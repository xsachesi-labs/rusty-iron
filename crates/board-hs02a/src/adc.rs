//! N32L403 ADC + circular DMA1 Ch1 scan, hardware AWD short latch, and synchronized shunt probe.

use core::ptr;
use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

use iron_core::hardware::ResistanceProbeRaw;
use iron_core::safety::{SHORT_PROBE_AVG_ADC, SHORT_PROBE_PEAK_ADC};
use n32l403_pac::{Adc, Dma, Rcc, Tim1, Tim4};

use crate::clocks::delay_us;
use crate::timers::{TIM1_PERIOD, latch_hardware_short};

pub const ADC_CH_TEMP: u8 = 2; // PA1
pub const ADC_CH_3V3: u8 = 3; // PA2
pub const ADC_CH_VBUS: u8 = 9; // PB0
pub const ADC_CH_CURR: u8 = 10; // PB1
pub const ADC_CH_DIE_TEMP: u8 = 17;

pub const ADC_AWD_HIGH_THRESHOLD: u16 = 3950;
const SAMP_55_5: u8 = 0x05;
const SAMP_239_5: u8 = 0x07;
const EXTJSEL_T4_TRGO: u8 = 0x05;
const EXTJSEL_NONE: u8 = 0x07;
const ADC_STS_MASK: u32 = 0x7F;
const ADC_FLAG_AWDG: u32 = 1 << 0;
const ADC_FLAG_JENDC: u32 = 1 << 2;

const ADC_LDO_CTR_ADDR: *mut u32 = (0x4002_0800 + 0x60) as *mut u32;
const VREF_CTRL_ADDR: *mut u32 = (0x4000_1800 + 0x24) as *mut u32;

const DMA_CHANNELS: usize = 4;
const DMA_OVERSAMPLE: usize = 8;
const DMA_BUF_LEN: usize = DMA_CHANNELS * DMA_OVERSAMPLE;

// AtomicU16 has identical size/alignment to u16 and avoids `static mut` UB in edition 2024.
static DMA_RING: [AtomicU16; DMA_BUF_LEN] = [const { AtomicU16::new(0) }; DMA_BUF_LEN];
static AWD_TRIP_COUNT: AtomicU8 = AtomicU8::new(0);
static LAST_INJECTED_BURST: [AtomicU16; 4] = [const { AtomicU16::new(0) }; 4];

/// Initializes circular DMA1 Ch1 (32 halfwords) and the N32L403 ADC (regular scan +
/// TIM4-triggered 4x injected thermocouple + AWD shunt overcurrent watchdog).
pub fn init_adc_and_dma(rcc: &Rcc, dma: &Dma, adc: &Adc) {
    rcc.rcc_ahbprst().modify(|_, w| w.adcrst().set_bit());
    rcc.rcc_ahbprst().modify(|_, w| w.adcrst().clear_bit());
    rcc.rcc_ahbpclken()
        .modify(|_, w| w.dmaen().set_bit().adcen().set_bit());
    init_dma_ch1(dma, adc);
    init_adc_channels(adc);
    enable_and_calibrate_adc(adc);
}

#[expect(
    unsafe_code,
    reason = "configures DMA1 Ch1 circular ADC transfer into static DMA_RING"
)]
fn init_dma_ch1(dma: &Dma, adc: &Adc) {
    let periph_addr = adc.adc_dat().as_ptr() as u32;
    let mem_addr = DMA_RING.as_ptr() as u32;
    // SAFETY: DMA_RING is static for program lifetime; circular count matches DMA_BUF_LEN.
    unsafe {
        dma.dma_chcfg1().write(|w| w.bits(0));
        dma.dma_intclr().write(|w| w.bits(0x0F));
        dma.dma_paddr1().write(|w| w.bits(periph_addr));
        dma.dma_maddr1().write(|w| w.bits(mem_addr));
        dma.dma_txnum1().write(|w| w.bits(DMA_BUF_LEN as u32));
        dma.dma_chsel1().write(|w| w.ch_sel().bits(0)); // DMA_REMAP_ADC1 = 0
        dma.dma_chcfg1().write(|w| {
            w.dir()
                .clear_bit()
                .circ()
                .set_bit()
                .pinc()
                .clear_bit()
                .minc()
                .set_bit()
                .psize()
                .bits(0b01)
                .msize()
                .bits(0b01)
                .priolvl()
                .bits(0b00)
                .mem2mem()
                .clear_bit()
                .chen()
                .set_bit()
        });
    }
}

#[expect(
    unsafe_code,
    reason = "writes undocumented N32L403 ADC_LDO/VREF registers and ADC channel sequencers"
)]
fn init_adc_channels(adc: &Adc) {
    // SAFETY: N32L403 ADC LDO (0x4002_0860) and VREF1P2/2P0 (0x4000_1824) silicon enable bits
    // plus valid channel/sequencer encodings.
    unsafe {
        let ldo = ptr::read_volatile(ADC_LDO_CTR_ADDR);
        ptr::write_volatile(ADC_LDO_CTR_ADDR, ldo | 0x0000_0028);
        let vref = ptr::read_volatile(VREF_CTRL_ADDR);
        ptr::write_volatile(VREF_CTRL_ADDR, vref | (1 << 13) | (1 << 20));

        adc.adc_ctrl1().write(|w| {
            w.scanmd()
                .set_bit()
                .awdgch()
                .bits(ADC_CH_CURR)
                .awdgsglen()
                .set_bit()
                .awdgerch()
                .set_bit()
                .jendcien()
                .set_bit()
        });
        adc.adc_ctrl2().write(|w| {
            w.ctu()
                .set_bit()
                .alig()
                .clear_bit()
                .extrsel()
                .bits(0b111)
                .endma()
                .set_bit()
                .tempen()
                .set_bit()
                .extjsel()
                .bits(EXTJSEL_T4_TRGO)
                .extjtrig()
                .set_bit()
        });

        adc.adc_smpr2().modify(|_, w| {
            w.samp2()
                .bits(SAMP_239_5)
                .samp3()
                .bits(SAMP_239_5)
                .samp9()
                .bits(SAMP_239_5)
        });
        adc.adc_smpr1()
            .modify(|_, w| w.samp10().bits(SAMP_239_5).samp17().bits(SAMP_239_5));

        adc.adc_rseq1().modify(|_, w| w.len().bits(3));
        adc.adc_rseq3().write(|w| {
            w.seq1()
                .bits(ADC_CH_3V3)
                .seq2()
                .bits(ADC_CH_CURR)
                .seq3()
                .bits(ADC_CH_DIE_TEMP)
                .seq4()
                .bits(ADC_CH_VBUS)
        });
        adc.adc_jseq().write(|w| {
            w.jlen()
                .bits(3)
                .jseq1()
                .bits(ADC_CH_TEMP)
                .jseq2()
                .bits(ADC_CH_TEMP)
                .jseq3()
                .bits(ADC_CH_TEMP)
                .jseq4()
                .bits(ADC_CH_TEMP)
        });
        adc.adc_wdghigh()
            .write(|w| w.bits(u32::from(ADC_AWD_HIGH_THRESHOLD)));
        adc.adc_wdglow().write(|w| w.bits(0));
    }
}

fn enable_and_calibrate_adc(adc: &Adc) {
    adc.adc_ctrl2().modify(|_, w| w.on().set_bit());
    delay_us(20);
    while !adc.adc_ctrl3().read().rdy().bit_is_set() {}

    if adc.adc_calfact().read().bits() == 0 {
        adc.adc_ctrl2().modify(|_, w| w.encal().set_bit());
        delay_us(20);
        while adc.adc_ctrl2().read().encal().bit_is_set() && adc.adc_calfact().read().bits() == 0 {}
    }

    clear_adc_flags(adc, ADC_FLAG_AWDG | ADC_FLAG_JENDC);
    adc.adc_ctrl1().modify(|_, w| w.awdgien().set_bit());
    adc.adc_ctrl2()
        .modify(|_, w| w.extrtrig().set_bit().swstrrch().set_bit());
}

#[expect(unsafe_code, reason = "clears ADC.STS rc_w0 flags masked with 0x7F")]
#[inline]
fn clear_adc_flags(adc: &n32l403_pac::adc::RegisterBlock, mask: u32) {
    // SAFETY: ADC.STS uses write-0-to-clear masked to bits [6:0].
    adc.adc_sts()
        .write(|w| unsafe { w.bits((!mask) & ADC_STS_MASK) });
}

/// Re-enables the hardware shunt overcurrent watchdog after a disconnected tip resets the fault.
#[expect(unsafe_code, reason = "clears AWDG flag and sets CTRL1.AWDGIEN")]
pub fn enable_current_watchdog() {
    cortex_m::interrupt::free(|_| {
        // SAFETY: Interrupts are masked so the prio-4 ADC ISR cannot race on ADC_CTRL1 RMW.
        unsafe {
            let adc = &*Adc::PTR;
            clear_adc_flags(adc, ADC_FLAG_AWDG);
            adc.adc_ctrl1().modify(|_, w| w.awdgien().set_bit());
        }
    });
}

/// `ADC_IRQHandler` body: latches hardware short on 2 AWD trips within one 50 ms `JENDC` window
/// while heating, and captures the 4-sample injected thermocouple burst on `JENDC`.
///
/// Returns `true` when an injected conversion completed and the PID task should be pended.
#[expect(unsafe_code, reason = "handles ADC AWD and JENDC interrupts")]
pub fn handle_adc_irq() -> bool {
    // SAFETY: Runs inside ADC_IRQHandler (highest priority); accesses ADC and TIM1.CCDAT1.
    unsafe {
        let adc = &*Adc::PTR;
        let tim1 = &*Tim1::PTR;
        let sts = adc.adc_sts().read();
        let ctrl1 = adc.adc_ctrl1().read();

        if sts.awdg().bit_is_set() && ctrl1.awdgien().bit_is_set() {
            clear_adc_flags(adc, ADC_FLAG_AWDG);
            if tim1.timx_ccdat1().read().bits() > 0 {
                let trips = AWD_TRIP_COUNT
                    .fetch_add(1, Ordering::AcqRel)
                    .saturating_add(1);
                if trips >= 2 {
                    tim1.timx_ccdat1().write(|w| w.bits(0));
                    latch_hardware_short();
                    adc.adc_ctrl1().modify(|_, w| w.awdgien().clear_bit());
                }
            }
        }

        if sts.jendc().bit_is_set() && ctrl1.jendcien().bit_is_set() {
            clear_adc_flags(adc, ADC_FLAG_JENDC);
            AWD_TRIP_COUNT.store(0, Ordering::Release);
            LAST_INJECTED_BURST[0].store(adc.adc_jdat1().read().bits() as u16, Ordering::Release);
            LAST_INJECTED_BURST[1].store(adc.adc_jdat2().read().bits() as u16, Ordering::Release);
            LAST_INJECTED_BURST[2].store(adc.adc_jdat3().read().bits() as u16, Ordering::Release);
            LAST_INJECTED_BURST[3].store(adc.adc_jdat4().read().bits() as u16, Ordering::Release);
            return true;
        }
    }
    false
}

pub fn last_injected_tip_burst() -> [u16; 4] {
    cortex_m::interrupt::free(|_| {
        [
            LAST_INJECTED_BURST[0].load(Ordering::Acquire),
            LAST_INJECTED_BURST[1].load(Ordering::Acquire),
            LAST_INJECTED_BURST[2].load(Ordering::Acquire),
            LAST_INJECTED_BURST[3].load(Ordering::Acquire),
        ]
    })
}

pub fn regular_handle_temp_sum_x8() -> u16 {
    sum_regular_channel(2)
}

pub fn regular_vbus_sum_x8() -> u16 {
    sum_regular_channel(3)
}

pub fn regular_shunt_samples() -> [u16; 8] {
    let mut out = [0u16; 8];
    for (slot, dst) in out.iter_mut().enumerate() {
        *dst = DMA_RING[slot * DMA_CHANNELS + 1].load(Ordering::Relaxed);
    }
    out
}

fn sum_regular_channel(channel_idx: usize) -> u16 {
    let mut sum = 0u32;
    for slot in 0..DMA_OVERSAMPLE {
        sum += u32::from(DMA_RING[slot * DMA_CHANNELS + channel_idx].load(Ordering::Relaxed));
    }
    sum as u16
}

/// Runs the synchronized 25/100 us solid-ON (`TIM1.CCDAT1 = 128`) shunt/Vbus resistance probe.
///
/// If `TIM4.CNT` is in `395..=399` (normal post-`JENDC` arrival), polls tightly (`<= 125 us`) for
/// wrap to `0`; if `TIM4.CNT` is in `320..395`, returns `None` immediately so the caller retries on
/// the next 50 ms tick without stalling. Inside a critical section, interleaves `ADC_CURR` and
/// `ADC_VBUS` at 55.5 cycles, tests for a dead short at 25 us before settling to 100 us, and
/// unconditionally restores `TIM1.CCDAT1 = 0`, regular 239.5-cycle sample times, and 4x `ADC_TEMP`.
#[expect(
    unsafe_code,
    reason = "reconfigures ADC injected channels and pulses TIM1 inside IRQ-free section"
)]
pub fn run_synchronized_resistance_probe() -> Option<ResistanceProbeRaw> {
    // SAFETY: Single-word volatile read of TIM4.CNT.
    let initial_cnt = unsafe { (*Tim4::PTR).timx_cnt().read().bits() };
    if (320..395).contains(&initial_cnt) {
        return None;
    }
    if initial_cnt >= 395 {
        let mut wait_guard = 10_000u32;
        // SAFETY: Single-word volatile read of TIM4.CNT waiting <= 125 us for 399 -> 0 wrap.
        while unsafe { (*Tim4::PTR).timx_cnt().read().bits() } >= 320 {
            if wait_guard == 0 {
                return None;
            }
            wait_guard -= 1;
        }
    }

    cortex_m::interrupt::free(|_| {
        // SAFETY: Interrupts are masked; ADC and TIM1 cannot be preempted by ADC/TIM4 ISRs.
        unsafe {
            let adc = &*Adc::PTR;
            let tim1 = &*Tim1::PTR;
            tim1.timx_ccdat1().write(|w| w.bits(0));
            adc.adc_ctrl1()
                .modify(|_, w| w.jendcien().clear_bit().awdgien().clear_bit());
            adc.adc_ctrl2()
                .modify(|_, w| w.extjtrig().clear_bit().extjsel().bits(EXTJSEL_NONE));

            // 55.5 cycles (~8.5 us/conv) handles Vbus divider impedance while interleaving CURR/VBUS.
            adc.adc_smpr1().modify(|_, w| w.samp10().bits(SAMP_55_5));
            adc.adc_smpr2().modify(|_, w| w.samp9().bits(SAMP_55_5));
            adc.adc_jseq().write(|w| {
                w.jlen()
                    .bits(3)
                    .jseq1()
                    .bits(ADC_CH_CURR)
                    .jseq2()
                    .bits(ADC_CH_VBUS)
                    .jseq3()
                    .bits(ADC_CH_CURR)
                    .jseq4()
                    .bits(ADC_CH_VBUS)
            });

            let off = probe_injected_curr_vbus(adc);
            let mut on = None;
            if off.is_some() {
                // AR + 1 = 128 forces 100% solid ON without a 1-tick notch every 50 us.
                tim1.timx_ccdat1()
                    .write(|w| w.bits(u32::from(TIM1_PERIOD) + 1));
                wait_tim1_ticks(tim1, 64); // 25 us
                on = probe_injected_curr_vbus(adc);
                if let Some((avg_25, peak_25, _)) = on
                    && avg_25 < SHORT_PROBE_AVG_ADC
                    && peak_25 < SHORT_PROBE_PEAK_ADC
                {
                    wait_tim1_ticks(tim1, 192); // +75 us = 100 us total settle
                    on = probe_injected_curr_vbus(adc).map(|(avg_100, peak_100, vbus_100)| {
                        (avg_100, peak_25.max(peak_100), vbus_100)
                    });
                }
                tim1.timx_ccdat1().write(|w| w.bits(0));
            }

            // Restore regular channel sample times and 4x ADC_TEMP TIM4-triggered injected sequence.
            adc.adc_smpr1().modify(|_, w| w.samp10().bits(SAMP_239_5));
            adc.adc_smpr2().modify(|_, w| w.samp9().bits(SAMP_239_5));
            adc.adc_jseq().write(|w| {
                w.jlen()
                    .bits(3)
                    .jseq1()
                    .bits(ADC_CH_TEMP)
                    .jseq2()
                    .bits(ADC_CH_TEMP)
                    .jseq3()
                    .bits(ADC_CH_TEMP)
                    .jseq4()
                    .bits(ADC_CH_TEMP)
            });
            adc.adc_ctrl2()
                .modify(|_, w| w.extjsel().bits(EXTJSEL_T4_TRGO).extjtrig().set_bit());
            clear_adc_flags(adc, ADC_FLAG_JENDC | ADC_FLAG_AWDG);
            adc.adc_ctrl1().modify(|_, w| w.jendcien().set_bit());

            match (off, on) {
                (Some((off_adc, _, _)), Some((on_adc, peak_adc, loaded_vbus_adc))) => {
                    Some(ResistanceProbeRaw {
                        off_adc,
                        on_adc,
                        peak_adc,
                        loaded_vbus_adc,
                    })
                }
                _ => None,
            }
        }
    })
}

#[expect(
    unsafe_code,
    reason = "software-triggers injected ADC conversion inside critical section"
)]
fn probe_injected_curr_vbus(adc: &n32l403_pac::adc::RegisterBlock) -> Option<(u16, u16, u16)> {
    // SAFETY: Called only inside run_synchronized_resistance_probe with IRQs masked.
    unsafe {
        adc.adc_sts()
            .write(|w| w.bits((!ADC_FLAG_JENDC) & ADC_STS_MASK));
        adc.adc_ctrl2()
            .modify(|_, w| w.extjtrig().set_bit().swstrjch().set_bit());
        let mut guard = 5_000u32;
        while !adc.adc_sts().read().jendc().bit_is_set() {
            if guard == 0 {
                return None;
            }
            guard -= 1;
        }
        let c0 = adc.adc_jdat1().read().bits() as u16;
        let v0 = adc.adc_jdat2().read().bits() as u16;
        let c1 = adc.adc_jdat3().read().bits() as u16;
        let v1 = adc.adc_jdat4().read().bits() as u16;
        adc.adc_sts()
            .write(|w| w.bits((!ADC_FLAG_JENDC) & ADC_STS_MASK));
        Some((c0.midpoint(c1), c0.max(c1), v0.midpoint(v1)))
    }
}

fn wait_tim1_ticks(tim1: &n32l403_pac::tim1::RegisterBlock, ticks: u16) {
    let mut last = tim1.timx_cnt().read().bits() as u16;
    let mut acc = 0u16;
    let mut guard = 5_000u32;
    while acc < ticks && guard > 0 {
        let now = tim1.timx_cnt().read().bits() as u16;
        acc = acc.saturating_add(now.wrapping_sub(last) & TIM1_PERIOD);
        last = now;
        guard -= 1;
    }
}
