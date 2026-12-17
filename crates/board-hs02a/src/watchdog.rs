//! Independent watchdog (`IWDG`) and raw-register emergency heater cutoff.

use cortex_m::asm;
use n32l403_pac::{Gpioa, Iwdg, Rcc, Tim1};

const KEY_WRITE_ENABLE: u16 = 0x5555;
const KEY_WRITE_DISABLE: u16 = 0x0000;
#[cfg(not(feature = "swd"))]
const KEY_RELOAD: u16 = 0xAAAA;
#[cfg(not(feature = "swd"))]
const KEY_ENABLE: u16 = 0xCCCC;
const PRESCALER_DIV256: u8 = 0x06;
const RELOAD_TICKS: u16 = 100;
const STS_POLL_LIMIT: u32 = 50_000;

/// Initializes and starts `IWDG` (~640 to 800 ms timeout). No-op under the `swd` debug feature.
#[expect(unsafe_code, reason = "writes IWDG key/prescaler/reload registers")]
pub fn init_iwdg(iwdg: &Iwdg) {
    // SAFETY: Standard N32L403 IWDG unlock/configure sequence with PVU/CRVU polls.
    unsafe {
        wait_sts_clear(iwdg, true, false);
        iwdg.iwdg_key()
            .write(|w| w.bits(u32::from(KEY_WRITE_ENABLE)));
        iwdg.iwdg_prediv()
            .write(|w| w.bits(u32::from(PRESCALER_DIV256)));

        wait_sts_clear(iwdg, false, true);
        iwdg.iwdg_key()
            .write(|w| w.bits(u32::from(KEY_WRITE_ENABLE)));
        iwdg.iwdg_relv().write(|w| w.bits(u32::from(RELOAD_TICKS)));
        iwdg.iwdg_key()
            .write(|w| w.bits(u32::from(KEY_WRITE_DISABLE)));

        #[cfg(not(feature = "swd"))]
        {
            iwdg.iwdg_key().write(|w| w.bits(u32::from(KEY_ENABLE)));
            wait_sts_clear(iwdg, true, true);
            iwdg.iwdg_key().write(|w| w.bits(u32::from(KEY_RELOAD)));
        }
    }
}

fn wait_sts_clear(iwdg: &Iwdg, check_pvu: bool, check_crvu: bool) {
    let mut guard = STS_POLL_LIMIT;
    while guard > 0 {
        let sts = iwdg.iwdg_sts().read();
        let pvu_busy = check_pvu && sts.pvu().bit_is_set();
        let crvu_busy = check_crvu && sts.crvu().bit_is_set();
        if !pvu_busy && !crvu_busy {
            break;
        }
        guard -= 1;
    }
}

/// Reloads the `IWDG` counter via raw peripheral pointer (usable from any task or init delay).
#[cfg_attr(
    not(feature = "swd"),
    expect(unsafe_code, reason = "writes write-only IWDG reload key register")
)]
#[inline]
pub fn feed_iwdg() {
    #[cfg(not(feature = "swd"))]
    // SAFETY: Writing 0xAAAA to IWDG.KEY is an atomic single-word reload with no aliasing UB.
    unsafe {
        (*Iwdg::PTR)
            .iwdg_key()
            .write(|w| w.bits(u32::from(KEY_RELOAD)));
    }
}

/// Raw-register emergency heater shutoff for panic/HardFault handlers.
///
/// Zeroes `TIM1.CCDAT1`, disables `TIM1.CCEN.CC1EN`, and forces `PA8` (`PWR_OUT`) to
/// push-pull GPIO output driven LOW. Leaves `TIM1.MOE` enabled so `PD14` (`TIM1_CH3N`,
/// LCD backlight) stays lit for on-LCD fault reporting.
#[expect(
    unsafe_code,
    reason = "panic/fault emergency MMIO shutoff of heater output"
)]
#[inline]
pub fn emergency_heater_cutoff() {
    // SAFETY: Called only on fatal fault/panic; checks APB2 clocks before touching TIM1/GPIOA
    // so early-boot faults cannot BusFault while physically de-energizing PA8.
    unsafe {
        let rcc = &*Rcc::PTR;
        let apb2 = rcc.rcc_apb2pclken().read();
        if apb2.tim1en().bit_is_set() {
            let tim1 = &*Tim1::PTR;
            tim1.timx_ccdat1().write(|w| w.bits(0));
            tim1.timx_ccen().modify(|_, w| w.cc1en().clear_bit());
        }

        if apb2.iopaen().bit_is_clear() {
            rcc.rcc_apb2pclken().modify(|_, w| w.iopaen().set_bit());
            asm::dsb();
        }
        let gpioa = &*Gpioa::PTR;
        // Clear PA8 output latch (PBC bit 8) then set PA8 to GPIO Out_PP (PMODE8 = 0b01).
        gpioa.gpiox_pbc().write(|w| w.bits(1 << 8));
        gpioa.gpiox_potype().modify(|_, w| w.pot8().clear_bit());
        gpioa.gpiox_pmode().modify(|_, w| w.pmode8().bits(0b01));
    }
}
