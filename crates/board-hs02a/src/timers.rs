//! TIM1 (20 kHz heater + LCD backlight), TIM2 (buzzer), and TIM4 (20 Hz ADC trigger/gate).

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, Ordering};

use n32l403_pac::{Rcc, Tim1, Tim2, Tim4};

pub const TIM1_PERIOD: u16 = 127;
pub const BUZZER_VOLUME: u16 = 6;
pub const TIM4_CC2_CUTOFF: u16 = 395;
pub const TIM4_CC1_ADC_TRIG: u16 = 398;
pub const TIM4_PERIOD: u16 = 399;
pub const PWM_SAFETY_RELOAD: u16 = 20;

static PENDING_PWM: AtomicU8 = AtomicU8::new(0);
static PWM_SAFETY_TIMER: AtomicU16 = AtomicU16::new(0);
static SHORT_LATCHED: AtomicBool = AtomicBool::new(false);
static FLASH_BUSY_DEPTH: AtomicU8 = AtomicU8::new(0);

/// Re-entrant RAII interlock preventing `TIM4` and `pid_task` from energizing the heater during
/// single-bank internal flash erase/program transactions.
#[derive(Debug)]
pub struct FlashHeaterGuard;

impl FlashHeaterGuard {
    /// Increments `FLASH_BUSY_DEPTH` and verifies both `TIM1.CCDAT1 == 0` and `PENDING_PWM == 0`
    /// on the outermost acquisition.
    ///
    /// Returns `None` if the heater is already active.
    pub fn try_acquire() -> Option<Self> {
        let prev = FLASH_BUSY_DEPTH.fetch_add(1, Ordering::SeqCst);
        if prev == 0 && (is_tim1_heater_active() || pending_heater_pwm() != 0) {
            FLASH_BUSY_DEPTH.fetch_sub(1, Ordering::Release);
            return None;
        }
        Some(Self)
    }
}

impl Drop for FlashHeaterGuard {
    fn drop(&mut self) {
        FLASH_BUSY_DEPTH.fetch_sub(1, Ordering::Release);
    }
}

#[inline]
pub fn is_flash_busy() -> bool {
    FLASH_BUSY_DEPTH.load(Ordering::Acquire) > 0
}

/// Initializes `TIM1` at 20 kHz (64 MHz / 25 / 128).
///
/// CH3N (`PD14`) drives the LCD backlight. CH1 (`PA8`) is only enabled when `enable_heater_ch1`
/// is `true`; during safe/sensor bring-up CH1 stays disabled and `CCDAT1 = 0`.
#[expect(
    unsafe_code,
    reason = "configures TIM1 prescaler, ARR, OC modes, and MOE"
)]
pub fn init_tim1(rcc: &Rcc, tim1: &Tim1, enable_heater_ch1: bool) {
    rcc.rcc_apb2prst().modify(|_, w| w.tim1rst().set_bit());
    rcc.rcc_apb2prst().modify(|_, w| w.tim1rst().clear_bit());
    rcc.rcc_apb2pclken().modify(|_, w| w.tim1en().set_bit());

    tim1.timx_ctrl1().write(|w| w.cnten().clear_bit());
    // SAFETY: PSC = 24 -> 2.56 MHz tick; AR = 127 -> 20 kHz period; PWM1 mode (0b110).
    unsafe {
        tim1.timx_psc().write(|w| w.bits(24));
        tim1.timx_ar().write(|w| w.bits(u32::from(TIM1_PERIOD)));
        tim1.timx_repcnt().write(|w| w.bits(0));
        tim1.timx_ccdat1().write(|w| w.bits(0));
        tim1.timx_ccdat3().write(|w| w.bits(0));

        tim1.timx_ccmod1()
            .modify(|_, w| w.cc1sel().bits(0).oc1m().bits(0b110).oc1fen().set_bit());
        tim1.timx_ccmod2()
            .modify(|_, w| w.cc3sel().bits(0).oc3m().bits(0b110).oc3fen().set_bit());

        // Enable CC3EN with CC3NEN (CC3NP=0) so TIM1_CH3N (PD14) outputs complementary !OC3REF
        // for the active-low LCD backlight driver (CCDAT3=0 -> HIGH/off).
        tim1.timx_ccen().modify(|_, w| {
            w.cc1p()
                .clear_bit()
                .cc1en()
                .bit(enable_heater_ch1)
                .cc3p()
                .clear_bit()
                .cc3en()
                .set_bit()
                .cc3np()
                .clear_bit()
                .cc3nen()
                .set_bit()
        });

        tim1.timx_evtgen().write(|w| w.udgn().set_bit());
        tim1.timx_sts().write(|w| w.bits(0));
        tim1.timx_bkdt().modify(|_, w| w.moen().set_bit());
        tim1.timx_ctrl1().modify(|_, w| w.cnten().set_bit());
    }
}

/// Initializes `TIM2` CH1 (`PA15`) for buzzer PWM (`PSC = 249`, `AR = 127`, ~1 kHz on 32 MHz APB1).
#[expect(
    unsafe_code,
    reason = "configures TIM2 prescaler, ARR, and CH1 PWM1 mode"
)]
pub fn init_tim2(rcc: &Rcc, tim2: &Tim2) {
    rcc.rcc_apb1prst().modify(|_, w| w.tim2rst().set_bit());
    rcc.rcc_apb1prst().modify(|_, w| w.tim2rst().clear_bit());
    rcc.rcc_apb1pclken().modify(|_, w| w.tim2en().set_bit());

    tim2.timx_ctrl1().write(|w| w.cnten().clear_bit());
    // SAFETY: PSC = 249, AR = 127 yields 1 kHz PWM on 32 MHz APB1 timer clock.
    unsafe {
        tim2.timx_psc().write(|w| w.bits(249));
        tim2.timx_ar().write(|w| w.bits(127));
        tim2.timx_ccdat1().write(|w| w.bits(0));
        tim2.timx_ccmod1()
            .modify(|_, w| w.cc1sel().bits(0).oc1m().bits(0b110));
        tim2.timx_ccen()
            .modify(|_, w| w.cc1p().clear_bit().cc1en().set_bit());
        tim2.timx_evtgen().write(|w| w.udgn().set_bit());
        tim2.timx_sts().write(|w| w.bits(0));
        tim2.timx_ctrl1().modify(|_, w| w.cnten().set_bit());
    }
}

/// Initializes `TIM4` at 20 Hz (`PSC = 3999` -> 8 kHz = 125 us/tick, `AR = 399`):
/// - `CC2 = 395`: interrupt stops `TIM1.CCDAT1 = 0` (375 us settle window before ADC)
/// - `CC1 = 398`: `TRGO = OC1` triggers 4x injected ADC (126 us finishes before Update at 399->0)
/// - `Update`: decrements `PWMSafetyTimer` and reloads `TIM1.CCDAT1` when safe
#[expect(
    unsafe_code,
    reason = "configures TIM4 prescaler, compare values, and TRGO"
)]
pub fn init_tim4(rcc: &Rcc, tim4: &Tim4) {
    rcc.rcc_apb1prst().modify(|_, w| w.tim4rst().set_bit());
    rcc.rcc_apb1prst().modify(|_, w| w.tim4rst().clear_bit());
    rcc.rcc_apb1pclken().modify(|_, w| w.tim4en().set_bit());

    tim4.timx_ctrl1()
        .write(|w| w.cnten().clear_bit().arpen().set_bit());
    // SAFETY: PSC = 3999 (8 kHz tick), AR = 399 (20 Hz), CC2 = 395, CC1 = 398, TRGO = OC1.
    unsafe {
        tim4.timx_psc().write(|w| w.bits(3999));
        tim4.timx_ar().write(|w| w.bits(u32::from(TIM4_PERIOD)));
        tim4.timx_ccdat1()
            .write(|w| w.bits(u32::from(TIM4_CC1_ADC_TRIG)));
        tim4.timx_ccdat2()
            .write(|w| w.bits(u32::from(TIM4_CC2_CUTOFF)));

        tim4.timx_ccmod1().modify(|_, w| {
            w.cc1sel()
                .bits(0)
                .oc1m()
                .bits(0b110)
                .oc1fen()
                .set_bit()
                .cc2sel()
                .bits(0)
                .oc2m()
                .bits(0b110)
                .oc2fen()
                .set_bit()
        });
        tim4.timx_ccen().modify(|_, w| {
            w.cc1p()
                .set_bit()
                .cc1en()
                .set_bit()
                .cc2p()
                .set_bit()
                .cc2en()
                .set_bit()
        });
        // TRGO = OC1 (MMSEL = 0b011 = TIM_TRGO_SRC_OC1).
        tim4.timx_ctrl2().modify(|_, w| w.mmsel().bits(0b011));

        tim4.timx_evtgen().write(|w| w.udgn().set_bit());
        tim4.timx_sts().write(|w| w.bits(0));
        tim4.timx_dinten()
            .modify(|_, w| w.uien().set_bit().cc2ien().set_bit());
        tim4.timx_ctrl1().modify(|_, w| w.cnten().set_bit());
    }
}

#[expect(unsafe_code, reason = "writes TIM1.CCDAT3 backlight duty register")]
#[inline]
pub fn set_backlight(brightness: u8) {
    let full = u32::from(TIM1_PERIOD) + 1;
    let duty = if brightness == 0 {
        0
    } else if brightness >= 105 {
        full
    } else {
        (u32::from(brightness) * full + 52) / 105
    };
    // SAFETY: CCDAT3 controls only TIM1_CH3N (LCD_BL on PD14), independent of CH1.
    unsafe {
        (*Tim1::PTR).timx_ccdat3().write(|w| w.bits(duty));
    }
}

#[expect(unsafe_code, reason = "writes TIM2.CCDAT1 buzzer duty register")]
#[inline]
pub fn set_buzzer(on: bool) {
    let duty = if on { u32::from(BUZZER_VOLUME) } else { 0 };
    // SAFETY: CCDAT1 on TIM2 drives only the buzzer on PA15.
    unsafe {
        (*Tim2::PTR).timx_ccdat1().write(|w| w.bits(duty));
    }
}

#[inline]
pub fn set_pending_heater_pwm(duty: u8) {
    let clamped = if is_flash_busy() || SHORT_LATCHED.load(Ordering::Acquire) {
        0
    } else {
        duty.min(TIM1_PERIOD as u8)
    };
    PENDING_PWM.store(clamped, Ordering::Release);
    PWM_SAFETY_TIMER.store(PWM_SAFETY_RELOAD, Ordering::Release);
}

#[inline]
pub fn latch_hardware_short() {
    SHORT_LATCHED.store(true, Ordering::Release);
    PENDING_PWM.store(0, Ordering::Release);
}

#[inline]
pub fn clear_hardware_short() {
    SHORT_LATCHED.store(false, Ordering::Release);
}

#[inline]
pub fn is_hardware_short_latched() -> bool {
    SHORT_LATCHED.load(Ordering::Acquire)
}

#[inline]
pub fn pending_heater_pwm() -> u8 {
    PENDING_PWM.load(Ordering::Acquire)
}

/// Returns `true` if `TIM1` CH1 heater output duty is currently non-zero.
#[expect(unsafe_code, reason = "reads TIM1.CCDAT1 register atomically")]
#[inline]
pub fn is_tim1_heater_active() -> bool {
    // SAFETY: Single-word volatile read of TIM1.CCDAT1.
    unsafe { (*Tim1::PTR).timx_ccdat1().read().bits() != 0 }
}

/// `TIM4_IRQHandler` body: enforces the thermocouple settling shutoff on `CC2` and
/// reloads `TIM1.CCDAT1` on `Update` using `saturating_sub(1)` on `PWMSafetyTimer`.
#[expect(
    unsafe_code,
    reason = "clears TIM4.STS rc_w0 flags and writes TIM1.CCDAT1"
)]
pub fn handle_tim4_irq(allow_heater: bool) {
    // SAFETY: Called from TIM4 ISR; TIM4.STS is rc_w0 (write 0 to clear specific flags).
    unsafe {
        let tim4 = &*Tim4::PTR;
        let tim1 = &*Tim1::PTR;
        let sts = tim4.timx_sts().read();

        if sts.uditf().bit_is_set() {
            // Write 0 to UDITF (bit 0), 1 to all other bits.
            tim4.timx_sts().write(|w| w.bits(!0x0001u32));
            let cur = PWM_SAFETY_TIMER.load(Ordering::Acquire);
            let remaining = cur.saturating_sub(1);
            if cur > 0 {
                let _ = PWM_SAFETY_TIMER.compare_exchange(
                    cur,
                    remaining,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
            }
            if !allow_heater
                || remaining == 0
                || SHORT_LATCHED.load(Ordering::Acquire)
                || is_flash_busy()
            {
                tim1.timx_ccdat1().write(|w| w.bits(0));
            } else {
                let duty = u32::from(PENDING_PWM.load(Ordering::Acquire));
                tim1.timx_ccdat1().write(|w| w.bits(duty));
            }
        }

        if sts.cc2itf().bit_is_set() {
            // Write 0 to CC2ITF (bit 2), 1 to all other bits.
            tim4.timx_sts().write(|w| w.bits(!0x0004u32));
            tim1.timx_ccdat1().write(|w| w.bits(0));
        }
    }
}
