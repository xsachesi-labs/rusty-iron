//! Status LED (PA13), 100 Hz software-PWM button backlight (PA14), backlight, and buzzer.

use core::sync::atomic::{AtomicU8, Ordering};

use iron_core::hardware::{BoardFeedback, StatusLed};

use crate::gpio::{set_led1, set_led2};
use crate::timers::{set_backlight, set_buzzer};

static BUTTON_LIGHT_LEVEL: AtomicU8 = AtomicU8::new(0);
static BUTTON_LIGHT_PHASE: AtomicU8 = AtomicU8::new(0);

/// Advances the 10-phase 100 Hz software PWM for `LED1` (`PA14`) from the 1 kHz `SysTick` ISR.
#[inline]
pub fn tick_button_backlight_pwm() {
    let prev = BUTTON_LIGHT_PHASE.load(Ordering::Relaxed);
    let next = if prev + 1 >= 10 { 0 } else { prev + 1 };
    BUTTON_LIGHT_PHASE.store(next, Ordering::Relaxed);
    let level = BUTTON_LIGHT_LEVEL.load(Ordering::Relaxed);
    set_led1(next < level);
}

#[derive(Debug, Default)]
pub struct Hs02aFeedback {
    led_on: bool,
    last_led_ms: u32,
}

impl Hs02aFeedback {
    pub const fn new() -> Self {
        Self {
            led_on: false,
            last_led_ms: 0,
        }
    }
}

impl BoardFeedback for Hs02aFeedback {
    fn set_status_led(&mut self, state: StatusLed, now_ms: u32) {
        let delta = now_ms.wrapping_sub(self.last_led_ms);
        match state {
            StatusLed::Hot => self.led_on = true,
            StatusLed::Heating => {
                if delta >= 200 {
                    self.led_on = !self.led_on;
                    self.last_led_ms = now_ms;
                }
            }
            StatusLed::CoolingStillHot => {
                if self.led_on && delta >= 100 {
                    self.led_on = false;
                    self.last_led_ms = now_ms;
                } else if !self.led_on && delta >= 900 {
                    self.led_on = true;
                    self.last_led_ms = now_ms;
                }
            }
            StatusLed::Off | StatusLed::Standby => self.led_on = false,
        }
        set_led2(self.led_on);
    }

    fn set_button_backlight(&mut self, level: u8) {
        BUTTON_LIGHT_LEVEL.store(level.min(10), Ordering::Relaxed);
    }

    fn set_display_brightness(&mut self, brightness: u8) {
        set_backlight(brightness);
    }

    fn set_buzzer(&mut self, on: bool) {
        set_buzzer(on);
    }
}
