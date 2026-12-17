//! HS-02A thermocouple conversion, factory calibration decoding, and fallback curve.

use crate::hardware::FactoryCalRaw;

pub const ADC_OVERSAMPLING: u32 = 8;
pub const ADC_MAX_READING: u16 = 4096 * 8;
pub const ADC_VDD_MV: u32 = 3300;
pub const DEFAULT_OP_AMP_GAIN: u32 = 57;

const STOCK_CAL_BIAS_140: i32 = 0x7F21;
const STOCK_CAL_BIAS_240: i32 = 0x7E77;
const STOCK_CAL_BIAS_340: i32 = 0x7DC4;

pub const CAL100_MIN_ABOVE_ZERO_UV: u16 = 50;
pub const CAL100_MAX_ABOVE_ZERO_UV: u16 = 3000;
pub const CAL100_MAX_UV: u16 = 6000;

const FALLBACK_SIGNAL_AT_100: i32 = 2000;
const FALLBACK_BLEND_UV: i32 = 300;
const S223: i32 = 5400;
const S273: i32 = 6680;
const S350: i32 = 8370;
const S400: i32 = 9610;
const S450: i32 = 11160;
const S500: i32 = 12710;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FactoryCal {
    pub valid: bool,
    pub count_140: u16,
    pub count_240: u16,
    pub count_340: u16,
}

impl FactoryCal {
    pub fn decode(raw: FactoryCalRaw) -> Self {
        if raw.word0 == 0xFFFF_FFFF {
            return Self::default();
        }
        let w140 = raw.word_140 & 0xFFFF;
        let w240 = raw.word_240 & 0xFFFF;
        let w340 = raw.word_340 & 0xFFFF;

        let a140 = (w140 as i32) - STOCK_CAL_BIAS_140;
        let a240 = (w240 as i32) - STOCK_CAL_BIAS_240;
        let a340 = (w340 as i32) - STOCK_CAL_BIAS_340;

        let count_140 = a140.max(0) as u16;
        let count_240 = a240.max(0) as u16;
        let count_340 = a340.max(0) as u16;

        // Neutral 0x8000 placeholder in all three words indicates an uncalibrated unit.
        if w140 == 0x8000 && w240 == 0x8000 && w340 == 0x8000 {
            return Self {
                valid: false,
                count_140,
                count_240,
                count_340,
            };
        }

        let valid = a140 >= 50 && a240 > a140 && a340 > a240 && a340 <= 1500;
        Self {
            valid,
            count_140,
            count_240,
            count_340,
        }
    }

    /// Direct absolute temperature in `0.1 C` anchored at ambient 25 C:
    /// `(0, 25 C) -> (a140, 140 C) -> (a240, 240 C) -> (a340, 340 C)` with linear extrapolation.
    pub fn convert_raw_x8_to_cx10(&self, raw_adc_x8: u16) -> i32 {
        let count_x10 = (u32::from(raw_adc_x8) * 10) / ADC_OVERSAMPLING;
        let a140_x10 = u32::from(self.count_140) * 10;
        let a240_x10 = u32::from(self.count_240) * 10;
        let a340_x10 = u32::from(self.count_340) * 10;

        let temp_x10 = if count_x10 <= a140_x10 {
            250 + (count_x10 * (1400 - 250)) / a140_x10.max(1)
        } else if count_x10 <= a240_x10 {
            1400 + ((count_x10 - a140_x10) * 1000) / a240_x10.saturating_sub(a140_x10).max(1)
        } else {
            2400 + ((count_x10 - a240_x10) * 1000) / a340_x10.saturating_sub(a240_x10).max(1)
        };
        temp_x10 as i32
    }
}

/// Converts x8 oversampled 12-bit tip ADC sum to amplifier-input microvolts (before offset removal).
pub fn raw_adc_x8_to_uv(raw_adc_x8: u16, op_amp_gain: u32) -> u32 {
    let vdd_mv_x10 = ADC_VDD_MV * 10;
    let raw_input_mv_x10 = (u32::from(raw_adc_x8) * vdd_mv_x10) / u32::from(ADC_MAX_READING);
    (raw_input_mv_x10 * 100) / op_amp_gain.max(1)
}

/// Evaluates the measured fallback absolute-temperature curve in `0.1 C` from raw amplifier uV.
pub fn fallback_uv_to_cx10(raw_uv: u32, cjc_offset_uv: u16, cal100_uv: u16) -> i32 {
    let offset = i32::from(cjc_offset_uv);
    let cal100 = i32::from(cal100_uv);
    // Clamp reading at the zero offset before applying the two-point linear blend.
    let input = (raw_uv as i32).max(offset);

    let mut zero = offset;
    let mut at100 = FALLBACK_SIGNAL_AT_100;
    if cal100 != 0 {
        let zero_from_100 = cal100 - FALLBACK_SIGNAL_AT_100;
        if zero_from_100 < zero {
            zero = zero_from_100;
        } else if cal100 - zero < S223 {
            at100 = cal100 - zero;
        }
    }

    let mut signal = input - zero;
    if zero < offset && input < offset + FALLBACK_BLEND_UV {
        signal = ((input - offset) * (offset + FALLBACK_BLEND_UV - zero)) / FALLBACK_BLEND_UV;
    }
    if signal <= 0 {
        return 250;
    }

    let x = signal as u32;
    let at100_u = at100.max(1) as u32;
    let s223 = S223 as u32;
    let s273 = S273 as u32;
    let s350 = S350 as u32;
    let s400 = S400 as u32;
    let s450 = S450 as u32;
    let s500 = S500 as u32;

    let temp_x10 = if x <= at100_u {
        interpolate(x, 0, 250, at100_u, 1000)
    } else if x <= s223 {
        interpolate(x, at100_u, 1000, s223, 2230)
    } else if x <= s273 {
        interpolate(x, s223, 2230, s273, 2730)
    } else if x <= s350 {
        interpolate(x, s273, 2730, s350, 3500)
    } else if x <= s400 {
        interpolate(x, s350, 3500, s400, 4000)
    } else if x <= s450 {
        interpolate(x, s400, 4000, s450, 4500)
    } else {
        interpolate(x, s450, 4500, s500, 5000)
    };
    temp_x10 as i32
}

fn interpolate(x: u32, lo_x: u32, lo_y: u32, hi_x: u32, hi_y: u32) -> u32 {
    lo_y + ((x - lo_x) * (hi_y - lo_y)) / (hi_x - lo_x).max(1)
}

#[derive(Debug, Clone, Copy)]
pub struct ThermoModel {
    pub factory_cal: FactoryCal,
    pub op_amp_gain: u32,
}

impl ThermoModel {
    pub const fn new(factory_cal: FactoryCal, op_amp_gain: u32) -> Self {
        Self {
            factory_cal,
            op_amp_gain,
        }
    }

    pub fn raw_x8_to_cx10(&self, raw_adc_x8: u16, cjc_offset_uv: u16, cal100_uv: u16) -> i32 {
        if self.factory_cal.valid {
            self.factory_cal.convert_raw_x8_to_cx10(raw_adc_x8)
        } else {
            let raw_uv = raw_adc_x8_to_uv(raw_adc_x8, self.op_amp_gain);
            fallback_uv_to_cx10(raw_uv, cjc_offset_uv, cal100_uv)
        }
    }

    pub fn max_measurable_c(&self, cjc_offset_uv: u16, cal100_uv: u16) -> i32 {
        (self.raw_x8_to_cx10(ADC_MAX_READING - 1, cjc_offset_uv, cal100_uv) / 10).saturating_sub(1)
    }

    pub const fn needs_user_cal(&self, cal100_uv: u16) -> bool {
        !self.factory_cal.valid && cal100_uv == 0
    }
}

pub const fn validate_cal100_uv(reading_uv: u32, cjc_offset_uv: u16) -> Option<u16> {
    let min_uv = (cjc_offset_uv as u32) + (CAL100_MIN_ABOVE_ZERO_UV as u32);
    let max_uv = (cjc_offset_uv as u32) + (CAL100_MAX_ABOVE_ZERO_UV as u32);
    if reading_uv >= min_uv && reading_uv <= max_uv && reading_uv <= (CAL100_MAX_UV as u32) {
        Some(reading_uv as u16)
    } else {
        None
    }
}

/// Converts x8 oversampled MCU temperature sensor sum to `0.1 C` (`3551 - sum / 4`).
pub const fn handle_temp_cx10(adc_sum_x8: u16) -> i32 {
    3551 - (adc_sum_x8 as i32) / 4
}

/// Converts x8 oversampled Vbus ADC sum and calibration divider to `0.1 V`.
pub const fn vbus_x10(adc_sum_x8: u16, voltage_div: u16) -> u16 {
    if voltage_div == 0 {
        return 0;
    }
    (((adc_sum_x8 as u32) * 6) / (voltage_div as u32)) as u16
}

pub const fn c_to_f(deg_c: i32) -> i32 {
    32 + (deg_c * 9) / 5
}

pub const fn f_to_c(deg_f: i32) -> i32 {
    if deg_f < 32 {
        0
    } else {
        ((deg_f - 32) * 5) / 9
    }
}

pub const fn cx10_to_fx10(deg_cx10: i32) -> i32 {
    320 + (deg_cx10 * 9) / 5
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn factory_cal_rejects_erased_and_placeholder_pages() {
        let erased = FactoryCal::decode(FactoryCalRaw {
            word0: 0xFFFF_FFFF,
            word_140: 0x8000,
            word_240: 0x8000,
            word_340: 0x8000,
        });
        assert!(!erased.valid);

        let placeholder = FactoryCal::decode(FactoryCalRaw {
            word0: 0x1234_5678,
            word_140: 0x8000,
            word_240: 0x8000,
            word_340: 0x8000,
        });
        assert!(!placeholder.valid);
        // Debug counts still exposed even when rejected.
        assert_eq!(placeholder.count_140, 223);
        assert_eq!(placeholder.count_240, 393);
        assert_eq!(placeholder.count_340, 572);
    }

    #[test]
    fn factory_cal_valid_curve_anchors_25c_and_extrapolates() {
        let cal = FactoryCal::decode(FactoryCalRaw {
            word0: 0x0000_0001,
            word_140: (STOCK_CAL_BIAS_140 + 250) as u32,
            word_240: (STOCK_CAL_BIAS_240 + 450) as u32,
            word_340: (STOCK_CAL_BIAS_340 + 650) as u32,
        });
        assert!(cal.valid);
        assert_eq!(cal.convert_raw_x8_to_cx10(0), 250);
        assert_eq!(cal.convert_raw_x8_to_cx10(250 * 8), 1400);
        assert_eq!(cal.convert_raw_x8_to_cx10(450 * 8), 2400);
        assert_eq!(cal.convert_raw_x8_to_cx10(650 * 8), 3400);
        assert_eq!(cal.convert_raw_x8_to_cx10(850 * 8), 4400);
    }

    #[test]
    fn fallback_curve_handles_negative_zero_from_100c_cal() {
        // 0 uV cold, 1300 uV at 100 C => zero = -700 uV, cold reads 25 C and 1300 uV reads 100 C.
        assert_eq!(fallback_uv_to_cx10(0, 0, 1300), 250);
        assert_eq!(fallback_uv_to_cx10(1300, 0, 1300), 1000);
        // Low-end 300 uV blend is monotonic without jumping on count 1.
        let low = fallback_uv_to_cx10(150, 0, 1300);
        assert!(low > 250 && low < 1000);
        // Standard points with zero offset.
        assert_eq!(fallback_uv_to_cx10(2000, 0, 0), 1000);
        assert_eq!(fallback_uv_to_cx10(5400, 0, 0), 2230);
        assert_eq!(fallback_uv_to_cx10(8370, 0, 0), 3500);
        assert_eq!(fallback_uv_to_cx10(9610, 0, 0), 4000);
        assert_eq!(fallback_uv_to_cx10(10540, 0, 0), 4300);
        assert_eq!(fallback_uv_to_cx10(11160, 0, 0), 4500);
        assert_eq!(fallback_uv_to_cx10(12090, 0, 0), 4800);
    }

    #[test]
    fn cal100_plausibility_rejects_hot_tip_and_no_signal() {
        assert_eq!(validate_cal100_uv(49, 0), None);
        assert_eq!(validate_cal100_uv(1300, 0), Some(1300));
        assert_eq!(validate_cal100_uv(3001, 0), None);
        assert_eq!(validate_cal100_uv(6001, 3500), None);
    }

    #[test]
    fn unit_and_sensor_helpers_match_expected_formulas() {
        assert_eq!(c_to_f(0), 32);
        assert_eq!(c_to_f(100), 212);
        assert_eq!(f_to_c(212), 100);
        assert_eq!(f_to_c(10), 0);
        assert_eq!(handle_temp_cx10(13107), 275);
        assert_eq!(vbus_x10(18000, 540), 200);
    }

    #[test]
    fn unordered_factory_cal_struct_does_not_underflow() {
        let cal = FactoryCal {
            valid: false,
            count_140: 300,
            count_240: 200,
            count_340: 100,
        };
        assert!(cal.convert_raw_x8_to_cx10(250 * 8) >= 250);
        assert!(cal.convert_raw_x8_to_cx10(350 * 8) >= 250);
    }
}
