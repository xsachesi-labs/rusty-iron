//! Dual-gain integer PID controller, power conversion, and rolling filters.

use crate::hardware::PidGains;

pub const POWER_PWM_TICKS: u16 = 395;
pub const TOTAL_PWM_TICKS: u16 = 400;
pub const TIM1_MAX_DUTY: u8 = 127;
pub const TIM1_PWM_STEPS: u32 = 128;
pub const PID_INPUT_SCALE: i32 = 10;
pub const WATT_EMA_WEIGHT: i32 = 96;

#[derive(Debug, Clone, Copy)]
pub struct RollingAverage<const N: usize> {
    buf: [u16; N],
    sum: u32,
    idx: usize,
}

impl<const N: usize> Default for RollingAverage<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> RollingAverage<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            sum: 0,
            idx: 0,
        }
    }

    pub fn update(&mut self, sample: u16) -> u16 {
        let slot = self.idx % N;
        if let Some(cell) = self.buf.get_mut(slot) {
            self.sum = self.sum.wrapping_sub(u32::from(*cell));
            self.sum = self.sum.wrapping_add(u32::from(sample));
            *cell = sample;
            self.idx = (slot + 1) % N;
        }
        self.average()
    }

    pub fn fill(&mut self, sample: u16) {
        self.buf = [sample; N];
        self.sum = u32::from(sample) * (N as u32);
        self.idx = 0;
    }

    pub fn average(&self) -> u16 {
        (self.sum / (N as u32)) as u16
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WattEma {
    sum: i32,
}

impl WattEma {
    pub const fn new() -> Self {
        Self { sum: 0 }
    }

    pub fn update(&mut self, watts_x10: i32) -> i32 {
        self.sum = (watts_x10 * WATT_EMA_WEIGHT + self.sum * (256 - WATT_EMA_WEIGHT)) / 256;
        self.sum
    }

    pub const fn average(&self) -> i32 {
        self.sum
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DualGainPid {
    gains: PidGains,
    min_temp_c: i32,
    previous_reading: i32,
    has_reading: bool,
    integral_sum: i32,
    hold_setpoint: i32,
    in_band_ms: u32,
    holding: bool,
}

impl DualGainPid {
    pub const fn new(gains: PidGains, min_temp_c: u16) -> Self {
        Self {
            gains,
            min_temp_c: min_temp_c as i32,
            previous_reading: 0,
            has_reading: false,
            integral_sum: 0,
            hold_setpoint: 0,
            in_band_ms: 0,
            holding: false,
        }
    }

    pub const fn is_holding(&self) -> bool {
        self.holding
    }

    pub const fn integral_sum(&self) -> i32 {
        self.integral_sum
    }

    pub fn reset(&mut self) {
        self.previous_reading = 0;
        self.has_reading = false;
        self.integral_sum = 0;
        self.hold_setpoint = 0;
        self.in_band_ms = 0;
        self.holding = false;
    }

    /// Computes heater demand in `0.1 W` (`x10 W`) from `setpoint_c` (whole C),
    /// `reading_cx10` (`0.1 C`), `interval_ms`, and `max_output_w10`.
    pub fn update(
        &mut self,
        setpoint_c: i32,
        reading_cx10: i32,
        interval_ms: u32,
        max_output_w10: i32,
    ) -> i32 {
        if setpoint_c < self.min_temp_c {
            self.reset();
            return 0;
        }
        let setpoint_x10 = setpoint_c * PID_INPUT_SCALE;
        let error = setpoint_x10 - reading_cx10;
        let dt_ms = interval_ms.clamp(1, 10_000) as i32;

        self.update_hold_state(setpoint_x10, error.abs(), interval_ms);

        let (kp, kd) = if self.holding {
            (self.gains.kp_hold, self.gains.kd_hold)
        } else {
            (self.gains.kp_approach, self.gains.kd_approach)
        };

        let p_term = (kp * error) / PID_INPUT_SCALE;
        let i_term = self.integral_sum / 100;
        // Differentiate measured temperature rather than error to avoid startup and setpoint kicks.
        let reading_delta = if self.has_reading {
            reading_cx10 - self.previous_reading
        } else {
            0
        };
        let d_term = (kd * -reading_delta) / (dt_ms * PID_INPUT_SCALE);
        let raw_output = p_term + i_term + d_term;

        self.update_integral(error, reading_delta, raw_output, max_output_w10, dt_ms);
        self.previous_reading = reading_cx10;
        self.has_reading = true;

        raw_output.max(0).min(max_output_w10.max(0))
    }

    fn update_hold_state(&mut self, setpoint_x10: i32, away_x10: i32, interval_ms: u32) {
        if setpoint_x10 != self.hold_setpoint {
            self.hold_setpoint = setpoint_x10;
            self.holding = false;
            self.in_band_ms = 0;
        }
        if away_x10 <= self.gains.hold_arrive_c * PID_INPUT_SCALE {
            self.in_band_ms = self.in_band_ms.saturating_add(interval_ms).min(60_000);
        } else {
            self.in_band_ms = 0;
        }
        if !self.holding && self.in_band_ms >= self.gains.hold_settle_ms {
            self.holding = true;
        } else if self.holding && away_x10 > self.gains.hold_leave_c * PID_INPUT_SCALE {
            self.holding = false;
        }
    }

    fn update_integral(
        &mut self,
        error: i32,
        reading_delta: i32,
        raw_output: i32,
        max_output: i32,
        dt_ms: i32,
    ) {
        let sat_high = raw_output >= max_output && error > 0;
        let sat_low = raw_output <= 0 && error < 0;
        let inside_zone = self.gains.integral_zone_c == 0
            || error.abs() <= self.gains.integral_zone_c * PID_INPUT_SCALE;
        let closing = if error > 0 {
            reading_delta
        } else {
            -reading_delta
        };
        let closing_slow = self.gains.integral_max_rate_c_per_s == 0
            || closing * 1000 <= self.gains.integral_max_rate_c_per_s * PID_INPUT_SCALE * dt_ms;

        if !sat_high && !sat_low && inside_zone && closing_slow {
            let delta = (((error * self.gains.ki) / PID_INPUT_SCALE) * dt_ms) / 1000;
            self.integral_sum = self.integral_sum.saturating_add(delta);
        }

        let limit = self
            .gains
            .integral_limit_scale
            .saturating_mul(max_output.max(0))
            .max(0);
        self.integral_sum = self.integral_sum.max(-limit).min(limit);
    }
}

/// Available heater power in `0.1 W` accounting for TIM4 sampling dead time.
pub fn available_watts_x10(vbus_x10: u16, tip_resistance_x10: u8) -> i32 {
    if tip_resistance_x10 == 0 {
        return 100;
    }
    let v = u32::from(vbus_x10);
    let r = u32::from(tip_resistance_x10);
    let raw = (v * v) / r;
    let scaled = (raw * u32::from(POWER_PWM_TICKS)) / u32::from(TOTAL_PWM_TICKS);
    scaled as i32
}

/// Effective wattage limit in `0.1 W` combining supply capability, user limit, and hardware ceiling.
pub fn effective_wattage_limit_x10(
    vbus_x10: u16,
    tip_resistance_x10: u8,
    user_power_limit_w: u16,
    hardware_max_w10: i32,
) -> i32 {
    let mut limit = available_watts_x10(vbus_x10, tip_resistance_x10);
    if user_power_limit_w > 0 {
        limit = limit.min(i32::from(user_power_limit_w) * 10);
    }
    if hardware_max_w10 > 0 {
        limit = limit.min(hardware_max_w10);
    }
    limit.max(0)
}

/// Converts requested `0.1 W` into TIM1 PWM duty (`0..=127`) and actual delivered `0.1 W`.
pub fn watts_x10_to_tim1_duty(watts_x10: i32, vbus_x10: u16, tip_resistance_x10: u8) -> (u8, i32) {
    watts_x10_to_tim1_duty_with_floor(watts_x10, vbus_x10, tip_resistance_x10, 0)
}

/// Converts requested `0.1 W` into TIM1 PWM duty (`min_duty..=127` when `watts_x10 > 0`) and
/// actual delivered `0.1 W` computed from the emitted hardware duty (`duty / 128`).
pub fn watts_x10_to_tim1_duty_with_floor(
    watts_x10: i32,
    vbus_x10: u16,
    tip_resistance_x10: u8,
    min_duty: u8,
) -> (u8, i32) {
    if watts_x10 <= 0 {
        return (0, 0);
    }
    let avail = available_watts_x10(vbus_x10, tip_resistance_x10);
    if avail <= 0 {
        return (0, 0);
    }
    let avail_u = avail as u32;
    let requested = watts_x10 as u32;
    let duty = if requested >= avail_u {
        TIM1_MAX_DUTY
    } else {
        // Rounding against the 128-tick hardware period avoids truncating low-wattage steps.
        let rounded = (requested.saturating_mul(TIM1_PWM_STEPS) + avail_u / 2) / avail_u;
        rounded.min(u32::from(TIM1_MAX_DUTY)) as u8
    };
    let final_duty = duty.max(min_duty.min(TIM1_MAX_DUTY));
    let actual_w10 = ((u32::from(final_duty) * avail_u) / TIM1_PWM_STEPS) as i32;
    (final_duty, actual_w10)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hardware::C245_SPEC;

    #[test]
    fn approach_and_hold_gain_transition_works() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        // Far below setpoint: stays in approach gains, zero integral outside 30 C zone.
        let out_far = pid.update(320, 2000, 50, 1000);
        assert!(!pid.is_holding());
        assert_eq!(out_far, 1000);
        assert_eq!(pid.integral_sum(), 0);

        // Settle within 3 C for 1000 ms (20 steps of 50 ms) -> switches to hold gains.
        for _ in 0..20 {
            let _ = pid.update(320, 3190, 50, 1000);
        }
        assert!(pid.is_holding());
        assert!(pid.integral_sum() > 0);

        // Large drop (> 40 C away) exits hold gains back to approach.
        let _ = pid.update(320, 2700, 50, 1000);
        assert!(!pid.is_holding());
    }

    #[test]
    fn setpoint_change_resets_hold_state() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        for _ in 0..20 {
            let _ = pid.update(300, 3000, 50, 1000);
        }
        assert!(pid.is_holding());
        let _ = pid.update(320, 3000, 50, 1000);
        assert!(!pid.is_holding());
    }

    #[test]
    fn integral_rate_gate_blocks_fast_approach_windup() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        // First step at 295 C (error 25 C inside 30 C zone).
        let _ = pid.update(320, 2950, 50, 1000);
        let sum_after_first = pid.integral_sum();
        // Rapid climb of 2 C in 50 ms = 40 C/s (> 8 C/s max rate): integral must not grow.
        let _ = pid.update(320, 2970, 50, 1000);
        assert_eq!(pid.integral_sum(), sum_after_first);
    }

    #[test]
    fn setpoint_below_min_forces_zero_output() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        assert_eq!(pid.update(0, 250, 50, 1000), 0);
        assert_eq!(pid.update(9, 250, 50, 1000), 0);
    }

    #[test]
    fn power_and_pwm_scaling_matches_physics() {
        // 20.0 V into 2.5 Ohm = 160 W * 395/400 = 158.0 W = 1580 x10 W.
        let avail = available_watts_x10(200, 25);
        assert_eq!(avail, 1580);
        let (duty_half, w10) = watts_x10_to_tim1_duty(790, 200, 25);
        assert!((63..=64).contains(&duty_half));
        assert!((785..=795).contains(&w10));
        let (duty_full, _) = watts_x10_to_tim1_duty(2000, 200, 25);
        assert_eq!(duty_full, TIM1_MAX_DUTY);
    }

    #[test]
    fn watt_ema_tracks_fast_with_weight_96() {
        let mut ema = WattEma::new();
        for _ in 0..15 {
            ema.update(1000);
        }
        assert!(ema.average() >= 995);
    }

    #[test]
    fn rolling_average_updates_and_fills_cleanly() {
        let mut avg = RollingAverage::<4>::new();
        avg.fill(100);
        assert_eq!(avg.average(), 100);
        assert_eq!(avg.update(140), 110);
        assert_eq!(avg.update(140), 120);
    }

    #[test]
    fn extreme_max_output_does_not_overflow_or_panic_in_integral_clamp() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        let out = pid.update(320, 3190, 50, i32::MAX);
        assert!(out >= 0);
    }

    #[test]
    fn huge_interval_ms_does_not_wrap_dt_negative() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        // First step establishes error = +5 C (50 x10).
        let _ = pid.update(320, 3150, 50, 1000);
        // Huge u32::MAX interval must stay positive (clamped), not flip integral negative.
        let _ = pid.update(320, 3150, u32::MAX, 1000);
        assert!(pid.integral_sum() > 0);
    }

    #[test]
    fn derivative_on_measurement_avoids_startup_and_setpoint_kicks() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        // Re-entering at 317 C -> 320 C (3 C error): pure P-term (6.0 W), no 78 W startup kick.
        let tick1 = pid.update(320, 3170, 50, 1000);
        assert_eq!(tick1, 60);

        // Settle at 320 C, then step target +5 C -> no 100 W derivative spike.
        for _ in 0..25 {
            let _ = pid.update(320, 3200, 50, 1000);
        }
        let step_up = pid.update(325, 3200, 50, 1000);
        assert!(
            step_up < 250,
            "unexpected setpoint step kick: {step_up} x10 W"
        );
    }

    #[test]
    fn watts_to_duty_matches_emitted_duty_and_respects_floor() {
        // Default 0.5 W at 20 V / 2.5 Ohm without floor reports 0 W if duty rounds to 0.
        let (d0, w0) = watts_x10_to_tim1_duty(5, 200, 25);
        assert_eq!(d0 == 0, w0 == 0);

        // With floor=1 (keep-awake pulse), 0.5 W at 20 V emits duty=1 and real delivered watts.
        let (d1, w1) = watts_x10_to_tim1_duty_with_floor(5, 200, 25, 1);
        assert_eq!(d1, 1);
        assert_eq!(w1, 12);
    }

    #[test]
    fn setpoint_below_min_resets_pid_state() {
        let mut pid = DualGainPid::new(C245_SPEC.pid, C245_SPEC.min_temp_c);
        for _ in 0..20 {
            let _ = pid.update(320, 3190, 50, 1000);
        }
        assert!(pid.is_holding() && pid.integral_sum() > 0);
        assert_eq!(pid.update(5, 0, 50, 1000), 0);
        assert!(!pid.is_holding() && pid.integral_sum() == 0);
    }
}
