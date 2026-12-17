//! Safety filters: contact-bounce open-tip protection, tip resistance classification,
//! and resettable sliding-window thermal runaway detection.

use crate::hardware::ResistanceProbeRaw;
use crate::pid::RollingAverage;
use crate::thermo::{ADC_MAX_READING, ADC_OVERSAMPLING};

pub const TIP_OPEN_RAW12_THRESHOLD: u16 = 3900;
pub const TIP_BURST_SPREAD12_THRESHOLD: u16 = 600;
pub const TIP_OPEN_LATCH_TICKS: u8 = 6;
pub const TIP_CLEAN_RECOVER_TICKS: u8 = 3;
pub const TIP_OPEN_HEATING_EXIT_MS: u32 = 2_000;

pub const CURRENT_SENSE_UA_PER_COUNT: u32 = 3357;
pub const SHORT_PROBE_AVG_ADC: u16 = 3900;
pub const SHORT_PROBE_PEAK_ADC: u16 = 3980;
pub const SHORT_RESISTANCE_X10: u8 = 12;
pub const MIN_VALID_RESISTANCE_X10: u8 = 15;
pub const MAX_VALID_RESISTANCE_X10: u8 = 100;
pub const PROBE_MIN_VOLTAGE_X10: u16 = 40;

pub const RUNAWAY_WINDOW_MS: u32 = 5_000;
pub const RUNAWAY_MIN_RISE_C: i32 = 3;
pub const RUNAWAY_MIN_POWER_W10: i32 = 100;
pub const RUNAWAY_MIN_ERROR_C: i32 = 15;
pub const RUNAWAY_UNCOMMANDED_RISE_C: i32 = 15;
pub const RUNAWAY_COAST_GRACE_MS: u32 = 3_000;
const RUNAWAY_EST_LOSS_W10_PER_10C: i32 = 6;
const RUNAWAY_POWER_MARGIN_W10: i32 = 40;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProbeVerdict {
    Shorted,
    Measured(u8),
    NoCurrentFallback(u8),
}

/// Classifies a synchronized shunt/Vbus resistance probe measurement.
pub fn classify_resistance_probe(
    raw: ResistanceProbeRaw,
    voltage_div: u16,
    idle_vbus_x10: u16,
    default_resistance_x10: u8,
) -> (ProbeVerdict, u16) {
    let loaded_vbus_x10 = if voltage_div > 0 && raw.loaded_vbus_adc > 0 {
        ((u32::from(raw.loaded_vbus_adc) * ADC_OVERSAMPLING * 6) / u32::from(voltage_div)) as u16
    } else {
        idle_vbus_x10
    };
    let vbus_x10 = if loaded_vbus_x10 >= 10 {
        loaded_vbus_x10
    } else {
        idle_vbus_x10
    };

    if raw.on_adc >= SHORT_PROBE_AVG_ADC || raw.peak_adc >= SHORT_PROBE_PEAK_ADC {
        return (ProbeVerdict::Shorted, vbus_x10);
    }

    let delta = raw.on_adc.saturating_sub(raw.off_adc);
    if delta < 30 {
        return (
            ProbeVerdict::NoCurrentFallback(default_resistance_x10),
            vbus_x10,
        );
    }

    let i_ma = (u32::from(delta) * CURRENT_SENSE_UA_PER_COUNT) / 1000;
    if i_ma == 0 {
        return (
            ProbeVerdict::NoCurrentFallback(default_resistance_x10),
            vbus_x10,
        );
    }

    let r_x10 = (u32::from(vbus_x10) * 1000 + i_ma / 2) / i_ma;
    if r_x10 < u32::from(SHORT_RESISTANCE_X10) {
        return (ProbeVerdict::Shorted, vbus_x10);
    }

    let clamped = r_x10.clamp(
        u32::from(MIN_VALID_RESISTANCE_X10),
        u32::from(MAX_VALID_RESISTANCE_X10),
    ) as u8;
    (ProbeVerdict::Measured(clamped), vbus_x10)
}

#[derive(Debug, Clone, Copy)]
pub struct OpenTipFilter {
    filter: RollingAverage<8>,
    seeded: bool,
    latest_instant_x8: u16,
    open_ticks: u8,
    clean_recovery_ticks: u8,
    disconnected_latched: bool,
}

impl Default for OpenTipFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl OpenTipFilter {
    pub const fn new() -> Self {
        Self {
            filter: RollingAverage::new(),
            seeded: false,
            latest_instant_x8: 0,
            open_ticks: 0,
            clean_recovery_ticks: 0,
            disconnected_latched: false,
        }
    }

    pub fn update(&mut self, burst: [u16; 4]) -> u16 {
        let mut lo = burst[0];
        let mut hi = burst[0];
        let mut sum = 0u32;
        for sample in burst {
            sum += u32::from(sample);
            lo = lo.min(sample);
            hi = hi.max(sample);
        }
        let sum_x8 = (sum * 2).min(u32::from(ADC_MAX_READING - 1)) as u16;
        self.latest_instant_x8 = sum_x8;

        let is_open =
            hi >= TIP_OPEN_RAW12_THRESHOLD || hi.saturating_sub(lo) >= TIP_BURST_SPREAD12_THRESHOLD;

        if is_open {
            self.clean_recovery_ticks = 0;
            self.open_ticks = self.open_ticks.saturating_add(1).min(100);
            if self.open_ticks >= TIP_OPEN_LATCH_TICKS {
                self.disconnected_latched = true;
            }
        } else if self.open_ticks == 0 && !self.disconnected_latched {
            if self.seeded {
                self.filter.update(sum_x8);
            } else {
                self.filter.fill(sum_x8);
                self.seeded = true;
            }
        } else {
            self.clean_recovery_ticks = self
                .clean_recovery_ticks
                .saturating_add(1)
                .min(TIP_CLEAN_RECOVER_TICKS);
            if self.clean_recovery_ticks >= TIP_CLEAN_RECOVER_TICKS {
                if self.disconnected_latched || !self.seeded {
                    self.filter.fill(sum_x8);
                    self.seeded = true;
                } else {
                    self.filter.update(sum_x8);
                }
                self.open_ticks = 0;
                self.disconnected_latched = false;
            }
        }

        self.filtered_raw_x8()
    }

    pub const fn is_open_instant(&self) -> bool {
        self.open_ticks > 0 || self.disconnected_latched
    }

    pub const fn is_disconnected_latched(&self) -> bool {
        self.disconnected_latched
    }

    pub const fn latest_instant_raw_x8(&self) -> u16 {
        self.latest_instant_x8
    }

    pub fn filtered_raw_x8(&self) -> u16 {
        if self.disconnected_latched {
            let open_min = TIP_OPEN_RAW12_THRESHOLD * 8;
            if self.latest_instant_x8 >= open_min {
                self.latest_instant_x8
            } else {
                ADC_MAX_READING - 1
            }
        } else {
            self.filter.average()
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunawayFault {
    HeatingStalled,
    UncommandedRise,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ThermalRunawayDetector {
    heat_window_start_ms: Option<u32>,
    heat_start_temp_c: i32,
    heat_peak_temp_c: i32,
    last_commanded_on_ms: Option<u32>,
    off_min_temp_c: Option<i32>,
    last_setpoint_c: i32,
    latched: Option<RunawayFault>,
}

impl ThermalRunawayDetector {
    pub const fn new() -> Self {
        Self {
            heat_window_start_ms: None,
            heat_start_temp_c: 0,
            heat_peak_temp_c: 0,
            last_commanded_on_ms: None,
            off_min_temp_c: None,
            last_setpoint_c: 0,
            latched: None,
        }
    }

    pub const fn fault(&self) -> Option<RunawayFault> {
        self.latched
    }

    pub fn clear_fault(&mut self) {
        self.latched = None;
        self.reset_windows();
    }

    pub fn reset_windows(&mut self) {
        self.heat_window_start_ms = None;
        self.last_commanded_on_ms = None;
        self.off_min_temp_c = None;
    }

    /// Updates both heating-stall and uncommanded-rise checks.
    pub fn update(
        &mut self,
        now_ms: u32,
        tip_temp_c: i32,
        setpoint_c: i32,
        commanded_w10: i32,
        tip_disconnected: bool,
    ) -> Option<RunawayFault> {
        if self.latched.is_some() {
            return self.latched;
        }
        if tip_disconnected {
            self.reset_windows();
            return None;
        }
        if setpoint_c != self.last_setpoint_c {
            self.last_setpoint_c = setpoint_c;
            self.heat_window_start_ms = None;
        }

        self.check_heating_stall(now_ms, tip_temp_c, setpoint_c, commanded_w10);
        if self.latched.is_none() {
            self.check_uncommanded_rise(now_ms, tip_temp_c, commanded_w10);
        }
        self.latched
    }

    fn check_heating_stall(
        &mut self,
        now_ms: u32,
        tip_temp_c: i32,
        setpoint_c: i32,
        commanded_w10: i32,
    ) {
        // Require commanded power to exceed ambient dissipation at the current tip temperature
        // so low-voltage (5 V) or low power-cap equilibrium does not trip as a stalled heater.
        let est_loss_w10 = ((tip_temp_c - 25).max(0) * RUNAWAY_EST_LOSS_W10_PER_10C) / 10;
        let min_active_w10 = RUNAWAY_MIN_POWER_W10.max(est_loss_w10 + RUNAWAY_POWER_MARGIN_W10);
        let actively_heating = commanded_w10 >= min_active_w10
            && setpoint_c.saturating_sub(tip_temp_c) >= RUNAWAY_MIN_ERROR_C;
        if !actively_heating {
            self.heat_window_start_ms = None;
            return;
        }

        match self.heat_window_start_ms {
            None => {
                self.heat_window_start_ms = Some(now_ms);
                self.heat_start_temp_c = tip_temp_c;
                self.heat_peak_temp_c = tip_temp_c;
            }
            Some(start) => {
                self.heat_peak_temp_c = self.heat_peak_temp_c.max(tip_temp_c);
                if self.heat_peak_temp_c - self.heat_start_temp_c >= RUNAWAY_MIN_RISE_C {
                    // Healthy thermal response: restart the sliding window from here.
                    self.heat_window_start_ms = Some(now_ms);
                    self.heat_start_temp_c = tip_temp_c;
                    self.heat_peak_temp_c = tip_temp_c;
                } else if now_ms.wrapping_sub(start) >= RUNAWAY_WINDOW_MS {
                    self.latched = Some(RunawayFault::HeatingStalled);
                }
            }
        }
    }

    fn check_uncommanded_rise(&mut self, now_ms: u32, tip_temp_c: i32, commanded_w10: i32) {
        if commanded_w10 > 0 {
            self.last_commanded_on_ms = Some(now_ms);
            self.off_min_temp_c = None;
            return;
        }

        // Allow heater-to-sensor thermal lag to equilibrate after power cuts to zero.
        if let Some(last_on) = self.last_commanded_on_ms
            && now_ms.wrapping_sub(last_on) < RUNAWAY_COAST_GRACE_MS
        {
            return;
        }

        // Never ratchet the baseline upward while off so slow leaking MOSFETs still trip.
        match self.off_min_temp_c {
            None => self.off_min_temp_c = Some(tip_temp_c),
            Some(min_t) => {
                if tip_temp_c < min_t {
                    self.off_min_temp_c = Some(tip_temp_c);
                } else if tip_temp_c - min_t >= RUNAWAY_UNCOMMANDED_RISE_C {
                    self.latched = Some(RunawayFault::UncommandedRise);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_bounce_cuts_immediately_and_isolates_filter() {
        let mut filter = OpenTipFilter::new();
        for _ in 0..8 {
            filter.update([500, 502, 498, 500]);
        }
        let steady = filter.filtered_raw_x8();
        assert_eq!(steady, 4000);

        // Single burst with spread >= 600 triggers instant open without poisoning filter.
        let out = filter.update([500, 500, 1200, 500]);
        assert!(filter.is_open_instant());
        assert!(!filter.is_disconnected_latched());
        assert_eq!(out, steady);

        // Three clean ticks clear instant open.
        for _ in 0..3 {
            filter.update([500, 500, 500, 500]);
        }
        assert!(!filter.is_open_instant());
    }

    #[test]
    fn six_open_ticks_latch_no_tip_and_three_clean_preseed_filter() {
        let mut filter = OpenTipFilter::new();
        for _ in 0..5 {
            filter.update([4000, 4000, 4000, 4000]);
            assert!(!filter.is_disconnected_latched());
        }
        filter.update([4000, 4000, 4000, 4000]);
        assert!(filter.is_disconnected_latched());
        assert!(filter.filtered_raw_x8() >= TIP_OPEN_RAW12_THRESHOLD * 8);

        filter.update([100, 100, 100, 100]);
        filter.update([100, 100, 100, 100]);
        assert!(filter.is_disconnected_latched());
        let recovered = filter.update([100, 100, 100, 100]);
        assert!(!filter.is_disconnected_latched());
        assert_eq!(recovered, 800);
    }

    #[test]
    fn resistance_probe_classifies_short_nominal_and_open() {
        // Real HS-02A calibration point: 1635 counts at 19.8 V => 3.6 Ohm (36 x10).
        let (verdict, vbus) = classify_resistance_probe(
            ResistanceProbeRaw {
                off_adc: 0,
                on_adc: 1635,
                peak_adc: 1640,
                loaded_vbus_adc: 2227, // 2227 * 8 * 6 / 540 = 197.9 -> 197 (19.7 V)
            },
            540,
            200,
            25,
        );
        assert_eq!(vbus, 197);
        assert_eq!(verdict, ProbeVerdict::Measured(36));

        // Dead short by peak ADC.
        let (short_adc, _) = classify_resistance_probe(
            ResistanceProbeRaw {
                off_adc: 5,
                on_adc: 3910,
                peak_adc: 3990,
                loaded_vbus_adc: 1000,
            },
            540,
            200,
            25,
        );
        assert_eq!(short_adc, ProbeVerdict::Shorted);

        // Dead short by R < 1.2 Ohm (10 V / 10 A = 1.0 Ohm).
        let (short_r, _) = classify_resistance_probe(
            ResistanceProbeRaw {
                off_adc: 0,
                on_adc: 3000, // ~10.07 A
                peak_adc: 3020,
                loaded_vbus_adc: 1125, // 10.0 V
            },
            540,
            100,
            25,
        );
        assert_eq!(short_r, ProbeVerdict::Shorted);
    }

    #[test]
    fn thermal_runaway_detects_stall_even_after_initial_warmup() {
        let mut det = ThermalRunawayDetector::new();
        // Normal warmup rises 20 C -> healthy.
        assert_eq!(det.update(0, 30, 320, 800, false), None);
        assert_eq!(det.update(1000, 50, 320, 800, false), None);
        // Now heater disconnects / sensor sticks at 50 C for 5 seconds -> MUST still trip!
        assert_eq!(det.update(3000, 51, 320, 800, false), None);
        assert_eq!(
            det.update(6000, 52, 320, 800, false),
            Some(RunawayFault::HeatingStalled)
        );
    }

    #[test]
    fn thermal_runaway_detects_stuck_mosfet_when_heater_off() {
        let mut det = ThermalRunawayDetector::new();
        assert_eq!(det.update(0, 30, 0, 0, false), None);
        assert_eq!(det.update(2000, 40, 0, 0, false), None);
        assert_eq!(
            det.update(3000, 46, 0, 0, false),
            Some(RunawayFault::UncommandedRise)
        );
    }

    #[test]
    fn open_tip_filter_clamps_out_of_range_burst_without_wrapping() {
        let mut filter = OpenTipFilter::new();
        let out = filter.update([20_000, 20_000, 20_000, 20_000]);
        assert!(filter.is_open_instant());
        assert_eq!(filter.latest_instant_raw_x8(), ADC_MAX_READING - 1);
        let _ = out;
    }

    #[test]
    fn thermal_runaway_catches_slow_leaking_mosfet_without_resetting_baseline() {
        let mut det = ThermalRunawayDetector::new();
        let mut tripped = None;
        // +2.0 C/s (+10 C per 5 s window) must still latch UncommandedRise once +15 C above start.
        for step in 0..200u32 {
            let now = step * 50;
            let temp = 25 + ((step * 2) / 20) as i32;
            if let Some(fault) = det.update(now, temp, 0, 0, false) {
                tripped = Some((temp, fault));
                break;
            }
        }
        assert_eq!(tripped, Some((40, RunawayFault::UncommandedRise)));
    }

    #[test]
    fn thermal_runaway_tolerates_thermal_coasting_after_power_cutoff() {
        let mut det = ThermalRunawayDetector::new();
        // Actively heating up to 305 C, then PID cuts to 0 W while core coasts to 322 C in 2 s.
        assert_eq!(det.update(1_000, 305, 320, 1000, false), None);
        assert_eq!(det.update(2_000, 318, 320, 0, false), None);
        assert_eq!(det.update(3_000, 322, 320, 0, false), None);
        // After 3 s coasting grace expires, tip settles and cools: must NOT trip.
        assert_eq!(det.update(4_500, 321, 320, 0, false), None);
        assert_eq!(det.update(6_000, 319, 320, 0, false), None);
    }

    #[test]
    fn thermal_runaway_ignores_low_power_equilibrium_below_setpoint() {
        let mut det = ThermalRunawayDetector::new();
        // At 260 C with 10 W cap (est loss ~14 W), staying flat at 260 C is power-limited, not stalled.
        for step in 0..200u32 {
            assert_eq!(det.update(step * 50, 260, 350, 100, false), None);
        }
    }
}
