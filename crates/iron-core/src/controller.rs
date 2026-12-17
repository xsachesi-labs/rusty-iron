//! Complete synchronous thermal control loop and UI operating-mode state machine.

use crate::hardware::{
    AccelSample, CurrentSenseStats, Orientation, ResistanceProbeRaw, StatusLed, TipSpec,
};
use crate::input::UiAction;
use crate::menu::{
    build_settings_view, is_action_item, is_toggle_item, items_for_category, step_setting,
    step_target_temperature,
};
use crate::motion::MotionTracker;
use crate::pid::{
    DualGainPid, RollingAverage, TIM1_MAX_DUTY, TIM1_PWM_STEPS, WattEma, available_watts_x10,
    effective_wattage_limit_x10, watts_x10_to_tim1_duty_with_floor,
};
use crate::safety::{
    OpenTipFilter, PROBE_MIN_VOLTAGE_X10, ProbeVerdict, TIP_OPEN_HEATING_EXIT_MS,
    ThermalRunawayDetector, classify_resistance_probe,
};
use crate::settings::{AutoStartMode, LockingMode, Settings};
use crate::thermo::{
    ADC_MAX_READING, FactoryCal, ThermoModel, cx10_to_fx10, f_to_c, handle_temp_cx10,
    raw_adc_x8_to_uv, validate_cal100_uv, vbus_x10,
};
use crate::view::{
    CalibrationView, DebugPage, DebugView, HomeTipStatus, HomeView, LockBanner, ScreenView,
    SettingCategory, SettingId, SleepView, SolderingView, WarningKind,
};

const DISPLAY_IDLE_SLEEP_MS: u32 = 60_000;
const AUTO_START_MOTION_MASK_MS: u32 = 2_000;
const UNDERVOLTAGE_WARMUP_MS: u32 = 2_000;
const TEMP_SAVE_DELAY_MS: u32 = 2_000;
const BEEP_DURATION_MS: u32 = 333;
const CJC_BOARD_WARM_CX10: i32 = 350;
const CJC_COLD_TIP_MAX_UV: u32 = 1_200;
const KEEP_AWAKE_IDLE_MAX_CX10: i32 = 500;
const MAX_PROBE_ATTEMPTS: u8 = 3;
const CAL_SAMPLE_COUNT: u8 = 16;
const CAL_SAMPLE_INTERVAL_MS: u32 = 100;
const WARNING_TIMEOUT_MS: u32 = 5_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlInput {
    pub now_ms: u32,
    pub tip_burst: [u16; 4],
    pub vbus_sum_x8: u16,
    pub handle_temp_sum_x8: u16,
    pub shunt_samples: [u16; 8],
    pub hardware_short_latched: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlOutput {
    pub pwm_duty: u8,
    pub request_resistance_probe: bool,
    pub clear_hardware_short: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UiOutputs {
    pub screen: ScreenView,
    pub status_led: StatusLed,
    pub buzzer_on: bool,
    pub display_enabled: bool,
    pub display_brightness: u8,
    pub button_light: u8,
    pub rotation_left_handed: Option<bool>,
    pub flush_settings_now: bool,
    pub wait_button_release: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    BootWarnings {
        step: u8,
        shown_at_ms: Option<u32>,
    },
    BootCjcWarmPrompt,
    BootCjcSampling {
        count: u8,
        sum: u32,
        last_ms: u32,
    },
    BootCjcDone {
        offset_uv: u16,
    },
    Home,
    Soldering,
    Sleep {
        hibernating: bool,
    },
    Settings {
        cat_idx: usize,
        sub_entry: usize,
        editing: bool,
    },
    Cal100Ask {
        cat_idx: usize,
        sub_entry: usize,
    },
    Cal100Sampling {
        cat_idx: usize,
        sub_entry: usize,
        count: u8,
        sum: u32,
        last_ms: u32,
    },
    Cal100Result {
        cat_idx: usize,
        sub_entry: usize,
        reading_uv: u32,
        saved: bool,
    },
    CalVin {
        cat_idx: usize,
        sub_entry: usize,
    },
    CjcQueueConfirm {
        cat_idx: usize,
        sub_entry: usize,
    },
    ResetConfirm {
        cat_idx: usize,
        sub_entry: usize,
    },
    Debug {
        page: DebugPage,
    },
    Warning {
        kind: WarningKind,
        entered_ms: u32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LockState {
    Unlocked,
    LockedJustEntered,
    Locked,
    Unlocking,
}

#[derive(Debug, Clone, Copy)]
struct CardSmoothing {
    steady_temp: Option<i32>,
    last_unit_f: bool,
    steady_watts_x256: i32,
    last_watts_ms: u32,
    holding_label: bool,
}

impl CardSmoothing {
    const fn new() -> Self {
        Self {
            steady_temp: None,
            last_unit_f: false,
            steady_watts_x256: 0,
            last_watts_ms: 0,
            holding_label: false,
        }
    }

    fn steady_display_temp(&mut self, tip_cx10: i32, unit_f: bool, tip_valid: bool) -> u16 {
        if self.last_unit_f != unit_f {
            self.last_unit_f = unit_f;
            self.steady_temp = None;
        }
        if !tip_valid {
            return self.steady_temp.unwrap_or(0).max(0) as u16;
        }
        let reading_x10 = if unit_f {
            cx10_to_fx10(tip_cx10)
        } else {
            tip_cx10
        };
        let shown = match self.steady_temp {
            None => (reading_x10 + 5) / 10,
            Some(prev) => {
                let diff = reading_x10 - prev * 10;
                if diff >= 7 || diff <= -7 {
                    (reading_x10 + 5) / 10
                } else {
                    prev
                }
            }
        };
        self.steady_temp = Some(shown);
        shown.max(0) as u16
    }

    fn steady_watts_x10(&mut self, now_ms: u32, x10_watts: i32) -> u16 {
        let target = x10_watts.max(0) * 256;
        if now_ms.wrapping_sub(self.last_watts_ms) > 500 {
            self.steady_watts_x256 = target;
        } else {
            self.steady_watts_x256 += (target - self.steady_watts_x256) / 3;
        }
        self.last_watts_ms = now_ms;
        ((self.steady_watts_x256 + 128) / 256).max(0) as u16
    }

    fn update_holding_label(&mut self, target: u16, display_temp: u16) -> bool {
        let abs_err = (i32::from(target) - i32::from(display_temp)).abs();
        self.holding_label = if self.holding_label {
            abs_err <= 14
        } else {
            abs_err <= 8
        };
        self.holding_label
    }
}

#[derive(Debug)]
pub struct IronController {
    spec: TipSpec,
    pub settings: Settings,
    pub thermo: ThermoModel,
    pid: DualGainPid,
    open_tip: OpenTipFilter,
    runaway: ThermalRunawayDetector,
    vbus_filter: RollingAverage<8>,
    handle_filter: RollingAverage<8>,
    regular_filters_seeded: bool,
    watt_ema: WattEma,
    smoothing: CardSmoothing,
    pub motion: MotionTracker,

    // Shared thermal/sensing state updated at 20 Hz
    target_temp_c: u16,
    last_control_ms: u32,
    tip_temp_cx10: i32,
    handle_temp_cx10: i32,
    vbus_x10: u16,
    measured_resistance_x10: u8,
    tip_probe_valid: bool,
    probe_attempts: u8,
    tip_shorted: bool,
    tip_disconnected_ticks: u8,
    tip_disconnect_reset_done: bool,
    tip_connected_ticks: u8,
    last_pwm_duty: u8,
    current_stats: CurrentSenseStats,
    probe_off_adc: u16,
    probe_on_adc: u16,
    probe_volts_x10: u16,
    keep_awake_start_ms: u32,
    keep_awake_end_ms: u32,

    // UI/mode state
    mode: Mode,
    settings_were_reset: bool,
    accel_present: bool,
    last_accel: AccelSample,
    last_orientation: Orientation,
    settings_gen: u32,
    settings_dirty: bool,
    temp_save_due_ms: Option<u32>,
    boost_active: bool,
    lock_state: LockState,
    lock_banner_until_ms: Option<u32>,
    beep_until_ms: Option<u32>,
    has_beeped_for_heat: bool,
    beeped_target_c: u16,
    heating_tip_open_since_ms: Option<u32>,
    last_button_ms: u32,
    sleep_entered_ms: u32,
    boot_warmup_done: bool,
    display_sleeping: bool,
    power_cap_w10_override: Option<i32>,
}

impl IronController {
    pub fn new(
        spec: TipSpec,
        mut settings: Settings,
        factory_cal: FactoryCal,
        settings_were_reset: bool,
        accel_present: bool,
        settings_gen: u32,
    ) -> Self {
        settings.sanitize();
        Self {
            spec,
            settings,
            thermo: ThermoModel::new(factory_cal, spec.op_amp_gain),
            pid: DualGainPid::new(spec.pid, spec.min_temp_c),
            open_tip: OpenTipFilter::new(),
            runaway: ThermalRunawayDetector::new(),
            vbus_filter: RollingAverage::new(),
            handle_filter: RollingAverage::new(),
            regular_filters_seeded: false,
            watt_ema: WattEma::new(),
            smoothing: CardSmoothing::new(),
            motion: MotionTracker::new(),
            target_temp_c: 0,
            last_control_ms: 0,
            tip_temp_cx10: 250,
            handle_temp_cx10: 250,
            vbus_x10: 0,
            measured_resistance_x10: spec.nominal_resistance_x10,
            tip_probe_valid: false,
            probe_attempts: 0,
            tip_shorted: false,
            tip_disconnected_ticks: 0,
            tip_disconnect_reset_done: false,
            tip_connected_ticks: 0,
            last_pwm_duty: 0,
            current_stats: CurrentSenseStats {
                off_mean: 0,
                on_mean: 0,
                peak: 0,
                on_pwm_percent: 0,
                on_volts_x10: 0,
            },
            probe_off_adc: 0,
            probe_on_adc: 0,
            probe_volts_x10: 0,
            keep_awake_start_ms: 0,
            keep_awake_end_ms: 0,
            mode: Mode::BootWarnings {
                step: 0,
                shown_at_ms: None,
            },
            settings_were_reset,
            accel_present,
            last_accel: AccelSample { x: 0, y: 0, z: 0 },
            last_orientation: Orientation::Flat,
            settings_gen,
            settings_dirty: false,
            temp_save_due_ms: None,
            boost_active: false,
            lock_state: LockState::Unlocked,
            lock_banner_until_ms: None,
            beep_until_ms: None,
            has_beeped_for_heat: false,
            beeped_target_c: 0,
            heating_tip_open_since_ms: None,
            last_button_ms: 0,
            sleep_entered_ms: 0,
            boot_warmup_done: false,
            display_sleeping: false,
            power_cap_w10_override: None,
        }
    }

    /// Optional wattage cap in tenths of a watt (e.g., 200 = 20.0 W).
    pub fn set_power_cap_w10(&mut self, cap_w10: Option<i32>) {
        self.power_cap_w10_override = cap_w10;
    }

    pub fn set_settings_generation(&mut self, gen_num: u32) {
        self.settings_gen = gen_num;
    }

    pub fn mark_settings_flushed(&mut self) {
        self.settings_dirty = false;
        self.temp_save_due_ms = None;
    }

    pub const fn is_heater_idle(&self) -> bool {
        self.target_temp_c == 0 && self.last_pwm_duty == 0
    }

    /// Returns `true` when `swap_plus_minus` should reverse UP/DOWN (Home and Soldering only,
    /// leaving labeled Settings, `CalVin`, and Debug footer hints aligned to physical keys).
    pub const fn should_swap_step_keys(&self) -> bool {
        self.settings.swap_plus_minus && matches!(self.mode, Mode::Home | Mode::Soldering)
    }

    pub const fn is_tip_shorted(&self) -> bool {
        self.tip_shorted
    }

    pub const fn is_tip_disconnected(&self) -> bool {
        self.open_tip.is_disconnected_latched()
    }

    pub const fn is_tip_overtemp(&self) -> bool {
        self.tip_temp_cx10 > ((self.spec.max_temp_c as i32 + 50) * 10)
    }

    pub const fn tip_temp_cx10(&self) -> i32 {
        self.tip_temp_cx10
    }

    pub const fn vbus_x10(&self) -> u16 {
        self.vbus_x10
    }

    pub const fn handle_temp_cx10(&self) -> i32 {
        self.handle_temp_cx10
    }

    pub const fn measured_resistance_x10(&self) -> u8 {
        self.measured_resistance_x10
    }

    /// Runs the 20 Hz thermal control step (triggered by ADC injected EOC).
    pub fn step_control(&mut self, input: ControlInput) -> ControlOutput {
        let interval_ms = if self.last_control_ms == 0 {
            50
        } else {
            input
                .now_ms
                .wrapping_sub(self.last_control_ms)
                .clamp(1, 500)
        };
        self.last_control_ms = input.now_ms;
        if input.now_ms >= UNDERVOLTAGE_WARMUP_MS {
            self.boot_warmup_done = true;
        }
        if input.hardware_short_latched {
            self.tip_shorted = true;
        }

        let filtered_raw_x8 = self.update_filtered_sensors(&input);
        let (request_probe, clear_hw_short) = self.update_tip_sense();
        let target_c = self.clamped_target_c();
        let hw_max = self
            .power_cap_w10_override
            .map_or(self.spec.hardware_max_watts_x10, |cap| {
                cap.min(self.spec.hardware_max_watts_x10)
            });
        let max_w10 = effective_wattage_limit_x10(
            self.vbus_x10,
            self.measured_resistance_x10,
            u16::from(self.settings.power_limit_w),
            hw_max,
        );

        let (mut watts_x10, keep_awake_active) = if request_probe {
            self.probe_attempts = self.probe_attempts.saturating_add(1);
            (0, false)
        } else {
            let pid_w = self.pid.update(
                i32::from(target_c),
                self.tip_temp_cx10,
                interval_ms,
                max_w10,
            );
            self.apply_keep_awake_pulse(input.now_ms, pid_w, max_w10)
        };
        if self.has_control_fault(input.now_ms, filtered_raw_x8, target_c, watts_x10) {
            watts_x10 = 0;
        }

        let min_duty = u8::from(keep_awake_active && watts_x10 > 0);
        let (duty, actual_w10) = watts_x10_to_tim1_duty_with_floor(
            watts_x10,
            self.vbus_x10,
            self.measured_resistance_x10,
            min_duty,
        );
        self.last_pwm_duty = duty;
        self.watt_ema.update(actual_w10);

        ControlOutput {
            pwm_duty: duty,
            request_resistance_probe: request_probe && duty == 0,
            clear_hardware_short: clear_hw_short,
        }
    }

    fn update_filtered_sensors(&mut self, input: &ControlInput) -> u16 {
        let filtered_raw_x8 = self.open_tip.update(input.tip_burst);
        let (avg_vbus, avg_handle) = if self.regular_filters_seeded {
            (
                self.vbus_filter.update(input.vbus_sum_x8),
                self.handle_filter.update(input.handle_temp_sum_x8),
            )
        } else {
            self.vbus_filter.fill(input.vbus_sum_x8);
            self.handle_filter.fill(input.handle_temp_sum_x8);
            self.regular_filters_seeded = true;
            (input.vbus_sum_x8, input.handle_temp_sum_x8)
        };
        self.vbus_x10 = vbus_x10(avg_vbus, self.settings.voltage_div);
        self.handle_temp_cx10 = handle_temp_cx10(avg_handle);
        self.tip_temp_cx10 = self.thermo.raw_x8_to_cx10(
            filtered_raw_x8,
            self.settings.calibration_offset_uv,
            self.settings.cal100_uv,
        );
        self.record_shunt_samples(input.shunt_samples);
        filtered_raw_x8
    }

    fn has_control_fault(
        &mut self,
        now_ms: u32,
        filtered_raw_x8: u16,
        target_c: u16,
        watts_x10: i32,
    ) -> bool {
        let tip_fault = filtered_raw_x8 > ADC_MAX_READING - 64
            || self.is_tip_disconnected()
            || self.tip_shorted
            || self.open_tip.is_open_instant();
        let overtemp = self.is_tip_overtemp();
        let undervoltage =
            self.regular_filters_seeded && self.vbus_x10 < self.settings.min_voltage_x10();
        let suppress_runaway = matches!(
            self.mode,
            Mode::Cal100Ask { .. } | Mode::Cal100Sampling { .. } | Mode::Cal100Result { .. }
        );
        let commanded = if !tip_fault && !overtemp && !undervoltage {
            watts_x10
        } else {
            0
        };
        let runaway_fault = self.runaway.update(
            now_ms,
            self.tip_temp_cx10 / 10,
            i32::from(target_c),
            commanded,
            self.is_tip_disconnected() || suppress_runaway,
        );
        tip_fault || overtemp || undervoltage || runaway_fault.is_some()
    }

    /// Consumes the result of a synchronized shunt/Vbus resistance probe.
    pub fn apply_resistance_probe(&mut self, raw: ResistanceProbeRaw) {
        let (verdict, vbus) = classify_resistance_probe(
            raw,
            self.settings.voltage_div,
            self.vbus_x10,
            self.spec.nominal_resistance_x10,
        );
        self.probe_off_adc = raw.off_adc;
        self.probe_on_adc = raw.on_adc;
        self.probe_volts_x10 = vbus;
        if raw.peak_adc > self.current_stats.peak {
            self.current_stats.peak = raw.peak_adc;
        }
        match verdict {
            ProbeVerdict::Shorted => self.tip_shorted = true,
            ProbeVerdict::Measured(r) | ProbeVerdict::NoCurrentFallback(r) => {
                self.tip_shorted = false;
                self.measured_resistance_x10 = r;
            }
        }
        self.tip_probe_valid = true;
        self.probe_attempts = 0;
    }

    /// Feeds a 20 Hz accelerometer reading into the motion and orientation tracker.
    pub fn step_imu(&mut self, now_ms: u32, sample: AccelSample) -> Option<bool> {
        self.last_accel = sample;
        self.last_orientation = MotionTracker::classify_orientation(sample);
        if now_ms >= AUTO_START_MOTION_MASK_MS {
            self.boot_warmup_done = true;
        }
        let boot_mask_active = !self.boot_warmup_done
            && matches!(
                self.settings.auto_start,
                AutoStartMode::Sleep | AutoStartMode::Zero
            );
        let sensitivity = if boot_mask_active {
            0
        } else {
            self.settings.motion_sensitivity
        };
        self.motion
            .update(now_ms, sample, sensitivity, self.settings.orientation_mode)
    }

    /// Runs one UI tick (~25 Hz): processes input, transitions modes, and builds the view-model.
    pub fn step_ui(
        &mut self,
        now_ms: u32,
        action: UiAction,
        ok_held: bool,
        any_button_held: bool,
    ) -> UiOutputs {
        if now_ms >= UNDERVOLTAGE_WARMUP_MS {
            self.boot_warmup_done = true;
        }
        let mut effective_action = action;
        let mut effective_ok_held = ok_held;
        let mut wait_release = false;

        if self.display_sleeping {
            if action.is_press() || ok_held || any_button_held {
                self.last_button_ms = now_ms;
                self.display_sleeping = false;
                effective_action = UiAction::None;
                effective_ok_held = false;
                wait_release = true;
            }
        } else if !matches!(self.mode, Mode::Sleep { .. })
            && (action.is_press() || ok_held || any_button_held)
        {
            self.last_button_ms = now_ms;
        }
        if now_ms.wrapping_sub(self.motion.last_movement_ms()) < DISPLAY_IDLE_SLEEP_MS
            && self.motion.last_movement_ms() != 0
        {
            self.display_sleeping = false;
        }

        self.step_mode(
            now_ms,
            effective_action,
            effective_ok_held,
            &mut wait_release,
        );
        self.update_target_and_safety_exits(now_ms);
        self.update_display_sleep(now_ms);

        let flush_now = self.should_flush_settings_now(now_ms);
        let status_led = self.compute_status_led(now_ms);
        let buzzer_on = self.settings.buzzer_enabled
            && self
                .beep_until_ms
                .is_some_and(|until| (now_ms.wrapping_sub(until) as i32) < 0);
        if !buzzer_on {
            self.beep_until_ms = None;
        }

        let screen = self.build_screen_view(now_ms);
        UiOutputs {
            screen,
            status_led,
            buzzer_on,
            display_enabled: !self.display_sleeping,
            display_brightness: if self.display_sleeping {
                0
            } else {
                self.settings.display_brightness
            },
            button_light: if self.display_sleeping {
                0
            } else {
                self.settings.button_light
            },
            rotation_left_handed: match self.settings.orientation_mode {
                crate::motion::OrientationMode::Right => Some(false),
                crate::motion::OrientationMode::Left => Some(true),
                crate::motion::OrientationMode::Auto => None,
            },
            flush_settings_now: flush_now,
            wait_button_release: wait_release,
        }
    }

    fn record_shunt_samples(&mut self, samples: [u16; 8]) {
        let mut sum = 0u32;
        let mut highest = 0u16;
        for s in samples {
            sum += u32::from(s);
            highest = highest.max(s);
        }
        let mean = (sum / 8) as u16;
        if self.last_pwm_duty == 0 {
            self.current_stats.off_mean = mean;
            return;
        }
        self.current_stats.peak = self.current_stats.peak.max(highest);
        let pct = ((u16::from(self.last_pwm_duty) * 100) / u16::from(TIM1_MAX_DUTY)) as u8;
        if pct >= self.current_stats.on_pwm_percent {
            self.current_stats.on_pwm_percent = pct;
            self.current_stats.on_mean = mean;
            self.current_stats.on_volts_x10 = self.vbus_x10;
        }
    }

    fn update_tip_sense(&mut self) -> (bool, bool) {
        if self.is_tip_disconnected() {
            self.tip_connected_ticks = 0;
            self.tip_disconnected_ticks = self.tip_disconnected_ticks.saturating_add(1).min(60);
            let reset_ticks = if self.target_temp_c > 0 { 40 } else { 10 };
            if !self.tip_disconnect_reset_done && self.tip_disconnected_ticks >= reset_ticks {
                self.tip_disconnect_reset_done = true;
                self.tip_shorted = false;
                self.tip_probe_valid = false;
                self.probe_attempts = 0;
                self.measured_resistance_x10 = self.spec.nominal_resistance_x10;
                self.probe_off_adc = 0;
                self.probe_on_adc = 0;
                self.probe_volts_x10 = 0;
                self.current_stats.on_mean = 0;
                self.current_stats.peak = 0;
                self.current_stats.on_pwm_percent = 0;
                self.current_stats.on_volts_x10 = 0;
                return (false, true);
            }
            return (false, false);
        }

        self.tip_disconnected_ticks = 0;
        self.tip_disconnect_reset_done = false;
        self.tip_connected_ticks = self.tip_connected_ticks.saturating_add(1).min(20);
        let should_probe = !self.tip_probe_valid
            && !self.tip_shorted
            && !self.open_tip.is_open_instant()
            && self.runaway.fault().is_none()
            && self.probe_attempts < MAX_PROBE_ATTEMPTS
            && self.last_pwm_duty == 0
            && self.vbus_x10 >= PROBE_MIN_VOLTAGE_X10
            && (self.target_temp_c > 0 || self.tip_connected_ticks >= 6);
        (should_probe, false)
    }

    fn clamped_target_c(&self) -> u16 {
        let max_c = self.spec.max_temp_c.min(
            self.thermo
                .max_measurable_c(self.settings.calibration_offset_uv, self.settings.cal100_uv)
                .max(0) as u16,
        );
        self.target_temp_c.min(max_c)
    }

    fn apply_keep_awake_pulse(&mut self, now_ms: u32, watts_x10: i32, max_w10: i32) -> (i32, bool) {
        let pulse = i32::from(self.settings.keep_awake_pulse_w10);
        let undervoltage =
            self.regular_filters_seeded && self.vbus_x10 < self.settings.min_voltage_x10();
        let idle_too_hot =
            self.target_temp_c == 0 && self.tip_temp_cx10 >= KEEP_AWAKE_IDLE_MAX_CX10;
        if pulse == 0
            || self.display_sleeping
            || undervoltage
            || idle_too_hot
            || matches!(
                self.mode,
                Mode::BootCjcWarmPrompt
                    | Mode::BootCjcSampling { .. }
                    | Mode::BootCjcDone { .. }
                    | Mode::Cal100Ask { .. }
                    | Mode::Cal100Sampling { .. }
                    | Mode::Cal100Result { .. }
                    | Mode::Warning { .. }
            )
        {
            return (watts_x10, false);
        }
        let wait_ms = u32::from(self.settings.keep_awake_wait) * 2_500;
        if now_ms.wrapping_sub(self.keep_awake_start_ms) > wait_ms {
            let raw_dur_ms = u32::from(self.settings.keep_awake_duration) * 250;
            let avail = available_watts_x10(self.vbus_x10, self.measured_resistance_x10);
            let min_step_w10 = avail / (TIM1_PWM_STEPS as i32);
            // Scale pulse width down when the 1/128 hardware duty floor exceeds requested watts.
            let dur_ms = if min_step_w10 > pulse {
                (raw_dur_ms.saturating_mul(pulse as u32) / (min_step_w10 as u32)).max(50)
            } else {
                raw_dur_ms
            };
            self.keep_awake_start_ms = now_ms;
            self.keep_awake_end_ms = now_ms.wrapping_add(dur_ms);
        }
        if watts_x10 < pulse && (now_ms.wrapping_sub(self.keep_awake_end_ms) as i32) < 0 {
            (pulse.min(max_w10), true)
        } else {
            (watts_x10, false)
        }
    }

    fn step_mode(&mut self, now_ms: u32, action: UiAction, ok_held: bool, wait_release: &mut bool) {
        match self.mode {
            Mode::BootWarnings { step, shown_at_ms } => {
                self.step_boot_warnings(now_ms, action, step, shown_at_ms);
            }
            Mode::BootCjcWarmPrompt => self.step_boot_cjc_warm_prompt(now_ms, action),
            Mode::BootCjcSampling {
                count,
                sum,
                last_ms,
            } => {
                self.step_boot_cjc_sampling(now_ms, count, sum, last_ms);
            }
            Mode::BootCjcDone { offset_uv: _ } => {
                if action.is_press() {
                    self.enter_post_boot_mode(now_ms);
                }
            }
            Mode::Home => self.step_home(now_ms, action, wait_release),
            Mode::Soldering => self.step_soldering(now_ms, action, ok_held),
            Mode::Sleep { hibernating } => {
                self.step_sleep(now_ms, action, hibernating, wait_release);
            }
            Mode::Settings {
                cat_idx,
                sub_entry,
                editing,
            } => self.step_settings(action, cat_idx, sub_entry, editing, wait_release),
            Mode::Cal100Ask { cat_idx, sub_entry } => {
                self.step_cal100_ask(now_ms, action, cat_idx, sub_entry, wait_release);
            }
            Mode::Cal100Sampling {
                cat_idx,
                sub_entry,
                count,
                sum,
                last_ms,
            } => self.step_cal100_sampling(now_ms, cat_idx, sub_entry, count, sum, last_ms),
            Mode::Cal100Result {
                cat_idx, sub_entry, ..
            } => {
                if action.is_press() {
                    *wait_release = true;
                    self.mode = Mode::Settings {
                        cat_idx,
                        sub_entry,
                        editing: false,
                    };
                }
            }
            Mode::CalVin { cat_idx, sub_entry } => {
                self.step_cal_vin(action, cat_idx, sub_entry, wait_release);
            }
            Mode::CjcQueueConfirm { cat_idx, sub_entry } => {
                self.step_cjc_queue_confirm(action, cat_idx, sub_entry, wait_release);
            }
            Mode::ResetConfirm { cat_idx, sub_entry } => {
                self.step_reset_confirm(action, cat_idx, sub_entry, wait_release);
            }
            Mode::Debug { page } => self.step_debug(action, page, wait_release),
            Mode::Warning { kind, entered_ms } => {
                self.step_warning(now_ms, action, kind, entered_ms);
            }
        }
    }

    fn step_boot_warnings(
        &mut self,
        now_ms: u32,
        mut action: UiAction,
        mut step: u8,
        mut shown_at_ms: Option<u32>,
    ) {
        if self.settings.calibrate_cjc_queued && step == 0 && shown_at_ms.is_none() {
            if !self.regular_filters_seeded {
                return;
            }
            let raw_uv = raw_adc_x8_to_uv(self.open_tip.filtered_raw_x8(), self.spec.op_amp_gain);
            if !self.is_tip_disconnected() && raw_uv <= CJC_COLD_TIP_MAX_UV {
                self.mode = if self.handle_temp_cx10 >= CJC_BOARD_WARM_CX10 {
                    Mode::BootCjcWarmPrompt
                } else {
                    Mode::BootCjcSampling {
                        count: 0,
                        sum: 0,
                        last_ms: now_ms,
                    }
                };
                return;
            }
        }

        loop {
            match step {
                0 => {
                    if self.settings_were_reset {
                        if let Some(t0) = shown_at_ms
                            && (action.is_press() || now_ms.wrapping_sub(t0) > WARNING_TIMEOUT_MS)
                        {
                            self.settings_were_reset = false;
                            step = 1;
                            shown_at_ms = None;
                            action = UiAction::None;
                            continue;
                        }
                        self.mode = Mode::BootWarnings {
                            step: 0,
                            shown_at_ms: Some(shown_at_ms.unwrap_or(now_ms)),
                        };
                        return;
                    }
                    step = 1;
                }
                1 => {
                    if !self.accel_present && self.settings.accel_missing_warnings < 2 {
                        if let Some(t0) = shown_at_ms
                            && (action.is_press() || now_ms.wrapping_sub(t0) > WARNING_TIMEOUT_MS)
                        {
                            self.settings.accel_missing_warnings += 1;
                            self.settings_dirty = true;
                            self.enter_post_boot_mode(now_ms);
                            return;
                        }
                        self.mode = Mode::BootWarnings {
                            step: 1,
                            shown_at_ms: Some(shown_at_ms.unwrap_or(now_ms)),
                        };
                        return;
                    }
                    self.enter_post_boot_mode(now_ms);
                    return;
                }
                _ => {
                    self.enter_post_boot_mode(now_ms);
                    return;
                }
            }
        }
    }

    fn enter_post_boot_mode(&mut self, now_ms: u32) {
        match self.settings.auto_start {
            AutoStartMode::Off => self.mode = Mode::Home,
            AutoStartMode::Heat => {
                self.motion.set_last_movement_ms(now_ms);
                self.last_button_ms = now_ms;
                self.enter_soldering();
            }
            AutoStartMode::Sleep => {
                self.motion.set_last_movement_ms(0);
                self.last_button_ms = 0;
                self.sleep_entered_ms = now_ms;
                self.mode = Mode::Sleep { hibernating: false };
            }
            AutoStartMode::Zero => {
                self.motion.set_last_movement_ms(0);
                self.last_button_ms = 0;
                self.sleep_entered_ms = now_ms;
                self.mode = Mode::Sleep { hibernating: true };
            }
        }
    }

    fn step_boot_cjc_warm_prompt(&mut self, now_ms: u32, action: UiAction) {
        match action {
            UiAction::Confirm => {
                self.mode = Mode::BootCjcSampling {
                    count: 0,
                    sum: 0,
                    last_ms: now_ms,
                };
            }
            UiAction::None | UiAction::BoostHold(false) => {}
            _ => self.enter_post_boot_mode(now_ms),
        }
    }

    fn step_boot_cjc_sampling(
        &mut self,
        now_ms: u32,
        mut count: u8,
        mut sum: u32,
        mut last_ms: u32,
    ) {
        if self.is_tip_disconnected() || self.open_tip.is_open_instant() {
            self.enter_post_boot_mode(now_ms);
            return;
        }
        if now_ms.wrapping_sub(last_ms) >= CAL_SAMPLE_INTERVAL_MS {
            sum += u32::from(self.open_tip.filtered_raw_x8());
            count += 1;
            last_ms = now_ms;
        }
        if count >= CAL_SAMPLE_COUNT {
            let avg_raw_x8 = (sum / u32::from(CAL_SAMPLE_COUNT)) as u16;
            let offset_uv = raw_adc_x8_to_uv(avg_raw_x8, self.spec.op_amp_gain).min(2500) as u16;
            self.settings.calibration_offset_uv = offset_uv;
            self.settings.calibrate_cjc_queued = false;
            self.settings_dirty = true;
            self.mode = Mode::BootCjcDone { offset_uv };
        } else {
            self.mode = Mode::BootCjcSampling {
                count,
                sum,
                last_ms,
            };
        }
    }

    fn enter_soldering(&mut self) {
        self.boost_active = false;
        self.lock_state = LockState::Unlocked;
        self.lock_banner_until_ms = None;
        self.has_beeped_for_heat = false;
        self.beeped_target_c = 0;
        self.heating_tip_open_since_ms = None;
        self.pid.reset();
        self.runaway.reset_windows();
        self.mode = Mode::Soldering;
    }

    fn step_home(&mut self, now_ms: u32, action: UiAction, wait_release: &mut bool) {
        match action {
            UiAction::StepUp => self.adjust_target_temp(now_ms, true, false),
            UiAction::StepDown => self.adjust_target_temp(now_ms, false, false),
            UiAction::StepUpRepeat => self.adjust_target_temp(now_ms, true, true),
            UiAction::StepDownRepeat => self.adjust_target_temp(now_ms, false, true),
            UiAction::Confirm => {
                if !self.is_tip_disconnected() && !self.tip_shorted {
                    self.motion.set_last_movement_ms(now_ms);
                    self.enter_soldering();
                }
            }
            UiAction::Back => {
                *wait_release = true;
                self.mode = Mode::Settings {
                    cat_idx: 0,
                    sub_entry: 0,
                    editing: false,
                };
            }
            _ => {}
        }
    }

    fn adjust_target_temp(&mut self, now_ms: u32, up: bool, large: bool) {
        step_target_temperature(&mut self.settings, up, large);
        self.settings_dirty = true;
        self.temp_save_due_ms = Some(now_ms.wrapping_add(TEMP_SAVE_DELAY_MS));
    }

    fn step_soldering(&mut self, now_ms: u32, action: UiAction, ok_held: bool) {
        if !ok_held {
            self.boost_active = false;
        }
        if matches!(
            self.lock_state,
            LockState::Locked | LockState::LockedJustEntered
        ) {
            self.step_soldering_locked(now_ms, action);
            return;
        }
        if self.lock_state == LockState::Unlocking && action == UiAction::None {
            self.lock_state = LockState::Unlocked;
        }

        match action {
            UiAction::Confirm | UiAction::BothShort => {
                self.leave_heating_to_home();
            }
            UiAction::Back => {
                if self.settings.boost_temp != 0 {
                    self.boost_active = true;
                }
            }
            UiAction::BoostHold(active) => {
                self.boost_active = active && self.settings.boost_temp != 0;
            }
            UiAction::StepUp => self.adjust_target_temp(now_ms, true, false),
            UiAction::StepDown => self.adjust_target_temp(now_ms, false, false),
            UiAction::StepUpRepeat => self.adjust_target_temp(now_ms, true, true),
            UiAction::StepDownRepeat => self.adjust_target_temp(now_ms, false, true),
            UiAction::ToggleLock => {
                if self.settings.locking_mode != LockingMode::Disabled
                    && self.lock_state == LockState::Unlocked
                {
                    self.lock_state = LockState::LockedJustEntered;
                    self.lock_banner_until_ms = Some(now_ms.wrapping_add(1_000));
                }
            }
            UiAction::None => {}
        }
    }

    fn step_soldering_locked(&mut self, now_ms: u32, action: UiAction) {
        match action {
            UiAction::None => {
                if self.lock_state == LockState::LockedJustEntered {
                    self.lock_state = LockState::Locked;
                }
            }
            UiAction::ToggleLock => {
                if self.lock_state == LockState::Locked {
                    self.lock_state = LockState::Unlocking;
                    self.lock_banner_until_ms = Some(now_ms.wrapping_add(1_000));
                }
            }
            UiAction::Back => {
                if self.settings.boost_temp != 0
                    && self.settings.locking_mode == LockingMode::BoostOnly
                {
                    self.boost_active = true;
                } else {
                    self.lock_banner_until_ms = Some(now_ms.wrapping_add(1_000));
                }
            }
            UiAction::BoostHold(active) => {
                if self.settings.locking_mode == LockingMode::BoostOnly {
                    self.boost_active = active && self.settings.boost_temp != 0;
                }
            }
            _ => {
                self.lock_banner_until_ms = Some(now_ms.wrapping_add(1_000));
            }
        }
    }

    fn step_sleep(
        &mut self,
        now_ms: u32,
        action: UiAction,
        hibernating: bool,
        wait_release: &mut bool,
    ) {
        if action == UiAction::Back {
            *wait_release = true;
            self.leave_heating_to_home();
            return;
        }
        if action.is_press() {
            self.last_button_ms = now_ms;
            self.motion.set_last_movement_ms(now_ms);
            self.enter_soldering();
            return;
        }
        if self.motion_woke_since_sleep() {
            self.enter_soldering();
            return;
        }
        if !hibernating && self.is_shutdown_due(now_ms) {
            self.leave_heating_to_home();
        }
    }

    fn motion_woke_since_sleep(&self) -> bool {
        if !self.accel_present || self.settings.motion_sensitivity == 0 {
            return false;
        }
        let last_mov = self.motion.last_movement_ms();
        last_mov != 0 && (last_mov.wrapping_sub(self.sleep_entered_ms) as i32) > 0
    }

    fn step_settings(
        &mut self,
        action: UiAction,
        mut cat_idx: usize,
        mut sub_entry: usize,
        mut editing: bool,
        wait_release: &mut bool,
    ) {
        let cat = SettingCategory::ALL[cat_idx % SettingCategory::ALL.len()];
        let items = items_for_category(cat);

        match action {
            UiAction::Back => {
                if editing {
                    editing = false;
                    self.settings_dirty = true;
                } else if sub_entry > 0 {
                    sub_entry = 0;
                } else {
                    self.settings_dirty = true;
                    self.mode = Mode::Home;
                    return;
                }
            }
            UiAction::Confirm => {
                if sub_entry == 0 {
                    sub_entry = 1;
                } else {
                    let id = items[(sub_entry - 1) % items.len()];
                    if editing {
                        editing = false;
                        self.settings_dirty = true;
                    } else if is_toggle_item(id) {
                        step_setting(&mut self.settings, id, true, false);
                        self.settings_dirty = true;
                    } else if is_action_item(id) {
                        self.trigger_settings_action(id, cat_idx, sub_entry, wait_release);
                        return;
                    } else {
                        editing = true;
                    }
                }
            }
            UiAction::StepUp | UiAction::StepUpRepeat => {
                let held = matches!(action, UiAction::StepUpRepeat);
                if editing && sub_entry > 0 {
                    let id = items[(sub_entry - 1) % items.len()];
                    step_setting(&mut self.settings, id, true, held);
                } else if sub_entry == 0 {
                    cat_idx =
                        (cat_idx + SettingCategory::ALL.len() - 1) % SettingCategory::ALL.len();
                } else {
                    let idx = (sub_entry - 1 + items.len() - 1) % items.len();
                    sub_entry = idx + 1;
                }
            }
            UiAction::StepDown | UiAction::StepDownRepeat => {
                let held = matches!(action, UiAction::StepDownRepeat);
                if editing && sub_entry > 0 {
                    let id = items[(sub_entry - 1) % items.len()];
                    step_setting(&mut self.settings, id, false, held);
                } else if sub_entry == 0 {
                    cat_idx = (cat_idx + 1) % SettingCategory::ALL.len();
                } else {
                    let idx = (sub_entry) % items.len();
                    sub_entry = idx + 1;
                }
            }
            _ => {}
        }

        self.mode = Mode::Settings {
            cat_idx,
            sub_entry,
            editing,
        };
    }

    fn trigger_settings_action(
        &mut self,
        id: SettingId,
        cat_idx: usize,
        sub_entry: usize,
        wait_release: &mut bool,
    ) {
        *wait_release = true;
        match id {
            SettingId::CalibrateCjc => {
                if self.settings.calibrate_cjc_queued {
                    self.settings.calibrate_cjc_queued = false;
                    self.settings_dirty = true;
                } else {
                    self.mode = Mode::CjcQueueConfirm { cat_idx, sub_entry };
                }
            }
            SettingId::Calibrate100 => {
                self.mode = Mode::Cal100Ask { cat_idx, sub_entry };
            }
            SettingId::CalibrateVin => {
                self.mode = Mode::CalVin { cat_idx, sub_entry };
            }
            SettingId::DebugPages => {
                self.mode = Mode::Debug {
                    page: DebugPage::FactoryCal,
                };
            }
            SettingId::FactoryReset => {
                self.mode = Mode::ResetConfirm { cat_idx, sub_entry };
            }
            _ => {}
        }
    }

    fn step_cal100_ask(
        &mut self,
        now_ms: u32,
        action: UiAction,
        cat_idx: usize,
        sub_entry: usize,
        wait_release: &mut bool,
    ) {
        match action {
            UiAction::Confirm => {
                self.mode = Mode::Cal100Sampling {
                    cat_idx,
                    sub_entry,
                    count: 0,
                    sum: 0,
                    last_ms: now_ms,
                };
            }
            UiAction::None | UiAction::BoostHold(false) => {}
            _ => {
                *wait_release = true;
                self.mode = Mode::Settings {
                    cat_idx,
                    sub_entry,
                    editing: false,
                };
            }
        }
    }

    fn step_cal100_sampling(
        &mut self,
        now_ms: u32,
        cat_idx: usize,
        sub_entry: usize,
        mut count: u8,
        mut sum: u32,
        mut last_ms: u32,
    ) {
        if self.is_tip_disconnected() || self.open_tip.is_open_instant() {
            self.mode = Mode::Cal100Result {
                cat_idx,
                sub_entry,
                reading_uv: 0,
                saved: false,
            };
            return;
        }
        if now_ms.wrapping_sub(last_ms) >= CAL_SAMPLE_INTERVAL_MS {
            sum += u32::from(self.open_tip.filtered_raw_x8());
            count += 1;
            last_ms = now_ms;
        }
        if count >= CAL_SAMPLE_COUNT {
            let avg_raw_x8 = (sum / u32::from(CAL_SAMPLE_COUNT)) as u16;
            let reading_uv = raw_adc_x8_to_uv(avg_raw_x8, self.spec.op_amp_gain);
            let saved = if let Some(valid) =
                validate_cal100_uv(reading_uv, self.settings.calibration_offset_uv)
            {
                self.settings.cal100_uv = valid;
                self.settings_dirty = true;
                true
            } else {
                false
            };
            self.mode = Mode::Cal100Result {
                cat_idx,
                sub_entry,
                reading_uv,
                saved,
            };
        } else {
            self.mode = Mode::Cal100Sampling {
                cat_idx,
                sub_entry,
                count,
                sum,
                last_ms,
            };
        }
    }

    fn step_cal_vin(
        &mut self,
        action: UiAction,
        cat_idx: usize,
        sub_entry: usize,
        wait_release: &mut bool,
    ) {
        match action {
            // Larger VoltageDiv lowers the displayed Vbus; UP raises displayed voltage.
            UiAction::StepUp | UiAction::StepUpRepeat => {
                self.settings.voltage_div = self.settings.voltage_div.saturating_sub(1).max(360);
            }
            UiAction::StepDown | UiAction::StepDownRepeat => {
                self.settings.voltage_div = (self.settings.voltage_div + 1).min(900);
            }
            UiAction::Confirm | UiAction::Back | UiAction::BothShort => {
                self.settings_dirty = true;
                *wait_release = true;
                self.mode = Mode::Settings {
                    cat_idx,
                    sub_entry,
                    editing: false,
                };
            }
            _ => {}
        }
    }

    fn step_cjc_queue_confirm(
        &mut self,
        action: UiAction,
        cat_idx: usize,
        sub_entry: usize,
        wait_release: &mut bool,
    ) {
        match action {
            UiAction::Confirm => {
                self.settings.calibrate_cjc_queued = true;
                self.settings_dirty = true;
                *wait_release = true;
                self.mode = Mode::Settings {
                    cat_idx,
                    sub_entry,
                    editing: false,
                };
            }
            UiAction::None | UiAction::BoostHold(false) => {}
            _ => {
                *wait_release = true;
                self.mode = Mode::Settings {
                    cat_idx,
                    sub_entry,
                    editing: false,
                };
            }
        }
    }

    fn step_reset_confirm(
        &mut self,
        action: UiAction,
        cat_idx: usize,
        sub_entry: usize,
        wait_release: &mut bool,
    ) {
        match action {
            UiAction::Confirm => {
                self.settings = Settings::default();
                self.settings_dirty = true;
                *wait_release = true;
                self.mode = Mode::Home;
            }
            UiAction::None | UiAction::BoostHold(false) => {}
            _ => {
                *wait_release = true;
                self.mode = Mode::Settings {
                    cat_idx,
                    sub_entry,
                    editing: false,
                };
            }
        }
    }

    fn step_debug(&mut self, action: UiAction, page: DebugPage, wait_release: &mut bool) {
        match action {
            UiAction::StepDown | UiAction::Confirm => {
                self.mode = Mode::Debug { page: page.next() };
            }
            UiAction::StepUp => {
                self.mode = Mode::Debug { page: page.prev() };
            }
            UiAction::Back | UiAction::BothShort => {
                *wait_release = true;
                self.mode = Mode::Home;
            }
            _ => {}
        }
    }

    fn step_warning(&mut self, now_ms: u32, action: UiAction, kind: WarningKind, entered_ms: u32) {
        match kind {
            WarningKind::ThermalRunaway(_) => {
                // Thermal runaway stays latched until explicit OK press.
                if matches!(action, UiAction::Confirm | UiAction::Back) {
                    self.runaway.clear_fault();
                    self.mode = Mode::Home;
                }
            }
            _ => {
                if action.is_press() || now_ms.wrapping_sub(entered_ms) > WARNING_TIMEOUT_MS {
                    self.mode = Mode::Home;
                }
            }
        }
    }

    fn leave_heating_to_home(&mut self) {
        self.target_temp_c = 0;
        self.boost_active = false;
        self.beep_until_ms = None;
        self.heating_tip_open_since_ms = None;
        self.pid.reset();
        self.mode = Mode::Home;
    }

    fn update_target_and_safety_exits(&mut self, now_ms: u32) {
        if let Some(fault) = self.runaway.fault() {
            self.target_temp_c = 0;
            self.beep_until_ms = None;
            self.pid.reset();
            if !matches!(
                self.mode,
                Mode::Warning {
                    kind: WarningKind::ThermalRunaway(_),
                    ..
                }
            ) {
                self.mode = Mode::Warning {
                    kind: WarningKind::ThermalRunaway(fault),
                    entered_ms: now_ms,
                };
            }
            return;
        }

        if !matches!(self.mode, Mode::Soldering | Mode::Sleep { .. }) {
            self.target_temp_c = 0;
            self.heating_tip_open_since_ms = None;
            return;
        }

        if self.check_heating_fault_exits(now_ms) {
            return;
        }

        match self.mode {
            Mode::Soldering => self.update_soldering_target_and_beep(now_ms),
            Mode::Sleep { hibernating } => {
                if hibernating {
                    self.target_temp_c = 0;
                } else {
                    let sleep_t = self.settings.sleep_temp.min(self.settings.soldering_temp);
                    self.target_temp_c = if self.settings.temp_in_f {
                        f_to_c(i32::from(sleep_t)) as u16
                    } else {
                        sleep_t
                    };
                }
            }
            _ => self.target_temp_c = 0,
        }
    }

    fn check_heating_fault_exits(&mut self, now_ms: u32) -> bool {
        if self.boot_warmup_done && self.vbus_x10 < self.settings.min_voltage_x10() {
            self.target_temp_c = 0;
            self.beep_until_ms = None;
            self.pid.reset();
            self.last_button_ms = now_ms;
            self.mode = Mode::Warning {
                kind: WarningKind::Undervoltage {
                    vbus_x10: self.vbus_x10,
                    min_vbus_x10: self.settings.min_voltage_x10(),
                },
                entered_ms: now_ms,
            };
            return true;
        }
        if self.tip_shorted {
            self.leave_heating_to_home();
            return true;
        }
        if self.is_tip_disconnected() {
            match self.heating_tip_open_since_ms {
                None => self.heating_tip_open_since_ms = Some(now_ms),
                Some(since) if now_ms.wrapping_sub(since) >= TIP_OPEN_HEATING_EXIT_MS => {
                    self.leave_heating_to_home();
                    return true;
                }
                Some(_) => {}
            }
        } else {
            self.heating_tip_open_since_ms = None;
        }
        false
    }

    fn update_soldering_target_and_beep(&mut self, now_ms: u32) {
        let raw_target = if self.boost_active && self.settings.boost_temp != 0 {
            self.settings.boost_temp
        } else {
            self.settings.soldering_temp
        };
        self.target_temp_c = if self.settings.temp_in_f {
            f_to_c(i32::from(raw_target)) as u16
        } else {
            raw_target
        };

        // Beep once on reaching within +/-10 C; beep again only on >= 20 C target rise.
        if self.target_temp_c < self.beeped_target_c {
            self.beeped_target_c = self.target_temp_c;
        }
        let err_c = i32::from(self.target_temp_c) - (self.tip_temp_cx10 / 10);
        if (-10..=10).contains(&err_c)
            && (!self.has_beeped_for_heat
                || self.target_temp_c >= self.beeped_target_c.saturating_add(20))
        {
            self.beep_until_ms = Some(now_ms.wrapping_add(BEEP_DURATION_MS));
            self.has_beeped_for_heat = true;
            self.beeped_target_c = self.target_temp_c;
        }

        if self.is_sleeping_due(now_ms) {
            self.sleep_entered_ms = now_ms;
            self.mode = Mode::Sleep { hibernating: false };
        }
    }

    fn idle_elapsed_ms(&self, now_ms: u32, fallback_ms: u32) -> u32 {
        let last_mov = self.motion.last_movement_ms();
        let last_btn = self.last_button_ms;
        match (last_mov != 0, last_btn != 0) {
            (true, true) => now_ms
                .wrapping_sub(last_mov)
                .min(now_ms.wrapping_sub(last_btn)),
            (true, false) => now_ms.wrapping_sub(last_mov),
            (false, true) => now_ms.wrapping_sub(last_btn),
            (false, false) => now_ms.wrapping_sub(fallback_ms),
        }
    }

    fn is_sleeping_due(&self, now_ms: u32) -> bool {
        if !self.accel_present {
            return false;
        }
        let timeout = self.settings.sleep_timeout_ms();
        if timeout == 0 {
            return false;
        }
        let last_mov = self.motion.last_movement_ms();
        if last_mov == 0 && self.last_button_ms == 0 {
            return true;
        }
        let mov_idle = last_mov == 0 || now_ms.wrapping_sub(last_mov) > timeout;
        let btn_idle =
            self.last_button_ms == 0 || now_ms.wrapping_sub(self.last_button_ms) > timeout;
        mov_idle && btn_idle
    }

    fn is_shutdown_due(&self, now_ms: u32) -> bool {
        let timeout = self.settings.shutdown_timeout_ms();
        timeout != 0 && self.idle_elapsed_ms(now_ms, self.sleep_entered_ms) > timeout
    }

    fn update_display_sleep(&mut self, now_ms: u32) {
        let tip_cold = (self.tip_temp_cx10 / 10) < 50;
        let in_idle = matches!(self.mode, Mode::Home | Mode::Sleep { hibernating: true });
        if self.accel_present
            && in_idle
            && tip_cold
            && self.settings.motion_sensitivity > 0
            && now_ms.wrapping_sub(self.motion.last_movement_ms()) > DISPLAY_IDLE_SLEEP_MS
            && now_ms.wrapping_sub(self.last_button_ms) > DISPLAY_IDLE_SLEEP_MS
        {
            self.display_sleeping = true;
        }
    }

    /// Defer single-bank flash writes while heating; flush once idle and debounce delay elapsed.
    fn should_flush_settings_now(&self, now_ms: u32) -> bool {
        if !self.settings_dirty || !self.is_heater_idle() {
            return false;
        }
        match self.temp_save_due_ms {
            None => true,
            Some(due) => !matches!(self.mode, Mode::Home) || (now_ms.wrapping_sub(due) as i32) >= 0,
        }
    }

    fn compute_status_led(&self, _now_ms: u32) -> StatusLed {
        if self.display_sleeping {
            return StatusLed::Off;
        }
        if matches!(self.mode, Mode::Soldering) {
            let err_c = i32::from(self.target_temp_c) - (self.tip_temp_cx10 / 10);
            if (-10..=10).contains(&err_c) {
                return StatusLed::Hot;
            }
            return StatusLed::Heating;
        }
        if (self.tip_temp_cx10 / 10) > 55 {
            StatusLed::CoolingStillHot
        } else {
            StatusLed::Standby
        }
    }

    fn build_screen_view(&mut self, now_ms: u32) -> ScreenView {
        let tip_valid = !self.is_tip_disconnected();
        let display_temp = self.smoothing.steady_display_temp(
            self.tip_temp_cx10,
            self.settings.temp_in_f,
            tip_valid,
        );
        let steady_watts = self
            .smoothing
            .steady_watts_x10(now_ms, self.watt_ema.average());

        match self.mode {
            Mode::BootWarnings { step, .. } => ScreenView::Warning(if step == 0 {
                WarningKind::SettingsReset
            } else {
                WarningKind::AccelMissing
            }),
            Mode::BootCjcWarmPrompt => ScreenView::Calibration(CalibrationView::CjcWarmPrompt {
                handle_temp_cx10: self.handle_temp_cx10,
            }),
            Mode::BootCjcSampling { count, .. } => {
                ScreenView::Calibration(CalibrationView::CjcSampling {
                    samples_done: count,
                    total: CAL_SAMPLE_COUNT,
                })
            }
            Mode::BootCjcDone { offset_uv } => {
                ScreenView::Calibration(CalibrationView::CjcDone { offset_uv })
            }
            Mode::Home => ScreenView::Home(self.build_home_view(now_ms, display_temp)),
            Mode::Soldering => {
                ScreenView::Soldering(self.build_soldering_view(now_ms, display_temp, steady_watts))
            }
            Mode::Sleep { hibernating } => {
                ScreenView::Sleep(self.build_sleep_view(hibernating, display_temp, steady_watts))
            }
            Mode::Settings {
                cat_idx,
                sub_entry,
                editing,
            } => ScreenView::Settings(build_settings_view(
                &self.settings,
                cat_idx,
                sub_entry,
                editing,
            )),
            Mode::Cal100Ask { .. } => ScreenView::Calibration(CalibrationView::Cal100Ask),
            Mode::Cal100Sampling { count, .. } => {
                ScreenView::Calibration(CalibrationView::Cal100Sampling {
                    samples_done: count,
                    total: CAL_SAMPLE_COUNT,
                })
            }
            Mode::Cal100Result {
                reading_uv, saved, ..
            } => ScreenView::Calibration(CalibrationView::Cal100Result { reading_uv, saved }),
            Mode::CalVin { .. } => ScreenView::Calibration(CalibrationView::CalVin {
                vbus_x10: self.vbus_x10,
                voltage_div: self.settings.voltage_div,
            }),
            Mode::CjcQueueConfirm { .. } => {
                ScreenView::Calibration(CalibrationView::CjcConfirmQueue)
            }
            Mode::ResetConfirm { .. } => ScreenView::Calibration(CalibrationView::ResetConfirm),
            Mode::Debug { page } => ScreenView::Debug(self.build_debug_view(now_ms, page)),
            Mode::Warning { kind, .. } => ScreenView::Warning(kind),
        }
    }

    fn build_home_view(&self, now_ms: u32, display_temp: u16) -> HomeView {
        let status = if self.is_tip_disconnected() {
            HomeTipStatus::NoTip { anim_ms: now_ms }
        } else if self.tip_shorted {
            HomeTipStatus::Shorted
        } else {
            HomeTipStatus::Ready {
                temp_display: display_temp,
                set_temp: self.settings.soldering_temp,
                resistance_x10: self.measured_resistance_x10,
                needs_cal: self.thermo.needs_user_cal(self.settings.cal100_uv),
            }
        };
        HomeView {
            status,
            vbus_x10: self.vbus_x10,
            accent: self.settings.color_ready,
        }
    }

    fn build_soldering_view(
        &mut self,
        now_ms: u32,
        display_temp: u16,
        steady_watts: u16,
    ) -> SolderingView {
        let target = if self.boost_active && self.settings.boost_temp != 0 {
            self.settings.boost_temp
        } else {
            self.settings.soldering_temp
        };
        let tip_c = (self.tip_temp_cx10 / 10).max(0) as u16;
        let holding = !self.boost_active
            && self
                .smoothing
                .update_holding_label(self.target_temp_c, tip_c);
        let lock_banner = if self
            .lock_banner_until_ms
            .is_some_and(|until| (now_ms.wrapping_sub(until) as i32) < 0)
        {
            match self.lock_state {
                LockState::LockedJustEntered => LockBanner::Locking,
                LockState::Locked => LockBanner::Locked,
                LockState::Unlocking => LockBanner::Unlocking,
                LockState::Unlocked => LockBanner::None,
            }
        } else {
            self.lock_banner_until_ms = None;
            LockBanner::None
        };
        SolderingView {
            temp_display: display_temp,
            target_temp: target,
            base_temp: self.settings.soldering_temp,
            boost_active: self.boost_active,
            holding,
            shorted: self.tip_shorted,
            vbus_x10: self.vbus_x10,
            resistance_x10: self.measured_resistance_x10,
            watts_x10: steady_watts,
            power_limit_w: self.settings.power_limit_w,
            lock_banner,
            accent: if self.boost_active {
                self.settings.color_boost
            } else {
                self.settings.color_heating
            },
        }
    }

    fn build_sleep_view(
        &self,
        hibernating: bool,
        display_temp: u16,
        steady_watts: u16,
    ) -> SleepView {
        SleepView {
            temp_display: display_temp,
            sleep_target: if hibernating {
                0
            } else {
                self.settings.sleep_temp.min(self.settings.soldering_temp)
            },
            hibernating,
            shorted: self.tip_shorted,
            vbus_x10: self.vbus_x10,
            resistance_x10: self.measured_resistance_x10,
            watts_x10: steady_watts,
            power_limit_w: self.settings.power_limit_w,
            accent: self.settings.color_sleep,
        }
    }

    /// Builds a read-only telemetry snapshot for bring-up and debug screens.
    pub fn debug_view(&self, now_ms: u32, page: DebugPage) -> DebugView {
        self.build_debug_view(now_ms, page)
    }

    fn build_debug_view(&self, now_ms: u32, page: DebugPage) -> DebugView {
        let raw_x8 = self.open_tip.filtered_raw_x8();
        let current = CurrentSenseStats {
            off_mean: if self.tip_probe_valid {
                self.probe_off_adc
            } else {
                self.current_stats.off_mean
            },
            on_mean: if self.tip_probe_valid {
                self.probe_on_adc
            } else {
                self.current_stats.on_mean
            },
            peak: self.current_stats.peak,
            on_pwm_percent: self.current_stats.on_pwm_percent,
            on_volts_x10: if self.tip_probe_valid && self.probe_volts_x10 != 0 {
                self.probe_volts_x10
            } else {
                self.current_stats.on_volts_x10
            },
        };
        DebugView {
            page,
            factory_cal: self.thermo.factory_cal,
            current,
            raw_tip_12: raw_x8 / 8,
            raw_tip_uv: raw_adc_x8_to_uv(raw_x8, self.spec.op_amp_gain),
            cjc_offset_uv: self.settings.calibration_offset_uv,
            cal100_uv: self.settings.cal100_uv,
            handle_temp_cx10: self.handle_temp_cx10,
            tip_temp_cx10: self.tip_temp_cx10,
            watts_x10: self.watt_ema.average().max(0) as u16,
            vbus_x10: self.vbus_x10,
            resistance_x10: self.measured_resistance_x10,
            accel_present: self.accel_present,
            accel: self.last_accel,
            orientation: self.last_orientation,
            uptime_sec: now_ms / 1000,
            settings_gen: self.settings_gen,
            tip_shorted: self.tip_shorted,
            tip_open: self.is_tip_disconnected(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hardware::C245_SPEC;

    fn make_ctrl() -> IronController {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings::default(),
            FactoryCal::default(),
            false,
            true,
            1,
        );
        // Prime filters with 20 V Vbus, ~28 C handle, cold tip (0 counts).
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        // Advance past boot warnings into Home.
        let out = ctrl.step_ui(400, UiAction::None, false, false);
        assert!(matches!(out.screen, ScreenView::Home(_)));
        ctrl
    }

    #[test]
    fn temp_edit_in_soldering_defers_flash_flush_until_idle() {
        let mut ctrl = make_ctrl();
        // Start soldering.
        let out = ctrl.step_ui(500, UiAction::Confirm, false, false);
        assert!(matches!(out.screen, ScreenView::Soldering(_)));

        // Control step applies heating PWM.
        let c = ctrl.step_control(ControlInput {
            now_ms: 550,
            tip_burst: [50, 50, 50, 50],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_000,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert!(c.pwm_duty > 0);

        // Adjust temp up while soldering and wait > 2 s -> must NOT flush flash while heating!
        ctrl.step_ui(600, UiAction::StepUp, false, false);
        assert_eq!(ctrl.settings.soldering_temp, 325);
        let during_heat = ctrl.step_ui(3_500, UiAction::None, false, false);
        assert!(!during_heat.flush_settings_now);

        // Exit soldering back to Home -> once PWM drops to 0, deferred save flushes immediately.
        ctrl.step_ui(3_600, UiAction::Confirm, false, false);
        let c_idle = ctrl.step_control(ControlInput {
            now_ms: 3_650,
            tip_burst: [50, 50, 50, 50],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_000,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(c_idle.pwm_duty, 0);
        let idle_out = ctrl.step_ui(3_700, UiAction::None, false, false);
        assert!(idle_out.flush_settings_now);
    }

    #[test]
    fn continuous_two_second_open_tip_exits_soldering_to_home() {
        let mut ctrl = make_ctrl();
        ctrl.step_ui(500, UiAction::Confirm, false, false);

        // Latch tip open (6 ticks at 50 ms = 300 ms).
        for t in 0..6u32 {
            let c = ctrl.step_control(ControlInput {
                now_ms: 600 + t * 50,
                tip_burst: [4090, 4090, 4090, 4090],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
            // Instant cutoff on very first open sample.
            assert_eq!(c.pwm_duty, 0);
        }

        let still_soldering = ctrl.step_ui(900, UiAction::None, false, false);
        assert!(matches!(still_soldering.screen, ScreenView::Soldering(_)));
        let exited = ctrl.step_ui(3_000, UiAction::None, false, false);
        assert!(matches!(exited.screen, ScreenView::Home(_)));
    }

    #[test]
    fn undervoltage_exits_soldering_and_respects_low_voltage_setting() {
        let mut ctrl = make_ctrl();
        ctrl.step_ui(2_500, UiAction::Confirm, false, false);

        // Drop Vbus to 5.0 V (sum = 4500 with vdiv 540 => 50 = 5.0 V) with LowVoltageAllowed = false.
        for i in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: 2_550 + i * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 4_500,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let warn = ctrl.step_ui(3_000, UiAction::None, false, false);
        assert!(matches!(
            warn.screen,
            ScreenView::Warning(WarningKind::Undervoltage { .. })
        ));

        // Dismiss warning, allow < 9 V, and retry at 5.0 V -> Soldering stays active.
        ctrl.step_ui(3_100, UiAction::Confirm, false, false);
        ctrl.settings.low_voltage_allowed = true;
        let ok = ctrl.step_ui(3_200, UiAction::Confirm, false, false);
        assert!(matches!(ok.screen, ScreenView::Soldering(_)));
    }

    #[test]
    fn cold_inactivity_sleeps_display_and_button_wakes_it() {
        let mut ctrl = make_ctrl();
        let sleeping = ctrl.step_ui(65_000, UiAction::None, false, false);
        assert!(!sleeping.display_enabled);
        assert_eq!(sleeping.display_brightness, 0);
        assert_eq!(sleeping.button_light, 0);

        let awake = ctrl.step_ui(65_100, UiAction::StepUp, false, false);
        assert!(awake.display_enabled);
        assert_eq!(awake.display_brightness, ctrl.settings.display_brightness);
    }

    #[test]
    fn settings_navigation_and_cal_vin_flow_work() {
        let mut ctrl = make_ctrl();
        // Long OK -> Settings (Power category)
        let s0 = ctrl.step_ui(500, UiAction::Back, false, false);
        assert!(matches!(s0.screen, ScreenView::Settings(_)));
        // StepUp wraps from Power -> Advanced
        ctrl.step_ui(600, UiAction::StepUp, false, false);
        // Enter Advanced -> move to CalibrateVin (index 5 -> 5 StepDowns from index 0)
        ctrl.step_ui(700, UiAction::Confirm, false, false);
        for t in 0..5u32 {
            ctrl.step_ui(800 + t * 50, UiAction::StepDown, false, false);
        }
        let cal_vin = ctrl.step_ui(1_200, UiAction::Confirm, false, false);
        assert!(matches!(
            cal_vin.screen,
            ScreenView::Calibration(CalibrationView::CalVin { .. })
        ));
        // StepUp lowers VoltageDiv (raises shown Vbus).
        let old_div = ctrl.settings.voltage_div;
        ctrl.step_ui(1_300, UiAction::StepUp, false, false);
        assert_eq!(ctrl.settings.voltage_div, old_div - 1);
    }

    #[test]
    fn boot_cjc_warm_board_prompts_and_saves_offset() {
        let settings = Settings {
            calibrate_cjc_queued: true,
            ..Settings::default()
        };
        let mut ctrl =
            IronController::new(C245_SPEC, settings, FactoryCal::default(), false, true, 1);
        // Prime warm board (~40 C: 3551 - 12604/4 = 400 -> 40.0 C) and cold tip with small
        // positive op-amp offset (20 counts -> ~282 uV -> ~35.5 C < 40 C threshold).
        for t in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: t * 50,
                tip_burst: [20, 20, 20, 20],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 12_604,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let warm = ctrl.step_ui(400, UiAction::None, false, false);
        assert!(matches!(
            warm.screen,
            ScreenView::Calibration(CalibrationView::CjcWarmPrompt { .. })
        ));
        // Confirm warm prompt -> sample 16 times at 100 ms spacing.
        ctrl.step_ui(500, UiAction::Confirm, false, false);
        let mut last = ctrl.step_ui(600, UiAction::None, false, false);
        for step in 1..=16u32 {
            last = ctrl.step_ui(600 + step * 100, UiAction::None, false, false);
        }
        assert!(matches!(
            last.screen,
            ScreenView::Calibration(CalibrationView::CjcDone { offset_uv }) if offset_uv > 200
        ));
        assert!(!ctrl.settings.calibrate_cjc_queued);
        assert!(ctrl.settings.calibration_offset_uv > 200);
    }

    #[test]
    fn boot_cjc_skips_when_tip_is_hot_and_keeps_request_queued() {
        let settings = Settings {
            calibrate_cjc_queued: true,
            ..Settings::default()
        };
        let mut ctrl =
            IronController::new(C245_SPEC, settings, FactoryCal::default(), false, true, 1);
        // 100 counts -> ~1412 uV -> ~78 C (>= 40 C) must skip CJC safely.
        for t in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: t * 50,
                tip_burst: [100, 100, 100, 100],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let home = ctrl.step_ui(400, UiAction::None, false, false);
        assert!(matches!(home.screen, ScreenView::Home(_)));
        assert!(ctrl.settings.calibrate_cjc_queued);
    }

    #[test]
    fn thermal_runaway_latches_warning_until_explicit_ok() {
        let mut ctrl = make_ctrl();
        ctrl.step_ui(500, UiAction::Confirm, false, false);
        // Feed stagnant 30 C tip reading under full heating demand for 6 seconds.
        let mut last_ctrl = ControlOutput {
            pwm_duty: 0,
            request_resistance_probe: false,
            clear_hardware_short: false,
        };
        for step in 0..120u32 {
            let now = 550 + step * 50;
            last_ctrl = ctrl.step_control(ControlInput {
                now_ms: now,
                tip_burst: [20, 20, 20, 20],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
            ctrl.step_ui(now, UiAction::None, false, false);
        }
        assert_eq!(last_ctrl.pwm_duty, 0);
        // Still latched even 10 s later without explicit confirmation.
        let still_warn = ctrl.step_ui(20_000, UiAction::None, false, false);
        assert!(matches!(
            still_warn.screen,
            ScreenView::Warning(WarningKind::ThermalRunaway(_))
        ));
        // Explicit OK clears fault and returns to Home.
        let cleared = ctrl.step_ui(20_100, UiAction::Confirm, false, false);
        assert!(matches!(cleared.screen, ScreenView::Home(_)));
    }

    #[test]
    fn boost_only_lock_blocks_temp_change_but_allows_boost() {
        let mut ctrl = make_ctrl();
        ctrl.settings.locking_mode = LockingMode::BoostOnly;
        ctrl.step_ui(500, UiAction::Confirm, false, false);

        // Lock via ToggleLock, then release to enter steady Locked state.
        ctrl.step_ui(600, UiAction::ToggleLock, false, false);
        ctrl.step_ui(700, UiAction::None, false, false);

        // StepUp must not change target temperature while locked.
        let before = ctrl.settings.soldering_temp;
        let locked_view = ctrl.step_ui(800, UiAction::StepUp, false, false);
        assert_eq!(ctrl.settings.soldering_temp, before);
        assert!(matches!(
            locked_view.screen,
            ScreenView::Soldering(SolderingView {
                lock_banner: LockBanner::Locked,
                ..
            })
        ));

        // Long OK activates boost in BoostOnly lock mode.
        let boosted = ctrl.step_ui(900, UiAction::Back, true, true);
        assert!(matches!(
            boosted.screen,
            ScreenView::Soldering(SolderingView {
                boost_active: true,
                ..
            })
        ));
    }

    #[test]
    fn sleep_and_shutdown_timeouts_transition_cleanly() {
        let mut ctrl = make_ctrl();
        ctrl.settings.sleep_time = 1; // 10 s
        ctrl.settings.shutdown_time_min = 1; // 60 s
        ctrl.step_ui(1_000, UiAction::Confirm, false, false);

        // After 11 s inactivity -> Sleep.
        let asleep = ctrl.step_ui(12_000, UiAction::None, false, false);
        assert!(matches!(asleep.screen, ScreenView::Sleep(_)));

        // After 62 s inactivity -> Shutdown returns to Home.
        let shut = ctrl.step_ui(63_000, UiAction::None, false, false);
        assert!(matches!(shut.screen, ScreenView::Home(_)));
    }

    #[test]
    fn first_control_sample_preseeds_vbus_and_handle_temp_without_false_warm_cjc() {
        let settings = Settings {
            calibrate_cjc_queued: true,
            ..Settings::default()
        };
        let mut ctrl =
            IronController::new(C245_SPEC, settings, FactoryCal::default(), false, true, 1);

        // Single first control tick at cold room temperature (~27.5 C handle, 20.0 V Vbus).
        ctrl.step_control(ControlInput {
            now_ms: 50,
            tip_burst: [10, 10, 10, 10],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(ctrl.vbus_x10(), 200);
        assert_eq!(ctrl.handle_temp_cx10(), 275);

        // Cold boot with queued CJC must enter CjcSampling directly, never CjcWarmPrompt.
        let out = ctrl.step_ui(60, UiAction::None, false, false);
        assert!(matches!(
            out.screen,
            ScreenView::Calibration(CalibrationView::CjcSampling { .. })
        ));
    }

    #[test]
    fn cal100_saves_plausible_reading_and_rejects_hot_tip() {
        let mut ctrl = make_ctrl();
        // Navigate Home -> Settings -> Advanced (StepUp wraps to index 4) -> Calibrate100 (index 4).
        ctrl.step_ui(500, UiAction::Back, false, false);
        ctrl.step_ui(550, UiAction::StepUp, false, false);
        ctrl.step_ui(600, UiAction::Confirm, false, false);
        for i in 0..4u32 {
            ctrl.step_ui(650 + i * 50, UiAction::StepDown, false, false);
        }
        let ask = ctrl.step_ui(900, UiAction::Confirm, false, false);
        assert!(matches!(
            ask.screen,
            ScreenView::Calibration(CalibrationView::Cal100Ask)
        ));

        // Confirm with boiling-water reading (~92 counts -> ~1300 uV, plausible).
        ctrl.step_ui(1_000, UiAction::Confirm, false, false);
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: 1_050 + tick * 50,
                tip_burst: [92, 92, 92, 92],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let mut res = ctrl.step_ui(1_500, UiAction::None, false, false);
        for step in 1..=16u32 {
            res = ctrl.step_ui(1_500 + step * 100, UiAction::None, false, false);
        }
        assert!(matches!(
            res.screen,
            ScreenView::Calibration(CalibrationView::Cal100Result { saved: true, .. })
        ));
        let saved_val = ctrl.settings.cal100_uv;
        assert!((1250..=1350).contains(&saved_val));

        // Dismiss back to Settings, re-enter Cal100 with a hot tip (300 counts -> ~4237 uV > 3000 uV).
        ctrl.step_ui(3_300, UiAction::Confirm, false, false);
        let ask2 = ctrl.step_ui(3_400, UiAction::Confirm, false, false);
        assert!(matches!(
            ask2.screen,
            ScreenView::Calibration(CalibrationView::Cal100Ask)
        ));
        ctrl.step_ui(3_500, UiAction::Confirm, false, false);
        for tick in 0..16u32 {
            ctrl.step_control(ControlInput {
                now_ms: 3_550 + tick * 50,
                tip_burst: [300, 300, 300, 300],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let mut bad = ctrl.step_ui(4_400, UiAction::None, false, false);
        for step in 1..=16u32 {
            bad = ctrl.step_ui(4_400 + step * 100, UiAction::None, false, false);
        }
        assert!(matches!(
            bad.screen,
            ScreenView::Calibration(CalibrationView::Cal100Result { saved: false, .. })
        ));
        assert_eq!(ctrl.settings.cal100_uv, saved_val);
    }

    #[test]
    fn factory_reset_cancel_keeps_settings_and_confirm_restores_defaults() {
        let mut ctrl = make_ctrl();
        ctrl.settings.soldering_temp = 385;
        ctrl.settings.power_limit_w = 60;

        // Home -> Settings -> Advanced (StepUp) -> FactoryReset (StepUp wraps to last item).
        ctrl.step_ui(500, UiAction::Back, false, false);
        ctrl.step_ui(550, UiAction::StepUp, false, false);
        ctrl.step_ui(600, UiAction::Confirm, false, false);
        ctrl.step_ui(650, UiAction::StepUp, false, false);
        let confirm = ctrl.step_ui(700, UiAction::Confirm, false, false);
        assert!(matches!(
            confirm.screen,
            ScreenView::Calibration(CalibrationView::ResetConfirm)
        ));

        // Cancel via StepDown -> stays in Settings with custom values untouched.
        let back = ctrl.step_ui(750, UiAction::StepDown, false, false);
        assert!(matches!(back.screen, ScreenView::Settings(_)));
        assert_eq!(ctrl.settings.soldering_temp, 385);
        assert_eq!(ctrl.settings.power_limit_w, 60);

        // Re-enter FactoryReset and confirm -> restores defaults, returns Home, requests flash flush.
        ctrl.step_ui(800, UiAction::Confirm, false, false);
        let reset = ctrl.step_ui(850, UiAction::Confirm, false, false);
        assert!(matches!(reset.screen, ScreenView::Home(_)));
        assert_eq!(ctrl.settings, Settings::default());
        assert!(reset.flush_settings_now);
    }

    #[test]
    fn button_while_display_sleeping_wakes_without_starting_heating_or_stepping_temp() {
        let mut ctrl = make_ctrl();
        let initial_temp = ctrl.settings.soldering_temp;

        // Enter cold idle display sleep (> 60 s).
        let sleeping = ctrl.step_ui(65_000, UiAction::None, false, false);
        assert!(!sleeping.display_enabled);

        // Confirm (OK) while display is blank must wake the display ONLY, not start heating.
        let wake_ok = ctrl.step_ui(65_100, UiAction::Confirm, false, false);
        assert!(wake_ok.display_enabled);
        assert!(wake_ok.wait_button_release);
        assert!(matches!(wake_ok.screen, ScreenView::Home(_)));
        assert!(ctrl.is_heater_idle());

        // Sleep again, then StepUp must wake without changing soldering_temp.
        let sleeping2 = ctrl.step_ui(130_000, UiAction::None, false, false);
        assert!(!sleeping2.display_enabled);
        let wake_up = ctrl.step_ui(130_100, UiAction::StepUp, false, false);
        assert!(wake_up.display_enabled);
        assert_eq!(ctrl.settings.soldering_temp, initial_temp);

        // Subsequent Confirm while already awake DOES start soldering.
        let heat = ctrl.step_ui(130_200, UiAction::Confirm, false, false);
        assert!(matches!(heat.screen, ScreenView::Soldering(_)));
    }

    #[test]
    fn keep_awake_pulse_suppressed_during_cjc_calibration() {
        let settings = Settings {
            calibrate_cjc_queued: true,
            keep_awake_pulse_w10: 25,
            keep_awake_wait: 1,
            keep_awake_duration: 2,
            ..Settings::default()
        };
        let mut ctrl =
            IronController::new(C245_SPEC, settings, FactoryCal::default(), false, true, 1);
        ctrl.step_control(ControlInput {
            now_ms: 50,
            tip_burst: [10, 10, 10, 10],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        let cjc = ctrl.step_ui(60, UiAction::None, false, false);
        assert!(matches!(
            cjc.screen,
            ScreenView::Calibration(CalibrationView::CjcSampling { .. })
        ));
        // Advance past keep_awake_wait (2.5 s) while still sampling CJC: heater must stay 0.
        let out = ctrl.step_control(ControlInput {
            now_ms: 3_000,
            tip_burst: [10, 10, 10, 10],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(out.pwm_duty, 0);
    }

    #[test]
    fn editing_settings_and_cal_vin_do_not_flush_flash_until_commit() {
        let mut ctrl = make_ctrl();
        // Home -> Settings -> Power -> step down to PowerLimit (index 1) -> enter edit mode.
        ctrl.step_ui(500, UiAction::Back, false, false);
        ctrl.step_ui(550, UiAction::Confirm, false, false);
        ctrl.step_ui(580, UiAction::StepDown, false, false);
        let edit = ctrl.step_ui(600, UiAction::Confirm, false, false);
        assert!(!edit.flush_settings_now);

        for step in 0..5u32 {
            let tick = ctrl.step_ui(700 + step * 100, UiAction::StepDownRepeat, false, false);
            assert!(
                !tick.flush_settings_now,
                "intermediate Settings edit step {step} should not flush flash"
            );
        }
        let commit = ctrl.step_ui(1_300, UiAction::Confirm, false, false);
        assert!(commit.flush_settings_now);
        ctrl.mark_settings_flushed();

        // Navigate to Advanced -> CalibrateVin (index 5).
        ctrl.step_ui(1_400, UiAction::Back, false, false);
        ctrl.step_ui(1_450, UiAction::StepUp, false, false);
        ctrl.step_ui(1_500, UiAction::Confirm, false, false);
        for i in 0..5u32 {
            ctrl.step_ui(1_550 + i * 50, UiAction::StepDown, false, false);
        }
        let cal_vin = ctrl.step_ui(1_900, UiAction::Confirm, false, false);
        assert!(matches!(
            cal_vin.screen,
            ScreenView::Calibration(CalibrationView::CalVin { .. })
        ));
        for step in 0..5u32 {
            let tick = ctrl.step_ui(2_000 + step * 100, UiAction::StepUpRepeat, false, false);
            assert!(
                !tick.flush_settings_now,
                "intermediate CalVin step {step} should not flush flash"
            );
        }
        let done = ctrl.step_ui(2_600, UiAction::Confirm, false, false);
        assert!(done.flush_settings_now);
    }

    #[test]
    fn auto_start_sleep_shuts_down_after_timeout_without_motion() {
        let settings = Settings {
            auto_start: AutoStartMode::Sleep,
            shutdown_time_min: 1,
            ..Settings::default()
        };
        let mut ctrl =
            IronController::new(C245_SPEC, settings, FactoryCal::default(), false, true, 1);
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let asleep = ctrl.step_ui(400, UiAction::None, false, false);
        assert!(matches!(asleep.screen, ScreenView::Sleep(_)));

        let still_asleep = ctrl.step_ui(30_400, UiAction::None, false, false);
        assert!(matches!(still_asleep.screen, ScreenView::Sleep(_)));

        let shut_down = ctrl.step_ui(61_000, UiAction::None, false, false);
        assert!(matches!(shut_down.screen, ScreenView::Home(_)));
        assert_eq!(ctrl.target_temp_c, 0);
    }

    #[test]
    fn pid_integral_resets_when_leaving_heating() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                soldering_temp: 165,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [260, 260, 260, 260],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        assert!(matches!(
            ctrl.step_ui(400, UiAction::None, false, false).screen,
            ScreenView::Home(_)
        ));
        assert!(matches!(
            ctrl.step_ui(500, UiAction::Confirm, false, false).screen,
            ScreenView::Soldering(_)
        ));
        // Tip is ~160.5 C with target 165 C (inside 30 C integral zone): builds positive integral.
        for step in 0..25u32 {
            let _ = ctrl.step_control(ControlInput {
                now_ms: 550 + step * 50,
                tip_burst: [260, 260, 260, 260],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        assert!(ctrl.pid.integral_sum() > 0);

        // Exiting Soldering to Home must clear the accumulated PID integral.
        ctrl.step_ui(2_000, UiAction::Confirm, false, false);
        assert_eq!(ctrl.pid.integral_sum(), 0);
    }

    #[test]
    fn display_sleep_wakes_immediately_on_non_ok_button_press() {
        let mut ctrl = make_ctrl();
        let initial_temp = ctrl.settings.soldering_temp;

        let sleeping = ctrl.step_ui(65_000, UiAction::None, false, false);
        assert!(!sleeping.display_enabled);

        // Pressing UP/DOWN sets any_button_held=true before release emits StepUp/StepDown.
        let wake_press = ctrl.step_ui(65_100, UiAction::None, false, true);
        assert!(wake_press.display_enabled);
        assert!(wake_press.wait_button_release);
        assert_eq!(ctrl.settings.soldering_temp, initial_temp);
    }

    #[test]
    fn button_activity_resets_shutdown_timer_without_motion() {
        let mut ctrl = make_ctrl();
        ctrl.settings.sleep_time = 1; // 10 s
        ctrl.settings.shutdown_time_min = 1; // 60 s
        ctrl.step_ui(1_000, UiAction::Confirm, false, false);

        // Button press at 50 s resets inactivity timer even with last_movement_ms still at 1 s.
        ctrl.step_ui(50_000, UiAction::StepUp, false, false);
        // Enter sleep after 10 s of inactivity (61 s), should NOT immediately shut down at 62 s.
        let asleep = ctrl.step_ui(61_000, UiAction::None, false, false);
        assert!(matches!(asleep.screen, ScreenView::Sleep(_)));
        let still_asleep = ctrl.step_ui(62_000, UiAction::None, false, false);
        assert!(matches!(still_asleep.screen, ScreenView::Sleep(_)));

        // Shuts down once > 60 s has elapsed since the 50 s button press.
        let shut = ctrl.step_ui(111_000, UiAction::None, false, false);
        assert!(matches!(shut.screen, ScreenView::Home(_)));
    }

    #[test]
    fn holding_ok_in_sleep_and_hibernating_exits_to_home_without_heating() {
        // 1. Regular Sleep: holding OK must stay asleep until Back fires, then exit to Home.
        let mut ctrl = make_ctrl();
        ctrl.settings.sleep_time = 1; // 10 s
        ctrl.step_ui(1_000, UiAction::Confirm, false, false);
        assert!(matches!(
            ctrl.step_ui(12_000, UiAction::None, false, false).screen,
            ScreenView::Sleep(_)
        ));
        // User begins holding OK (ok_held=true, any_held=true) for 360 ms before OkLong fires.
        let holding = ctrl.step_ui(13_000, UiAction::None, true, true);
        assert!(matches!(holding.screen, ScreenView::Sleep(_)));
        // At 400 ms, OkLong emits Back -> must return to Home (target 0), NOT boost.
        let exited = ctrl.step_ui(13_400, UiAction::Back, true, true);
        assert!(matches!(exited.screen, ScreenView::Home(_)));
        assert_eq!(ctrl.target_temp_c, 0);
        assert!(exited.wait_button_release);

        // 2. Hibernating (AutoStartMode::Zero): holding OK must also exit to Home, not heat.
        let mut zero_ctrl = IronController::new(
            C245_SPEC,
            Settings {
                auto_start: AutoStartMode::Zero,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        for tick in 0..8u32 {
            zero_ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        assert!(matches!(
            zero_ctrl.step_ui(400, UiAction::None, false, false).screen,
            ScreenView::Sleep(SleepView {
                hibernating: true,
                ..
            })
        ));
        let zero_hold = zero_ctrl.step_ui(1_000, UiAction::None, true, true);
        assert!(matches!(zero_hold.screen, ScreenView::Sleep(_)));
        let zero_exit = zero_ctrl.step_ui(1_400, UiAction::Back, true, true);
        assert!(matches!(zero_exit.screen, ScreenView::Home(_)));
        assert_eq!(zero_ctrl.target_temp_c, 0);
    }

    #[test]
    fn auto_start_sleep_stays_asleep_when_sleep_timeout_or_motion_sense_is_off() {
        for (sleep_time, motion_sensitivity) in [(0, 7), (5, 0)] {
            let mut ctrl = IronController::new(
                C245_SPEC,
                Settings {
                    auto_start: AutoStartMode::Sleep,
                    sleep_time,
                    motion_sensitivity,
                    ..Settings::default()
                },
                FactoryCal::default(),
                false,
                true,
                1,
            );
            for tick in 0..8u32 {
                ctrl.step_control(ControlInput {
                    now_ms: tick * 50,
                    tip_burst: [0, 0, 0, 0],
                    vbus_sum_x8: 18_000,
                    handle_temp_sum_x8: 13_000,
                    shunt_samples: [0; 8],
                    hardware_short_latched: false,
                });
            }
            assert!(matches!(
                ctrl.step_ui(400, UiAction::None, false, false).screen,
                ScreenView::Sleep(_)
            ));
            let next = ctrl.step_ui(500, UiAction::None, false, false);
            assert!(
                matches!(next.screen, ScreenView::Sleep(_)),
                "sleep_time={sleep_time} sens={motion_sensitivity} woke unprompted"
            );
        }
    }

    #[test]
    fn boot_cjc_aborts_without_saving_when_tip_disconnects_mid_sampling() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                calibrate_cjc_queued: true,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        ctrl.step_control(ControlInput {
            now_ms: 50,
            tip_burst: [10, 10, 10, 10],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert!(matches!(
            ctrl.step_ui(60, UiAction::None, false, false).screen,
            ScreenView::Calibration(CalibrationView::CjcSampling { .. })
        ));
        // Pull tip mid-sampling (open readings).
        for t in 0..6u32 {
            ctrl.step_control(ControlInput {
                now_ms: 100 + t * 50,
                tip_burst: [4095, 4095, 4095, 4095],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_107,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let out = ctrl.step_ui(500, UiAction::None, false, false);
        assert!(matches!(out.screen, ScreenView::Home(_)));
        assert_eq!(ctrl.settings.calibration_offset_uv, 0);
        assert!(ctrl.settings.calibrate_cjc_queued);
        assert!(!out.flush_settings_now);
    }

    #[test]
    fn missing_imu_disables_motion_sleep_while_soldering() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                sleep_time: 1, // 10 s
                accel_missing_warnings: 2,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            false, // accel_present = false
            1,
        );
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        ctrl.step_ui(400, UiAction::None, false, false);
        ctrl.step_ui(1_000, UiAction::Confirm, false, false);
        let still_heating = ctrl.step_ui(20_000, UiAction::None, false, false);
        assert!(matches!(still_heating.screen, ScreenView::Soldering(_)));
    }

    #[test]
    fn auto_start_sleep_masks_boot_motion_for_two_seconds_then_wakes_on_motion() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                auto_start: AutoStartMode::Sleep,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        assert!(matches!(
            ctrl.step_ui(400, UiAction::None, false, false).screen,
            ScreenView::Sleep(_)
        ));
        // Plug-in vibration during first 2 s must NOT wake AutoStart::Sleep.
        ctrl.step_imu(
            500,
            AccelSample {
                x: 0,
                y: 0,
                z: 4096,
            },
        );
        ctrl.step_imu(
            550,
            AccelSample {
                x: 2000,
                y: 2000,
                z: 4096,
            },
        );
        assert!(matches!(
            ctrl.step_ui(600, UiAction::None, false, false).screen,
            ScreenView::Sleep(_)
        ));
        // Movement after 2 s DOES wake AutoStart::Sleep into Soldering.
        ctrl.step_imu(
            2_500,
            AccelSample {
                x: -1500,
                y: -1500,
                z: 4096,
            },
        );
        assert!(matches!(
            ctrl.step_ui(2_550, UiAction::None, false, false).screen,
            ScreenView::Soldering(_)
        ));
    }

    #[test]
    fn holding_label_hysteresis_matches_celsius_band_in_fahrenheit() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                temp_in_f: true,
                soldering_temp: 608, // 320 C
                ..Settings::default()
            },
            FactoryCal {
                valid: true,
                count_140: 250,
                count_240: 450,
                count_340: 650,
            },
            false,
            true,
            1,
        );
        // 600 counts -> 315 C = 599 F (5 C / 9 F below target: within 8 C band -> holding=true).
        for tick in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: tick * 50,
                tip_burst: [600, 600, 600, 600],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        ctrl.step_ui(400, UiAction::None, false, false);
        let view = ctrl.step_ui(500, UiAction::Confirm, false, false);
        assert!(matches!(
            view.screen,
            ScreenView::Soldering(SolderingView { holding: true, .. })
        ));
    }

    #[test]
    fn keep_awake_pulse_allows_full_ten_watts() {
        let mut s = Settings {
            keep_awake_pulse_w10: 100,
            ..Settings::default()
        };
        s.sanitize();
        assert_eq!(s.keep_awake_pulse_w10, 100);
    }

    #[test]
    fn swap_plus_minus_only_applies_on_home_and_soldering() {
        let mut ctrl = make_ctrl();
        ctrl.settings.swap_plus_minus = true;
        assert!(ctrl.should_swap_step_keys());

        ctrl.step_ui(500, UiAction::Confirm, false, false);
        assert!(ctrl.should_swap_step_keys());

        ctrl.step_ui(600, UiAction::Confirm, false, false);
        ctrl.step_ui(700, UiAction::Back, false, false);
        assert!(!ctrl.should_swap_step_keys());
    }

    #[test]
    fn both_settings_reset_and_accel_missing_boot_warnings_are_shown() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings::default(),
            FactoryCal::default(),
            true,  // settings_were_reset
            false, // accel_present = false
            0,
        );
        let w0 = ctrl.step_ui(400, UiAction::None, false, false);
        assert!(matches!(
            w0.screen,
            ScreenView::Warning(WarningKind::SettingsReset)
        ));

        // Dismissing SettingsReset must advance to AccelMissing, not skip past it to Home.
        let w1 = ctrl.step_ui(500, UiAction::Confirm, false, false);
        assert!(matches!(
            w1.screen,
            ScreenView::Warning(WarningKind::AccelMissing)
        ));

        // Dismissing AccelMissing then reaches Home.
        let home = ctrl.step_ui(600, UiAction::Confirm, false, false);
        assert!(matches!(home.screen, ScreenView::Home(_)));
    }

    #[test]
    fn undervoltage_lockout_stays_active_after_u32_wraparound() {
        let mut ctrl = make_ctrl();
        // Advance past 2 s warmup, then wrap u32 now_ms past 49.7 days back to 500 ms.
        ctrl.step_ui(3_000, UiAction::Confirm, false, false);
        for i in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: 100 + i * 50,
                tip_burst: [0, 0, 0, 0],
                vbus_sum_x8: 4_500, // 5.0 V < 9.0 V floor
                handle_temp_sum_x8: 13_000,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        let warn = ctrl.step_ui(500, UiAction::None, false, false);
        assert!(matches!(
            warn.screen,
            ScreenView::Warning(WarningKind::Undervoltage { .. })
        ));
    }

    #[test]
    fn auto_start_heat_and_fast_insert_probe_tip_before_energizing() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                auto_start: AutoStartMode::Heat,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        let ui = ctrl.step_ui(40, UiAction::None, false, false);
        assert!(matches!(ui.screen, ScreenView::Soldering(_)));

        // First control tick must request resistance probe with pwm_duty = 0.
        let tick1 = ctrl.step_control(ControlInput {
            now_ms: 50,
            tip_burst: [10; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(tick1.pwm_duty, 0);
        assert!(tick1.request_resistance_probe);

        // Applying a shorted probe must prevent heating on the next tick.
        ctrl.apply_resistance_probe(ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 3950,
            peak_adc: 4000,
            loaded_vbus_adc: 1800,
        });
        let tick2 = ctrl.step_control(ControlInput {
            now_ms: 100,
            tip_burst: [10; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(tick2.pwm_duty, 0);
        assert!(ctrl.is_tip_shorted());
    }

    #[test]
    fn exiting_heating_mid_disconnect_still_resets_probe_and_short_latch() {
        let mut ctrl = make_ctrl();
        ctrl.apply_resistance_probe(ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 2380,
            peak_adc: 2400,
            loaded_vbus_adc: 2250,
        });
        ctrl.step_ui(500, UiAction::Confirm, false, false);

        // Unplug for 20 ticks (tip_disconnected_ticks > 10 but < 40), then exit Soldering to Home.
        for t in 0..20u32 {
            ctrl.step_control(ControlInput {
                now_ms: 550 + t * 50,
                tip_burst: [4095; 4],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_107,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        ctrl.step_ui(1_600, UiAction::Confirm, false, false);

        // Next control tick on Home must fire clear_hardware_short and invalidate the old probe.
        let cleared = ctrl.step_control(ControlInput {
            now_ms: 1_650,
            tip_burst: [4095; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert!(cleared.clear_hardware_short);

        // Re-inserting a new tip must request a fresh probe.
        let reprobed = (0..12u32).any(|t| {
            ctrl.step_control(ControlInput {
                now_ms: 1_700 + t * 50,
                tip_burst: [10; 4],
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_107,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            })
            .request_resistance_probe
        });
        assert!(reprobed);
    }

    #[test]
    fn auto_start_heat_holds_zero_pwm_during_undervoltage_warmup() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                auto_start: AutoStartMode::Heat,
                low_voltage_allowed: false,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        for step in 0..45u32 {
            let now = 50 + step * 50;
            let c = ctrl.step_control(ControlInput {
                now_ms: now,
                tip_burst: [10; 4],
                vbus_sum_x8: 4_500, // 5.0 V < 9.0 V floor
                handle_temp_sum_x8: 13_107,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
            assert_eq!(c.pwm_duty, 0);
            if c.request_resistance_probe {
                ctrl.apply_resistance_probe(ResistanceProbeRaw {
                    off_adc: 0,
                    on_adc: 600,
                    peak_adc: 610,
                    loaded_vbus_adc: 560,
                });
            }
            ctrl.step_ui(now, UiAction::None, false, false);
        }
        let warn = ctrl.step_ui(2_300, UiAction::None, false, false);
        assert!(matches!(
            warn.screen,
            ScreenView::Warning(WarningKind::Undervoltage { .. })
        ));
    }

    #[test]
    fn keep_awake_default_emits_nonzero_duty_at_20v_and_respects_guards() {
        let mut ctrl = make_ctrl();
        ctrl.apply_resistance_probe(ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 2380,
            peak_adc: 2400,
            loaded_vbus_adc: 2250,
        });
        // Default 0.5 W keep-awake (wait = 10 s) at 20 V must emit duty = 1 when triggered.
        let pulse = ctrl.step_control(ControlInput {
            now_ms: 10_500,
            tip_burst: [0; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(pulse.pwm_duty, 1);

        // Undervoltage (5.0 V with low_voltage_allowed=false) suppresses keep-awake completely.
        let mut low_v = IronController::new(
            C245_SPEC,
            Settings {
                keep_awake_pulse_w10: 50,
                keep_awake_wait: 1,
                low_voltage_allowed: false,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        low_v.apply_resistance_probe(ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 600,
            peak_adc: 610,
            loaded_vbus_adc: 560,
        });
        for step in 0..80u32 {
            let c = low_v.step_control(ControlInput {
                now_ms: 2_500 + step * 50,
                tip_burst: [0; 4],
                vbus_sum_x8: 4_500,
                handle_temp_sum_x8: 13_107,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
            assert_eq!(c.pwm_duty, 0);
        }
    }

    #[test]
    fn boot_cjc_accepts_cold_tip_with_moderate_opamp_offset() {
        let mut ctrl = IronController::new(
            C245_SPEC,
            Settings {
                calibrate_cjc_queued: true,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        // 60 counts (~847 uV, reads ~57 C uncalibrated) is a valid cold op-amp offset (< 1200 uV).
        ctrl.step_control(ControlInput {
            now_ms: 50,
            tip_burst: [60; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        let out = ctrl.step_ui(100, UiAction::None, false, false);
        assert!(matches!(
            out.screen,
            ScreenView::Calibration(CalibrationView::CjcSampling { .. })
        ));
    }

    #[test]
    fn overtemp_cuts_pwm_without_masking_as_disconnected() {
        let cal = FactoryCal {
            valid: true,
            count_140: 250,
            count_240: 450,
            count_340: 650,
        };
        let mut ctrl = IronController::new(C245_SPEC, Settings::default(), cal, false, true, 1);
        for t in 0..8u32 {
            ctrl.step_control(ControlInput {
                now_ms: t * 50,
                tip_burst: [1000; 4], // 515 C (> 500 C) while still connected (< 3900)
                vbus_sum_x8: 18_000,
                handle_temp_sum_x8: 13_107,
                shunt_samples: [0; 8],
                hardware_short_latched: false,
            });
        }
        assert!(ctrl.is_tip_overtemp());
        assert!(!ctrl.is_tip_disconnected());
        let out = ctrl.step_control(ControlInput {
            now_ms: 450,
            tip_burst: [1000; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(out.pwm_duty, 0);
    }

    #[test]
    fn sleep_view_clamps_target_and_zero_mode_enters_display_sleep() {
        let mut ctrl = make_ctrl();
        ctrl.settings.soldering_temp = 120;
        ctrl.settings.sleep_temp = 150;
        ctrl.settings.sleep_time = 1;
        ctrl.step_ui(1_000, UiAction::Confirm, false, false);
        let asleep = ctrl.step_ui(12_000, UiAction::None, false, false);
        assert!(matches!(
            asleep.screen,
            ScreenView::Sleep(SleepView {
                sleep_target: 120,
                ..
            })
        ));

        let mut zero = IronController::new(
            C245_SPEC,
            Settings {
                auto_start: AutoStartMode::Zero,
                ..Settings::default()
            },
            FactoryCal::default(),
            false,
            true,
            1,
        );
        zero.step_control(ControlInput {
            now_ms: 50,
            tip_burst: [0; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        let init_zero = zero.step_ui(400, UiAction::None, false, false);
        assert!(init_zero.display_enabled);
        let slept_zero = zero.step_ui(65_000, UiAction::None, false, false);
        assert!(!slept_zero.display_enabled);
    }
}
