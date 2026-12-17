//! Settings category tables, value stepping, and card presentation builders.

use crate::motion::OrientationMode;
use crate::settings::{
    AccentChoice, AutoStartMode, BRIGHTNESS_STEP, LockingMode, MAX_BRIGHTNESS, MAX_SLEEP_TEMP_C,
    MAX_SLEEP_TEMP_F, MAX_TEMP_C, MAX_TEMP_F, MIN_BOOST_TEMP_C, MIN_BOOST_TEMP_F, MIN_BRIGHTNESS,
    MIN_TEMP_C, MIN_TEMP_F, Settings,
};
use crate::thermo::{c_to_f, f_to_c};
use crate::view::{SettingCategory, SettingControl, SettingId, SettingsView};

const POWER_ITEMS: &[SettingId] = &[SettingId::LowVoltageAllowed, SettingId::PowerLimit];

const SOLDER_ITEMS: &[SettingId] = &[
    SettingId::BoostTemp,
    SettingId::AutoStart,
    SettingId::TempShortStep,
    SettingId::TempLongStep,
    SettingId::LockingMode,
];

const SLEEP_ITEMS: &[SettingId] = &[
    SettingId::MotionSensitivity,
    SettingId::SleepTemp,
    SettingId::SleepTimeout,
    SettingId::ShutdownTimeout,
];

const INTERFACE_ITEMS: &[SettingId] = &[
    SettingId::TempUnit,
    SettingId::Orientation,
    SettingId::SwapPlusMinus,
    SettingId::Brightness,
    SettingId::ButtonLight,
    SettingId::BuzzerEnabled,
    SettingId::ColorReady,
    SettingId::ColorHeating,
    SettingId::ColorBoost,
    SettingId::ColorSleep,
    SettingId::ColorMenu,
];

const ADVANCED_ITEMS: &[SettingId] = &[
    SettingId::KeepAwakePulse,
    SettingId::KeepAwakeWait,
    SettingId::KeepAwakeDuration,
    SettingId::CalibrateCjc,
    SettingId::Calibrate100,
    SettingId::CalibrateVin,
    SettingId::DebugPages,
    SettingId::FactoryReset,
];

pub fn items_for_category(category: SettingCategory) -> &'static [SettingId] {
    match category {
        SettingCategory::Power => POWER_ITEMS,
        SettingCategory::Soldering => SOLDER_ITEMS,
        SettingCategory::Sleep => SLEEP_ITEMS,
        SettingCategory::Interface => INTERFACE_ITEMS,
        SettingCategory::Advanced => ADVANCED_ITEMS,
    }
}

pub const fn is_action_item(id: SettingId) -> bool {
    matches!(
        id,
        SettingId::CalibrateCjc
            | SettingId::Calibrate100
            | SettingId::CalibrateVin
            | SettingId::DebugPages
            | SettingId::FactoryReset
    )
}

pub const fn is_toggle_item(id: SettingId) -> bool {
    matches!(
        id,
        SettingId::LowVoltageAllowed | SettingId::SwapPlusMinus | SettingId::BuzzerEnabled
    )
}

/// Steps target soldering temperature to the next multiple of `step` in the given direction.
pub fn step_target_temperature(settings: &mut Settings, up: bool, large: bool) {
    let step = i32::from(if large {
        settings.temp_long_step
    } else {
        settings.temp_short_step
    })
    .max(1);
    let (lowest, highest) = if settings.temp_in_f {
        (i32::from(MIN_TEMP_F), i32::from(MAX_TEMP_F))
    } else {
        (i32::from(MIN_TEMP_C), i32::from(MAX_TEMP_C))
    };
    let current = i32::from(settings.soldering_temp);
    let next = if up {
        (current / step + 1) * step
    } else {
        ((current + step - 1) / step - 1) * step
    };
    settings.soldering_temp = next.clamp(lowest, highest) as u16;
}

/// Steps one menu setting up or down (`held` uses coarse 10-degree steps for Sleep/Boost).
pub fn step_setting(settings: &mut Settings, id: SettingId, up: bool, held: bool) {
    match id {
        SettingId::LowVoltageAllowed => {
            settings.low_voltage_allowed = !settings.low_voltage_allowed;
        }
        SettingId::PowerLimit => {
            settings.power_limit_w = step_wrap_u8(settings.power_limit_w, 0, 100, 5, up);
        }
        SettingId::BoostTemp => step_boost_temp(settings, up, held),
        SettingId::AutoStart => {
            settings.auto_start =
                AutoStartMode::from_u8(step_wrap_u8(settings.auto_start as u8, 0, 3, 1, up));
        }
        SettingId::TempShortStep => {
            settings.temp_short_step = step_wrap_u8(settings.temp_short_step, 1, 50, 1, up);
        }
        SettingId::TempLongStep => {
            settings.temp_long_step = step_wrap_u8(settings.temp_long_step, 5, 90, 5, up);
        }
        SettingId::LockingMode => {
            settings.locking_mode =
                LockingMode::from_u8(step_wrap_u8(settings.locking_mode as u8, 0, 2, 1, up));
        }
        SettingId::MotionSensitivity => {
            settings.motion_sensitivity = step_wrap_u8(settings.motion_sensitivity, 0, 9, 1, up);
        }
        SettingId::SleepTemp => step_sleep_temp(settings, up, held),
        SettingId::SleepTimeout => {
            settings.sleep_time = step_wrap_u8(settings.sleep_time, 0, 15, 1, up);
        }
        SettingId::ShutdownTimeout => {
            settings.shutdown_time_min = step_wrap_u8(settings.shutdown_time_min, 0, 60, 1, up);
        }
        SettingId::TempUnit => toggle_temperature_unit(settings),
        SettingId::Orientation => {
            settings.orientation_mode = OrientationMode::from_u8(step_wrap_u8(
                settings.orientation_mode as u8,
                0,
                2,
                1,
                up,
            ));
        }
        SettingId::SwapPlusMinus => settings.swap_plus_minus = !settings.swap_plus_minus,
        SettingId::Brightness => {
            settings.display_brightness = step_wrap_u8(
                settings.display_brightness,
                MIN_BRIGHTNESS,
                MAX_BRIGHTNESS,
                BRIGHTNESS_STEP,
                up,
            );
        }
        SettingId::ButtonLight => {
            settings.button_light = step_wrap_u8(settings.button_light, 0, 10, 1, up);
        }
        SettingId::BuzzerEnabled => settings.buzzer_enabled = !settings.buzzer_enabled,
        SettingId::ColorReady => settings.color_ready = step_accent(settings.color_ready, up),
        SettingId::ColorHeating => {
            settings.color_heating = step_accent(settings.color_heating, up);
        }
        SettingId::ColorBoost => settings.color_boost = step_accent(settings.color_boost, up),
        SettingId::ColorSleep => settings.color_sleep = step_accent(settings.color_sleep, up),
        SettingId::ColorMenu => settings.color_menu = step_accent(settings.color_menu, up),
        SettingId::KeepAwakePulse => {
            settings.keep_awake_pulse_w10 =
                step_wrap_u8(settings.keep_awake_pulse_w10, 0, 100, 1, up);
        }
        SettingId::KeepAwakeWait => {
            settings.keep_awake_wait = step_wrap_u8(settings.keep_awake_wait, 1, 9, 1, up);
        }
        SettingId::KeepAwakeDuration => {
            settings.keep_awake_duration = step_wrap_u8(settings.keep_awake_duration, 1, 9, 1, up);
        }
        SettingId::CalibrateCjc
        | SettingId::Calibrate100
        | SettingId::CalibrateVin
        | SettingId::DebugPages
        | SettingId::FactoryReset => {}
    }
    settings.sanitize();
}

fn toggle_temperature_unit(settings: &mut Settings) {
    let to_f = !settings.temp_in_f;
    let convert = |t: u16| -> u16 {
        let raw = if to_f {
            c_to_f(i32::from(t))
        } else {
            f_to_c(i32::from(t))
        };
        (((raw + 2) / 5) * 5).max(0) as u16
    };
    settings.temp_in_f = to_f;
    settings.soldering_temp = convert(settings.soldering_temp);
    settings.sleep_temp = convert(settings.sleep_temp);
    if settings.boost_temp != 0 {
        settings.boost_temp = convert(settings.boost_temp);
    }
}

fn step_boost_temp(settings: &mut Settings, up: bool, held: bool) {
    let (lo, hi) = if settings.temp_in_f {
        (i32::from(MIN_BOOST_TEMP_F), i32::from(MAX_TEMP_F))
    } else {
        (i32::from(MIN_BOOST_TEMP_C), i32::from(MAX_TEMP_C))
    };
    let cur = i32::from(settings.boost_temp);
    let next = if cur == 0 {
        if up { lo } else { hi }
    } else {
        let stepped = step_temp_value(cur, up, held);
        if stepped > hi || stepped < lo {
            0
        } else {
            stepped
        }
    };
    settings.boost_temp = next as u16;
}

fn step_sleep_temp(settings: &mut Settings, up: bool, held: bool) {
    let (lo, hi) = if settings.temp_in_f {
        (i32::from(MIN_TEMP_F), i32::from(MAX_SLEEP_TEMP_F))
    } else {
        (i32::from(MIN_TEMP_C), i32::from(MAX_SLEEP_TEMP_C))
    };
    let stepped = step_temp_value(i32::from(settings.sleep_temp), up, held);
    let next = if stepped > hi {
        lo
    } else if stepped < lo {
        hi
    } else {
        stepped
    };
    settings.sleep_temp = next as u16;
}

fn step_temp_value(cur: i32, up: bool, held: bool) -> i32 {
    if !held {
        cur + if up { 1 } else { -1 }
    } else if up {
        (cur / 10 + 1) * 10
    } else {
        ((cur + 9) / 10 - 1) * 10
    }
}

fn step_accent(cur: AccentChoice, up: bool) -> AccentChoice {
    AccentChoice::from_u8(step_wrap_u8(cur as u8, 0, AccentChoice::COUNT - 1, 1, up))
}

fn step_wrap_u8(cur: u8, min: u8, max: u8, step: u8, up: bool) -> u8 {
    if up {
        if cur >= max {
            min
        } else {
            cur.saturating_add(step).min(max)
        }
    } else if cur <= min {
        max
    } else {
        cur.saturating_sub(step).max(min)
    }
}

fn scale_bar(val: u32, lo: u32, hi: u32) -> u8 {
    if hi <= lo || val <= lo {
        return 0;
    }
    if val >= hi {
        return 10;
    }
    (((val - lo) * 10 + (hi - lo) / 2) / (hi - lo)) as u8
}

pub fn build_settings_view(
    settings: &Settings,
    cat_idx: usize,
    sub_entry: usize,
    editing: bool,
) -> SettingsView {
    let category = SettingCategory::ALL[cat_idx % SettingCategory::ALL.len()];
    if sub_entry == 0 {
        return SettingsView::Category {
            category,
            pos: (cat_idx % SettingCategory::ALL.len()) as u8 + 1,
            total: SettingCategory::ALL.len() as u8,
            accent: settings.color_menu,
        };
    }

    let items = items_for_category(category);
    let idx = (sub_entry - 1) % items.len();
    let id = items[idx];
    let (label, control) = describe_setting(settings, id);
    SettingsView::Item {
        category,
        id,
        label,
        control,
        pos: idx as u8 + 1,
        total: items.len() as u8,
        editing,
        accent: settings.color_menu,
    }
}

fn describe_setting(settings: &Settings, id: SettingId) -> (&'static str, SettingControl) {
    let deg = if settings.temp_in_f { "F" } else { "C" };
    if let Some(desc) = describe_power_and_solder(settings, id, deg) {
        return desc;
    }
    if let Some(desc) = describe_sleep_and_ui(settings, id, deg) {
        return desc;
    }
    describe_advanced(settings, id)
}

fn describe_power_and_solder(
    settings: &Settings,
    id: SettingId,
    deg: &'static str,
) -> Option<(&'static str, SettingControl)> {
    let res = match id {
        SettingId::LowVoltageAllowed => (
            "Allow < 9V",
            SettingControl::Toggle {
                detail: "Enable 5V USB heat",
                on: settings.low_voltage_allowed,
            },
        ),
        SettingId::PowerLimit => numeric_item(
            "Power limit",
            u16::from(settings.power_limit_w),
            false,
            settings.power_limit_w == 0,
            "W",
            scale_bar(u32::from(settings.power_limit_w), 0, 100),
        ),
        SettingId::BoostTemp => {
            let (lo, hi) = if settings.temp_in_f {
                (u32::from(MIN_BOOST_TEMP_F), u32::from(MAX_TEMP_F))
            } else {
                (u32::from(MIN_BOOST_TEMP_C), u32::from(MAX_TEMP_C))
            };
            numeric_item(
                "Boost temp",
                settings.boost_temp,
                false,
                settings.boost_temp == 0,
                deg,
                scale_bar(u32::from(settings.boost_temp), lo, hi),
            )
        }
        SettingId::AutoStart => {
            let lbl = match settings.auto_start {
                AutoStartMode::Off => "Off",
                AutoStartMode::Heat => "Heat",
                AutoStartMode::Sleep => "Sleep",
                AutoStartMode::Zero => "Zero",
            };
            choice_item("Start-up mode", lbl, 4, settings.auto_start as u8)
        }
        SettingId::TempShortStep => numeric_item(
            "Short step",
            u16::from(settings.temp_short_step),
            false,
            false,
            deg,
            scale_bar(u32::from(settings.temp_short_step), 1, 50),
        ),
        SettingId::TempLongStep => numeric_item(
            "Long step",
            u16::from(settings.temp_long_step),
            false,
            false,
            deg,
            scale_bar(u32::from(settings.temp_long_step), 5, 90),
        ),
        SettingId::LockingMode => {
            let lbl = match settings.locking_mode {
                LockingMode::Disabled => "Off",
                LockingMode::BoostOnly => "Boost",
                LockingMode::Full => "Full",
            };
            choice_item("Button lock", lbl, 3, settings.locking_mode as u8)
        }
        _ => return None,
    };
    Some(res)
}

fn describe_sleep_and_ui(
    settings: &Settings,
    id: SettingId,
    deg: &'static str,
) -> Option<(&'static str, SettingControl)> {
    let res = match id {
        SettingId::MotionSensitivity => numeric_item(
            "Motion sense",
            u16::from(settings.motion_sensitivity),
            false,
            settings.motion_sensitivity == 0,
            "",
            scale_bar(u32::from(settings.motion_sensitivity), 0, 9),
        ),
        SettingId::SleepTemp => {
            let (lo, hi) = if settings.temp_in_f {
                (u32::from(MIN_TEMP_F), u32::from(MAX_SLEEP_TEMP_F))
            } else {
                (u32::from(MIN_TEMP_C), u32::from(MAX_SLEEP_TEMP_C))
            };
            numeric_item(
                "Sleep temp",
                settings.sleep_temp,
                false,
                false,
                deg,
                scale_bar(u32::from(settings.sleep_temp), lo, hi),
            )
        }
        SettingId::SleepTimeout => {
            let (val, unit) = if settings.sleep_time < 6 {
                (u16::from(settings.sleep_time) * 10, "s")
            } else {
                (u16::from(settings.sleep_time - 5), "m")
            };
            numeric_item(
                "Sleep timeout",
                val,
                false,
                settings.sleep_time == 0,
                unit,
                scale_bar(u32::from(settings.sleep_time), 0, 15),
            )
        }
        SettingId::ShutdownTimeout => numeric_item(
            "Shutdown time",
            u16::from(settings.shutdown_time_min),
            false,
            settings.shutdown_time_min == 0,
            "m",
            scale_bar(u32::from(settings.shutdown_time_min), 0, 60),
        ),
        SettingId::TempUnit => choice_item(
            "Temp unit",
            if settings.temp_in_f {
                "Fahrenheit"
            } else {
                "Celsius"
            },
            2,
            u8::from(settings.temp_in_f),
        ),
        SettingId::Orientation => {
            let lbl = match settings.orientation_mode {
                OrientationMode::Right => "Right",
                OrientationMode::Left => "Left",
                OrientationMode::Auto => "Auto",
            };
            choice_item("Orientation", lbl, 3, settings.orientation_mode as u8)
        }
        SettingId::SwapPlusMinus => (
            "Swap + / -",
            SettingControl::Toggle {
                detail: "Reverse temp keys",
                on: settings.swap_plus_minus,
            },
        ),
        SettingId::Brightness => {
            let lvl = settings.brightness_level();
            numeric_item("Brightness", u16::from(lvl), false, false, "/10", lvl)
        }
        SettingId::ButtonLight => numeric_item(
            "Button light",
            u16::from(settings.button_light),
            false,
            settings.button_light == 0,
            "/10",
            settings.button_light,
        ),
        SettingId::BuzzerEnabled => (
            "Buzzer",
            SettingControl::Toggle {
                detail: "Beep at target",
                on: settings.buzzer_enabled,
            },
        ),
        SettingId::ColorReady => describe_color("Ready color", settings.color_ready),
        SettingId::ColorHeating => describe_color("Heat color", settings.color_heating),
        SettingId::ColorBoost => describe_color("Boost color", settings.color_boost),
        SettingId::ColorSleep => describe_color("Sleep color", settings.color_sleep),
        SettingId::ColorMenu => describe_color("Menu color", settings.color_menu),
        _ => return None,
    };
    Some(res)
}

fn describe_advanced(settings: &Settings, id: SettingId) -> (&'static str, SettingControl) {
    match id {
        SettingId::KeepAwakePulse => numeric_item(
            "Power pulse",
            u16::from(settings.keep_awake_pulse_w10),
            true,
            settings.keep_awake_pulse_w10 == 0,
            "W",
            scale_bar(u32::from(settings.keep_awake_pulse_w10), 0, 100),
        ),
        SettingId::KeepAwakeWait => numeric_item(
            "Pulse delay",
            u16::from(settings.keep_awake_wait) * 25,
            true,
            false,
            "s",
            scale_bar(u32::from(settings.keep_awake_wait), 1, 9),
        ),
        SettingId::KeepAwakeDuration => numeric_item(
            "Pulse length",
            u16::from(settings.keep_awake_duration) * 250,
            false,
            false,
            "ms",
            scale_bar(u32::from(settings.keep_awake_duration), 1, 9),
        ),
        SettingId::CalibrateCjc => (
            "Calibrate CJC",
            SettingControl::Action {
                detail: if settings.calibrate_cjc_queued {
                    "Queued for next boot"
                } else {
                    "Zero cold iron"
                },
                alert: false,
            },
        ),
        SettingId::Calibrate100 => (
            "Calibrate 100C",
            SettingControl::Action {
                detail: "Tip in boiling water",
                alert: true,
            },
        ),
        SettingId::CalibrateVin => (
            "Calibrate Vin",
            SettingControl::Action {
                detail: "Adjust input voltage",
                alert: false,
            },
        ),
        SettingId::DebugPages => (
            "Debug pages",
            SettingControl::Action {
                detail: "Tip cal, I sense, raw",
                alert: false,
            },
        ),
        _ => (
            "Factory reset",
            SettingControl::Action {
                detail: "Restore all defaults",
                alert: true,
            },
        ),
    }
}

fn numeric_item(
    label: &'static str,
    value_x10: u16,
    is_tenths: bool,
    is_off: bool,
    unit: &'static str,
    bar_filled: u8,
) -> (&'static str, SettingControl) {
    (
        label,
        SettingControl::Numeric {
            value_x10,
            is_tenths,
            is_off,
            unit,
            bar_filled,
        },
    )
}

fn choice_item(
    label: &'static str,
    value_label: &'static str,
    count: u8,
    active: u8,
) -> (&'static str, SettingControl) {
    (
        label,
        SettingControl::Choice {
            value_label,
            count,
            active,
        },
    )
}

fn describe_color(label: &'static str, choice: AccentChoice) -> (&'static str, SettingControl) {
    choice_item(label, choice.name(), AccentChoice::COUNT, choice as u8)
}
