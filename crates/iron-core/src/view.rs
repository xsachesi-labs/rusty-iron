//! Display-agnostic semantic view-models emitted by `IronController`.

use crate::hardware::{AccelSample, CurrentSenseStats, Orientation};
use crate::safety::RunawayFault;
use crate::settings::AccentChoice;
use crate::thermo::FactoryCal;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomeTipStatus {
    Ready {
        temp_display: u16,
        set_temp: u16,
        resistance_x10: u8,
        needs_cal: bool,
    },
    NoTip {
        anim_ms: u32,
    },
    Shorted,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HomeView {
    pub status: HomeTipStatus,
    pub vbus_x10: u16,
    pub accent: AccentChoice,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LockBanner {
    None,
    Locked,
    Locking,
    Unlocking,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SolderingView {
    pub temp_display: u16,
    pub target_temp: u16,
    pub base_temp: u16,
    pub boost_active: bool,
    pub holding: bool,
    pub shorted: bool,
    pub vbus_x10: u16,
    pub resistance_x10: u8,
    pub watts_x10: u16,
    pub power_limit_w: u8,
    pub lock_banner: LockBanner,
    pub accent: AccentChoice,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SleepView {
    pub temp_display: u16,
    pub sleep_target: u16,
    pub hibernating: bool,
    pub shorted: bool,
    pub vbus_x10: u16,
    pub resistance_x10: u8,
    pub watts_x10: u16,
    pub power_limit_w: u8,
    pub accent: AccentChoice,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingCategory {
    Power = 0,
    Soldering = 1,
    Sleep = 2,
    Interface = 3,
    Advanced = 4,
}

impl SettingCategory {
    pub const ALL: [Self; 5] = [
        Self::Power,
        Self::Soldering,
        Self::Sleep,
        Self::Interface,
        Self::Advanced,
    ];

    pub const fn title(self) -> &'static str {
        match self {
            Self::Power => "Power",
            Self::Soldering => "Soldering",
            Self::Sleep => "Sleep",
            Self::Interface => "Interface",
            Self::Advanced => "Advanced",
        }
    }

    pub const fn subtitle(self) -> &'static str {
        match self {
            Self::Power => "9V floor, power cap",
            Self::Soldering => "Boost, steps, lock",
            Self::Sleep => "Motion, sleep, off",
            Self::Interface => "Unit, light, colors",
            Self::Advanced => "Pulse, cal, debug",
        }
    }

    pub const fn pill(self) -> &'static str {
        match self {
            Self::Power => "POWER",
            Self::Soldering => "SOLDER",
            Self::Sleep => "SLEEP",
            Self::Interface => "UI",
            Self::Advanced => "ADVANCED",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingId {
    // Power
    LowVoltageAllowed,
    PowerLimit,
    // Soldering
    BoostTemp,
    AutoStart,
    TempShortStep,
    TempLongStep,
    LockingMode,
    // Sleep
    MotionSensitivity,
    SleepTemp,
    SleepTimeout,
    ShutdownTimeout,
    // Interface
    TempUnit,
    Orientation,
    SwapPlusMinus,
    Brightness,
    ButtonLight,
    BuzzerEnabled,
    ColorReady,
    ColorHeating,
    ColorBoost,
    ColorSleep,
    ColorMenu,
    // Advanced
    KeepAwakePulse,
    KeepAwakeWait,
    KeepAwakeDuration,
    CalibrateCjc,
    Calibrate100,
    CalibrateVin,
    DebugPages,
    FactoryReset,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingControl {
    Numeric {
        value_x10: u16,
        is_tenths: bool,
        is_off: bool,
        unit: &'static str,
        bar_filled: u8,
    },
    Choice {
        value_label: &'static str,
        count: u8,
        active: u8,
    },
    Toggle {
        detail: &'static str,
        on: bool,
    },
    Action {
        detail: &'static str,
        alert: bool,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsView {
    Category {
        category: SettingCategory,
        pos: u8,
        total: u8,
        accent: AccentChoice,
    },
    Item {
        category: SettingCategory,
        id: SettingId,
        label: &'static str,
        control: SettingControl,
        pos: u8,
        total: u8,
        editing: bool,
        accent: AccentChoice,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationView {
    CjcConfirmQueue,
    CjcWarmPrompt { handle_temp_cx10: i32 },
    CjcSampling { samples_done: u8, total: u8 },
    CjcDone { offset_uv: u16 },
    Cal100Ask,
    Cal100Sampling { samples_done: u8, total: u8 },
    Cal100Result { reading_uv: u32, saved: bool },
    CalVin { vbus_x10: u16, voltage_div: u16 },
    ResetConfirm,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DebugPage {
    FactoryCal = 0,
    CurrentSense = 1,
    LiveSensors = 2,
    SystemAndImu = 3,
}

impl DebugPage {
    pub const COUNT: u8 = 4;

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::FactoryCal => Self::CurrentSense,
            Self::CurrentSense => Self::LiveSensors,
            Self::LiveSensors => Self::SystemAndImu,
            Self::SystemAndImu => Self::FactoryCal,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::FactoryCal => Self::SystemAndImu,
            Self::CurrentSense => Self::FactoryCal,
            Self::LiveSensors => Self::CurrentSense,
            Self::SystemAndImu => Self::LiveSensors,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DebugView {
    pub page: DebugPage,
    pub factory_cal: FactoryCal,
    pub current: CurrentSenseStats,
    pub raw_tip_12: u16,
    pub raw_tip_uv: u32,
    pub cjc_offset_uv: u16,
    pub cal100_uv: u16,
    pub handle_temp_cx10: i32,
    pub tip_temp_cx10: i32,
    pub watts_x10: u16,
    pub vbus_x10: u16,
    pub resistance_x10: u8,
    pub accel_present: bool,
    pub accel: AccelSample,
    pub orientation: Orientation,
    pub uptime_sec: u32,
    pub settings_gen: u32,
    pub tip_shorted: bool,
    pub tip_open: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WarningKind {
    Undervoltage { vbus_x10: u16, min_vbus_x10: u16 },
    ThermalRunaway(RunawayFault),
    SettingsReset,
    AccelMissing,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BringUpView {
    pub title: &'static str,
    pub uptime_sec: u32,
    pub buttons_mask: u8,
    pub brightness_level: u8,
    pub button_light: u8,
    pub vbus_x10: u16,
    pub tip_raw_12: u16,
    pub handle_cx10: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScreenView {
    Home(HomeView),
    Soldering(SolderingView),
    Sleep(SleepView),
    Settings(SettingsView),
    Calibration(CalibrationView),
    Debug(DebugView),
    Warning(WarningKind),
    BringUp(BringUpView),
}
