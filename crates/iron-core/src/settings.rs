//! Versioned HS-02A user settings, IEEE CRC32 framing, and 2-page ping-pong journal.

use crate::hardware::{SettingsStorage, StorageError};
use crate::motion::OrientationMode;

pub const SETTINGS_MAGIC: u32 = 0x4853_3032; // "HS02"
pub const SETTINGS_SCHEMA_VERSION: u16 = 1;
pub const RECORD_HEADER_LEN: usize = 16;
pub const SLOT_SIZE: usize = 128;
pub const PAGE_SIZE: usize = 2048;
pub const SLOTS_PER_PAGE: usize = PAGE_SIZE / SLOT_SIZE;
pub const PAYLOAD_LEN: usize = 40;

pub const MIN_TEMP_C: u16 = 10;
pub const MAX_TEMP_C: u16 = 450;
pub const MIN_TEMP_F: u16 = 50;
pub const MAX_TEMP_F: u16 = 850;
pub const MIN_BOOST_TEMP_C: u16 = 250;
pub const MIN_BOOST_TEMP_F: u16 = 480;
pub const MAX_SLEEP_TEMP_C: u16 = 300;
pub const MAX_SLEEP_TEMP_F: u16 = 580;

pub const MIN_BRIGHTNESS: u8 = 6;
pub const MAX_BRIGHTNESS: u8 = 105;
pub const BRIGHTNESS_STEP: u8 = 11;

pub const DEFAULT_MIN_VOLTAGE_X10: u16 = 90;
pub const LOW_VOLTAGE_FLOOR_X10: u16 = 40;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LockingMode {
    Disabled = 0,
    BoostOnly = 1,
    Full = 2,
}

impl LockingMode {
    pub const fn from_u8(val: u8) -> Self {
        match val {
            1 => Self::BoostOnly,
            2 => Self::Full,
            _ => Self::Disabled,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutoStartMode {
    Off = 0,
    Heat = 1,
    Sleep = 2,
    Zero = 3,
}

impl AutoStartMode {
    pub const fn from_u8(val: u8) -> Self {
        match val {
            1 => Self::Heat,
            2 => Self::Sleep,
            3 => Self::Zero,
            _ => Self::Off,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccentChoice {
    Auto = 0,
    Blue = 1,
    Green = 2,
    Red = 3,
    Orange = 4,
    Yellow = 5,
    Purple = 6,
    Pink = 7,
    White = 8,
}

impl AccentChoice {
    pub const COUNT: u8 = 9;

    pub const fn from_u8(val: u8) -> Self {
        match val {
            1 => Self::Blue,
            2 => Self::Green,
            3 => Self::Red,
            4 => Self::Orange,
            5 => Self::Yellow,
            6 => Self::Purple,
            7 => Self::Pink,
            8 => Self::White,
            _ => Self::Auto,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Auto => "Auto",
            Self::Blue => "Blue",
            Self::Green => "Green",
            Self::Red => "Red",
            Self::Orange => "Orange",
            Self::Yellow => "Yellow",
            Self::Purple => "Purple",
            Self::Pink => "Pink",
            Self::White => "White",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Settings {
    pub soldering_temp: u16,
    pub boost_temp: u16,
    pub sleep_temp: u16,
    pub sleep_time: u8,
    pub shutdown_time_min: u8,
    pub power_limit_w: u8,
    pub temp_in_f: bool,
    pub temp_short_step: u8,
    pub temp_long_step: u8,
    pub locking_mode: LockingMode,
    pub auto_start: AutoStartMode,
    pub voltage_div: u16,
    pub calibration_offset_uv: u16,
    pub cal100_uv: u16,
    pub low_voltage_allowed: bool,
    pub keep_awake_pulse_w10: u8,
    pub keep_awake_wait: u8,
    pub keep_awake_duration: u8,
    pub motion_sensitivity: u8,
    pub orientation_mode: OrientationMode,
    pub swap_plus_minus: bool,
    pub display_brightness: u8,
    pub button_light: u8,
    pub buzzer_enabled: bool,
    pub color_ready: AccentChoice,
    pub color_heating: AccentChoice,
    pub color_boost: AccentChoice,
    pub color_sleep: AccentChoice,
    pub color_menu: AccentChoice,
    pub calibrate_cjc_queued: bool,
    pub accel_missing_warnings: u8,
}

impl Default for Settings {
    fn default() -> Self {
        Self::defaults()
    }
}

impl Settings {
    pub const fn defaults() -> Self {
        Self {
            soldering_temp: 320,
            boost_temp: 420,
            sleep_temp: 150,
            sleep_time: 5,
            shutdown_time_min: 10,
            power_limit_w: 100,
            temp_in_f: false,
            temp_short_step: 5,
            temp_long_step: 10,
            locking_mode: LockingMode::Disabled,
            auto_start: AutoStartMode::Off,
            voltage_div: 540,
            calibration_offset_uv: 0,
            cal100_uv: 0,
            low_voltage_allowed: false,
            keep_awake_pulse_w10: 5,
            keep_awake_wait: 4,
            keep_awake_duration: 1,
            motion_sensitivity: 7,
            orientation_mode: OrientationMode::Auto,
            swap_plus_minus: false,
            display_brightness: MAX_BRIGHTNESS,
            button_light: 10,
            buzzer_enabled: true,
            color_ready: AccentChoice::Auto,
            color_heating: AccentChoice::Auto,
            color_boost: AccentChoice::Auto,
            color_sleep: AccentChoice::Auto,
            color_menu: AccentChoice::Auto,
            calibrate_cjc_queued: false,
            accel_missing_warnings: 0,
        }
    }

    pub fn sanitize(&mut self) {
        let (min_t, max_t) = if self.temp_in_f {
            (MIN_TEMP_F, MAX_TEMP_F)
        } else {
            (MIN_TEMP_C, MAX_TEMP_C)
        };
        let max_sleep = if self.temp_in_f {
            MAX_SLEEP_TEMP_F
        } else {
            MAX_SLEEP_TEMP_C
        };
        let min_boost = if self.temp_in_f {
            MIN_BOOST_TEMP_F
        } else {
            MIN_BOOST_TEMP_C
        };

        self.soldering_temp = self.soldering_temp.clamp(min_t, max_t);
        if self.boost_temp != 0 {
            self.boost_temp = self.boost_temp.clamp(min_boost, max_t);
        }
        self.sleep_temp = self.sleep_temp.clamp(min_t, max_sleep);
        self.sleep_time = self.sleep_time.min(15);
        self.shutdown_time_min = self.shutdown_time_min.min(60);
        self.power_limit_w = self.power_limit_w.min(100);
        self.temp_short_step = self.temp_short_step.clamp(1, 50);
        self.temp_long_step = self.temp_long_step.clamp(5, 90);
        self.voltage_div = self.voltage_div.clamp(360, 900);
        self.calibration_offset_uv = self.calibration_offset_uv.min(2500);
        self.cal100_uv = self.cal100_uv.min(6000);
        self.keep_awake_pulse_w10 = self.keep_awake_pulse_w10.min(100);
        self.keep_awake_wait = self.keep_awake_wait.clamp(1, 9);
        self.keep_awake_duration = self.keep_awake_duration.clamp(1, 9);
        self.motion_sensitivity = self.motion_sensitivity.min(9);
        self.display_brightness = self
            .display_brightness
            .clamp(MIN_BRIGHTNESS, MAX_BRIGHTNESS);
        self.button_light = self.button_light.min(10);
        self.accel_missing_warnings = self.accel_missing_warnings.min(9);
    }

    pub const fn min_voltage_x10(&self) -> u16 {
        if self.low_voltage_allowed {
            LOW_VOLTAGE_FLOOR_X10
        } else {
            DEFAULT_MIN_VOLTAGE_X10
        }
    }

    /// Sleep timeout in milliseconds (0 = disabled).
    pub const fn sleep_timeout_ms(&self) -> u32 {
        if self.motion_sensitivity == 0 || self.sleep_time == 0 {
            return 0;
        }
        if self.sleep_time < 6 {
            (self.sleep_time as u32) * 10_000
        } else {
            ((self.sleep_time - 5) as u32) * 60_000
        }
    }

    /// Shutdown timeout in milliseconds (0 = disabled).
    pub const fn shutdown_timeout_ms(&self) -> u32 {
        (self.shutdown_time_min as u32) * 60_000
    }

    pub const fn brightness_level(&self) -> u8 {
        let lvl = if self.display_brightness > MIN_BRIGHTNESS {
            (self.display_brightness - MIN_BRIGHTNESS) / BRIGHTNESS_STEP + 1
        } else {
            1
        };
        if lvl > 10 { 10 } else { lvl }
    }

    pub fn encode_payload(&self, out: &mut [u8; PAYLOAD_LEN]) {
        out.fill(0);
        out[0..2].copy_from_slice(&self.soldering_temp.to_le_bytes());
        out[2..4].copy_from_slice(&self.boost_temp.to_le_bytes());
        out[4..6].copy_from_slice(&self.sleep_temp.to_le_bytes());
        out[6] = self.sleep_time;
        out[7] = self.shutdown_time_min;
        out[8] = self.power_limit_w;
        out[9] = u8::from(self.temp_in_f);
        out[10] = self.temp_short_step;
        out[11] = self.temp_long_step;
        out[12] = self.locking_mode as u8;
        out[13] = self.auto_start as u8;
        out[14..16].copy_from_slice(&self.voltage_div.to_le_bytes());
        out[16..18].copy_from_slice(&self.calibration_offset_uv.to_le_bytes());
        out[18..20].copy_from_slice(&self.cal100_uv.to_le_bytes());
        out[20] = u8::from(self.low_voltage_allowed);
        out[21] = self.keep_awake_pulse_w10;
        out[22] = self.keep_awake_wait;
        out[23] = self.keep_awake_duration;
        out[24] = self.motion_sensitivity;
        out[25] = self.orientation_mode as u8;
        out[26] = u8::from(self.swap_plus_minus);
        out[27] = self.display_brightness;
        out[28] = self.button_light;
        out[29] = u8::from(self.buzzer_enabled);
        out[30] = self.color_ready as u8;
        out[31] = self.color_heating as u8;
        out[32] = self.color_boost as u8;
        out[33] = self.color_sleep as u8;
        out[34] = self.color_menu as u8;
        out[35] = u8::from(self.calibrate_cjc_queued);
        out[36] = self.accel_missing_warnings;
    }

    pub fn decode_payload(buf: &[u8]) -> Option<Self> {
        if buf.len() < PAYLOAD_LEN {
            return None;
        }
        let mut s = Self {
            soldering_temp: u16::from_le_bytes([buf[0], buf[1]]),
            boost_temp: u16::from_le_bytes([buf[2], buf[3]]),
            sleep_temp: u16::from_le_bytes([buf[4], buf[5]]),
            sleep_time: buf[6],
            shutdown_time_min: buf[7],
            power_limit_w: buf[8],
            temp_in_f: buf[9] != 0,
            temp_short_step: buf[10],
            temp_long_step: buf[11],
            locking_mode: LockingMode::from_u8(buf[12]),
            auto_start: AutoStartMode::from_u8(buf[13]),
            voltage_div: u16::from_le_bytes([buf[14], buf[15]]),
            calibration_offset_uv: u16::from_le_bytes([buf[16], buf[17]]),
            cal100_uv: u16::from_le_bytes([buf[18], buf[19]]),
            low_voltage_allowed: buf[20] != 0,
            keep_awake_pulse_w10: buf[21],
            keep_awake_wait: buf[22],
            keep_awake_duration: buf[23],
            motion_sensitivity: buf[24],
            orientation_mode: OrientationMode::from_u8(buf[25]),
            swap_plus_minus: buf[26] != 0,
            display_brightness: buf[27],
            button_light: buf[28],
            buzzer_enabled: buf[29] != 0,
            color_ready: AccentChoice::from_u8(buf[30]),
            color_heating: AccentChoice::from_u8(buf[31]),
            color_boost: AccentChoice::from_u8(buf[32]),
            color_sleep: AccentChoice::from_u8(buf[33]),
            color_menu: AccentChoice::from_u8(buf[34]),
            calibrate_cjc_queued: buf[35] != 0,
            accel_missing_warnings: buf[36],
        };
        s.sanitize();
        Some(s)
    }
}

/// IEEE 802.3 CRC-32 (polynomial `0xEDB88320`, bitwise to avoid a 1 KB lookup table).
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

pub fn encode_slot(settings: &Settings, generation: u32) -> [u8; SLOT_SIZE] {
    let mut slot = [0xFFu8; SLOT_SIZE];
    let mut payload = [0u8; PAYLOAD_LEN];
    settings.encode_payload(&mut payload);

    slot[0..4].copy_from_slice(&SETTINGS_MAGIC.to_le_bytes());
    slot[4..6].copy_from_slice(&SETTINGS_SCHEMA_VERSION.to_le_bytes());
    slot[6..8].copy_from_slice(&(PAYLOAD_LEN as u16).to_le_bytes());
    slot[8..12].copy_from_slice(&generation.to_le_bytes());
    slot[RECORD_HEADER_LEN..RECORD_HEADER_LEN + PAYLOAD_LEN].copy_from_slice(&payload);

    let mut crc_input = [0u8; 12 + PAYLOAD_LEN];
    crc_input[0..12].copy_from_slice(&slot[0..12]);
    crc_input[12..].copy_from_slice(&payload);
    let checksum = crc32(&crc_input);
    slot[12..16].copy_from_slice(&checksum.to_le_bytes());
    slot
}

pub fn decode_slot(slot: &[u8]) -> Option<(Settings, u32)> {
    if slot.len() < RECORD_HEADER_LEN + PAYLOAD_LEN {
        return None;
    }
    let magic = u32::from_le_bytes([slot[0], slot[1], slot[2], slot[3]]);
    let version = u16::from_le_bytes([slot[4], slot[5]]);
    let payload_len = u16::from_le_bytes([slot[6], slot[7]]) as usize;
    if magic != SETTINGS_MAGIC || version != SETTINGS_SCHEMA_VERSION || payload_len != PAYLOAD_LEN {
        return None;
    }
    let generation = u32::from_le_bytes([slot[8], slot[9], slot[10], slot[11]]);
    let expected_crc = u32::from_le_bytes([slot[12], slot[13], slot[14], slot[15]]);
    let payload = &slot[RECORD_HEADER_LEN..RECORD_HEADER_LEN + PAYLOAD_LEN];

    let mut crc_input = [0u8; 12 + PAYLOAD_LEN];
    crc_input[0..12].copy_from_slice(&slot[0..12]);
    crc_input[12..].copy_from_slice(payload);
    if crc32(&crc_input) != expected_crc {
        return None;
    }
    Settings::decode_payload(payload).map(|s| (s, generation))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoadedSettings {
    pub settings: Settings,
    pub was_reset: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct PingPongJournal {
    active_page: usize,
    next_slot: usize,
    generation: u32,
    last_saved: Settings,
    has_saved: bool,
}

impl Default for PingPongJournal {
    fn default() -> Self {
        Self::new()
    }
}

impl PingPongJournal {
    pub const fn new() -> Self {
        Self {
            active_page: 0,
            next_slot: 0,
            generation: 0,
            last_saved: Settings::defaults(),
            has_saved: false,
        }
    }

    pub const fn generation(&self) -> u32 {
        self.generation
    }

    pub const fn active_page(&self) -> usize {
        self.active_page
    }

    /// Scans all ping-pong pages and returns the valid record with the highest `generation`.
    pub fn load<S: SettingsStorage>(&mut self, storage: &S) -> LoadedSettings {
        let mut best: Option<(Settings, u32, usize, usize)> = None;
        let mut slot_buf = [0xFFu8; SLOT_SIZE];
        let pages = storage.page_count().min(2);

        for page in 0..pages {
            let mut page_best: Option<(Settings, u32, usize)> = None;
            for slot_idx in 0..SLOTS_PER_PAGE {
                if storage
                    .read_slice(page, slot_idx * SLOT_SIZE, &mut slot_buf)
                    .is_err()
                {
                    break;
                }
                if let Some((settings, gen_num)) = decode_slot(&slot_buf) {
                    let is_newer =
                        page_best.is_none_or(|(_, g, _)| is_generation_newer(gen_num, g));
                    if is_newer {
                        page_best = Some((settings, gen_num, slot_idx));
                    }
                }
            }
            if let Some((settings, gen_num, slot_idx)) = page_best
                && best.is_none_or(|(_, best_gen, _, _)| is_generation_newer(gen_num, best_gen))
            {
                let next_slot = find_next_erased_slot(storage, page, slot_idx + 1, &mut slot_buf);
                best = Some((settings, gen_num, page, next_slot));
            }
        }

        if let Some((settings, gen_num, page, next_slot)) = best {
            self.active_page = page;
            self.generation = gen_num;
            self.next_slot = next_slot;
            self.last_saved = settings;
            self.has_saved = true;
            LoadedSettings {
                settings,
                was_reset: false,
            }
        } else {
            let defaults = Settings::default();
            self.active_page = 0;
            self.generation = 0;
            self.next_slot = SLOTS_PER_PAGE; // Force clean erase on first save.
            self.last_saved = defaults;
            self.has_saved = false;
            LoadedSettings {
                settings: defaults,
                was_reset: true,
            }
        }
    }

    /// Persists `settings` if changed, appending sequentially or rolling to the inactive page.
    ///
    /// # Errors
    /// Returns [`StorageError`] if erasing or programming flash fails or the heater is active.
    pub fn save<S: SettingsStorage>(
        &mut self,
        storage: &mut S,
        settings: &Settings,
    ) -> Result<bool, StorageError> {
        if self.has_saved && *settings == self.last_saved {
            return Ok(false);
        }
        let next_gen = self.generation.wrapping_add(1).max(1);
        let record = encode_slot(settings, next_gen);
        let page_count = storage.page_count().max(1);

        let appending = self.next_slot < SLOTS_PER_PAGE;
        let (target_page, target_slot) = if appending {
            (self.active_page, self.next_slot)
        } else {
            let other_page = if page_count >= 2 {
                1 - self.active_page
            } else {
                0
            };
            storage.erase_page(other_page)?;
            (other_page, 0)
        };

        let write_len = RECORD_HEADER_LEN + PAYLOAD_LEN;
        if let Err(err) =
            storage.write_slice(target_page, target_slot * SLOT_SIZE, &record[..write_len])
        {
            if appending
                && matches!(
                    err,
                    StorageError::ProgramFailed | StorageError::VerifyFailed
                )
            {
                // Skip a partially programmed NOR slot so subsequent saves do not retry over dirty bits.
                self.next_slot = target_slot + 1;
            }
            return Err(err);
        }

        self.active_page = target_page;
        self.next_slot = target_slot + 1;
        self.generation = next_gen;
        self.last_saved = *settings;
        self.has_saved = true;
        Ok(true)
    }
}

const fn is_generation_newer(candidate: u32, current: u32) -> bool {
    (candidate.wrapping_sub(current) as i32) >= 0
}

fn find_next_erased_slot<S: SettingsStorage>(
    storage: &S,
    page: usize,
    start_slot: usize,
    slot_buf: &mut [u8; SLOT_SIZE],
) -> usize {
    for slot_idx in start_slot..SLOTS_PER_PAGE {
        if storage
            .read_slice(page, slot_idx * SLOT_SIZE, slot_buf)
            .is_ok()
            && slot_buf.iter().all(|&b| b == 0xFF)
        {
            return slot_idx;
        }
    }
    SLOTS_PER_PAGE
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hardware::FactoryCalRaw;

    struct FakeFlash {
        pages: [[u8; PAGE_SIZE]; 2],
        erase_counts: [u32; 2],
        fail_next_write: bool,
    }

    impl FakeFlash {
        fn new() -> Self {
            Self {
                pages: [[0xFF; PAGE_SIZE]; 2],
                erase_counts: [0; 2],
                fail_next_write: false,
            }
        }
    }

    impl SettingsStorage for FakeFlash {
        fn page_count(&self) -> usize {
            2
        }

        fn page_size(&self) -> usize {
            PAGE_SIZE
        }

        fn read_page(&self, page: usize, out: &mut [u8]) -> Result<(), StorageError> {
            out[..PAGE_SIZE].copy_from_slice(&self.pages[page]);
            Ok(())
        }

        fn erase_page(&mut self, page: usize) -> Result<(), StorageError> {
            self.pages[page].fill(0xFF);
            self.erase_counts[page] += 1;
            Ok(())
        }

        fn write_slice(
            &mut self,
            page: usize,
            offset: usize,
            data: &[u8],
        ) -> Result<(), StorageError> {
            if self.fail_next_write {
                self.fail_next_write = false;
                return Err(StorageError::ProgramFailed);
            }
            for (dst, &src) in self.pages[page][offset..offset + data.len()]
                .iter_mut()
                .zip(data.iter())
            {
                // NOR flash can only clear 1-bits to 0-bits.
                *dst &= src;
            }
            Ok(())
        }

        fn read_factory_cal(&self) -> Option<FactoryCalRaw> {
            None
        }
    }

    #[test]
    fn crc32_matches_ieee_test_vector() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn ping_pong_appends_16_slots_then_rolls_to_other_page() {
        let mut flash = FakeFlash::new();
        let mut journal = PingPongJournal::new();
        let loaded = journal.load(&flash);
        assert!(loaded.was_reset);

        let mut cfg = loaded.settings;
        for step in 0..20u16 {
            cfg.soldering_temp = 300 + step;
            assert!(journal.save(&mut flash, &cfg).unwrap());
        }
        assert_eq!(journal.generation(), 20);
        // 1st write erased page 1 (since initial active=0 rolled over), 17th write rolled to page 0.
        assert_eq!(flash.erase_counts[0] + flash.erase_counts[1], 2);

        let mut reboot = PingPongJournal::new();
        let after = reboot.load(&flash);
        assert!(!after.was_reset);
        assert_eq!(after.settings.soldering_temp, 319);
        assert_eq!(reboot.generation(), 20);
    }

    #[test]
    fn power_loss_during_rollover_preserves_prior_page() {
        let mut flash = FakeFlash::new();
        let mut journal = PingPongJournal::new();
        let mut cfg = journal.load(&flash).settings;

        // Fill active page completely (16 writes).
        for step in 0..16u16 {
            cfg.soldering_temp = 250 + step;
            journal.save(&mut flash, &cfg).unwrap();
        }
        // 17th write erases the other page, then simulate power cut before program completes.
        cfg.soldering_temp = 400;
        flash.fail_next_write = true;
        assert_eq!(
            journal.save(&mut flash, &cfg),
            Err(StorageError::ProgramFailed)
        );

        let mut reboot = PingPongJournal::new();
        let recovered = reboot.load(&flash);
        assert!(!recovered.was_reset);
        assert_eq!(recovered.settings.soldering_temp, 265);
    }

    #[test]
    fn corrupted_latest_slot_falls_back_to_previous_valid_slot() {
        let mut flash = FakeFlash::new();
        let mut journal = PingPongJournal::new();
        let mut cfg = journal.load(&flash).settings;
        cfg.soldering_temp = 330;
        journal.save(&mut flash, &cfg).unwrap();
        cfg.soldering_temp = 360;
        journal.save(&mut flash, &cfg).unwrap();

        // Corrupt a byte in slot 1 of active page.
        let page = journal.active_page();
        flash.pages[page][SLOT_SIZE + 20] ^= 0x55;

        let mut reboot = PingPongJournal::new();
        let recovered = reboot.load(&flash);
        assert!(!recovered.was_reset);
        assert_eq!(recovered.settings.soldering_temp, 330);
    }

    #[test]
    fn generation_wraparound_selects_newer_record() {
        let mut flash = FakeFlash::new();
        let old_cfg = Settings {
            soldering_temp: 310,
            ..Settings::defaults()
        };
        let new_cfg = Settings {
            soldering_temp: 375,
            ..Settings::defaults()
        };
        let old_slot = encode_slot(&old_cfg, u32::MAX);
        let new_slot = encode_slot(&new_cfg, 1);
        let write_len = RECORD_HEADER_LEN + PAYLOAD_LEN;
        flash.write_slice(0, 0, &old_slot[..write_len]).unwrap();
        flash.write_slice(1, 0, &new_slot[..write_len]).unwrap();

        let mut journal = PingPongJournal::new();
        let loaded = journal.load(&flash);
        assert!(!loaded.was_reset);
        assert_eq!(loaded.settings.soldering_temp, 375);
        assert_eq!(journal.generation(), 1);
    }

    #[test]
    fn partial_write_failure_skips_dirty_slot_on_next_save() {
        struct PartialNorFlash {
            pages: [[u8; PAGE_SIZE]; 2],
            corrupt_next_write: bool,
        }
        impl SettingsStorage for PartialNorFlash {
            fn page_count(&self) -> usize {
                2
            }
            fn page_size(&self) -> usize {
                PAGE_SIZE
            }
            fn read_page(&self, page: usize, out: &mut [u8]) -> Result<(), StorageError> {
                out[..PAGE_SIZE].copy_from_slice(&self.pages[page]);
                Ok(())
            }
            fn erase_page(&mut self, page: usize) -> Result<(), StorageError> {
                self.pages[page].fill(0xFF);
                Ok(())
            }
            fn write_slice(
                &mut self,
                page: usize,
                offset: usize,
                data: &[u8],
            ) -> Result<(), StorageError> {
                if self.corrupt_next_write {
                    self.corrupt_next_write = false;
                    for (dst, &src) in self.pages[page][offset..offset + 16]
                        .iter_mut()
                        .zip(data.iter())
                    {
                        *dst &= src;
                    }
                    return Err(StorageError::VerifyFailed);
                }
                for (dst, &src) in self.pages[page][offset..offset + data.len()]
                    .iter_mut()
                    .zip(data.iter())
                {
                    *dst &= src;
                }
                if &self.pages[page][offset..offset + data.len()] != data {
                    return Err(StorageError::VerifyFailed);
                }
                Ok(())
            }
            fn read_factory_cal(&self) -> Option<FactoryCalRaw> {
                None
            }
        }

        let mut flash = PartialNorFlash {
            pages: [[0xFF; PAGE_SIZE]; 2],
            corrupt_next_write: false,
        };
        let mut journal = PingPongJournal::new();
        let mut cfg = journal.load(&flash).settings;
        cfg.soldering_temp = 330;
        assert!(journal.save(&mut flash, &cfg).unwrap());

        cfg.soldering_temp = 340;
        flash.corrupt_next_write = true;
        assert_eq!(
            journal.save(&mut flash, &cfg),
            Err(StorageError::VerifyFailed)
        );

        // Next save must skip the dirty slot and commit cleanly.
        cfg.soldering_temp = 355;
        assert!(journal.save(&mut flash, &cfg).unwrap());

        let mut reboot = PingPongJournal::new();
        let recovered = reboot.load(&flash);
        assert_eq!(recovered.settings.soldering_temp, 355);
    }
}
