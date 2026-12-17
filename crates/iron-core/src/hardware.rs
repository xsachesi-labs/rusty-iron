//! Hardware abstraction traits and shared board/cartridge descriptors.
//!
//! All traits use static dispatch (generics) so firmware binaries incur zero dynamic
//! allocation or vtable overhead.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StatusLed {
    Off,
    Standby,
    Heating,
    Hot,
    CoolingStillHot,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orientation {
    RightHand,
    LeftHand,
    Flat,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AccelSample {
    pub x: i16,
    pub y: i16,
    pub z: i16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FactoryCalRaw {
    pub word0: u32,
    pub word_140: u32,
    pub word_240: u32,
    pub word_340: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResistanceProbeRaw {
    pub off_adc: u16,
    pub on_adc: u16,
    pub peak_adc: u16,
    pub loaded_vbus_adc: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CurrentSenseStats {
    pub off_mean: u16,
    pub on_mean: u16,
    pub peak: u16,
    pub on_pwm_percent: u8,
    pub on_volts_x10: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PidGains {
    pub kp_approach: i32,
    pub ki: i32,
    pub kd_approach: i32,
    pub kp_hold: i32,
    pub kd_hold: i32,
    pub hold_arrive_c: i32,
    pub hold_settle_ms: u32,
    pub hold_leave_c: i32,
    pub integral_zone_c: i32,
    pub integral_max_rate_c_per_s: i32,
    pub integral_limit_scale: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TipSpec {
    pub nominal_resistance_x10: u8,
    pub min_temp_c: u16,
    pub max_temp_c: u16,
    pub min_boost_c: u16,
    pub hardware_max_watts_x10: i32,
    pub op_amp_gain: u32,
    pub pid: PidGains,
}

pub const C245_SPEC: TipSpec = TipSpec {
    nominal_resistance_x10: 25,
    min_temp_c: 10,
    max_temp_c: 450,
    min_boost_c: 250,
    hardware_max_watts_x10: 1000,
    op_amp_gain: 57,
    pid: PidGains {
        kp_approach: 20,
        ki: 700,
        kd_approach: 12_000,
        kp_hold: 40,
        kd_hold: 8_000,
        hold_arrive_c: 3,
        hold_settle_ms: 1_000,
        hold_leave_c: 40,
        integral_zone_c: 30,
        integral_max_rate_c_per_s: 8,
        integral_limit_scale: 60,
    },
};

pub trait Accelerometer {
    fn detect_and_init(&mut self) -> bool;
    fn read_sample(&mut self) -> Option<AccelSample>;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StorageError {
    HeaterActive,
    EraseFailed,
    ProgramFailed,
    VerifyFailed,
    OutOfBounds,
}

pub trait SettingsStorage {
    fn page_count(&self) -> usize;
    fn page_size(&self) -> usize;
    /// Reads one full settings page into `out`.
    ///
    /// # Errors
    /// Returns [`StorageError::OutOfBounds`] when `page` or `out` is invalid.
    fn read_page(&self, page: usize, out: &mut [u8]) -> Result<(), StorageError>;
    /// Reads a slice at `offset` within `page` into `out`.
    ///
    /// Implementations backed by memory-mapped flash override this to avoid a full-page buffer.
    ///
    /// # Errors
    /// Returns [`StorageError::OutOfBounds`] when `page`, `offset`, or `out` is invalid.
    fn read_slice(&self, page: usize, offset: usize, out: &mut [u8]) -> Result<(), StorageError> {
        let size = self.page_size();
        if offset.saturating_add(out.len()) > size || size > crate::settings::PAGE_SIZE {
            return Err(StorageError::OutOfBounds);
        }
        let mut page_buf = [0xFFu8; crate::settings::PAGE_SIZE];
        self.read_page(page, &mut page_buf[..size])?;
        out.copy_from_slice(&page_buf[offset..offset + out.len()]);
        Ok(())
    }
    /// Erases one settings page.
    ///
    /// # Errors
    /// Returns [`StorageError`] if the heater is active, `page` is out of range, or flash erase fails.
    fn erase_page(&mut self, page: usize) -> Result<(), StorageError>;
    /// Programs `data` at `offset` within `page`.
    ///
    /// # Errors
    /// Returns [`StorageError`] if the heater is active, the range is out of bounds, or flash programming fails.
    fn write_slice(&mut self, page: usize, offset: usize, data: &[u8]) -> Result<(), StorageError>;
    fn read_factory_cal(&self) -> Option<FactoryCalRaw>;
}

pub trait BoardFeedback {
    fn set_status_led(&mut self, state: StatusLed, now_ms: u32);
    fn set_button_backlight(&mut self, level: u8);
    fn set_display_brightness(&mut self, brightness: u8);
    fn set_buzzer(&mut self, on: bool);
}

pub trait DisplaySink {
    fn set_rotation(&mut self, left_handed: bool);
    fn set_window(&mut self, x: u8, y: u8, w: u8, h: u8);
    fn begin_pixels(&mut self) {}
    fn write_rgb565_bytes(&mut self, bytes: &[u8]);
    fn end_pixels(&mut self) {}
}
