//! Debounced physical button state machine, repeat acceleration, and HS-02A `InputMapper`.

pub const LONG_PRESS_MS: u32 = 400;
pub const MIN_SHORT_PRESS_MS: u32 = 25;
pub const RELEASE_DEBOUNCE_MS: u32 = 50;
pub const REPEAT_INTERVAL_MAX_MS: u32 = 300;
pub const REPEAT_INTERVAL_MIN_MS: u32 = 100;
pub const REPEAT_ACCEL_STEP_MS: u32 = 33;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhysicalButtons {
    pub down: bool,
    pub up: bool,
    pub ok: bool,
}

impl PhysicalButtons {
    pub const fn mask(self) -> u8 {
        (self.down as u8) | ((self.up as u8) << 1) | ((self.ok as u8) << 2)
    }

    pub const fn any(self) -> bool {
        self.down || self.up || self.ok
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RawButtonEvent {
    None,
    DownShort,
    UpShort,
    OkShort,
    BothShort,
    DownLong,
    UpLong,
    OkLong,
    BothLong,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UiAction {
    None,
    StepUp,
    StepDown,
    StepUpRepeat,
    StepDownRepeat,
    Confirm,
    Back,
    BoostHold(bool),
    ToggleLock,
    BothShort,
}

impl UiAction {
    /// Returns `true` for active user input events (excluding idle and boost-release).
    pub const fn is_press(self) -> bool {
        !matches!(self, Self::None | Self::BoostHold(false))
    }
}

pub trait InputMapper {
    fn map(&mut self, now_ms: u32, buttons: PhysicalButtons, swap_plus_minus: bool) -> UiAction;
    fn last_activity_ms(&self) -> u32;
    fn is_ok_held(&self) -> bool;
    fn wait_for_release(&mut self);
}

#[derive(Debug, Clone, Copy)]
pub struct ButtonDebouncer {
    prev_mask: u8,
    long_pressed: bool,
    ok_long_fired: bool,
    both_long_fired: bool,
    prev_change_ms: u32,
    last_release_ms: u32,
    has_released: bool,
    last_activity_ms: u32,
}

impl Default for ButtonDebouncer {
    fn default() -> Self {
        Self::new()
    }
}

impl ButtonDebouncer {
    pub const fn new() -> Self {
        Self {
            prev_mask: 0,
            long_pressed: false,
            ok_long_fired: false,
            both_long_fired: false,
            prev_change_ms: 0,
            last_release_ms: 0,
            has_released: false,
            last_activity_ms: 0,
        }
    }

    pub const fn last_activity_ms(&self) -> u32 {
        self.last_activity_ms
    }

    pub fn poll(&mut self, now_ms: u32, buttons: PhysicalButtons) -> RawButtonEvent {
        let mask = buttons.mask();
        if mask != 0 {
            self.last_activity_ms = now_ms;
        }
        // Keep partial releases of an already-latched chord in steady polling rather than
        // resetting `prev_change_ms` on every tick.
        if mask == self.prev_mask || (mask != 0 && (mask & !self.prev_mask) == 0) {
            return self.poll_steady(now_ms, self.prev_mask);
        }
        self.poll_transition(now_ms, mask)
    }

    fn poll_steady(&mut self, now_ms: u32, mask: u8) -> RawButtonEvent {
        if mask == 0 || now_ms.wrapping_sub(self.prev_change_ms) < LONG_PRESS_MS {
            return RawButtonEvent::None;
        }
        self.long_pressed = true;
        match mask {
            0x01 => RawButtonEvent::DownLong,
            0x02 => RawButtonEvent::UpLong,
            0x04 => {
                if self.ok_long_fired {
                    RawButtonEvent::None
                } else {
                    self.ok_long_fired = true;
                    RawButtonEvent::OkLong
                }
            }
            _ => {
                if self.both_long_fired {
                    RawButtonEvent::None
                } else {
                    self.both_long_fired = true;
                    RawButtonEvent::BothLong
                }
            }
        }
    }

    fn poll_transition(&mut self, now_ms: u32, mask: u8) -> RawButtonEvent {
        let mut event = RawButtonEvent::None;
        if mask != 0 {
            if self.prev_mask == 0
                && self.has_released
                && now_ms.wrapping_sub(self.last_release_ms) < RELEASE_DEBOUNCE_MS
            {
                return RawButtonEvent::None;
            }
            // Latch chord masks so staggered releases of two buttons still emit Both.
            self.prev_mask |= mask;
        } else {
            if !self.long_pressed && now_ms.wrapping_sub(self.prev_change_ms) >= MIN_SHORT_PRESS_MS
            {
                event = match self.prev_mask {
                    0x01 => RawButtonEvent::DownShort,
                    0x02 => RawButtonEvent::UpShort,
                    0x04 => RawButtonEvent::OkShort,
                    _ => RawButtonEvent::BothShort,
                };
            }
            self.prev_mask = 0;
            self.long_pressed = false;
            self.ok_long_fired = false;
            self.both_long_fired = false;
            self.last_release_ms = now_ms;
            self.has_released = true;
        }
        self.prev_change_ms = now_ms;
        event
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RepeatAccelerator {
    last_fire_ms: u32,
    accel_ms: u32,
    active: bool,
}

impl RepeatAccelerator {
    pub const fn new() -> Self {
        Self {
            last_fire_ms: 0,
            accel_ms: 0,
            active: false,
        }
    }

    pub fn reset(&mut self) {
        self.active = false;
        self.accel_ms = 0;
        self.last_fire_ms = 0;
    }

    pub fn tick(&mut self, now_ms: u32) -> bool {
        if !self.active {
            self.active = true;
            self.last_fire_ms = now_ms;
            self.accel_ms = REPEAT_ACCEL_STEP_MS;
            return true;
        }
        let interval = REPEAT_INTERVAL_MAX_MS
            .saturating_sub(self.accel_ms)
            .max(REPEAT_INTERVAL_MIN_MS);
        if now_ms.wrapping_sub(self.last_fire_ms) >= interval {
            self.last_fire_ms = now_ms;
            self.accel_ms = self
                .accel_ms
                .saturating_add(REPEAT_ACCEL_STEP_MS)
                .min(REPEAT_INTERVAL_MAX_MS - REPEAT_INTERVAL_MIN_MS);
            return true;
        }
        false
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Hs02aInputMapper {
    debouncer: ButtonDebouncer,
    repeat: RepeatAccelerator,
    wait_release: bool,
    ok_held: bool,
}

impl Hs02aInputMapper {
    pub const fn new() -> Self {
        Self {
            debouncer: ButtonDebouncer::new(),
            repeat: RepeatAccelerator::new(),
            wait_release: false,
            ok_held: false,
        }
    }

    pub fn map_raw(&mut self, now_ms: u32, buttons: PhysicalButtons) -> RawButtonEvent {
        self.ok_held = buttons.ok;
        let event = self.debouncer.poll(now_ms, buttons);
        if self.wait_release {
            if !buttons.any() {
                self.wait_release = false;
            }
            return RawButtonEvent::None;
        }
        event
    }
}

impl InputMapper for Hs02aInputMapper {
    fn map(&mut self, now_ms: u32, buttons: PhysicalButtons, swap_plus_minus: bool) -> UiAction {
        let event = self.map_raw(now_ms, buttons);
        if !matches!(event, RawButtonEvent::UpLong | RawButtonEvent::DownLong) {
            self.repeat.reset();
        }

        match event {
            RawButtonEvent::None => UiAction::None,
            RawButtonEvent::OkShort => UiAction::Confirm,
            RawButtonEvent::OkLong => UiAction::Back,
            RawButtonEvent::BothShort => UiAction::BothShort,
            RawButtonEvent::BothLong => UiAction::ToggleLock,
            RawButtonEvent::UpShort => {
                if swap_plus_minus {
                    UiAction::StepDown
                } else {
                    UiAction::StepUp
                }
            }
            RawButtonEvent::DownShort => {
                if swap_plus_minus {
                    UiAction::StepUp
                } else {
                    UiAction::StepDown
                }
            }
            RawButtonEvent::UpLong => {
                if self.repeat.tick(now_ms) {
                    if swap_plus_minus {
                        UiAction::StepDownRepeat
                    } else {
                        UiAction::StepUpRepeat
                    }
                } else {
                    UiAction::None
                }
            }
            RawButtonEvent::DownLong => {
                if self.repeat.tick(now_ms) {
                    if swap_plus_minus {
                        UiAction::StepUpRepeat
                    } else {
                        UiAction::StepDownRepeat
                    }
                } else {
                    UiAction::None
                }
            }
        }
    }

    fn last_activity_ms(&self) -> u32 {
        self.debouncer.last_activity_ms()
    }

    fn is_ok_held(&self) -> bool {
        self.ok_held
    }

    fn wait_for_release(&mut self) {
        self.wait_release = true;
        self.repeat.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_press_requires_min_duration_and_rejects_release_bounce() {
        let mut deb = ButtonDebouncer::new();
        let ok = PhysicalButtons {
            ok: true,
            ..Default::default()
        };
        let none = PhysicalButtons::default();

        // 10 ms glitch ignored.
        assert_eq!(deb.poll(100, ok), RawButtonEvent::None);
        assert_eq!(deb.poll(110, none), RawButtonEvent::None);

        // Wait past 50 ms post-release debounce, then hold 30 ms -> OkShort.
        assert_eq!(deb.poll(200, ok), RawButtonEvent::None);
        assert_eq!(deb.poll(230, none), RawButtonEvent::OkShort);

        // Contact bounce 20 ms after release is ignored.
        assert_eq!(deb.poll(250, ok), RawButtonEvent::None);
        assert_eq!(deb.poll(280, none), RawButtonEvent::None);
    }

    #[test]
    fn ok_long_press_is_one_shot_while_held() {
        let mut deb = ButtonDebouncer::new();
        let ok = PhysicalButtons {
            ok: true,
            ..Default::default()
        };
        let none = PhysicalButtons::default();

        assert_eq!(deb.poll(0, ok), RawButtonEvent::None);
        assert_eq!(deb.poll(400, ok), RawButtonEvent::OkLong);
        assert_eq!(deb.poll(500, ok), RawButtonEvent::None);
        assert_eq!(deb.poll(600, none), RawButtonEvent::None);
    }

    #[test]
    fn repeat_accelerates_from_300ms_down_to_100ms() {
        let mut mapper = Hs02aInputMapper::new();
        let up = PhysicalButtons {
            up: true,
            ..Default::default()
        };

        assert_eq!(mapper.map(0, up, false), UiAction::None);
        assert_eq!(mapper.map(400, up, false), UiAction::StepUpRepeat);
        // 200 ms later: still waiting (interval starts at 267 ms).
        assert_eq!(mapper.map(600, up, false), UiAction::None);
        assert_eq!(mapper.map(700, up, false), UiAction::StepUpRepeat);
    }

    #[test]
    fn swap_plus_minus_reverses_step_actions() {
        let mut mapper = Hs02aInputMapper::new();
        let up = PhysicalButtons {
            up: true,
            ..Default::default()
        };
        let none = PhysicalButtons::default();

        mapper.map(100, up, true);
        assert_eq!(mapper.map(140, none, true), UiAction::StepDown);
    }

    #[test]
    fn ok_long_release_emits_none_even_without_wait_release() {
        let mut mapper = Hs02aInputMapper::new();
        let ok = PhysicalButtons {
            ok: true,
            ..Default::default()
        };
        let none = PhysicalButtons::default();

        assert_eq!(mapper.map(0, ok, false), UiAction::None);
        assert_eq!(mapper.map(400, ok, false), UiAction::Back);
        mapper.wait_for_release();
        assert_eq!(mapper.map(450, ok, false), UiAction::None);
        assert_eq!(mapper.map(500, none, false), UiAction::None);
    }

    #[test]
    fn wait_for_release_on_boot_suppresses_held_ok_from_emitting_confirm() {
        let mut mapper = Hs02aInputMapper::new();
        mapper.wait_for_release();
        let ok = PhysicalButtons {
            ok: true,
            ..Default::default()
        };
        let none = PhysicalButtons::default();

        assert_eq!(mapper.map(40, ok, false), UiAction::None);
        assert_eq!(mapper.map(80, none, false), UiAction::None);
        // Next fresh press after release works normally.
        assert_eq!(mapper.map(200, ok, false), UiAction::None);
        assert_eq!(mapper.map(240, none, false), UiAction::Confirm);
    }

    #[test]
    fn partial_chord_release_fires_one_shot_both_long_and_never_emits_both_short() {
        let mut mapper = Hs02aInputMapper::new();
        let up = PhysicalButtons {
            up: true,
            ..Default::default()
        };
        let both = PhysicalButtons {
            up: true,
            down: true,
            ok: false,
        };
        let down = PhysicalButtons {
            down: true,
            ..Default::default()
        };
        let none = PhysicalButtons::default();

        assert_eq!(mapper.map(0, up, false), UiAction::None);
        assert_eq!(mapper.map(40, both, false), UiAction::None);
        // Release UP while keeping DOWN held past LONG_PRESS_MS: BothLong fires exactly once.
        let mut lock_fires = 0u32;
        for step in 2..40u32 {
            let act = mapper.map(step * 40, down, false);
            if act == UiAction::ToggleLock {
                lock_fires += 1;
            } else {
                assert_eq!(act, UiAction::None);
            }
        }
        assert_eq!(lock_fires, 1);
        // Final release after long hold must emit None, never BothShort.
        assert_eq!(mapper.map(2_000, none, false), UiAction::None);
    }
}
