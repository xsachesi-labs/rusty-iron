//! KXTJ3 4-sample motion detection and 150 ms orientation-flip hysteresis.

use crate::hardware::{AccelSample, Orientation};

pub const KXTJ3_ORIENTATION_THRESHOLD: i16 = 1600;
pub const ORIENTATION_FLIP_VOTES: u8 = 3;
const INITIAL_ORIENTATION_VOTES: u8 = 1;
const WINDOW_LEN: usize = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrientationMode {
    Right = 0,
    Left = 1,
    Auto = 2,
}

impl OrientationMode {
    pub const fn from_u8(val: u8) -> Self {
        match val {
            0 => Self::Right,
            1 => Self::Left,
            _ => Self::Auto,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct MotionTracker {
    window: [AccelSample; WINDOW_LEN],
    cursor: usize,
    initialized: bool,
    last_movement_ms: u32,
    flip_votes: u8,
    pending_left: bool,
    applied_left_handed: Option<bool>,
}

impl Default for MotionTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionTracker {
    pub const fn new() -> Self {
        let zero = AccelSample { x: 0, y: 0, z: 0 };
        Self {
            window: [zero; WINDOW_LEN],
            cursor: 0,
            initialized: false,
            last_movement_ms: 0,
            flip_votes: 0,
            pending_left: false,
            applied_left_handed: None,
        }
    }

    pub const fn last_movement_ms(&self) -> u32 {
        self.last_movement_ms
    }

    pub fn set_last_movement_ms(&mut self, ts_ms: u32) {
        self.last_movement_ms = ts_ms;
    }

    pub const fn movement_threshold(sensitivity: u8) -> i32 {
        1120 - (sensitivity as i32) * 120
    }

    pub const fn classify_orientation(sample: AccelSample) -> Orientation {
        if sample.x > KXTJ3_ORIENTATION_THRESHOLD {
            Orientation::RightHand
        } else if sample.x < -KXTJ3_ORIENTATION_THRESHOLD {
            Orientation::LeftHand
        } else {
            Orientation::Flat
        }
    }

    /// Processes a 50 ms KXTJ3 reading. Returns `Some(left_handed)` when display rotation changes.
    pub fn update(
        &mut self,
        now_ms: u32,
        sample: AccelSample,
        sensitivity: u8,
        mode: OrientationMode,
    ) -> Option<bool> {
        let orientation = Self::classify_orientation(sample);
        let new_rotation = self.update_orientation(mode, orientation);

        if !self.initialized {
            self.window = [sample; WINDOW_LEN];
            self.initialized = true;
            self.cursor = 1 % WINDOW_LEN;
            return new_rotation;
        }

        let slot = self.cursor % WINDOW_LEN;
        self.window[slot] = sample;
        self.cursor = (slot + 1) % WINDOW_LEN;

        let (mut sx, mut sy, mut sz) = (0i32, 0i32, 0i32);
        for s in self.window {
            sx += i32::from(s.x);
            sy += i32::from(s.y);
            sz += i32::from(s.z);
        }
        let avg_x = sx / (WINDOW_LEN as i32);
        let avg_y = sy / (WINDOW_LEN as i32);
        let avg_z = sz / (WINDOW_LEN as i32);
        let error = (avg_x - i32::from(sample.x)).abs()
            + (avg_y - i32::from(sample.y)).abs()
            + (avg_z - i32::from(sample.z)).abs();

        if sensitivity > 0 && error > Self::movement_threshold(sensitivity) {
            self.last_movement_ms = now_ms;
        }
        new_rotation
    }

    fn update_orientation(
        &mut self,
        mode: OrientationMode,
        orientation: Orientation,
    ) -> Option<bool> {
        if mode != OrientationMode::Auto {
            self.applied_left_handed = None;
            self.flip_votes = 0;
            return None;
        }
        let wanted = match orientation {
            Orientation::LeftHand => true,
            Orientation::RightHand => false,
            Orientation::Flat => {
                // Decay gently so a single brief flat wobble does not restart a flip.
                self.flip_votes = self.flip_votes.saturating_sub(1);
                return None;
            }
        };
        if self.applied_left_handed == Some(wanted) {
            self.flip_votes = 0;
            return None;
        }
        if self.pending_left == wanted {
            self.flip_votes = self.flip_votes.saturating_add(1);
        } else {
            self.pending_left = wanted;
            self.flip_votes = 1;
        }
        let needed = if self.applied_left_handed.is_none() {
            INITIAL_ORIENTATION_VOTES
        } else {
            ORIENTATION_FLIP_VOTES
        };
        if self.flip_votes >= needed {
            self.flip_votes = 0;
            self.applied_left_handed = Some(wanted);
            return Some(wanted);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orientation_flips_snappily_and_rejects_short_spikes() {
        let mut tracker = MotionTracker::new();
        let right = AccelSample {
            x: 1800,
            y: 0,
            z: 0,
        };
        let left = AccelSample {
            x: -1800,
            y: 0,
            z: 0,
        };
        let flat = AccelSample {
            x: 0,
            y: 0,
            z: 4096,
        };

        // Initial orientation snaps immediately on the first tilted reading (50 ms).
        assert_eq!(
            tracker.update(0, right, 7, OrientationMode::Auto),
            Some(false)
        );
        // Transient 1- or 2-sample opposite spikes must not flip.
        assert_eq!(tracker.update(50, left, 7, OrientationMode::Auto), None);
        assert_eq!(tracker.update(100, left, 7, OrientationMode::Auto), None);
        assert_eq!(tracker.update(150, right, 7, OrientationMode::Auto), None);

        // Subsequent flip requires ORIENTATION_FLIP_VOTES (3 = 150 ms), tolerating one flat wobble.
        assert_eq!(tracker.update(200, left, 7, OrientationMode::Auto), None);
        assert_eq!(tracker.update(250, left, 7, OrientationMode::Auto), None);
        assert_eq!(tracker.update(300, flat, 7, OrientationMode::Auto), None);
        assert_eq!(tracker.update(350, left, 7, OrientationMode::Auto), None);
        assert_eq!(
            tracker.update(400, left, 7, OrientationMode::Auto),
            Some(true)
        );
        // Already left-handed: no duplicate flip.
        assert_eq!(tracker.update(450, left, 7, OrientationMode::Auto), None);
    }

    #[test]
    fn movement_updates_timestamp_above_threshold() {
        let mut tracker = MotionTracker::new();
        let still = AccelSample {
            x: 0,
            y: 0,
            z: 4096,
        };
        tracker.update(100, still, 7, OrientationMode::Right);
        tracker.update(150, still, 7, OrientationMode::Right);
        assert_eq!(tracker.last_movement_ms(), 0);

        let moved = AccelSample {
            x: 600,
            y: 0,
            z: 4096,
        };
        tracker.update(200, moved, 7, OrientationMode::Right);
        assert_eq!(tracker.last_movement_ms(), 200);
    }
}
