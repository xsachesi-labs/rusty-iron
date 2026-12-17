#![no_std]
#![forbid(unsafe_code)]

//! Unified 2bpp `Hs02Manrope` renderer for 160x80 color LCDs (ST7735S).

pub mod cards;
pub mod font;
pub mod framebuffer;
pub mod manrope_data;
pub mod screens;
pub mod settings;

use iron_core::hardware::DisplaySink;
use iron_core::view::ScreenView;

use crate::framebuffer::{FlushStats, Framebuffer2bpp};

#[derive(Debug, Default)]
pub struct UiRenderer {
    fb: Framebuffer2bpp,
    last_view: Option<ScreenView>,
}

impl UiRenderer {
    pub const fn new() -> Self {
        Self {
            fb: Framebuffer2bpp::new(),
            last_view: None,
        }
    }

    pub fn framebuffer(&self) -> &Framebuffer2bpp {
        &self.fb
    }

    pub fn invalidate(&mut self) {
        self.fb.invalidate_shadow();
        self.last_view = None;
    }

    pub fn draw_only(&mut self, view: &ScreenView) {
        self.last_view = None;
        self.fb.clear();
        match view {
            ScreenView::Home(v) => cards::render_home(&mut self.fb, v),
            ScreenView::Soldering(v) => cards::render_soldering(&mut self.fb, v),
            ScreenView::Sleep(v) => cards::render_sleep(&mut self.fb, v),
            ScreenView::Settings(v) => settings::render_settings(&mut self.fb, v),
            ScreenView::Calibration(v) => screens::render_calibration(&mut self.fb, v),
            ScreenView::Debug(v) => screens::render_debug(&mut self.fb, v),
            ScreenView::Warning(kind) => screens::render_warning(&mut self.fb, *kind),
            ScreenView::BringUp(v) => screens::render_bring_up(&mut self.fb, v),
        }
    }

    pub fn render<S: DisplaySink>(
        &mut self,
        view: &ScreenView,
        sink: &mut S,
        force: bool,
    ) -> FlushStats {
        if !force && self.last_view.as_ref() == Some(view) {
            return FlushStats {
                flushed: false,
                min_x: 0,
                max_x: 0,
                columns: 0,
            };
        }
        self.draw_only(view);
        let stats = self.fb.flush(sink, force);
        self.last_view = Some(*view);
        stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_core::hardware::{AccelSample, CurrentSenseStats, Orientation};
    use iron_core::safety::RunawayFault;
    use iron_core::settings::AccentChoice;
    use iron_core::thermo::FactoryCal;
    use iron_core::view::{
        CalibrationView, DebugPage, DebugView, HomeTipStatus, HomeView, LockBanner,
        SettingCategory, SettingControl, SettingId, SettingsView, SleepView, SolderingView,
        WarningKind,
    };

    struct MockSink {
        windows: [(u8, u8, u8, u8); 4],
        window_count: usize,
        bytes_written: usize,
    }

    impl MockSink {
        fn new() -> Self {
            Self {
                windows: [(0, 0, 0, 0); 4],
                window_count: 0,
                bytes_written: 0,
            }
        }
    }

    impl DisplaySink for MockSink {
        fn set_rotation(&mut self, _left_handed: bool) {}

        fn set_window(&mut self, x: u8, y: u8, w: u8, h: u8) {
            if self.window_count < self.windows.len() {
                self.windows[self.window_count] = (x, y, w, h);
            }
            self.window_count += 1;
        }

        fn write_rgb565_bytes(&mut self, bytes: &[u8]) {
            self.bytes_written += bytes.len();
        }
    }

    #[test]
    fn dirty_column_flush_skips_identical_frames_and_updates_only_changed_span() {
        let mut ui = UiRenderer::new();
        let mut sink = MockSink::new();
        let home_a = ScreenView::Home(HomeView {
            status: HomeTipStatus::Ready {
                temp_display: 25,
                set_temp: 320,
                resistance_x10: 25,
                needs_cal: false,
            },
            vbus_x10: 200,
            accent: AccentChoice::Auto,
        });

        let first = ui.render(&home_a, &mut sink, false);
        assert!(first.flushed);
        assert_eq!(first.columns, 160);
        assert_eq!(sink.bytes_written, 160 * 80 * 2);

        // Identical second frame flushes zero bytes.
        let bytes_before = sink.bytes_written;
        let second = ui.render(&home_a, &mut sink, false);
        assert!(!second.flushed);
        assert_eq!(sink.bytes_written, bytes_before);

        // Changing only the set temperature updates a narrow right-hand column span.
        let home_b = ScreenView::Home(HomeView {
            status: HomeTipStatus::Ready {
                temp_display: 25,
                set_temp: 325,
                resistance_x10: 25,
                needs_cal: false,
            },
            vbus_x10: 200,
            accent: AccentChoice::Auto,
        });
        let third = ui.render(&home_b, &mut sink, false);
        assert!(third.flushed);
        assert!(third.min_x >= 104);
        assert!(third.columns < 60);

        // Simultaneous left (temp) and right (watts) changes flush separate dirty spans,
        // skipping unchanged middle columns.
        let mut solder = SolderingView {
            temp_display: 319,
            target_temp: 320,
            base_temp: 320,
            boost_active: false,
            holding: true,
            shorted: false,
            vbus_x10: 200,
            resistance_x10: 25,
            watts_x10: 140,
            power_limit_w: 100,
            lock_banner: LockBanner::None,
            accent: AccentChoice::Auto,
        };
        ui.render(&ScreenView::Soldering(solder), &mut sink, false);
        solder.temp_display = 320;
        solder.watts_x10 = 150;
        let split = ui.render(&ScreenView::Soldering(solder), &mut sink, false);
        assert!(split.flushed);
        assert!(
            split.columns <= 64,
            "expected split spans <= 64 cols, got {}",
            split.columns
        );
    }

    fn sample_debug_view() -> DebugView {
        DebugView {
            page: DebugPage::LiveSensors,
            factory_cal: FactoryCal::default(),
            current: CurrentSenseStats {
                off_mean: 5,
                on_mean: 1635,
                peak: 1650,
                on_pwm_percent: 100,
                on_volts_x10: 198,
            },
            raw_tip_12: 400,
            raw_tip_uv: 5600,
            cjc_offset_uv: 0,
            cal100_uv: 1300,
            handle_temp_cx10: 320,
            tip_temp_cx10: 3200,
            watts_x10: 350,
            vbus_x10: 200,
            resistance_x10: 25,
            accel_present: true,
            accel: AccelSample {
                x: 100,
                y: -50,
                z: 4096,
            },
            orientation: Orientation::RightHand,
            uptime_sec: 42,
            settings_gen: 3,
            tip_shorted: false,
            tip_open: false,
        }
    }

    #[test]
    fn all_screen_variants_render_non_empty_distinct_frames() {
        let mut ui = UiRenderer::new();
        let views = [
            ScreenView::Home(HomeView {
                status: HomeTipStatus::Ready {
                    temp_display: 28,
                    set_temp: 320,
                    resistance_x10: 25,
                    needs_cal: true,
                },
                vbus_x10: 200,
                accent: AccentChoice::Auto,
            }),
            ScreenView::Home(HomeView {
                status: HomeTipStatus::NoTip { anim_ms: 400 },
                vbus_x10: 200,
                accent: AccentChoice::Auto,
            }),
            ScreenView::Home(HomeView {
                status: HomeTipStatus::Shorted,
                vbus_x10: 200,
                accent: AccentChoice::Auto,
            }),
            ScreenView::Soldering(SolderingView {
                temp_display: 320,
                target_temp: 320,
                base_temp: 320,
                boost_active: false,
                holding: true,
                shorted: false,
                vbus_x10: 200,
                resistance_x10: 25,
                watts_x10: 145,
                power_limit_w: 100,
                lock_banner: LockBanner::None,
                accent: AccentChoice::Auto,
            }),
            ScreenView::Sleep(SleepView {
                temp_display: 150,
                sleep_target: 150,
                hibernating: false,
                shorted: false,
                vbus_x10: 200,
                resistance_x10: 25,
                watts_x10: 40,
                power_limit_w: 100,
                accent: AccentChoice::Auto,
            }),
            ScreenView::Settings(SettingsView::Category {
                category: SettingCategory::Power,
                pos: 1,
                total: 5,
                accent: AccentChoice::Blue,
            }),
            ScreenView::Settings(SettingsView::Item {
                category: SettingCategory::Power,
                id: SettingId::PowerLimit,
                label: "Power limit",
                control: SettingControl::Numeric {
                    value_x10: 100,
                    is_tenths: false,
                    is_off: false,
                    unit: "W",
                    bar_filled: 10,
                },
                pos: 2,
                total: 2,
                editing: true,
                accent: AccentChoice::Auto,
            }),
            ScreenView::Calibration(CalibrationView::CalVin {
                vbus_x10: 200,
                voltage_div: 540,
            }),
            ScreenView::Debug(sample_debug_view()),
            ScreenView::Warning(WarningKind::ThermalRunaway(RunawayFault::HeatingStalled)),
        ];

        let mut hashes = [0u64; 10];
        for (i, view) in views.iter().enumerate() {
            ui.draw_only(view);
            assert!(
                ui.framebuffer().buffer().iter().any(|&b| b != 0),
                "view index {i} rendered blank"
            );
            hashes[i] = ui.framebuffer().frame_hash();
        }
        for i in 0..hashes.len() {
            for j in (i + 1)..hashes.len() {
                assert_ne!(hashes[i], hashes[j], "views {i} and {j} collided");
            }
        }
    }
}
