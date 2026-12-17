//! Exhaustive screen, settings-item, RGB565 wire-format, and boundary rendering tests.

use iron_core::hardware::{AccelSample, CurrentSenseStats, DisplaySink, Orientation};
use iron_core::menu::{build_settings_view, items_for_category};
use iron_core::safety::RunawayFault;
use iron_core::settings::{AccentChoice, Settings};
use iron_core::thermo::FactoryCal;
use iron_core::view::{
    BringUpView, CalibrationView, DebugPage, DebugView, HomeTipStatus, HomeView, LockBanner,
    ScreenView, SettingCategory, SleepView, SolderingView, WarningKind,
};
use iron_ui_160x80::UiRenderer;
use iron_ui_160x80::framebuffer::{HEIGHT, READY_PALETTE, WIDTH};

struct RecordingSink {
    last_window: (u8, u8, u8, u8),
    window_calls: usize,
    raw_bytes: Vec<u8>,
}

impl RecordingSink {
    fn new() -> Self {
        Self {
            last_window: (0, 0, 0, 0),
            window_calls: 0,
            raw_bytes: Vec::new(),
        }
    }

    fn reset(&mut self) {
        self.window_calls = 0;
        self.raw_bytes.clear();
    }
}

impl DisplaySink for RecordingSink {
    fn set_rotation(&mut self, _left_handed: bool) {}

    fn set_window(&mut self, x: u8, y: u8, w: u8, h: u8) {
        assert!(usize::from(x) + usize::from(w) <= WIDTH);
        assert!(usize::from(y) + usize::from(h) <= HEIGHT);
        self.last_window = (x, y, w, h);
        self.window_calls += 1;
    }

    fn write_rgb565_bytes(&mut self, bytes: &[u8]) {
        self.raw_bytes.extend_from_slice(bytes);
    }
}

#[test]
fn every_settings_category_and_all_30_items_render_browsing_and_editing() {
    let mut ui = UiRenderer::new();
    let mut sink = RecordingSink::new();
    let cfg = Settings::defaults();
    let mut total_items = 0usize;

    for (cat_idx, &cat) in SettingCategory::ALL.iter().enumerate() {
        let cat_view = ScreenView::Settings(build_settings_view(&cfg, cat_idx, 0, false));
        sink.reset();
        let stats = ui.render(&cat_view, &mut sink, true);
        assert!(stats.flushed);
        assert_eq!(sink.raw_bytes.len(), WIDTH * HEIGHT * 2);

        let items = items_for_category(cat);
        total_items += items.len();
        for item_idx in 0..items.len() {
            for editing in [false, true] {
                let view =
                    ScreenView::Settings(build_settings_view(&cfg, cat_idx, item_idx + 1, editing));
                ui.draw_only(&view);
                assert!(
                    ui.framebuffer().buffer().iter().any(|&b| b != 0),
                    "blank frame for {cat:?} item {item_idx} editing={editing}"
                );
            }
        }
    }
    assert_eq!(total_items, 30);
}

fn sample_debug_view() -> DebugView {
    DebugView {
        page: DebugPage::FactoryCal,
        factory_cal: FactoryCal {
            valid: true,
            count_140: 250,
            count_240: 450,
            count_340: 650,
        },
        current: CurrentSenseStats {
            off_mean: 4,
            on_mean: 1635,
            peak: 1640,
            on_pwm_percent: 98,
            on_volts_x10: 198,
        },
        raw_tip_12: 450,
        raw_tip_uv: 6350,
        cjc_offset_uv: 120,
        cal100_uv: 1300,
        handle_temp_cx10: 315,
        tip_temp_cx10: 3200,
        watts_x10: 145,
        vbus_x10: 200,
        resistance_x10: 36,
        accel_present: true,
        accel: AccelSample {
            x: 3100,
            y: -120,
            z: 2800,
        },
        orientation: Orientation::RightHand,
        uptime_sec: 123,
        settings_gen: 7,
        tip_shorted: false,
        tip_open: false,
    }
}

fn calibration_and_warning_views() -> Vec<ScreenView> {
    vec![
        ScreenView::Calibration(CalibrationView::CjcConfirmQueue),
        ScreenView::Calibration(CalibrationView::CjcWarmPrompt {
            handle_temp_cx10: 412,
        }),
        ScreenView::Calibration(CalibrationView::CjcSampling {
            samples_done: 8,
            total: 16,
        }),
        ScreenView::Calibration(CalibrationView::CjcDone { offset_uv: 240 }),
        ScreenView::Calibration(CalibrationView::Cal100Ask),
        ScreenView::Calibration(CalibrationView::Cal100Sampling {
            samples_done: 12,
            total: 16,
        }),
        ScreenView::Calibration(CalibrationView::Cal100Result {
            reading_uv: 1310,
            saved: true,
        }),
        ScreenView::Calibration(CalibrationView::Cal100Result {
            reading_uv: 4500,
            saved: false,
        }),
        ScreenView::Calibration(CalibrationView::CalVin {
            vbus_x10: 200,
            voltage_div: 540,
        }),
        ScreenView::Calibration(CalibrationView::ResetConfirm),
        ScreenView::Warning(WarningKind::Undervoltage {
            vbus_x10: 50,
            min_vbus_x10: 90,
        }),
        ScreenView::Warning(WarningKind::ThermalRunaway(RunawayFault::HeatingStalled)),
        ScreenView::Warning(WarningKind::ThermalRunaway(RunawayFault::UncommandedRise)),
        ScreenView::Warning(WarningKind::SettingsReset),
        ScreenView::Warning(WarningKind::AccelMissing),
    ]
}

fn debug_and_mode_views() -> Vec<ScreenView> {
    let base_debug = sample_debug_view();
    vec![
        ScreenView::Debug(DebugView {
            page: DebugPage::FactoryCal,
            ..base_debug
        }),
        ScreenView::Debug(DebugView {
            page: DebugPage::CurrentSense,
            ..base_debug
        }),
        ScreenView::Debug(DebugView {
            page: DebugPage::LiveSensors,
            ..base_debug
        }),
        ScreenView::Debug(DebugView {
            page: DebugPage::SystemAndImu,
            ..base_debug
        }),
        ScreenView::BringUp(BringUpView {
            title: "STAGE 0 SAFE",
            uptime_sec: 42,
            buttons_mask: 0b101,
            brightness_level: 10,
            button_light: 5,
            vbus_x10: 200,
            tip_raw_12: 12,
            handle_cx10: 295,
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
            watts_x10: 120,
            power_limit_w: 100,
            lock_banner: LockBanner::Locked,
            accent: AccentChoice::Auto,
        }),
        ScreenView::Soldering(SolderingView {
            temp_display: 320,
            target_temp: 420,
            base_temp: 320,
            boost_active: true,
            holding: false,
            shorted: false,
            vbus_x10: 200,
            resistance_x10: 25,
            watts_x10: 980,
            power_limit_w: 100,
            lock_banner: LockBanner::None,
            accent: AccentChoice::Auto,
        }),
        ScreenView::Sleep(SleepView {
            temp_display: 45,
            sleep_target: 0,
            hibernating: true,
            shorted: false,
            vbus_x10: 200,
            resistance_x10: 25,
            watts_x10: 0,
            power_limit_w: 100,
            accent: AccentChoice::Auto,
        }),
    ]
}

#[test]
fn all_calibration_debug_warning_bringup_and_lock_variants_render_distinctly() {
    let mut ui = UiRenderer::new();
    let mut sink = RecordingSink::new();
    let mut views = calibration_and_warning_views();
    views.extend(debug_and_mode_views());

    let mut hashes = Vec::with_capacity(views.len());
    for (idx, view) in views.iter().enumerate() {
        sink.reset();
        let stats = ui.render(view, &mut sink, false);
        assert!(stats.flushed, "variant {idx} failed to flush");
        assert!(ui.framebuffer().buffer().iter().any(|&b| b != 0));
        hashes.push(ui.framebuffer().frame_hash());
    }
    for i in 0..hashes.len() {
        for j in (i + 1)..hashes.len() {
            assert_ne!(hashes[i], hashes[j], "variants {i} and {j} collided");
        }
    }
}

#[test]
fn palette_change_and_invalidation_force_full_flush_with_direct_rgb565() {
    let mut ui = UiRenderer::new();
    let mut sink = RecordingSink::new();
    let home_auto = ScreenView::Home(HomeView {
        status: HomeTipStatus::Ready {
            temp_display: 25,
            set_temp: 320,
            resistance_x10: 25,
            needs_cal: false,
        },
        vbus_x10: 200,
        accent: AccentChoice::Auto,
    });
    let first = ui.render(&home_auto, &mut sink, false);
    assert_eq!(first.columns, WIDTH as u16);

    // Top-left corner pixel (0, 0) is background index 0 -> READY_PALETTE[0] big-endian (INVON handles polarity).
    let bg = READY_PALETTE[0];
    assert_eq!(sink.raw_bytes[0], (bg >> 8) as u8);
    assert_eq!(sink.raw_bytes[1], (bg & 0xFF) as u8);

    // Changing only the accent palette must flush all 160 columns even with identical 2bpp pixels.
    sink.reset();
    let home_purple = ScreenView::Home(HomeView {
        accent: AccentChoice::Purple,
        ..match home_auto {
            ScreenView::Home(v) => v,
            _ => unreachable!(),
        }
    });
    let pal_flush = ui.render(&home_purple, &mut sink, false);
    assert!(pal_flush.flushed);
    assert_eq!(pal_flush.columns, WIDTH as u16);

    // Explicit invalidate() (e.g. after rotation) also forces a full 160-column flush.
    sink.reset();
    ui.invalidate();
    let inv_flush = ui.render(&home_purple, &mut sink, false);
    assert!(inv_flush.flushed);
    assert_eq!(inv_flush.columns, WIDTH as u16);
}

#[test]
fn extreme_boundary_values_render_without_panic_or_oob_windows() {
    let mut ui = UiRenderer::new();
    let mut sink = RecordingSink::new();
    let extreme_views = [
        ScreenView::Home(HomeView {
            status: HomeTipStatus::Ready {
                temp_display: u16::MAX,
                set_temp: u16::MAX,
                resistance_x10: u8::MAX,
                needs_cal: true,
            },
            vbus_x10: u16::MAX,
            accent: AccentChoice::White,
        }),
        ScreenView::Soldering(SolderingView {
            temp_display: 850,
            target_temp: 850,
            base_temp: 50,
            boost_active: true,
            holding: false,
            shorted: false,
            vbus_x10: u16::MAX,
            resistance_x10: u8::MAX,
            watts_x10: u16::MAX,
            power_limit_w: 0,
            lock_banner: LockBanner::None,
            accent: AccentChoice::Red,
        }),
        ScreenView::Calibration(CalibrationView::CjcWarmPrompt {
            handle_temp_cx10: i32::MIN,
        }),
        ScreenView::Calibration(CalibrationView::CjcSampling {
            samples_done: 255,
            total: 0,
        }),
        ScreenView::Calibration(CalibrationView::Cal100Result {
            reading_uv: u32::MAX,
            saved: false,
        }),
        ScreenView::Debug(DebugView {
            page: DebugPage::LiveSensors,
            factory_cal: FactoryCal::default(),
            current: CurrentSenseStats {
                off_mean: u16::MAX,
                on_mean: u16::MAX,
                peak: u16::MAX,
                on_pwm_percent: u8::MAX,
                on_volts_x10: u16::MAX,
            },
            raw_tip_12: u16::MAX,
            raw_tip_uv: u32::MAX,
            cjc_offset_uv: u16::MAX,
            cal100_uv: u16::MAX,
            handle_temp_cx10: i32::MIN,
            tip_temp_cx10: i32::MAX,
            watts_x10: u16::MAX,
            vbus_x10: u16::MAX,
            resistance_x10: u8::MAX,
            accel_present: true,
            accel: AccelSample {
                x: i16::MIN,
                y: i16::MAX,
                z: i16::MIN,
            },
            orientation: Orientation::Flat,
            uptime_sec: u32::MAX,
            settings_gen: u32::MAX,
            tip_shorted: true,
            tip_open: true,
        }),
    ];

    for view in &extreme_views {
        sink.reset();
        let stats = ui.render(view, &mut sink, true);
        assert!(stats.flushed);
        assert_eq!(sink.raw_bytes.len(), WIDTH * HEIGHT * 2);
    }
}
