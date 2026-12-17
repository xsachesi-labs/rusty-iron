//! Unified 2bpp Manrope renderers for Calibration, Debug, Warning, and Bring-Up screens.

use iron_core::hardware::Orientation;
use iron_core::safety::RunawayFault;
use iron_core::view::{BringUpView, CalibrationView, DebugPage, DebugView, WarningKind};

use crate::font::{
    CHAR_OMEGA, StackBuf, TextStyle, draw_bytes, draw_text, measure_bytes, measure_text,
};
use crate::framebuffer::{
    ACCENT, BG, Framebuffer2bpp, INK, MENU_PALETTE, MUTED, READY_PALETTE, SHORT_PALETTE,
    WARN_PALETTE,
};
use crate::manrope_data::{BADGE_FONT, MID_FONT, SMALL_FONT};

pub fn render_calibration(fb: &mut Framebuffer2bpp, view: &CalibrationView) {
    match *view {
        CalibrationView::CjcConfirmQueue => draw_confirm_modal(
            fb,
            MENU_PALETTE,
            "CAL CJC",
            "Queue zero offset for",
            "next cold power-on?",
        ),
        CalibrationView::CjcWarmPrompt { handle_temp_cx10 } => {
            draw_cjc_warm_prompt(fb, handle_temp_cx10);
        }
        CalibrationView::CjcSampling {
            samples_done,
            total,
        } => {
            draw_sampling_modal(fb, MENU_PALETTE, "CAL CJC", samples_done, total);
        }
        CalibrationView::CjcDone { offset_uv } => {
            draw_uv_result(
                fb,
                READY_PALETTE,
                "CJC SAVED",
                u32::from(offset_uv),
                "Press any key",
            );
        }
        CalibrationView::Cal100Ask => draw_confirm_modal(
            fb,
            WARN_PALETTE,
            "CAL 100C",
            "Hold cold tip in boiling",
            "water 30s, then press OK",
        ),
        CalibrationView::Cal100Sampling {
            samples_done,
            total,
        } => {
            draw_sampling_modal(fb, WARN_PALETTE, "CAL 100C", samples_done, total);
        }
        CalibrationView::Cal100Result { reading_uv, saved } => {
            let (pal, title, note) = if saved {
                (READY_PALETTE, "100C SAVED", "Press any key")
            } else {
                (SHORT_PALETTE, "OUT OF RANGE", "Not saved; check tip")
            };
            draw_uv_result(fb, pal, title, reading_uv, note);
        }
        CalibrationView::CalVin {
            vbus_x10,
            voltage_div,
        } => draw_cal_vin(fb, vbus_x10, voltage_div),
        CalibrationView::ResetConfirm => draw_confirm_modal(
            fb,
            SHORT_PALETTE,
            "FACTORY RESET",
            "Restore all settings to",
            "compiled defaults?",
        ),
    }
}

fn draw_confirm_modal(
    fb: &mut Framebuffer2bpp,
    palette: [u16; 4],
    title: &str,
    line1: &str,
    line2: &str,
) {
    fb.set_palette(palette);
    draw_header_bar(fb, title, None);
    draw_text(fb, &SMALL_FONT, line1, 6, 22, TextStyle::solid(INK));
    draw_text(fb, &SMALL_FONT, line2, 6, 39, TextStyle::solid(MUTED));
    draw_yes_no_footer(fb);
}

fn draw_cjc_warm_prompt(fb: &mut Framebuffer2bpp, handle_temp_cx10: i32) {
    fb.set_palette(WARN_PALETTE);
    draw_header_bar(fb, "BOARD WARM", None);
    let mut line = StackBuf::<24>::new();
    line.push_str("MCU ");
    line.push_tenths(handle_temp_cx10.max(0) as u32, Some(b'C'));
    line.push_str(" - run CJC?");
    draw_bytes(
        fb,
        &SMALL_FONT,
        line.as_bytes(),
        6,
        22,
        TextStyle::solid(INK),
    );
    draw_text(
        fb,
        &SMALL_FONT,
        "Let iron cool for best zero",
        6,
        39,
        TextStyle::solid(MUTED),
    );
    draw_yes_no_footer(fb);
}

fn draw_sampling_modal(
    fb: &mut Framebuffer2bpp,
    palette: [u16; 4],
    title: &str,
    done: u8,
    total: u8,
) {
    fb.set_palette(palette);
    draw_header_bar(fb, title, None);
    draw_text(
        fb,
        &MID_FONT,
        "Sampling...",
        6,
        22,
        TextStyle::aa(INK, MUTED),
    );
    draw_progress_bar(fb, done, total);
}

fn draw_uv_result(fb: &mut Framebuffer2bpp, palette: [u16; 4], title: &str, uv: u32, note: &str) {
    fb.set_palette(palette);
    draw_header_bar(fb, title, None);
    let mut v = StackBuf::<16>::new();
    v.push_u32(uv);
    v.push_str(" uV");
    draw_bytes(
        fb,
        &MID_FONT,
        v.as_bytes(),
        6,
        24,
        TextStyle::aa(INK, MUTED),
    );
    draw_text(fb, &SMALL_FONT, note, 6, 54, TextStyle::solid(MUTED));
}

fn draw_cal_vin(fb: &mut Framebuffer2bpp, vbus_x10: u16, voltage_div: u16) {
    fb.set_palette(MENU_PALETTE);
    draw_header_bar(fb, "CAL VIN", None);
    let mut v = StackBuf::<10>::new();
    v.push_tenths(u32::from(vbus_x10), Some(b'V'));
    draw_bytes(
        fb,
        &MID_FONT,
        v.as_bytes(),
        6,
        24,
        TextStyle::aa(INK, MUTED),
    );
    let mut d = StackBuf::<12>::new();
    d.push_str("DIV ");
    d.push_u32(u32::from(voltage_div));
    draw_bytes(
        fb,
        &SMALL_FONT,
        d.as_bytes(),
        94,
        30,
        TextStyle::solid(ACCENT),
    );
    fb.draw_h_stipple(4, 156, 62, MUTED);
    draw_text(fb, &BADGE_FONT, "LESS", 8, 65, TextStyle::tracked(MUTED, 1));
    draw_text(
        fb,
        &BADGE_FONT,
        "MORE",
        56,
        65,
        TextStyle::tracked(MUTED, 1),
    );
    fb.fill_round_rect(108, 65, 48, 12, ACCENT);
    draw_text(fb, &BADGE_FONT, "DONE", 118, 65, TextStyle::tracked(BG, 1));
}

pub fn render_debug(fb: &mut Framebuffer2bpp, view: &DebugView) {
    fb.set_palette(MENU_PALETTE);
    let mut page_tag = StackBuf::<6>::new();
    page_tag.push_u32(u32::from(view.page as u8 + 1));
    page_tag.push_byte(b'/');
    page_tag.push_u32(u32::from(DebugPage::COUNT));

    match view.page {
        DebugPage::FactoryCal => draw_debug_factory_cal(fb, view, page_tag.as_bytes()),
        DebugPage::CurrentSense => draw_debug_current_sense(fb, view, page_tag.as_bytes()),
        DebugPage::LiveSensors => draw_debug_live_sensors(fb, view, page_tag.as_bytes()),
        DebugPage::SystemAndImu => draw_debug_imu_sys(fb, view, page_tag.as_bytes()),
    }
}

fn draw_debug_factory_cal(fb: &mut Framebuffer2bpp, view: &DebugView, tag: &[u8]) {
    draw_header_bar(fb, "TIP CAL", Some(tag));
    let mut row1 = StackBuf::<24>::new();
    row1.push_u32(u32::from(view.factory_cal.count_140));
    row1.push_str(" / ");
    row1.push_u32(u32::from(view.factory_cal.count_240));
    row1.push_str(" / ");
    row1.push_u32(u32::from(view.factory_cal.count_340));
    draw_bytes(
        fb,
        &SMALL_FONT,
        row1.as_bytes(),
        6,
        22,
        TextStyle::solid(INK),
    );
    let mode = if view.factory_cal.valid {
        "Factory 0x0801F800"
    } else {
        "Fallback curve"
    };
    draw_text(fb, &SMALL_FONT, mode, 6, 39, TextStyle::solid(ACCENT));
    let mut row3 = StackBuf::<24>::new();
    row3.push_str("CJC ");
    row3.push_u32(u32::from(view.cjc_offset_uv));
    row3.push_str("  100C ");
    row3.push_u32(u32::from(view.cal100_uv));
    draw_bytes(
        fb,
        &SMALL_FONT,
        row3.as_bytes(),
        6,
        58,
        TextStyle::solid(MUTED),
    );
}

fn draw_debug_current_sense(fb: &mut Framebuffer2bpp, view: &DebugView, tag: &[u8]) {
    draw_header_bar(fb, "I SENSE", Some(tag));
    let mut r1 = StackBuf::<24>::new();
    r1.push_str("OFF ");
    r1.push_u32(u32::from(view.current.off_mean));
    r1.push_str("  ON ");
    r1.push_u32(u32::from(view.current.on_mean));
    draw_bytes(fb, &SMALL_FONT, r1.as_bytes(), 6, 22, TextStyle::solid(INK));

    let mut r2 = StackBuf::<24>::new();
    r2.push_str("PK ");
    r2.push_u32(u32::from(view.current.peak));
    r2.push_str("  R ");
    r2.push_tenths(u32::from(view.resistance_x10), Some(CHAR_OMEGA));
    draw_bytes(
        fb,
        &SMALL_FONT,
        r2.as_bytes(),
        6,
        39,
        TextStyle::solid(ACCENT),
    );

    let mut r3 = StackBuf::<24>::new();
    r3.push_str("PWM ");
    r3.push_u32(u32::from(view.current.on_pwm_percent));
    r3.push_str("%  ");
    r3.push_tenths(u32::from(view.current.on_volts_x10), Some(b'V'));
    draw_bytes(
        fb,
        &SMALL_FONT,
        r3.as_bytes(),
        6,
        58,
        TextStyle::solid(MUTED),
    );
}

fn draw_debug_live_sensors(fb: &mut Framebuffer2bpp, view: &DebugView, tag: &[u8]) {
    draw_header_bar(fb, "SENSORS", Some(tag));
    let mut r1 = StackBuf::<24>::new();
    r1.push_str("RAW ");
    r1.push_u32(u32::from(view.raw_tip_12));
    r1.push_str("  ");
    r1.push_u32(view.raw_tip_uv);
    r1.push_str("uV");
    draw_bytes(fb, &SMALL_FONT, r1.as_bytes(), 6, 22, TextStyle::solid(INK));

    let mut r2 = StackBuf::<24>::new();
    r2.push_str("TIP ");
    r2.push_tenths(view.tip_temp_cx10.max(0) as u32, Some(b'C'));
    r2.push_str(" MCU ");
    r2.push_tenths(view.handle_temp_cx10.max(0) as u32, Some(b'C'));
    draw_bytes(
        fb,
        &SMALL_FONT,
        r2.as_bytes(),
        6,
        39,
        TextStyle::solid(ACCENT),
    );

    let mut r3 = StackBuf::<24>::new();
    r3.push_str("VIN ");
    r3.push_tenths(u32::from(view.vbus_x10), Some(b'V'));
    r3.push_str("  ");
    r3.push_tenths(u32::from(view.watts_x10), Some(b'W'));
    draw_bytes(
        fb,
        &SMALL_FONT,
        r3.as_bytes(),
        6,
        58,
        TextStyle::solid(MUTED),
    );
}

fn draw_debug_imu_sys(fb: &mut Framebuffer2bpp, view: &DebugView, tag: &[u8]) {
    draw_header_bar(fb, "IMU + SYS", Some(tag));
    let mut r1 = StackBuf::<26>::new();
    if view.accel_present {
        r1.push_i32(i32::from(view.accel.x));
        r1.push_byte(b' ');
        r1.push_i32(i32::from(view.accel.y));
        r1.push_byte(b' ');
        r1.push_i32(i32::from(view.accel.z));
    } else {
        r1.push_str("KXTJ3 MISSING");
    }
    draw_bytes(fb, &SMALL_FONT, r1.as_bytes(), 6, 22, TextStyle::solid(INK));

    let ori = match view.orientation {
        Orientation::RightHand => "RIGHT",
        Orientation::LeftHand => "LEFT",
        Orientation::Flat => "FLAT",
    };
    let mut r2 = StackBuf::<24>::new();
    r2.push_str("ORI ");
    r2.push_str(ori);
    r2.push_str("  GEN ");
    r2.push_u32(view.settings_gen);
    draw_bytes(
        fb,
        &SMALL_FONT,
        r2.as_bytes(),
        6,
        39,
        TextStyle::solid(ACCENT),
    );

    let mut r3 = StackBuf::<24>::new();
    r3.push_str("UP ");
    r3.push_u32(view.uptime_sec);
    r3.push_str("s ");
    if view.tip_shorted {
        r3.push_str("SHORT");
    } else if view.tip_open {
        r3.push_str("OPEN");
    } else {
        r3.push_str("OK");
    }
    draw_bytes(
        fb,
        &SMALL_FONT,
        r3.as_bytes(),
        6,
        58,
        TextStyle::solid(MUTED),
    );
}

pub fn render_warning(fb: &mut Framebuffer2bpp, kind: WarningKind) {
    match kind {
        WarningKind::Undervoltage {
            vbus_x10,
            min_vbus_x10,
        } => {
            fb.set_palette(WARN_PALETTE);
            draw_header_bar(fb, "LOW VOLTAGE", None);
            let mut r1 = StackBuf::<24>::new();
            r1.push_str("VIN ");
            r1.push_tenths(u32::from(vbus_x10), Some(b'V'));
            r1.push_str(" < ");
            r1.push_tenths(u32::from(min_vbus_x10), Some(b'V'));
            draw_bytes(fb, &SMALL_FONT, r1.as_bytes(), 6, 26, TextStyle::solid(INK));
            draw_text(
                fb,
                &SMALL_FONT,
                "Check supply or <9V opt",
                6,
                48,
                TextStyle::solid(MUTED),
            );
        }
        WarningKind::ThermalRunaway(fault) => {
            fb.set_palette(SHORT_PALETTE);
            draw_header_bar(fb, "THERMAL FAULT", None);
            let msg = match fault {
                RunawayFault::HeatingStalled => "No temp rise under power",
                RunawayFault::UncommandedRise => "Temp rising heater off",
            };
            draw_text(fb, &SMALL_FONT, msg, 6, 26, TextStyle::solid(INK));
            draw_text(
                fb,
                &SMALL_FONT,
                "HEATER OFF - PRESS OK",
                6,
                52,
                TextStyle::solid(ACCENT),
            );
        }
        WarningKind::SettingsReset => {
            fb.set_palette(MENU_PALETTE);
            draw_header_bar(fb, "DEFAULTS", None);
            draw_text(
                fb,
                &SMALL_FONT,
                "Settings initialized to",
                6,
                26,
                TextStyle::solid(INK),
            );
            draw_text(
                fb,
                &SMALL_FONT,
                "compiled defaults",
                6,
                44,
                TextStyle::solid(MUTED),
            );
        }
        WarningKind::AccelMissing => {
            fb.set_palette(WARN_PALETTE);
            draw_header_bar(fb, "NO IMU", None);
            draw_text(
                fb,
                &SMALL_FONT,
                "KXTJ3 not detected",
                6,
                26,
                TextStyle::solid(INK),
            );
            draw_text(
                fb,
                &SMALL_FONT,
                "Motion sleep disabled",
                6,
                44,
                TextStyle::solid(MUTED),
            );
        }
    }
}

pub fn render_bring_up(fb: &mut Framebuffer2bpp, view: &BringUpView) {
    fb.set_palette(READY_PALETTE);
    let mut up = StackBuf::<10>::new();
    up.push_u32(view.uptime_sec);
    up.push_byte(b's');
    draw_header_bar(fb, view.title, Some(up.as_bytes()));

    let mut r1 = StackBuf::<24>::new();
    r1.push_str("BTN ");
    r1.push_str(if (view.buttons_mask & 1) != 0 {
        "D"
    } else {
        "-"
    });
    r1.push_str(if (view.buttons_mask & 2) != 0 {
        "U"
    } else {
        "-"
    });
    r1.push_str(if (view.buttons_mask & 4) != 0 {
        "O"
    } else {
        "-"
    });
    r1.push_str("  BL ");
    r1.push_u32(u32::from(view.brightness_level));
    r1.push_str(" LED ");
    r1.push_u32(u32::from(view.button_light));
    draw_bytes(fb, &SMALL_FONT, r1.as_bytes(), 6, 22, TextStyle::solid(INK));

    let mut r2 = StackBuf::<24>::new();
    r2.push_str("VIN ");
    r2.push_tenths(u32::from(view.vbus_x10), Some(b'V'));
    r2.push_str("  RAW ");
    r2.push_u32(u32::from(view.tip_raw_12));
    draw_bytes(
        fb,
        &SMALL_FONT,
        r2.as_bytes(),
        6,
        40,
        TextStyle::solid(ACCENT),
    );

    let mut r3 = StackBuf::<24>::new();
    r3.push_str("MCU ");
    r3.push_tenths(view.handle_cx10.max(0) as u32, Some(b'C'));
    r3.push_str("  PA8=0V");
    draw_bytes(
        fb,
        &SMALL_FONT,
        r3.as_bytes(),
        6,
        58,
        TextStyle::solid(MUTED),
    );
}

fn draw_header_bar(fb: &mut Framebuffer2bpp, title: &str, right_tag: Option<&[u8]>) {
    let tw = measure_text(&BADGE_FONT, title, 1);
    let bw = (tw + 10) as u8;
    fb.fill_round_rect(4, 3, bw, 13, ACCENT);
    draw_text(
        fb,
        &BADGE_FONT,
        title,
        4 + i16::from(bw - tw as u8) / 2,
        3,
        TextStyle::tracked(BG, 1),
    );
    if let Some(tag) = right_tag {
        let rw = measure_bytes(&BADGE_FONT, tag, 1);
        draw_bytes(
            fb,
            &BADGE_FONT,
            tag,
            156 - rw as i16,
            3,
            TextStyle::tracked(MUTED, 1),
        );
    }
    fb.draw_h_stipple(4, 156, 18, MUTED);
}

fn draw_progress_bar(fb: &mut Framebuffer2bpp, done: u8, total: u8) {
    fb.stroke_round_rect(6, 54, 148, 12, MUTED);
    let fill = if total == 0 {
        0
    } else {
        ((u16::from(done.min(total)) * 144) / u16::from(total)) as u8
    };
    if fill > 0 {
        fb.fill_rect(8, 56, fill, 8, ACCENT);
    }
}

fn draw_yes_no_footer(fb: &mut Framebuffer2bpp) {
    fb.draw_h_stipple(4, 156, 62, MUTED);
    draw_text(fb, &BADGE_FONT, "NO", 16, 65, TextStyle::tracked(MUTED, 1));
    draw_text(fb, &BADGE_FONT, "NO", 64, 65, TextStyle::tracked(MUTED, 1));
    fb.fill_round_rect(108, 65, 48, 12, ACCENT);
    draw_text(fb, &BADGE_FONT, "YES", 120, 65, TextStyle::tracked(BG, 1));
}
