//! Primary card-theme renderers for Home, Soldering, and Sleep screens.

use iron_core::view::{HomeTipStatus, HomeView, LockBanner, SleepView, SolderingView};

use crate::font::{
    CHAR_OMEGA, HERO_ADVANCE, StackBuf, TextStyle, draw_bytes, draw_hero_digit, draw_text,
    measure_bytes, measure_text,
};
use crate::framebuffer::{
    ACCENT, BG, BOOST_PALETTE, Framebuffer2bpp, INK, MUTED, NO_TIP_PALETTE, READY_PALETTE,
    SHORT_PALETTE, SLEEP_PALETTE, SOLDER_PALETTE, palette_with_accent,
};
use crate::manrope_data::{BADGE_FONT, MID_FONT, SMALL_FONT};

pub fn render_home(fb: &mut Framebuffer2bpp, view: &HomeView) {
    match view.status {
        HomeTipStatus::NoTip { anim_ms } => draw_no_tip(fb, view.vbus_x10, anim_ms),
        HomeTipStatus::Shorted => draw_tip_short(fb, view.vbus_x10),
        HomeTipStatus::Ready {
            temp_display,
            set_temp,
            resistance_x10,
            needs_cal,
        } => {
            fb.set_palette(palette_with_accent(READY_PALETTE, view.accent));
            draw_top_strip(fb, "READY", view.vbus_x10, Some(resistance_x10), None);
            draw_card_temperature(fb, temp_display, MUTED);
            let sub = if needs_cal { "NO CAL" } else { "OK HEAT" };
            draw_right_target_column(fb, "SET", set_temp, sub);
            draw_segmented_power_bar(fb, 0, 100, false);
        }
    }
}

pub fn render_soldering(fb: &mut Framebuffer2bpp, view: &SolderingView) {
    if view.shorted {
        draw_tip_short(fb, view.vbus_x10);
        return;
    }
    let base_pal = if view.boost_active {
        BOOST_PALETTE
    } else {
        SOLDER_PALETTE
    };
    fb.set_palette(palette_with_accent(base_pal, view.accent));
    let badge = if view.boost_active { "BOOST" } else { "HEAT" };
    draw_top_strip(fb, badge, view.vbus_x10, Some(view.resistance_x10), None);

    if view.lock_banner != LockBanner::None {
        let msg = match view.lock_banner {
            LockBanner::Locked => "KEYS LOCKED",
            LockBanner::Locking => "LOCKING KEYS",
            LockBanner::Unlocking => "UNLOCKING",
            LockBanner::None => "",
        };
        let w = measure_text(&MID_FONT, msg, 0);
        draw_text(
            fb,
            &MID_FONT,
            msg,
            80 - (w as i16) / 2,
            32,
            TextStyle::aa(INK, MUTED),
        );
        draw_segmented_power_bar(fb, view.watts_x10, view.power_limit_w, true);
        return;
    }

    draw_card_temperature(fb, view.temp_display, ACCENT);
    let mut delta_buf = StackBuf::<8>::new();
    let sub: &str = if view.boost_active {
        if view.target_temp > view.base_temp {
            delta_buf.push_byte(b'+');
            delta_buf.push_u32(u32::from(view.target_temp - view.base_temp));
            core::str::from_utf8(delta_buf.as_bytes()).unwrap_or("MAX")
        } else {
            "MAX"
        }
    } else if view.holding {
        "HOLD"
    } else {
        "HEAT"
    };
    let col_label = if view.boost_active { "BOOST" } else { "SET" };
    draw_right_target_column(fb, col_label, view.target_temp, sub);
    draw_segmented_power_bar(fb, view.watts_x10, view.power_limit_w, true);
}

pub fn render_sleep(fb: &mut Framebuffer2bpp, view: &SleepView) {
    if view.shorted {
        draw_tip_short(fb, view.vbus_x10);
        return;
    }
    fb.set_palette(palette_with_accent(SLEEP_PALETTE, view.accent));
    let badge = if view.hibernating { "IDLE" } else { "SLEEP" };
    draw_top_strip(fb, badge, view.vbus_x10, Some(view.resistance_x10), None);
    draw_card_temperature(fb, view.temp_display, MUTED);
    draw_right_target_column(fb, "IDLE", view.sleep_target, "ZZZ");
    draw_segmented_power_bar(fb, view.watts_x10, view.power_limit_w, !view.hibernating);
}

fn draw_top_strip(
    fb: &mut Framebuffer2bpp,
    badge: &str,
    vbus_x10: u16,
    resistance_x10: Option<u8>,
    override_right: Option<&[u8]>,
) {
    let badge_w = measure_text(&BADGE_FONT, badge, 1);
    let pill_w = (badge_w + 10) as u8;
    fb.fill_round_rect(4, 3, pill_w, 13, ACCENT);
    draw_text(
        fb,
        &BADGE_FONT,
        badge,
        4 + i16::from(pill_w - badge_w as u8) / 2,
        3,
        TextStyle::tracked(BG, 1),
    );

    let mut right_x = 156i16;
    if let Some(custom) = override_right {
        let rw = measure_bytes(&SMALL_FONT, custom, 0);
        right_x -= rw as i16;
        draw_bytes(fb, &SMALL_FONT, custom, right_x, 2, TextStyle::solid(MUTED));
        right_x -= 5;
        fb.fill_rect(right_x as u8, 6, 1, 7, MUTED);
        right_x -= 4;
    } else if let Some(r_x10) = resistance_x10 {
        let mut rbuf = StackBuf::<10>::new();
        rbuf.push_tenths(u32::from(r_x10), Some(CHAR_OMEGA));
        let rw = measure_bytes(&SMALL_FONT, rbuf.as_bytes(), 0);
        right_x -= rw as i16;
        draw_bytes(
            fb,
            &SMALL_FONT,
            rbuf.as_bytes(),
            right_x,
            2,
            TextStyle::solid(MUTED),
        );
        right_x -= 5;
        fb.fill_rect(right_x as u8, 6, 1, 7, MUTED);
        right_x -= 4;
    }

    let mut vbuf = StackBuf::<10>::new();
    vbuf.push_tenths(u32::from(vbus_x10), Some(b'V'));
    let vw = measure_bytes(&SMALL_FONT, vbuf.as_bytes(), 0);
    draw_bytes(
        fb,
        &SMALL_FONT,
        vbuf.as_bytes(),
        right_x - vw as i16,
        2,
        TextStyle::solid(INK),
    );
    fb.draw_h_stipple(4, 156, 18, MUTED);
}

fn draw_card_temperature(fb: &mut Framebuffer2bpp, temp: u16, ring_color: u8) {
    let clamped = temp.min(999);
    let digits = [
        (clamped / 100 % 10) as u8,
        (clamped / 10 % 10) as u8,
        (clamped % 10) as u8,
    ];
    let mut x = 6i16;
    let mut started = false;
    for (idx, &d) in digits.iter().enumerate() {
        if idx < 2 && !started && d == 0 {
            continue;
        }
        started = true;
        draw_hero_digit(fb, d, x, 24, INK, MUTED);
        x += i16::from(HERO_ADVANCE);
    }
    fb.draw_deg_ring_large((x + 3) as u8, 26, ring_color);
}

fn draw_right_target_column(fb: &mut Framebuffer2bpp, label: &str, target: u16, sub_note: &str) {
    fb.draw_v_stipple(102, 22, 62, MUTED);
    draw_text(
        fb,
        &BADGE_FONT,
        label,
        108,
        21,
        TextStyle::tracked(MUTED, 1),
    );
    let mut tbuf = StackBuf::<6>::new();
    tbuf.push_u32(u32::from(target));
    let end_x = draw_bytes(
        fb,
        &MID_FONT,
        tbuf.as_bytes(),
        108,
        32,
        TextStyle::solid(ACCENT),
    );
    fb.draw_deg_ring_small((end_x + 2) as u8, 35, ACCENT);
    draw_text(
        fb,
        &BADGE_FONT,
        sub_note,
        108,
        52,
        TextStyle::tracked(MUTED, 1),
    );
}

fn draw_segmented_power_bar(
    fb: &mut Framebuffer2bpp,
    watts_x10: u16,
    power_limit_w: u8,
    active: bool,
) {
    let limit = if power_limit_w == 0 {
        1000u32
    } else {
        u32::from(power_limit_w) * 10
    };
    let clamped = u32::from(watts_x10).min(limit);
    let lit = if active {
        ((clamped * 19 + limit / 2) / limit) as u8
    } else {
        0
    };
    for i in 0..19u8 {
        let sx = 4 + i * 6;
        if i < lit {
            fb.fill_rect(sx, 68, 5, 7, ACCENT);
        } else {
            fb.fill_rect(sx, 73, 5, 2, MUTED);
        }
    }
    let display_w = if active {
        (u32::from(watts_x10) + 5) / 10
    } else {
        0
    };
    let mut wbuf = StackBuf::<8>::new();
    wbuf.push_u32(display_w);
    wbuf.push_byte(b'W');
    let ww = measure_bytes(&SMALL_FONT, wbuf.as_bytes(), 0);
    let color = if active && display_w > 0 { INK } else { MUTED };
    draw_bytes(
        fb,
        &SMALL_FONT,
        wbuf.as_bytes(),
        156 - ww as i16,
        64,
        TextStyle::solid(color),
    );
}

fn draw_no_tip(fb: &mut Framebuffer2bpp, vbus_x10: u16, anim_ms: u32) {
    fb.set_palette(NO_TIP_PALETTE);
    draw_top_strip(fb, "NO TIP", vbus_x10, None, None);

    let t = anim_ms % 1_600;
    let gap = if t < 1_000 {
        (18 - (18 * t) / 1_000) as u8
    } else {
        0
    };
    fb.fill_round_rect(96, 29, 54, 18, MUTED);
    fb.fill_rect(88, 32, 8, 12, MUTED);
    for rx in (110..=131).step_by(7) {
        fb.fill_rect(rx as u8, 33, 2, 10, BG);
    }
    let x = 34 - gap;
    fb.fill_rect(x, 37, 6, 2, INK);
    fb.fill_rect(x + 6, 36, 9, 4, INK);
    fb.fill_rect(x + 15, 35, 43, 6, INK);
    fb.fill_rect(x + 46, 35, 2, 6, BG);
    fb.fill_rect(x + 52, 35, 2, 6, BG);
    if gap == 0 {
        fb.fill_rect(88, 31, 2, 14, ACCENT);
    }

    fb.draw_h_stipple(4, 156, 61, MUTED);
    draw_text(
        fb,
        &SMALL_FONT,
        "INSERT C245 TIP",
        4,
        63,
        TextStyle::tracked(MUTED, 1),
    );
    let ww = measure_text(&SMALL_FONT, "0W", 0);
    draw_text(
        fb,
        &SMALL_FONT,
        "0W",
        156 - ww as i16,
        63,
        TextStyle::solid(MUTED),
    );
}

fn draw_tip_short(fb: &mut Framebuffer2bpp, vbus_x10: u16) {
    fb.set_palette(SHORT_PALETTE);
    let short_ohms = [b'<', b'1', b'.', b'2', CHAR_OMEGA];
    draw_top_strip(fb, "SHORT", vbus_x10, None, Some(&short_ohms));

    for dy in 0..26u8 {
        let half = (i16::from(dy) * 15) / 25;
        for dx in -half..=half {
            if dx <= -half + 2 || dx >= half - 2 || dy >= 23 {
                fb.set_pixel((24 + dx) as u8, 26 + dy, ACCENT);
            }
        }
    }
    fb.fill_rect(23, 34, 3, 9, INK);
    fb.fill_rect(23, 45, 3, 3, INK);
    draw_text(
        fb,
        &MID_FONT,
        "TIP SHORT",
        48,
        22,
        TextStyle::aa(INK, MUTED),
    );
    draw_text(
        fb,
        &SMALL_FONT,
        "CHANGE TIP",
        48,
        43,
        TextStyle::tracked(ACCENT, 1),
    );
    fb.draw_h_stipple(4, 156, 61, MUTED);
    draw_text(
        fb,
        &SMALL_FONT,
        "HEATER LOCKED",
        4,
        63,
        TextStyle::tracked(MUTED, 1),
    );
    let ww = measure_text(&SMALL_FONT, "0W", 0);
    draw_text(
        fb,
        &SMALL_FONT,
        "0W",
        156 - ww as i16,
        63,
        TextStyle::solid(ACCENT),
    );
}
