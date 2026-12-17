//! 2bpp graphic card-deck Settings menu renderer.

use iron_core::view::{SettingCategory, SettingControl, SettingsView};

use crate::font::{StackBuf, TextStyle, draw_bytes, draw_text, measure_bytes, measure_text};
use crate::framebuffer::{
    ACCENT, BG, Framebuffer2bpp, INK, MENU_PALETTE, MUTED, WARN_PALETTE, palette_with_accent,
};
use crate::manrope_data::{BADGE_FONT, MID_FONT, SMALL_FONT};

pub fn render_settings(fb: &mut Framebuffer2bpp, view: &SettingsView) {
    match *view {
        SettingsView::Category {
            category,
            pos,
            total,
            accent,
        } => {
            fb.set_palette(palette_with_accent(MENU_PALETTE, accent));
            draw_menu_header(fb, "SETTINGS", pos, total, false);
            draw_group_icon(fb, category, 6, 28);
            draw_text(
                fb,
                &MID_FONT,
                category.title(),
                35,
                22,
                TextStyle::aa(INK, MUTED),
            );
            draw_text(
                fb,
                &SMALL_FONT,
                category.subtitle(),
                35,
                44,
                TextStyle::solid(MUTED),
            );
            draw_menu_footer(fb, "OPEN", false, total > 1);
        }
        SettingsView::Item {
            category,
            id: _,
            label,
            control,
            pos,
            total,
            editing,
            accent,
        } => {
            let alert = matches!(control, SettingControl::Action { alert: true, .. });
            let pal = if alert {
                WARN_PALETTE
            } else {
                palette_with_accent(MENU_PALETTE, accent)
            };
            fb.set_palette(pal);
            let pill = if editing { "EDITING" } else { category.pill() };
            draw_menu_header(fb, pill, pos, total, editing);

            match control {
                SettingControl::Numeric {
                    value_x10,
                    is_tenths,
                    is_off,
                    unit,
                    bar_filled,
                } => draw_numeric_deck(
                    fb,
                    label,
                    (value_x10, is_tenths, is_off, unit, bar_filled),
                    editing,
                ),
                SettingControl::Choice {
                    value_label,
                    count,
                    active,
                } => draw_choice_deck(fb, label, value_label, (count, active), editing),
                SettingControl::Toggle { detail, on } => {
                    draw_toggle_deck(fb, label, detail, on, editing);
                }
                SettingControl::Action { detail, .. } => draw_action_deck(fb, label, detail),
            }

            let ok_label = match control {
                SettingControl::Action { .. } => "RUN",
                SettingControl::Toggle { .. } => "SET",
                SettingControl::Numeric { .. } | SettingControl::Choice { .. } => "EDIT",
            };
            draw_menu_footer(fb, ok_label, editing, total > 1);
        }
    }
}

fn draw_menu_header(fb: &mut Framebuffer2bpp, pill: &str, pos: u8, total: u8, editing: bool) {
    let tw = measure_text(&BADGE_FONT, pill, 1);
    let bw = (tw + 10) as u8;
    let tx = 4 + i16::from(bw - tw as u8) / 2;
    if editing {
        fb.fill_round_rect(4, 3, bw, 13, ACCENT);
        draw_text(fb, &BADGE_FONT, pill, tx, 3, TextStyle::tracked(BG, 1));
    } else {
        fb.stroke_round_rect(4, 3, bw, 13, ACCENT);
        draw_text(fb, &BADGE_FONT, pill, tx, 3, TextStyle::tracked(ACCENT, 1));
    }
    let mut ibuf = StackBuf::<8>::new();
    ibuf.push_u32(u32::from(pos));
    ibuf.push_byte(b'/');
    ibuf.push_u32(u32::from(total));
    let iw = measure_bytes(&BADGE_FONT, ibuf.as_bytes(), 1);
    draw_bytes(
        fb,
        &BADGE_FONT,
        ibuf.as_bytes(),
        156 - iw as i16,
        3,
        TextStyle::tracked(MUTED, 1),
    );
    fb.draw_h_stipple(4, 156, 18, MUTED);
}

fn draw_menu_footer(fb: &mut Framebuffer2bpp, ok_label: &str, editing: bool, has_nav: bool) {
    fb.draw_h_stipple(4, 156, 62, MUTED);
    if editing {
        fb.stroke_round_rect(6, 65, 42, 12, MUTED);
        let lw = measure_text(&BADGE_FONT, "-", 0);
        draw_text(
            fb,
            &BADGE_FONT,
            "-",
            27 - (lw as i16) / 2,
            65,
            TextStyle::solid(INK),
        );
        fb.stroke_round_rect(54, 65, 42, 12, MUTED);
        let mw = measure_text(&BADGE_FONT, "+", 0);
        draw_text(
            fb,
            &BADGE_FONT,
            "+",
            75 - (mw as i16) / 2,
            65,
            TextStyle::solid(INK),
        );
        fb.fill_round_rect(104, 65, 52, 12, ACCENT);
        let rw = measure_text(&BADGE_FONT, "SAVE", 1);
        draw_text(
            fb,
            &BADGE_FONT,
            "SAVE",
            130 - (rw as i16) / 2,
            65,
            TextStyle::tracked(BG, 1),
        );
    } else {
        if has_nav {
            draw_text(fb, &BADGE_FONT, "NEXT", 8, 65, TextStyle::tracked(MUTED, 1));
            draw_text(
                fb,
                &BADGE_FONT,
                "PREV",
                56,
                65,
                TextStyle::tracked(MUTED, 1),
            );
        }
        fb.stroke_round_rect(108, 65, 48, 12, ACCENT);
        let rw = measure_text(&BADGE_FONT, ok_label, 1);
        draw_text(
            fb,
            &BADGE_FONT,
            ok_label,
            132 - (rw as i16) / 2,
            65,
            TextStyle::tracked(ACCENT, 1),
        );
    }
}

fn draw_numeric_deck(
    fb: &mut Framebuffer2bpp,
    label: &str,
    spec: (u16, bool, bool, &str, u8),
    editing: bool,
) {
    let (value_x10, is_tenths, is_off, unit, bar_filled) = spec;
    let mut vbuf = StackBuf::<16>::new();
    if is_off {
        vbuf.push_str("Off");
    } else if is_tenths {
        vbuf.push_tenths(u32::from(value_x10), None);
        vbuf.push_str(unit);
    } else {
        vbuf.push_u32(u32::from(value_x10));
        vbuf.push_str(unit);
    }

    if editing {
        let lw = measure_text(&SMALL_FONT, label, 0);
        draw_text(
            fb,
            &SMALL_FONT,
            label,
            80 - (lw as i16) / 2,
            20,
            TextStyle::solid(MUTED),
        );
        fb.stroke_round_rect(28, 35, 104, 24, ACCENT);
        draw_chevron(fb, 16, 44, -1, ACCENT);
        draw_chevron(fb, 140, 44, 1, ACCENT);
        let vw = measure_bytes(&MID_FONT, vbuf.as_bytes(), 0);
        draw_bytes(
            fb,
            &MID_FONT,
            vbuf.as_bytes(),
            80 - (vw as i16) / 2,
            36,
            TextStyle::aa(INK, MUTED),
        );
        return;
    }
    draw_text(fb, &SMALL_FONT, label, 6, 21, TextStyle::solid(MUTED));
    draw_bytes(
        fb,
        &MID_FONT,
        vbuf.as_bytes(),
        6,
        36,
        TextStyle::aa(INK, MUTED),
    );
    for i in 0..10u8 {
        let sx = 94 + i * 6;
        if i < bar_filled {
            fb.fill_rect(sx, 43, 4, 8, ACCENT);
        } else {
            fb.fill_rect(sx, 47, 4, 4, MUTED);
        }
    }
}

fn draw_choice_deck(
    fb: &mut Framebuffer2bpp,
    label: &str,
    value_label: &str,
    dots: (u8, u8),
    editing: bool,
) {
    let (count, active) = dots;
    if editing {
        let lw = measure_text(&SMALL_FONT, label, 0);
        draw_text(
            fb,
            &SMALL_FONT,
            label,
            80 - (lw as i16) / 2,
            20,
            TextStyle::solid(MUTED),
        );
        fb.stroke_round_rect(24, 35, 112, 24, ACCENT);
        draw_chevron(fb, 12, 44, -1, ACCENT);
        draw_chevron(fb, 144, 44, 1, ACCENT);
        let vw = measure_text(&MID_FONT, value_label, 0);
        draw_text(
            fb,
            &MID_FONT,
            value_label,
            80 - (vw as i16) / 2,
            36,
            TextStyle::aa(INK, MUTED),
        );
        return;
    }
    draw_text(fb, &SMALL_FONT, label, 6, 21, TextStyle::solid(MUTED));
    draw_text(fb, &MID_FONT, value_label, 6, 36, TextStyle::aa(INK, MUTED));
    draw_choice_dots(fb, 132, 46, count, active);
}

fn draw_toggle_deck(fb: &mut Framebuffer2bpp, label: &str, detail: &str, on: bool, editing: bool) {
    draw_text(fb, &MID_FONT, label, 6, 22, TextStyle::aa(INK, MUTED));
    draw_text(fb, &SMALL_FONT, detail, 6, 44, TextStyle::solid(MUTED));
    if on {
        fb.fill_round_rect(118, 28, 36, 16, ACCENT);
        fb.fill_round_rect(140, 30, 12, 12, BG);
    } else {
        fb.stroke_round_rect(118, 28, 36, 16, MUTED);
        fb.fill_round_rect(120, 30, 12, 12, MUTED);
    }
    let state = if on { "ON" } else { "OFF" };
    let sw = measure_text(&BADGE_FONT, state, 1);
    let col = if on || editing { ACCENT } else { MUTED };
    draw_text(
        fb,
        &BADGE_FONT,
        state,
        136 - (sw as i16) / 2,
        47,
        TextStyle::tracked(col, 1),
    );
}

fn draw_action_deck(fb: &mut Framebuffer2bpp, label: &str, detail: &str) {
    draw_text(fb, &MID_FONT, label, 6, 22, TextStyle::aa(INK, MUTED));
    draw_text(fb, &SMALL_FONT, detail, 6, 44, TextStyle::solid(MUTED));
}

fn draw_chevron(fb: &mut Framebuffer2bpp, x: u8, y: u8, dir: i8, color: u8) {
    for k in 0..4u8 {
        let px = x + if dir < 0 { 3 - k } else { k };
        fb.set_pixel(px, y + k, color);
        fb.set_pixel(px, y + 6 - k, color);
    }
}

fn draw_choice_dots(fb: &mut Framebuffer2bpp, cx: u8, y: u8, count: u8, active: u8) {
    if count == 0 || count > 9 {
        return;
    }
    let step = if count > 5 { 6 } else { 8 };
    let total_w = (count - 1) * step + 5;
    let sx = cx.saturating_sub(total_w / 2);
    for i in 0..count {
        if i == active {
            fb.fill_rect(sx + i * step, y, 5, 3, ACCENT);
        } else {
            fb.fill_rect(sx + i * step + 1, y + 1, 3, 2, MUTED);
        }
    }
}

fn draw_group_icon(fb: &mut Framebuffer2bpp, category: SettingCategory, x: u8, y: u8) {
    fb.stroke_round_rect(x, y, 22, 22, MUTED);
    match category {
        SettingCategory::Power => {
            fb.fill_rect(x + 10, y + 4, 4, 3, ACCENT);
            fb.fill_rect(x + 8, y + 7, 5, 3, ACCENT);
            fb.fill_rect(x + 6, y + 10, 10, 2, INK);
            fb.fill_rect(x + 9, y + 12, 5, 3, ACCENT);
            fb.fill_rect(x + 8, y + 15, 3, 3, ACCENT);
        }
        SettingCategory::Soldering => {
            for k in 0..12u8 {
                let col = if k >= 7 { ACCENT } else { INK };
                fb.fill_rect(x + 5 + k, y + 16 - k, 2, 2, col);
            }
            fb.fill_rect(x + 4, y + 17, 2, 1, INK);
        }
        SettingCategory::Sleep => {
            fb.fill_round_rect(x + 5, y + 5, 12, 12, ACCENT);
            fb.fill_round_rect(x + 9, y + 4, 10, 10, BG);
        }
        SettingCategory::Interface => {
            fb.fill_rect(x + 5, y + 7, 12, 2, MUTED);
            fb.fill_rect(x + 7, y + 5, 4, 6, ACCENT);
            fb.fill_rect(x + 5, y + 14, 12, 2, MUTED);
            fb.fill_rect(x + 12, y + 12, 4, 6, INK);
        }
        SettingCategory::Advanced => {
            fb.stroke_round_rect(x + 5, y + 5, 12, 12, INK);
            fb.fill_round_rect(x + 9, y + 9, 4, 4, ACCENT);
            fb.fill_rect(x + 10, y + 3, 2, 2, MUTED);
            fb.fill_rect(x + 10, y + 17, 2, 2, MUTED);
            fb.fill_rect(x + 3, y + 10, 2, 2, MUTED);
            fb.fill_rect(x + 17, y + 10, 2, 2, MUTED);
        }
    }
}
