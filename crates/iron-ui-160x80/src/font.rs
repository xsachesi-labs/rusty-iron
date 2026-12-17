//! Manrope font metrics, 1bpp/2bpp glyph blitting, and stack-only integer formatting.

use crate::framebuffer::{Framebuffer2bpp, HEIGHT, WIDTH};
use crate::manrope_data::HERO_DIGITS;

pub const CHAR_OMEGA: u8 = 0x7F;
pub const CHAR_DEGREE: u8 = 0x80;

pub const HERO_WIDTH: u8 = 24;
pub const HERO_HEIGHT: u8 = 34;
pub const HERO_ADVANCE: u8 = 25;
pub const HERO_STRIDE: usize = 204;

#[derive(Debug, Clone, Copy)]
pub struct GlyphMeta {
    pub offset: u16,
    pub width: u8,
    pub height: u8,
    pub x_offset: i8,
    pub y_offset: i8,
    pub advance: u8,
}

#[derive(Debug, Clone, Copy)]
pub struct Font {
    pub first_char: u8,
    pub last_char: u8,
    pub line_height: u8,
    pub is_2bpp: bool,
    pub meta: &'static [GlyphMeta],
    pub data: &'static [u8],
}

#[derive(Debug, Clone, Copy)]
pub struct TextStyle {
    pub fg: u8,
    pub aa: u8,
    pub tracking: u8,
}

impl TextStyle {
    pub const fn solid(fg: u8) -> Self {
        Self {
            fg,
            aa: 0,
            tracking: 0,
        }
    }

    pub const fn aa(fg: u8, aa: u8) -> Self {
        Self {
            fg,
            aa,
            tracking: 0,
        }
    }

    pub const fn tracked(fg: u8, tracking: u8) -> Self {
        Self {
            fg,
            aa: 0,
            tracking,
        }
    }
}

fn lookup_glyph(font: &Font, mut ch: u8) -> Option<&'static GlyphMeta> {
    if ch < font.first_char || ch > font.last_char {
        if ch.is_ascii_lowercase() && font.last_char == b'Z' {
            ch = ch.to_ascii_uppercase();
        } else {
            return None;
        }
    }
    font.meta.get(usize::from(ch - font.first_char))
}

pub fn measure_bytes(font: &Font, bytes: &[u8], tracking: u8) -> u16 {
    let mut width = 0u16;
    for (idx, &b) in bytes.iter().enumerate() {
        if let Some(g) = lookup_glyph(font, b) {
            width += u16::from(g.advance);
            if idx + 1 < bytes.len() {
                width += u16::from(tracking);
            }
        }
    }
    width
}

pub fn measure_text(font: &Font, text: &str, tracking: u8) -> u16 {
    measure_bytes(font, text.as_bytes(), tracking)
}

pub fn draw_bytes(
    fb: &mut Framebuffer2bpp,
    font: &Font,
    bytes: &[u8],
    x: i16,
    y: i16,
    style: TextStyle,
) -> i16 {
    let mut cx = x;
    for (idx, &b) in bytes.iter().enumerate() {
        let Some(g) = lookup_glyph(font, b) else {
            continue;
        };
        if g.width > 0 && g.height > 0 {
            let start = usize::from(g.offset);
            let gx = cx + i16::from(g.x_offset);
            let gy = y + i16::from(g.y_offset);
            if let Some(glyph_data) = font.data.get(start..) {
                if font.is_2bpp {
                    blit_2bpp(fb, glyph_data, (g.width, g.height), (gx, gy), style);
                } else {
                    blit_1bpp(fb, glyph_data, (g.width, g.height), (gx, gy), style.fg);
                }
            }
        }
        cx += i16::from(g.advance);
        if idx + 1 < bytes.len() {
            cx += i16::from(style.tracking);
        }
    }
    cx
}

pub fn draw_text(
    fb: &mut Framebuffer2bpp,
    font: &Font,
    text: &str,
    x: i16,
    y: i16,
    style: TextStyle,
) -> i16 {
    draw_bytes(fb, font, text.as_bytes(), x, y, style)
}

pub fn draw_hero_digit(fb: &mut Framebuffer2bpp, digit: u8, x: i16, y: i16, fg: u8, aa: u8) {
    if usize::from(digit) >= HERO_DIGITS.len() {
        return;
    }
    blit_2bpp(
        fb,
        &HERO_DIGITS[usize::from(digit)],
        (HERO_WIDTH, HERO_HEIGHT),
        (x, y),
        TextStyle::aa(fg, aa),
    );
}

fn blit_1bpp(
    fb: &mut Framebuffer2bpp,
    data: &[u8],
    size: (u8, u8),
    origin: (i16, i16),
    fg_color: u8,
) {
    let (w, h) = size;
    let (x0, y0) = origin;
    let row_bytes = usize::from(w.div_ceil(8));
    for r in 0..usize::from(h) {
        let py = y0 + r as i16;
        if py < 0 || py >= HEIGHT as i16 {
            continue;
        }
        let Some(row) = data.get(r * row_bytes..) else {
            break;
        };
        for c in 0..usize::from(w) {
            let px = x0 + c as i16;
            if px < 0 || px >= WIDTH as i16 {
                continue;
            }
            if let Some(&byte) = row.get(c >> 3)
                && (byte & (1u8 << (c & 7))) != 0
            {
                fb.set_pixel(px as u8, py as u8, fg_color);
            }
        }
    }
}

fn blit_2bpp(
    fb: &mut Framebuffer2bpp,
    data: &[u8],
    size: (u8, u8),
    origin: (i16, i16),
    style: TextStyle,
) {
    let (w, h) = size;
    let (x0, y0) = origin;
    let row_bytes = usize::from(w.div_ceil(4));
    for r in 0..usize::from(h) {
        let py = y0 + r as i16;
        if py < 0 || py >= HEIGHT as i16 {
            continue;
        }
        let Some(row) = data.get(r * row_bytes..) else {
            break;
        };
        for c in 0..usize::from(w) {
            let px = x0 + c as i16;
            if px < 0 || px >= WIDTH as i16 {
                continue;
            }
            let Some(&byte) = row.get(c >> 2) else {
                break;
            };
            let val = (byte >> ((c & 3) * 2)) & 0x03;
            if val == 2 {
                fb.set_pixel(px as u8, py as u8, style.fg);
            } else if val == 1 && style.aa != 0 {
                fb.set_pixel(px as u8, py as u8, style.aa);
            }
        }
    }
}

/// Fixed-capacity ASCII/glyph byte buffer avoiding `core::fmt` flash overhead on Cortex-M.
#[derive(Debug, Clone, Copy)]
pub struct StackBuf<const N: usize> {
    data: [u8; N],
    len: usize,
}

impl<const N: usize> Default for StackBuf<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> StackBuf<N> {
    pub const fn new() -> Self {
        Self {
            data: [0; N],
            len: 0,
        }
    }

    pub fn as_bytes(&self) -> &[u8] {
        self.data.get(..self.len).unwrap_or(&self.data)
    }

    #[inline]
    pub fn push_byte(&mut self, b: u8) {
        push_byte_into(&mut self.data, &mut self.len, b);
    }

    #[inline]
    pub fn push_str(&mut self, s: &str) {
        push_str_into(&mut self.data, &mut self.len, s);
    }

    #[inline]
    pub fn push_u32(&mut self, val: u32) {
        push_u32_into(&mut self.data, &mut self.len, val);
    }

    #[inline]
    pub fn push_i32(&mut self, val: i32) {
        push_i32_into(&mut self.data, &mut self.len, val);
    }

    #[inline]
    pub fn push_tenths(&mut self, tenths: u32, suffix: Option<u8>) {
        push_tenths_into(&mut self.data, &mut self.len, tenths, suffix);
    }
}

fn push_byte_into(buf: &mut [u8], len: &mut usize, b: u8) {
    if let Some(slot) = buf.get_mut(*len) {
        *slot = b;
        *len += 1;
    }
}

fn push_str_into(buf: &mut [u8], len: &mut usize, s: &str) {
    for &b in s.as_bytes() {
        push_byte_into(buf, len, b);
    }
}

fn push_u32_into(buf: &mut [u8], len: &mut usize, mut val: u32) {
    let mut rev = [0u8; 10];
    let mut n = 0usize;
    while let Some(slot) = rev.get_mut(n) {
        *slot = b'0' + (val % 10) as u8;
        val /= 10;
        n += 1;
        if val == 0 {
            break;
        }
    }
    while n > 0 {
        n -= 1;
        if let Some(&digit) = rev.get(n) {
            push_byte_into(buf, len, digit);
        }
    }
}

fn push_i32_into(buf: &mut [u8], len: &mut usize, val: i32) {
    if val < 0 {
        push_byte_into(buf, len, b'-');
        push_u32_into(buf, len, val.unsigned_abs());
    } else {
        push_u32_into(buf, len, val as u32);
    }
}

fn push_tenths_into(buf: &mut [u8], len: &mut usize, tenths: u32, suffix: Option<u8>) {
    push_u32_into(buf, len, tenths / 10);
    push_byte_into(buf, len, b'.');
    push_byte_into(buf, len, b'0' + (tenths % 10) as u8);
    if let Some(s) = suffix {
        push_byte_into(buf, len, s);
    }
}
