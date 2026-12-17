//! 160x80 2bpp framebuffer with shadow diffing and dirty-column RGB565 flushing.

use iron_core::hardware::DisplaySink;
use iron_core::settings::AccentChoice;

pub const WIDTH: usize = 160;
pub const HEIGHT: usize = 80;
pub const ROW_BYTES: usize = WIDTH / 4;
pub const FRAME_BYTES: usize = ROW_BYTES * HEIGHT;

pub const BG: u8 = 0;
pub const INK: u8 = 1;
pub const ACCENT: u8 = 2;
pub const MUTED: u8 = 3;

pub const READY_PALETTE: [u16; 4] = [0x0042, 0xFFFF, 0x2731, 0x6BD2];
pub const SOLDER_PALETTE: [u16; 4] = [0x0821, 0xFFFF, 0xFA67, 0x83AF];
pub const BOOST_PALETTE: [u16; 4] = [0x0840, 0xFFFF, 0xFD84, 0x8BED];
pub const SLEEP_PALETTE: [u16; 4] = [0x0042, 0xEF9F, 0x3D5F, 0x63B2];
pub const NO_TIP_PALETTE: [u16; 4] = [0x0841, 0xFFFF, 0x9517, 0x532E];
pub const SHORT_PALETTE: [u16; 4] = [0x1021, 0xFFFF, 0xF949, 0x9B4E];
pub const MENU_PALETTE: [u16; 4] = [0x0042, 0xFFFF, 0x3D5F, 0x6BD2];
pub const WARN_PALETTE: [u16; 4] = [0x1021, 0xFFFF, 0xFA67, 0x83AF];

const ACCENT_RGB565: [u16; 9] = [
    0x0000, // Auto (unused)
    0x3DFF, // Blue
    0x262B, // Green
    0xEA28, // Red
    0xF4E1, // Orange
    0xFE62, // Yellow
    0xA45F, // Purple
    0xF396, // Pink
    0xFFFF, // White
];

pub const fn palette_with_accent(mut base: [u16; 4], choice: AccentChoice) -> [u16; 4] {
    let idx = choice as usize;
    if idx > 0 && idx < ACCENT_RGB565.len() {
        base[ACCENT as usize] = ACCENT_RGB565[idx];
    }
    base
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlushStats {
    pub flushed: bool,
    pub min_x: u8,
    pub max_x: u8,
    pub columns: u16,
}

#[derive(Debug)]
pub struct Framebuffer2bpp {
    buf: [u8; FRAME_BYTES],
    shadow: [u8; FRAME_BYTES],
    palette: [u16; 4],
    last_palette: [u16; 4],
    shadow_valid: bool,
}

impl Default for Framebuffer2bpp {
    fn default() -> Self {
        Self::new()
    }
}

impl Framebuffer2bpp {
    pub const fn new() -> Self {
        Self {
            buf: [0; FRAME_BYTES],
            shadow: [0; FRAME_BYTES],
            palette: READY_PALETTE,
            last_palette: [0; 4],
            shadow_valid: false,
        }
    }

    pub fn invalidate_shadow(&mut self) {
        self.shadow_valid = false;
    }

    pub fn clear(&mut self) {
        self.buf.fill(0);
    }

    pub fn set_palette(&mut self, palette: [u16; 4]) {
        self.palette = palette;
    }

    pub fn buffer(&self) -> &[u8; FRAME_BYTES] {
        &self.buf
    }

    pub fn pixel(&self, x: u8, y: u8) -> u8 {
        if usize::from(x) >= WIDTH || usize::from(y) >= HEIGHT {
            return 0;
        }
        let idx = usize::from(y) * ROW_BYTES + usize::from(x) / 4;
        let shift = (x & 3) * 2;
        (self.buf[idx] >> shift) & 0x03
    }

    pub fn set_pixel(&mut self, x: u8, y: u8, color: u8) {
        if usize::from(x) >= WIDTH || usize::from(y) >= HEIGHT {
            return;
        }
        let idx = usize::from(y) * ROW_BYTES + usize::from(x) / 4;
        let shift = (x & 3) * 2;
        let mask = !(0x03u8 << shift);
        self.buf[idx] = (self.buf[idx] & mask) | ((color & 0x03) << shift);
    }

    pub fn fill_rect(&mut self, x0: u8, y0: u8, w: u8, h: u8, color: u8) {
        let y_end = (usize::from(y0) + usize::from(h)).min(HEIGHT);
        let x_end = (usize::from(x0) + usize::from(w)).min(WIDTH);
        for y in usize::from(y0)..y_end {
            for x in usize::from(x0)..x_end {
                self.set_pixel(x as u8, y as u8, color);
            }
        }
    }

    pub fn fill_round_rect(&mut self, x: u8, y: u8, w: u8, h: u8, color: u8) {
        if w < 2 || h < 2 {
            self.fill_rect(x, y, w, h, color);
            return;
        }
        self.fill_rect(x + 1, y, w - 2, h, color);
        self.fill_rect(x, y + 1, w, h - 2, color);
    }

    pub fn stroke_round_rect(&mut self, x: u8, y: u8, w: u8, h: u8, color: u8) {
        if w < 2 || h < 2 {
            self.fill_rect(x, y, w, h, color);
            return;
        }
        self.fill_rect(x + 1, y, w - 2, 1, color);
        self.fill_rect(x + 1, y + h - 1, w - 2, 1, color);
        self.fill_rect(x, y + 1, 1, h - 2, color);
        self.fill_rect(x + w - 1, y + 1, 1, h - 2, color);
    }

    pub fn draw_h_stipple(&mut self, x0: u8, x1: u8, y: u8, color: u8) {
        let mut x = x0;
        while x < x1 {
            self.set_pixel(x, y, color);
            x = x.saturating_add(2);
        }
    }

    pub fn draw_v_stipple(&mut self, x: u8, y0: u8, y1: u8, color: u8) {
        let mut y = y0;
        while y < y1 {
            self.set_pixel(x, y, color);
            y = y.saturating_add(2);
        }
    }

    pub fn draw_deg_ring_large(&mut self, x: u8, y: u8, color: u8) {
        self.fill_rect(x + 2, y, 3, 2, color);
        self.fill_rect(x + 2, y + 5, 3, 2, color);
        self.fill_rect(x, y + 2, 2, 3, color);
        self.fill_rect(x + 5, y + 2, 2, 3, color);
        self.set_pixel(x + 1, y + 1, color);
        self.set_pixel(x + 5, y + 1, color);
        self.set_pixel(x + 1, y + 5, color);
        self.set_pixel(x + 5, y + 5, color);
    }

    pub fn draw_deg_ring_small(&mut self, x: u8, y: u8, color: u8) {
        self.fill_rect(x + 1, y, 2, 1, color);
        self.fill_rect(x + 1, y + 3, 2, 1, color);
        self.set_pixel(x, y + 1, color);
        self.set_pixel(x, y + 2, color);
        self.set_pixel(x + 3, y + 1, color);
        self.set_pixel(x + 3, y + 2, color);
    }

    /// Streams dirty column spans (or the full frame on palette change/`force`) in column-major
    /// big-endian RGB565 order (the ST7735S IPS panel handles polarity in hardware via `INVON`).
    pub fn flush<S: DisplaySink>(&mut self, sink: &mut S, force: bool) -> FlushStats {
        let palette_unchanged = self.palette == self.last_palette;
        let full_mask = (1u64 << ROW_BYTES) - 1;
        let dirty_mask = if !force && self.shadow_valid && palette_unchanged {
            dirty_column_mask(&self.buf, &self.shadow)
        } else {
            full_mask
        };
        if dirty_mask == 0 {
            return FlushStats {
                flushed: false,
                min_x: 0,
                max_x: 0,
                columns: 0,
            };
        }

        let pal_be = [
            self.palette[0].to_be_bytes(),
            self.palette[1].to_be_bytes(),
            self.palette[2].to_be_bytes(),
            self.palette[3].to_be_bytes(),
        ];
        let mut total_cols = 0u16;
        let mut overall_min = (WIDTH - 1) as u8;
        let mut overall_max = 0u8;
        let mut remaining = dirty_mask;

        while remaining != 0 {
            let start_g = remaining.trailing_zeros() as usize;
            let shifted = remaining >> start_g;
            let run_len = shifted.trailing_ones() as usize;
            let end_g = (start_g + run_len - 1).min(ROW_BYTES - 1);
            let clear_bits = if run_len >= 64 {
                u64::MAX
            } else {
                ((1u64 << run_len) - 1) << start_g
            };
            remaining &= !clear_bits;

            let min_col = start_g * 4;
            let max_col = (end_g * 4 + 3).min(WIDTH - 1);
            let cols = (max_col - min_col + 1) as u16;
            self.flush_span(sink, min_col, max_col, pal_be);
            total_cols += cols;
            overall_min = overall_min.min(min_col as u8);
            overall_max = overall_max.max(max_col as u8);
        }

        self.shadow.copy_from_slice(&self.buf);
        self.last_palette = self.palette;
        self.shadow_valid = true;

        FlushStats {
            flushed: true,
            min_x: overall_min,
            max_x: overall_max,
            columns: total_cols,
        }
    }

    fn flush_span<S: DisplaySink>(
        &self,
        sink: &mut S,
        min_col: usize,
        max_col: usize,
        pal_be: [[u8; 2]; 4],
    ) {
        let cols = (max_col - min_col + 1) as u8;
        sink.set_window(min_col as u8, 0, cols, HEIGHT as u8);
        sink.begin_pixels();
        let mut col_rgb = [0u8; HEIGHT * 2];
        for x in min_col..=max_col {
            let group = x / 4;
            let shift = (x & 3) * 2;
            for (row, dst) in self
                .buf
                .as_chunks::<ROW_BYTES>()
                .0
                .iter()
                .zip(col_rgb.as_chunks_mut::<2>().0.iter_mut())
            {
                let packed = row.get(group).copied().unwrap_or(0);
                let rgb = pal_be[usize::from((packed >> shift) & 0x03)];
                *dst = rgb;
            }
            sink.write_rgb565_bytes(&col_rgb);
        }
        sink.end_pixels();
    }

    /// Deterministic FNV-1a 64-bit hash of the framebuffer + palette for host golden-frame tests.
    pub fn frame_hash(&self) -> u64 {
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for &word in &self.palette {
            for b in word.to_le_bytes() {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0100_0000_01b3);
            }
        }
        for &b in &self.buf {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        h
    }
}

fn dirty_column_mask(curr: &[u8; FRAME_BYTES], prev: &[u8; FRAME_BYTES]) -> u64 {
    let mut mask = 0u64;
    for (c_row, p_row) in curr
        .as_chunks::<ROW_BYTES>()
        .0
        .iter()
        .zip(prev.as_chunks::<ROW_BYTES>().0.iter())
    {
        for (word_idx, (cw, pw)) in c_row
            .as_chunks::<4>()
            .0
            .iter()
            .zip(p_row.as_chunks::<4>().0.iter())
            .enumerate()
        {
            let diff = u32::from_le_bytes(*cw) ^ u32::from_le_bytes(*pw);
            if diff != 0 {
                let base = word_idx * 4;
                if (diff & 0x0000_00FF) != 0 {
                    mask |= 1u64 << base;
                }
                if (diff & 0x0000_FF00) != 0 {
                    mask |= 1u64 << (base + 1);
                }
                if (diff & 0x00FF_0000) != 0 {
                    mask |= 1u64 << (base + 2);
                }
                if (diff & 0xFF00_0000) != 0 {
                    mask |= 1u64 << (base + 3);
                }
            }
        }
    }
    mask
}

pub fn find_dirty_columns(curr: &[u8; FRAME_BYTES], prev: &[u8; FRAME_BYTES]) -> Option<(u8, u8)> {
    let mask = dirty_column_mask(curr, prev);
    if mask == 0 {
        return None;
    }
    let min_group = mask.trailing_zeros() as usize;
    let max_group = 63 - mask.leading_zeros() as usize;
    Some(((min_group * 4) as u8, (max_group * 4 + 3) as u8))
}
