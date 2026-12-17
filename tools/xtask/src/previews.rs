use std::fs;
use std::io::ErrorKind;
use std::path::Path;
use std::process::Command;

use anyhow::{Context, Result, bail, ensure};
use iron_core::hardware::{AccelSample, CurrentSenseStats, DisplaySink, Orientation};
use iron_core::menu::build_settings_view;
use iron_core::settings::{AccentChoice, Settings};
use iron_core::thermo::FactoryCal;
use iron_core::view::{
    CalibrationView, DebugPage, DebugView, HomeTipStatus, HomeView, LockBanner, ScreenView,
    SleepView, SolderingView,
};
use iron_ui_160x80::UiRenderer;
use iron_ui_160x80::framebuffer::{HEIGHT, WIDTH};

pub const PREVIEW_SCALE: usize = 4;
const PNG_SIGNATURE: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];
const MAX_STORED_BLOCK: usize = 65_535;

pub struct PreviewSpec {
    pub filename: &'static str,
    pub view: ScreenView,
}

pub fn preview_specs() -> Vec<PreviewSpec> {
    let mut specs = Vec::with_capacity(10);
    specs.extend(primary_preview_specs());
    specs.extend(utility_preview_specs());
    specs
}

fn primary_preview_specs() -> [PreviewSpec; 4] {
    [
        PreviewSpec {
            filename: "home.png",
            view: ScreenView::Home(HomeView {
                status: HomeTipStatus::Ready {
                    temp_display: 28,
                    set_temp: 320,
                    resistance_x10: 25,
                    needs_cal: false,
                },
                vbus_x10: 200,
                accent: AccentChoice::Auto,
            }),
        },
        PreviewSpec {
            filename: "soldering.png",
            view: ScreenView::Soldering(SolderingView {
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
        },
        PreviewSpec {
            filename: "boost.png",
            view: ScreenView::Soldering(SolderingView {
                temp_display: 385,
                target_temp: 420,
                base_temp: 320,
                boost_active: true,
                holding: false,
                shorted: false,
                vbus_x10: 200,
                resistance_x10: 25,
                watts_x10: 820,
                power_limit_w: 100,
                lock_banner: LockBanner::None,
                accent: AccentChoice::Auto,
            }),
        },
        PreviewSpec {
            filename: "sleep.png",
            view: ScreenView::Sleep(SleepView {
                temp_display: 150,
                sleep_target: 150,
                hibernating: false,
                shorted: false,
                vbus_x10: 200,
                resistance_x10: 25,
                watts_x10: 50,
                power_limit_w: 100,
                accent: AccentChoice::Auto,
            }),
        },
    ]
}

fn utility_preview_specs() -> [PreviewSpec; 6] {
    let settings = Settings {
        power_limit_w: 65,
        ..Settings::defaults()
    };
    [
        PreviewSpec {
            filename: "settings-category.png",
            view: ScreenView::Settings(build_settings_view(&settings, 1, 0, false)),
        },
        PreviewSpec {
            filename: "settings-edit.png",
            view: ScreenView::Settings(build_settings_view(&settings, 0, 2, true)),
        },
        PreviewSpec {
            filename: "cal-vin.png",
            view: ScreenView::Calibration(CalibrationView::CalVin {
                vbus_x10: 200,
                voltage_div: 540,
            }),
        },
        PreviewSpec {
            filename: "debug.png",
            view: ScreenView::Debug(sample_debug_view()),
        },
        PreviewSpec {
            filename: "no-tip.png",
            view: ScreenView::Home(HomeView {
                status: HomeTipStatus::NoTip { anim_ms: 450 },
                vbus_x10: 200,
                accent: AccentChoice::Auto,
            }),
        },
        PreviewSpec {
            filename: "short.png",
            view: ScreenView::Home(HomeView {
                status: HomeTipStatus::Shorted,
                vbus_x10: 200,
                accent: AccentChoice::Auto,
            }),
        },
    ]
}

fn sample_debug_view() -> DebugView {
    DebugView {
        page: DebugPage::LiveSensors,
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
            on_pwm_percent: 100,
            on_volts_x10: 198,
        },
        raw_tip_12: 610,
        raw_tip_uv: 8610,
        cjc_offset_uv: 0,
        cal100_uv: 0,
        handle_temp_cx10: 315,
        tip_temp_cx10: 3200,
        watts_x10: 145,
        vbus_x10: 200,
        resistance_x10: 25,
        accel_present: true,
        accel: AccelSample {
            x: 2400,
            y: -120,
            z: 3200,
        },
        orientation: Orientation::RightHand,
        uptime_sec: 142,
        settings_gen: 7,
        tip_shorted: false,
        tip_open: false,
    }
}

pub fn render_all_previews(out_dir: &Path) -> Result<()> {
    fs::create_dir_all(out_dir)
        .with_context(|| format!("creating preview directory {}", out_dir.display()))?;

    let mut ui = UiRenderer::new();
    let mut paths = Vec::new();
    for spec in preview_specs() {
        let mut sink = Rgb565CaptureSink::new();
        ui.render(&spec.view, &mut sink, true);
        let png = encode_scaled_png(&sink.pixels, PREVIEW_SCALE)?;
        let path = out_dir.join(spec.filename);
        fs::write(&path, &png).with_context(|| format!("writing {}", path.display()))?;
        paths.push(path);
    }

    optimize_pngs_if_available(&paths)?;
    println!(
        "rendered {} pixel-exact {}x{} previews to {}",
        paths.len(),
        WIDTH * PREVIEW_SCALE,
        HEIGHT * PREVIEW_SCALE,
        out_dir.display()
    );
    Ok(())
}

fn optimize_pngs_if_available(paths: &[std::path::PathBuf]) -> Result<()> {
    let status = Command::new("oxipng")
        .args(["-o", "4", "--strip", "safe", "--quiet"])
        .args(paths)
        .status();
    match status {
        Ok(exit) => {
            ensure!(exit.success(), "oxipng failed with {exit}");
            Ok(())
        }
        Err(err) if err.kind() == ErrorKind::NotFound => Ok(()),
        Err(err) => Err(err).context("running oxipng"),
    }
}

struct Rgb565CaptureSink {
    pixels: Vec<u16>,
    win_x: usize,
    win_y: usize,
    win_h: usize,
    cur_x: usize,
    cur_y: usize,
}

impl Rgb565CaptureSink {
    fn new() -> Self {
        Self {
            pixels: vec![0; WIDTH * HEIGHT],
            win_x: 0,
            win_y: 0,
            win_h: HEIGHT,
            cur_x: 0,
            cur_y: 0,
        }
    }
}

impl DisplaySink for Rgb565CaptureSink {
    fn set_rotation(&mut self, _left_handed: bool) {}

    fn set_window(&mut self, x: u8, y: u8, _w: u8, h: u8) {
        self.win_x = usize::from(x);
        self.win_y = usize::from(y);
        self.win_h = usize::from(h).max(1);
        self.cur_x = self.win_x;
        self.cur_y = self.win_y;
    }

    fn write_rgb565_bytes(&mut self, bytes: &[u8]) {
        for pair in bytes.as_chunks::<2>().0 {
            if self.cur_x < WIDTH && self.cur_y < HEIGHT {
                self.pixels[self.cur_y * WIDTH + self.cur_x] = u16::from_be_bytes(*pair);
            }
            self.cur_y += 1;
            if self.cur_y >= self.win_y + self.win_h {
                self.cur_y = self.win_y;
                self.cur_x += 1;
            }
        }
    }
}

fn rgb565_to_rgb888(c: u16) -> [u8; 3] {
    let r5 = ((c >> 11) & 0x1F) as u8;
    let g6 = ((c >> 5) & 0x3F) as u8;
    let b5 = (c & 0x1F) as u8;
    [
        (r5 << 3) | (r5 >> 2),
        (g6 << 2) | (g6 >> 4),
        (b5 << 3) | (b5 >> 2),
    ]
}

pub fn encode_scaled_png(pixels: &[u16], scale: usize) -> Result<Vec<u8>> {
    ensure!(scale >= 1, "scale must be >= 1");
    ensure!(
        pixels.len() == WIDTH * HEIGHT,
        "expected {} pixels, found {}",
        WIDTH * HEIGHT,
        pixels.len()
    );
    let mut palette = Vec::with_capacity(4);
    for &px in pixels {
        if !palette.contains(&px) {
            palette.push(px);
        }
    }
    if palette.len() > 4 {
        bail!("expected <= 4 palette colors, found {}", palette.len());
    }

    let out_w = WIDTH * scale;
    let out_h = HEIGHT * scale;
    let row_bytes = (out_w * 2).div_ceil(8);
    let mut raw = Vec::with_capacity(out_h * (1 + row_bytes));
    let mut packed_row = vec![0u8; row_bytes];

    for y in 0..HEIGHT {
        packed_row.fill(0);
        let src_row = &pixels[y * WIDTH..(y + 1) * WIDTH];
        for (x, &px) in src_row.iter().enumerate() {
            let idx = palette.iter().position(|&c| c == px).unwrap_or(0) as u8;
            for sx in 0..scale {
                let ox = x * scale + sx;
                let shift = 6 - ((ox & 3) * 2);
                packed_row[ox >> 2] |= idx << shift;
            }
        }
        for _ in 0..scale {
            raw.push(0); // PNG filter type 0 (None)
            raw.extend_from_slice(&packed_row);
        }
    }

    let mut png = Vec::new();
    png.extend_from_slice(&PNG_SIGNATURE);

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&(out_w as u32).to_be_bytes());
    ihdr[4..8].copy_from_slice(&(out_h as u32).to_be_bytes());
    ihdr[8] = 2; // 2-bit indexed
    ihdr[9] = 3; // PLTE color type
    write_png_chunk(&mut png, *b"IHDR", &ihdr);

    let mut plte = Vec::with_capacity(palette.len() * 3);
    for &c in &palette {
        plte.extend_from_slice(&rgb565_to_rgb888(c));
    }
    write_png_chunk(&mut png, *b"PLTE", &plte);

    let idat = zlib_stored(&raw);
    write_png_chunk(&mut png, *b"IDAT", &idat);
    write_png_chunk(&mut png, *b"IEND", &[]);
    Ok(png)
}

fn write_png_chunk(out: &mut Vec<u8>, chunk_type: [u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let start = out.len();
    out.extend_from_slice(&chunk_type);
    out.extend_from_slice(data);
    let crc = iron_core::settings::crc32(&out[start..]);
    out.extend_from_slice(&crc.to_be_bytes());
}

fn zlib_stored(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + (data.len() / MAX_STORED_BLOCK + 1) * 5 + 6);
    out.extend_from_slice(&[0x78, 0x01]);
    let mut offset = 0usize;
    loop {
        let end = (offset + MAX_STORED_BLOCK).min(data.len());
        let is_last = end == data.len();
        let len = (end - offset) as u16;
        out.push(u8::from(is_last));
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(&(!len).to_le_bytes());
        out.extend_from_slice(&data[offset..end]);
        offset = end;
        if is_last {
            break;
        }
    }
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

fn adler32(bytes: &[u8]) -> u32 {
    const MOD: u32 = 65_521;
    let mut s1 = 1u32;
    let mut s2 = 0u32;
    for &b in bytes {
        s1 = (s1 + u32::from(b)) % MOD;
        s2 = (s2 + s1) % MOD;
    }
    (s2 << 16) | s1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encoded_preview_png_has_valid_signature_dimensions_and_palette() {
        let mut ui = UiRenderer::new();
        let mut sink = Rgb565CaptureSink::new();
        let home = &preview_specs()[0];
        ui.render(&home.view, &mut sink, true);

        let png = encode_scaled_png(&sink.pixels, 4).unwrap();
        assert_eq!(&png[0..8], &PNG_SIGNATURE);
        assert_eq!(&png[12..16], b"IHDR");
        assert_eq!(u32::from_be_bytes(png[16..20].try_into().unwrap()), 640);
        assert_eq!(u32::from_be_bytes(png[20..24].try_into().unwrap()), 320);
        assert_eq!(png[24], 2);
        assert_eq!(png[25], 3);
        assert_eq!(&png[png.len() - 8..png.len() - 4], b"IEND");
    }

    #[test]
    fn rgb565_expansion_maps_endpoints_exactly() {
        assert_eq!(rgb565_to_rgb888(0x0000), [0, 0, 0]);
        assert_eq!(rgb565_to_rgb888(0xFFFF), [255, 255, 255]);
        assert_eq!(rgb565_to_rgb888(0xF800), [255, 0, 0]);
        assert_eq!(rgb565_to_rgb888(0x07E0), [0, 255, 0]);
        assert_eq!(rgb565_to_rgb888(0x001F), [0, 0, 255]);
    }
}
