//! SPI1 (16 MHz Mode 3 single-line TX) and ST7735S 160x80 IPS LCD driver.

use iron_core::hardware::DisplaySink;
use n32l403_pac::{Gpioa, Rcc, Spi1, Tim1};

use crate::clocks::delay_ms;
use crate::timers::TIM1_PERIOD;
use crate::watchdog::feed_iwdg;

const X_OFFSET: u8 = 1;
const Y_OFFSET: u8 = 26;
const LCD_WIDTH: u8 = 160;
const LCD_HEIGHT: u8 = 80;
const GRAM_ROWS: u8 = 162;
const GRAM_COLS: u8 = 132;

const CMD_SWRESET: u8 = 0x01;
const CMD_SLPOUT: u8 = 0x11;
const CMD_NORON: u8 = 0x13;
const CMD_INVON: u8 = 0x21;
const CMD_DISPOFF: u8 = 0x28;
const CMD_DISPON: u8 = 0x29;
const CMD_CASET: u8 = 0x2A;
const CMD_RASET: u8 = 0x2B;
const CMD_RAMWR: u8 = 0x2C;
const CMD_MADCTL: u8 = 0x36;
const CMD_COLMOD: u8 = 0x3A;
const CMD_FRMCTR1: u8 = 0xB1;
const CMD_FRMCTR2: u8 = 0xB2;
const CMD_FRMCTR3: u8 = 0xB3;
const CMD_INVCTR: u8 = 0xB4;
const CMD_PWCTR1: u8 = 0xC0;
const CMD_PWCTR2: u8 = 0xC1;
const CMD_PWCTR3: u8 = 0xC2;
const CMD_PWCTR4: u8 = 0xC3;
const CMD_PWCTR5: u8 = 0xC4;
const CMD_VMCTR1: u8 = 0xC5;
const CMD_GMCTRP1: u8 = 0xE0;
const CMD_GMCTRN1: u8 = 0xE1;

const MADCTL_RIGHT: u8 = 0x88;
const MADCTL_LEFT: u8 = 0x48;

#[derive(Debug)]
pub struct St7735Display {
    left_handed: bool,
    display_on: bool,
    in_pixel_stream: bool,
}

impl St7735Display {
    /// Initializes `SPI1` (16 MHz, Mode 3, single-line TX) and the ST7735S panel.
    ///
    /// Keeps backlight off until the caller draws the first frame; clears panel GRAM to
    /// the card background (`0x0042`) so random power-on pixels never flash.
    #[expect(unsafe_code, reason = "configures SPI1 peripheral registers")]
    pub fn init(rcc: &Rcc, spi1: &Spi1) -> Self {
        rcc.rcc_apb2prst().modify(|_, w| w.spi1rst().set_bit());
        rcc.rcc_apb2prst().modify(|_, w| w.spi1rst().clear_bit());
        rcc.rcc_apb2pclken().modify(|_, w| w.spi1en().set_bit());

        // Single-line TX master, 8-bit, CPOL=1, CPHA=1 (Mode 3), software NSS, BR=/2 (16 MHz).
        // Write SPI_CTRL1 with SPIEN=0 first, then enable SPIEN=1 in a second write.
        // SAFETY: Valid N32L403 SPI1_CTRL1 configuration bitfields.
        spi1.spi_ctrl1().write(|w| unsafe {
            w.bidirmode()
                .set_bit()
                .bidiroen()
                .set_bit()
                .ssmen()
                .set_bit()
                .ssel()
                .set_bit()
                .msel_()
                .set_bit()
                .br()
                .bits(0)
                .clkpol()
                .set_bit()
                .clkpha()
                .set_bit()
                .datff()
                .clear_bit()
                .lsbff_()
                .clear_bit()
                .spien()
                .clear_bit()
        });
        spi1.spi_ctrl1().modify(|_, w| w.spien().set_bit());

        let this = Self {
            left_handed: false,
            display_on: false,
            in_pixel_stream: false,
        };
        hardware_reset();
        send_init_sequence();
        clear_full_gram(0x0042);
        this
    }

    /// Applies panel rotation if changed; returns `true` when `MADCTL` was updated.
    pub fn apply_rotation(&mut self, left_handed: bool) -> bool {
        if self.left_handed == left_handed {
            return false;
        }
        self.end_pixels();
        self.left_handed = left_handed;
        send_cmd_data(
            CMD_MADCTL,
            &[if left_handed {
                MADCTL_LEFT
            } else {
                MADCTL_RIGHT
            }],
        );
        true
    }

    /// Enables or disables panel scan-out (`DISPON` / `DISPOFF`).
    ///
    /// Returns `true` when transitioning from off to on so the caller can wait one refresh
    /// interval before raising the backlight.
    pub fn set_display_enabled(&mut self, enabled: bool) -> bool {
        if self.display_on == enabled {
            return false;
        }
        self.end_pixels();
        self.display_on = enabled;
        send_cmd(if enabled { CMD_DISPON } else { CMD_DISPOFF });
        enabled
    }
}

impl DisplaySink for St7735Display {
    fn set_rotation(&mut self, left_handed: bool) {
        let _ = self.apply_rotation(left_handed);
    }

    fn set_window(&mut self, x: u8, y: u8, w: u8, h: u8) {
        self.end_pixels();
        let x0 = x.saturating_add(X_OFFSET);
        let x1 = x0.saturating_add(w.saturating_sub(1));
        let y0 = y.saturating_add(Y_OFFSET);
        let y1 = y0.saturating_add(h.saturating_sub(1));
        // Panel scans column-major (RASET = X, CASET = Y).
        send_cmd_data(CMD_RASET, &[0, x0, 0, x1]);
        send_cmd_data(CMD_CASET, &[0, y0, 0, y1]);
        send_cmd(CMD_RAMWR);
    }

    fn begin_pixels(&mut self) {
        if !self.in_pixel_stream {
            set_cs(false);
            self.in_pixel_stream = true;
        }
    }

    fn write_rgb565_bytes(&mut self, bytes: &[u8]) {
        if self.in_pixel_stream {
            stream_bytes(bytes);
        } else {
            fast_send(bytes);
        }
    }

    fn end_pixels(&mut self) {
        if self.in_pixel_stream {
            drain_spi();
            set_cs(true);
            self.in_pixel_stream = false;
        }
    }
}

fn hardware_reset() {
    set_rst(true);
    delay_ms(10);
    set_rst(false);
    delay_ms(10);
    set_rst(true);
    feed_iwdg();
    delay_ms(120);
    feed_iwdg();
}

fn send_init_sequence() {
    send_cmd(CMD_SWRESET);
    delay_ms(120);
    feed_iwdg();

    send_cmd(CMD_SLPOUT);
    delay_ms(120);
    feed_iwdg();

    send_cmd_data(CMD_FRMCTR1, &[0x05, 0x3A, 0x3A]);
    send_cmd_data(CMD_FRMCTR2, &[0x05, 0x3A, 0x3A]);
    send_cmd_data(CMD_FRMCTR3, &[0x05, 0x3A, 0x3A, 0x05, 0x3A, 0x3A]);

    send_cmd_data(CMD_PWCTR1, &[0x62, 0x02, 0x04]);
    send_cmd_data(CMD_PWCTR2, &[0xC0]);
    send_cmd_data(CMD_PWCTR3, &[0x0D, 0x00]);
    send_cmd_data(CMD_PWCTR4, &[0x8D, 0x6A]);
    send_cmd_data(CMD_PWCTR5, &[0x8D, 0xEE]);

    send_cmd_data(
        CMD_GMCTRP1,
        &[
            0x10, 0x0E, 0x02, 0x03, 0x0E, 0x07, 0x02, 0x07, 0x0A, 0x12, 0x27, 0x37, 0x00, 0x0D,
            0x0E, 0x10,
        ],
    );
    send_cmd_data(
        CMD_GMCTRN1,
        &[
            0x10, 0x0E, 0x03, 0x03, 0x0F, 0x06, 0x02, 0x08, 0x0A, 0x13, 0x26, 0x36, 0x00, 0x0D,
            0x0E, 0x10,
        ],
    );

    send_cmd_data(CMD_INVCTR, &[0x03]);
    send_cmd(CMD_INVON);
    send_cmd_data(CMD_VMCTR1, &[0x0E]);
    send_cmd_data(CMD_MADCTL, &[MADCTL_RIGHT]);
    send_cmd_data(CMD_COLMOD, &[0x05]);

    send_cmd(CMD_NORON);
    delay_ms(10);
    // Keep panel in DISPOFF until GRAM is cleared and the first UI frame is rendered.
    send_cmd(CMD_DISPOFF);
    feed_iwdg();
}

fn clear_full_gram(rgb565: u16) {
    let hi = (rgb565 >> 8) as u8;
    let lo = (rgb565 & 0xFF) as u8;
    let mut chunk = [0u8; 36];
    for i in (0..chunk.len()).step_by(2) {
        chunk[i] = hi;
        chunk[i + 1] = lo;
    }
    // Clear all 162x132 ST7735S GRAM pixels (42,768 B = 1,188 * 36 B) while DISPOFF is active
    // so neither rotation nor panel margins can ever reveal random power-on pixels.
    send_cmd_data(CMD_RASET, &[0, 0, 0, GRAM_ROWS - 1]);
    send_cmd_data(CMD_CASET, &[0, 0, 0, GRAM_COLS - 1]);
    send_cmd(CMD_RAMWR);
    let chunks = (usize::from(GRAM_ROWS) * usize::from(GRAM_COLS) * 2) / chunk.len();
    for _ in 0..chunks {
        fast_send(&chunk);
    }
    feed_iwdg();
}

/// Raw-register emergency crimson fill for panic/HardFault indication if `SPI1` is active.
#[expect(
    unsafe_code,
    reason = "checks RCC.SPI1EN and SPI1 enabled bit in fatal fault handler"
)]
pub fn panic_flash_red_screen() {
    // SAFETY: Check APB2 SPI1 clock enable before reading SPI1_CTRL1 to avoid early-boot BusFault.
    let spi_ready = unsafe {
        (*Rcc::PTR).rcc_apb2pclken().read().spi1en().bit_is_set()
            && (*Spi1::PTR).spi_ctrl1().read().spien().bit_is_set()
    };
    if !spi_ready {
        return;
    }
    // Drain any interrupted SPI transfer (bounded) and raise CS to resync ST7735S command state.
    // SAFETY: SPI1 clock and enable verified above; read-only poll of SPI_STS.BUSY.
    unsafe {
        let spi = &*Spi1::PTR;
        let mut guard = 1_000u32;
        while spi.spi_sts().read().busy_().bit_is_set() && guard > 0 {
            guard -= 1;
        }
    }
    set_cs(true);
    let crimson = 0x8000u16;
    let mut chunk = [0u8; 32];
    for i in (0..chunk.len()).step_by(2) {
        chunk[i] = (crimson >> 8) as u8;
        chunk[i + 1] = (crimson & 0xFF) as u8;
    }
    send_cmd_data(CMD_RASET, &[0, X_OFFSET, 0, X_OFFSET + LCD_WIDTH - 1]);
    send_cmd_data(CMD_CASET, &[0, Y_OFFSET, 0, Y_OFFSET + LCD_HEIGHT - 1]);
    send_cmd(CMD_RAMWR);
    let chunks = (usize::from(LCD_WIDTH) * usize::from(LCD_HEIGHT) * 2) / chunk.len();
    for _ in 0..chunks {
        fast_send(&chunk);
    }
    send_cmd(CMD_DISPON);
    // Ensure the fault screen is illuminated even if a fault occurs during boot or display sleep.
    // SAFETY: Check TIM1 APB2 clock before touching TIM1.CCDAT3; CCDAT3 drives only LCD_BL.
    unsafe {
        if (*Rcc::PTR).rcc_apb2pclken().read().tim1en().bit_is_set() {
            (*Tim1::PTR)
                .timx_ccdat3()
                .write(|w| w.bits(u32::from(TIM1_PERIOD) + 1));
        }
    }
}

#[expect(unsafe_code, reason = "atomic GPIOA set/reset for LCD_RESET (PA3)")]
#[inline]
fn set_rst(high: bool) {
    // SAFETY: PBSC/PBC atomically control only PA3.
    unsafe {
        if high {
            (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(1 << 3));
        } else {
            (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(1 << 3));
        }
    }
}

#[expect(unsafe_code, reason = "atomic GPIOA set/reset for LCD_CS (PA4)")]
#[inline]
fn set_cs(high: bool) {
    // SAFETY: PBSC/PBC atomically control only PA4.
    unsafe {
        if high {
            (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(1 << 4));
        } else {
            (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(1 << 4));
        }
    }
}

#[expect(unsafe_code, reason = "atomic GPIOA set/reset for LCD_CMD/DC (PA6)")]
#[inline]
fn set_dc_data(data: bool) {
    // SAFETY: PBSC/PBC atomically control only PA6.
    unsafe {
        if data {
            (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(1 << 6));
        } else {
            (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(1 << 6));
        }
    }
}

fn send_cmd(cmd: u8) {
    set_dc_data(false);
    fast_send(&[cmd]);
    set_dc_data(true);
}

fn send_cmd_data(cmd: u8, payload: &[u8]) {
    send_cmd(cmd);
    if !payload.is_empty() {
        fast_send(payload);
    }
}

#[expect(unsafe_code, reason = "TXE-pipelined SPI1 data register writes")]
fn stream_bytes(bytes: &[u8]) {
    // SAFETY: SPI1 is owned exclusively by the display driver (single-line TX master).
    unsafe {
        let spi = &*Spi1::PTR;
        for &b in bytes {
            while !spi.spi_sts().read().te().bit_is_set() {}
            spi.spi_dat().write(|w| w.bits(u32::from(b)));
        }
    }
}

#[expect(unsafe_code, reason = "polls SPI1 TE and BUSY before releasing CS")]
fn drain_spi() {
    // SAFETY: SPI1 is owned exclusively by the display driver.
    unsafe {
        let spi = &*Spi1::PTR;
        while !spi.spi_sts().read().te().bit_is_set() {}
        while spi.spi_sts().read().busy_().bit_is_set() {}
    }
}

fn fast_send(bytes: &[u8]) {
    set_cs(false);
    stream_bytes(bytes);
    drain_spi();
    set_cs(true);
}
