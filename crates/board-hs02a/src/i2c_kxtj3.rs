//! Bitbanged soft-I2C on PA9 (SCL) / PA10 (SDA) and KXTJ3 accelerometer driver.

use cortex_m::asm;
use iron_core::hardware::{AccelSample, Accelerometer};
use n32l403_pac::Gpioa;

const KXTJ3_ADDR_W: u8 = 0x0E << 1;
const REG_XOUT_L: u8 = 0x06;
const REG_WHO_AM_I: u8 = 0x0F;
const WHO_AM_I_ID: u8 = 0x35;
const REG_CTRL_REG1: u8 = 0x1B;
const REG_DATA_CTRL: u8 = 0x21;

const SCL_BIT: u32 = 1 << 9;
const SDA_BIT: u32 = 1 << 10;

#[derive(Debug, Default)]
pub struct SoftI2cKxtj3 {
    present: bool,
}

impl SoftI2cKxtj3 {
    pub fn new() -> Self {
        bus_unstick();
        Self { present: false }
    }

    pub const fn is_present(&self) -> bool {
        self.present
    }
}

impl Accelerometer for SoftI2cKxtj3 {
    fn detect_and_init(&mut self) -> bool {
        let mut who = [0u8; 1];
        if !mem_read(KXTJ3_ADDR_W, REG_WHO_AM_I, &mut who) || who[0] != WHO_AM_I_ID {
            self.present = false;
            return false;
        }
        let ok = mem_write(KXTJ3_ADDR_W, REG_CTRL_REG1, &[0x00])
            && mem_write(KXTJ3_ADDR_W, REG_DATA_CTRL, &[0x02]) // 50 Hz ODR
            && mem_write(KXTJ3_ADDR_W, REG_CTRL_REG1, &[0xC0]); // active, +/-2 g, 14-bit
        self.present = ok;
        ok
    }

    fn read_sample(&mut self) -> Option<AccelSample> {
        if !self.present {
            return None;
        }
        let mut buf = [0u8; 6];
        if !mem_read(KXTJ3_ADDR_W, REG_XOUT_L, &mut buf) {
            return None;
        }
        let x = i16::from_le_bytes([buf[0], buf[1]]) >> 2;
        let y = i16::from_le_bytes([buf[2], buf[3]]) >> 2;
        let z = i16::from_le_bytes([buf[4], buf[5]]) >> 2;
        Some(AccelSample { x, y, z })
    }
}

fn bus_unstick() {
    sda_high();
    scl_high();
    for _ in 0..128 {
        scl_low();
        i2c_delay();
        scl_high();
        i2c_delay();
    }
}

fn mem_write(addr_w: u8, reg: u8, data: &[u8]) -> bool {
    start();
    if !send_byte(addr_w) || !send_byte(reg) {
        stop();
        return false;
    }
    for &b in data {
        if !send_byte(b) {
            stop();
            return false;
        }
    }
    stop();
    true
}

fn mem_read(addr_w: u8, reg: u8, out: &mut [u8]) -> bool {
    start();
    if !send_byte(addr_w) || !send_byte(reg) {
        stop();
        return false;
    }
    scl_low();
    i2c_delay();
    start();
    if !send_byte(addr_w | 1) {
        stop();
        return false;
    }
    let last = out.len().saturating_sub(1);
    for (idx, slot) in out.iter_mut().enumerate() {
        *slot = read_byte(idx < last);
    }
    stop();
    true
}

fn start() {
    sda_high();
    i2c_delay();
    scl_high();
    i2c_delay();
    sda_low();
    i2c_delay();
    scl_low();
    i2c_delay();
}

fn stop() {
    sda_low();
    i2c_delay();
    scl_high();
    i2c_delay();
    sda_high();
    i2c_delay();
}

fn send_byte(mut byte: u8) -> bool {
    for _ in 0..8 {
        if (byte & 0x80) != 0 {
            sda_high();
        } else {
            sda_low();
        }
        i2c_delay();
        scl_high();
        i2c_delay();
        scl_low();
        i2c_delay();
        byte <<= 1;
    }
    // ACK bit (slave pulls SDA low).
    sda_high();
    i2c_delay();
    scl_high();
    i2c_delay();
    let ack = !read_sda();
    scl_low();
    i2c_delay();
    ack
}

fn read_byte(ack: bool) -> u8 {
    sda_high();
    let mut byte = 0u8;
    for _ in 0..8 {
        byte <<= 1;
        i2c_delay();
        scl_high();
        i2c_delay();
        if read_sda() {
            byte |= 1;
        }
        scl_low();
    }
    i2c_delay();
    if ack {
        sda_low();
    } else {
        sda_high();
    }
    i2c_delay();
    scl_high();
    i2c_delay();
    scl_low();
    i2c_delay();
    sda_high();
    i2c_delay();
    byte
}

#[inline]
fn i2c_delay() {
    // ~2.25 us half-bit delay at 64 MHz (~150 kHz bitbanged I2C, within KXTJ3 400 kHz spec).
    asm::delay(48);
}

#[expect(unsafe_code, reason = "atomic open-drain high on PA9 (I2C_SCL)")]
#[inline]
fn scl_high() {
    // SAFETY: PBSC atomically affects only PA9.
    unsafe { (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(SCL_BIT)) };
}

#[expect(unsafe_code, reason = "atomic open-drain low on PA9 (I2C_SCL)")]
#[inline]
fn scl_low() {
    // SAFETY: PBC atomically affects only PA9.
    unsafe { (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(SCL_BIT)) };
}

#[expect(unsafe_code, reason = "atomic open-drain high on PA10 (I2C_SDA)")]
#[inline]
fn sda_high() {
    // SAFETY: PBSC atomically affects only PA10.
    unsafe { (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(SDA_BIT)) };
}

#[expect(unsafe_code, reason = "atomic open-drain low on PA10 (I2C_SDA)")]
#[inline]
fn sda_low() {
    // SAFETY: PBC atomically affects only PA10.
    unsafe { (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(SDA_BIT)) };
}

#[expect(unsafe_code, reason = "reads PA10 input level (I2C_SDA)")]
#[inline]
fn read_sda() -> bool {
    // SAFETY: Single-word volatile read of GPIOA.PID.
    unsafe { ((*Gpioa::PTR).gpiox_pid().read().bits() & SDA_BIT) != 0 }
}
