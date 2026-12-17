//! HS-02A GPIO pin setup (including SPI1 errata 6.1.3) and fast atomic pin helpers.

use iron_core::input::PhysicalButtons;
use n32l403_pac::{Exti, Gpioa, Gpiob, Gpiod, Rcc};

#[derive(Clone, Copy)]
enum Mode {
    Input = 0b00,
    Output = 0b01,
    Alt = 0b10,
    Analog = 0b11,
}

#[derive(Clone, Copy)]
enum Pull {
    None = 0b00,
    Up = 0b01,
}

#[derive(Clone, Copy)]
enum Drive {
    Low2Ma = 0b00,
    High = 0b01,
}

#[derive(Clone, Copy)]
struct PinCfg {
    mode: Mode,
    open_drain: bool,
    pull: Pull,
    drive: Drive,
    high_slew: bool,
    af: u8,
}

/// Initializes Gpioa, Gpiob, Gpiod, and AFIO clocks plus all HS-02A board pins.
///
/// Resets AFIO/GPIO ports and clears EXTI masks left by the factory USB bootloader so no
/// GPIO edge can fire software-pended `EXTI0..2` tasks. When `attach_heater_pwm` is `false`,
/// `PA8` stays configured as a push-pull GPIO output driven LOW.
#[expect(
    unsafe_code,
    reason = "clears EXTI mask/pending registers left by bootloader"
)]
pub fn init_gpio(
    rcc: &Rcc,
    exti: &Exti,
    port_a: &Gpioa,
    port_b: &Gpiob,
    port_d: &Gpiod,
    attach_heater_pwm: bool,
) {
    // SAFETY: Writing 0 to IMASK/EMASK and 1s to rc_w1 PEND clears all 28 EXTI lines.
    unsafe {
        exti.exti_imask().write(|w| w.bits(0));
        exti.exti_emask().write(|w| w.bits(0));
        exti.exti_pend().write(|w| w.bits(0x0FFF_FFFF));
    }
    rcc.rcc_apb2prst().modify(|_, w| {
        w.afiorst()
            .set_bit()
            .ioparst()
            .set_bit()
            .iopbrst()
            .set_bit()
            .iopdrst()
            .set_bit()
    });
    rcc.rcc_apb2prst().modify(|_, w| {
        w.afiorst()
            .clear_bit()
            .ioparst()
            .clear_bit()
            .iopbrst()
            .clear_bit()
            .iopdrst()
            .clear_bit()
    });
    rcc.rcc_apb2pclken().modify(|_, w| {
        w.afioen()
            .set_bit()
            .iopaen()
            .set_bit()
            .iopben()
            .set_bit()
            .iopden()
            .set_bit()
    });
    // Force PA8 latch LOW and pre-latch PD14 HIGH (active-low LCD_BL off) before attaching AF2.
    reset_bits_a(port_a, 1 << 8);
    set_bits_d(port_d, 1 << 14);
    configure_pin_d(
        port_d,
        14,
        PinCfg {
            mode: Mode::Alt,
            open_drain: false,
            pull: Pull::None,
            drive: Drive::Low2Ma,
            high_slew: true,
            af: 2,
        },
    );
    init_inputs_and_lcd(port_a, port_b);
    init_pwm_i2c_and_misc(port_a, port_b, port_d, attach_heater_pwm);
}

fn init_inputs_and_lcd(port_a: &Gpioa, port_b: &Gpiob) {
    // Buttons: PB3 (OK), PB4 (UP), PB5 (DOWN) as input pull-up (active low).
    let btn = PinCfg {
        mode: Mode::Input,
        open_drain: false,
        pull: Pull::Up,
        drive: Drive::Low2Ma,
        high_slew: false,
        af: 0,
    };
    configure_pin_b(port_b, 3, btn);
    configure_pin_b(port_b, 4, btn);
    configure_pin_b(port_b, 5, btn);

    // ADC analog inputs: PA1 (TEMP), PA2 (3V3), PB0 (VBUS), PB1 (CURR).
    let analog = PinCfg {
        mode: Mode::Analog,
        open_drain: false,
        pull: Pull::None,
        drive: Drive::Low2Ma,
        high_slew: false,
        af: 0,
    };
    configure_pin_a(port_a, 1, analog);
    configure_pin_a(port_a, 2, analog);
    configure_pin_b(port_b, 0, analog);
    configure_pin_b(port_b, 1, analog);

    // LCD control outputs: PA3 (RESET), PA4 (CS), PA6 (DC/CMD).
    let lcd_ctrl = PinCfg {
        mode: Mode::Output,
        open_drain: false,
        pull: Pull::None,
        drive: Drive::High,
        high_slew: true,
        af: 0,
    };
    configure_pin_a(port_a, 3, lcd_ctrl);
    configure_pin_a(port_a, 4, lcd_ctrl);
    configure_pin_a(port_a, 6, lcd_ctrl);
    set_bits_a(port_a, (1 << 4) | (1 << 6));

    // SPI1 pins PA5 (SCK), PA7 (MOSI): N32L40x errata 6.1.3 requires Out_PP first, then AF0.
    let spi_step1 = PinCfg {
        mode: Mode::Output,
        open_drain: false,
        pull: Pull::Up,
        drive: Drive::High,
        high_slew: true,
        af: 0,
    };
    configure_pin_a(port_a, 5, spi_step1);
    configure_pin_a(port_a, 7, spi_step1);
    let spi_af = PinCfg {
        mode: Mode::Alt,
        ..spi_step1
    };
    configure_pin_a(port_a, 5, spi_af);
    configure_pin_a(port_a, 7, spi_af);
}

fn init_pwm_i2c_and_misc(port_a: &Gpioa, port_b: &Gpiob, port_d: &Gpiod, attach_heater_pwm: bool) {
    // Heater PWM PA8: forced GPIO low unless heater stage is enabled.
    reset_bits_a(port_a, 1 << 8);
    let pwr_out = if attach_heater_pwm {
        PinCfg {
            mode: Mode::Alt,
            open_drain: false,
            pull: Pull::None,
            drive: Drive::Low2Ma,
            high_slew: true,
            af: 2,
        }
    } else {
        PinCfg {
            mode: Mode::Output,
            open_drain: false,
            pull: Pull::None,
            drive: Drive::Low2Ma,
            high_slew: false,
            af: 0,
        }
    };
    configure_pin_a(port_a, 8, pwr_out);

    // Buzzer PA15 (AF5 TIM2_CH1); PD14 (LCD_BL) is already attached in init_gpio.
    configure_pin_a(
        port_a,
        15,
        PinCfg {
            mode: Mode::Alt,
            open_drain: false,
            pull: Pull::None,
            drive: Drive::Low2Ma,
            high_slew: true,
            af: 5,
        },
    );

    // Soft-I2C PA9 (SCL), PA10 (SDA): open-drain + pull-up, start high.
    set_bits_a(port_a, (1 << 9) | (1 << 10));
    let i2c_pin = PinCfg {
        mode: Mode::Output,
        open_drain: true,
        pull: Pull::Up,
        drive: Drive::High,
        high_slew: true,
        af: 0,
    };
    configure_pin_a(port_a, 9, i2c_pin);
    configure_pin_a(port_a, 10, i2c_pin);

    // USB-PD CH224 routing: PD15 (USB_CTL = low), PB6 (CFG3 = low), PB7 (CFG2 = high) -> 20 V.
    let misc_out = PinCfg {
        mode: Mode::Output,
        open_drain: false,
        pull: Pull::None,
        drive: Drive::High,
        high_slew: false,
        af: 0,
    };
    configure_pin_d(port_d, 15, misc_out);
    configure_pin_b(port_b, 6, misc_out);
    configure_pin_b(port_b, 7, misc_out);
    reset_bits_d(port_d, 1 << 15);
    reset_bits_b(port_b, 1 << 6);
    set_bits_b(port_b, 1 << 7);

    // LED1 (PA14) and LED2 (PA13): SWD debug pins when `swd` feature is active.
    #[cfg(feature = "swd")]
    let led_cfg = PinCfg {
        mode: Mode::Alt,
        open_drain: false,
        pull: Pull::None,
        drive: Drive::High,
        high_slew: false,
        af: 0,
    };
    #[cfg(not(feature = "swd"))]
    let led_cfg = misc_out;
    #[cfg(not(feature = "swd"))]
    reset_bits_a(port_a, (1 << 13) | (1 << 14));
    configure_pin_a(port_a, 13, led_cfg);
    configure_pin_a(port_a, 14, led_cfg);
}

#[expect(unsafe_code, reason = "reads Gpiob input data register atomically")]
#[inline]
pub fn read_buttons() -> PhysicalButtons {
    // SAFETY: Reading Gpiob.PID is a lock-free single-word MMIO read.
    let pid = unsafe { (*Gpiob::PTR).gpiox_pid().read().bits() };
    PhysicalButtons {
        ok: (pid & (1 << 3)) == 0,
        up: (pid & (1 << 4)) == 0,
        down: (pid & (1 << 5)) == 0,
    }
}

#[cfg_attr(
    not(feature = "swd"),
    expect(
        unsafe_code,
        reason = "atomic BSRR/BRR write to PA14 button backlight LED"
    )
)]
#[inline]
pub fn set_led1(on: bool) {
    #[cfg(not(feature = "swd"))]
    // SAFETY: PBSC/PBC are atomic set/reset registers on Gpioa affecting only bit 14.
    unsafe {
        if on {
            (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(1 << 14));
        } else {
            (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(1 << 14));
        }
    }
    #[cfg(feature = "swd")]
    let _ = on;
}

#[cfg_attr(
    not(feature = "swd"),
    expect(unsafe_code, reason = "atomic BSRR/BRR write to PA13 status LED")
)]
#[inline]
pub fn set_led2(on: bool) {
    #[cfg(not(feature = "swd"))]
    // SAFETY: PBSC/PBC are atomic set/reset registers on Gpioa affecting only bit 13.
    unsafe {
        if on {
            (*Gpioa::PTR).gpiox_pbsc().write(|w| w.bits(1 << 13));
        } else {
            (*Gpioa::PTR).gpiox_pbc().write(|w| w.bits(1 << 13));
        }
    }
    #[cfg(feature = "swd")]
    let _ = on;
}

#[expect(unsafe_code, reason = "configures GPIO register fields by pin index")]
fn configure_pin(port: &n32l403_pac::gpioa::RegisterBlock, pin: u8, cfg: PinCfg) {
    let shift2 = u32::from(pin) * 2;
    let mask2 = !(0b11u32 << shift2);
    let bit = 1u32 << pin;
    // SAFETY: All register bit masks strictly target `pin` in 0..16 using verified N32L403 layout.
    unsafe {
        if matches!(cfg.pull, Pull::Up) {
            // Drive POD=1 before switching mode so SPI1 errata 6.1.3 step 1 holds SCK/MOSI HIGH
            // (Mode 3 idle polarity).
            port.gpiox_pbsc().write(|w| w.bits(bit));
        }
        if pin < 8 {
            let s4 = u32::from(pin) * 4;
            port.gpiox_afl()
                .modify(|r, w| w.bits((r.bits() & !(0xFu32 << s4)) | (u32::from(cfg.af) << s4)));
        } else {
            let s4 = u32::from(pin - 8) * 4;
            port.gpiox_afh()
                .modify(|r, w| w.bits((r.bits() & !(0xFu32 << s4)) | (u32::from(cfg.af) << s4)));
        }
        port.gpiox_pmode()
            .modify(|r, w| w.bits((r.bits() & mask2) | ((cfg.mode as u32) << shift2)));
        port.gpiox_pupd()
            .modify(|r, w| w.bits((r.bits() & mask2) | ((cfg.pull as u32) << shift2)));
        port.gpiox_ds()
            .modify(|r, w| w.bits((r.bits() & mask2) | ((cfg.drive as u32) << shift2)));
        // N32L403 GPIO_SR uses bit=0 for high slew rate and bit=1 for low slew rate.
        port.gpiox_sr().modify(|r, w| {
            let v = if cfg.high_slew {
                r.bits() & !bit
            } else {
                r.bits() | bit
            };
            w.bits(v)
        });
        port.gpiox_potype().modify(|r, w| {
            let v = if cfg.open_drain {
                r.bits() | bit
            } else {
                r.bits() & !bit
            };
            w.bits(v)
        });
    }
}

fn configure_pin_a(port: &Gpioa, pin: u8, cfg: PinCfg) {
    configure_pin(port, pin, cfg);
}

fn configure_pin_b(port: &Gpiob, pin: u8, cfg: PinCfg) {
    configure_pin(port, pin, cfg);
}

fn configure_pin_d(port: &Gpiod, pin: u8, cfg: PinCfg) {
    configure_pin(port, pin, cfg);
}

#[expect(unsafe_code, reason = "atomic set register write")]
fn set_bits_a(port: &Gpioa, mask: u32) {
    // SAFETY: PBSC sets only bits present in `mask`.
    port.gpiox_pbsc().write(|w| unsafe { w.bits(mask) });
}

#[expect(unsafe_code, reason = "atomic reset register write")]
fn reset_bits_a(port: &Gpioa, mask: u32) {
    // SAFETY: PBC resets only bits present in `mask`.
    port.gpiox_pbc().write(|w| unsafe { w.bits(mask) });
}

#[expect(unsafe_code, reason = "atomic set register write")]
fn set_bits_b(port: &Gpiob, mask: u32) {
    // SAFETY: PBSC sets only bits present in `mask`.
    port.gpiox_pbsc().write(|w| unsafe { w.bits(mask) });
}

#[expect(unsafe_code, reason = "atomic reset register write")]
fn reset_bits_b(port: &Gpiob, mask: u32) {
    // SAFETY: PBC resets only bits present in `mask`.
    port.gpiox_pbc().write(|w| unsafe { w.bits(mask) });
}

#[expect(unsafe_code, reason = "atomic set register write")]
fn set_bits_d(port: &Gpiod, mask: u32) {
    // SAFETY: PBSC sets only bits present in `mask`.
    port.gpiox_pbsc().write(|w| unsafe { w.bits(mask) });
}

#[expect(unsafe_code, reason = "atomic reset register write")]
fn reset_bits_d(port: &Gpiod, mask: u32) {
    // SAFETY: PBC resets only bits present in `mask`.
    port.gpiox_pbc().write(|w| unsafe { w.bits(mask) });
}
