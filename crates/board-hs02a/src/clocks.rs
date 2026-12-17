//! N32L403 silicon startup, 64 MHz PLL clock tree, `SysTick`, and busy-wait delays.

use core::ptr;

use cortex_m::asm;
use cortex_m::peripheral::SYST;
use cortex_m::peripheral::syst::SystClkSource;
use n32l403_pac::{Flash, Pwr, Rcc};

pub const SYSCLK_HZ: u32 = 64_000_000;
const SRAM_VOL_ADDR: *mut u32 = 0x4000_1820 as *mut u32;

/// Calibrated busy-wait in microseconds at 64 MHz `SYSCLK` (safe inside `#[init]` with IRQs off).
#[inline]
pub fn delay_us(us: u32) {
    // `asm::delay` executes `subs + taken bne` (3 cycles/iter on Cortex-M4F): 22 * 3 = 66 cycles/us.
    asm::delay(us.saturating_mul(22));
}

/// Calibrated busy-wait in milliseconds at 64 MHz `SYSCLK`.
#[inline]
pub fn delay_ms(ms: u32) {
    for _ in 0..ms {
        delay_us(1_000);
    }
}

/// Applies N32L403 vendor `SystemInit()` power/flash tuning and configures 64 MHz PLL clocks:
/// - `SYSCLK = AHB = 64 MHz` (HSI 16 MHz / 2 * 8), `FLASH` 1 wait state + ICACHE + prefetch
/// - `APB1 = 16 MHz` (timers 32 MHz), `APB2 = 32 MHz` (timers 64 MHz)
/// - `TIM1` clock = 64 MHz, `ADC_CLK = PLL / 8 = 8 MHz`, `ADC_1MCLK = HSI / 16 = 1 MHz`
pub fn init_silicon_and_clocks(rcc: &Rcc, flash: &Flash, pwr: &Pwr) {
    switch_to_hsi_and_scrub_bootloader_clocks(rcc);
    configure_core_voltage_1v(rcc, pwr);
    configure_flash_for_64mhz(flash);
    configure_pll_64mhz(rcc);
}

#[expect(unsafe_code, reason = "writes RCC_CLKINT and clock switch bitfields")]
fn switch_to_hsi_and_scrub_bootloader_clocks(rcc: &Rcc) {
    // SAFETY: 0x04BF_8000 clears all RCC_CLKINT flags and disables all clock IRQs.
    rcc.rcc_clkint().write(|w| unsafe { w.bits(0x04BF_8000) });
    rcc.rcc_apb1prst().modify(|_, w| w.usbrst().set_bit());
    rcc.rcc_apb1prst().modify(|_, w| w.usbrst().clear_bit());
    rcc.rcc_apb1pclken().modify(|_, w| w.usben().clear_bit());

    // Drop down to 16 MHz HSI before altering core voltage, SRAM margin, or PLL settings.
    rcc.rcc_ctrl().modify(|_, w| w.hsien().set_bit());
    while !rcc.rcc_ctrl().read().hsirdf().bit_is_set() {}

    // SAFETY: SCLKSW = 0b01 selects HSI as system clock.
    rcc.rcc_cfg()
        .modify(|_, w| unsafe { w.sclksw().bits(0b01) });
    while rcc.rcc_cfg().read().sclksts().bits() != 0b01 {}

    // Disable bootloader PLL, HSE, HSE bypass, and HSE clock security (prevents stray NMI).
    rcc.rcc_ctrl().modify(|_, w| {
        w.pllen()
            .clear_bit()
            .hseen()
            .clear_bit()
            .hsebp()
            .clear_bit()
            .clkssen()
            .clear_bit()
    });
    while rcc.rcc_ctrl().read().pllrdf().bit_is_set() {}
}

#[expect(
    unsafe_code,
    reason = "writes undocumented N32L403 SRAM_VOL register and PWR_CTRL1.MRSEL"
)]
fn configure_core_voltage_1v(rcc: &Rcc, pwr: &Pwr) {
    rcc.rcc_apb1pclken().modify(|_, w| w.pwren().set_bit());

    // Required N32L403 1.0 V regulator sequence: wait MRF=1, set SRAM_VOL,
    // write MRSEL=0b10 (1.0 V), then wait MRF=0 and MRF=1.
    let mut guard = 2_000u32;
    while !pwr.pwr_sts2().read().mrf().bit_is_set() && guard > 0 {
        guard -= 1;
    }
    // SAFETY: 0x4000_1820 is the N32L403 AFEC SRAM read-margin control register.
    unsafe {
        let val = ptr::read_volatile(SRAM_VOL_ADDR);
        ptr::write_volatile(SRAM_VOL_ADDR, val | (1 << 25));
    }
    // SAFETY: MRSEL = 0b10 selects valid regulator range 2 (1.0 V, PWR_CTRL1_MRSEL2 = 0x0400).
    pwr.pwr_ctrl1()
        .modify(|_, w| unsafe { w.mrsel().bits(0b10) });
    guard = 2_000;
    while pwr.pwr_sts2().read().mrf().bit_is_set() && guard > 0 {
        guard -= 1;
    }
    guard = 2_000;
    while !pwr.pwr_sts2().read().mrf().bit_is_set() && guard > 0 {
        guard -= 1;
    }
}

#[expect(unsafe_code, reason = "sets 1 Flash wait state in FLASH_AC.LATENCY")]
fn configure_flash_for_64mhz(flash: &Flash) {
    flash
        .flash_ac()
        .modify(|_, w| w.icahen().set_bit().prftbfe().set_bit());
    if flash.flash_ac().read().lvmf().bit_is_set() {
        flash.flash_ac().modify(|_, w| w.lvmen().clear_bit());
    }
    // SAFETY: LATENCY = 1 cycle for 32 MHz < SYSCLK <= 64 MHz (set before switching to PLL).
    flash
        .flash_ac()
        .modify(|_, w| unsafe { w.latency().bits(1) });
}

#[expect(unsafe_code, reason = "configures N32L403 PLL and bus prescalers")]
fn configure_pll_64mhz(rcc: &Rcc) {
    // HSI / 2 (8 MHz) -> PLL * 8 = 64 MHz (PLLMULFCT = 6 = 8 - 2, PLLMULFCT_H = 0).
    rcc.rcc_pllhsipre()
        .modify(|_, w| w.pllhsipre().set_bit().pllsrcdiv().clear_bit());
    // SAFETY: Valid N32L403 bus prescaler and PLL multiplier encodings from n32l40x.h.
    rcc.rcc_cfg().modify(|_, w| unsafe {
        w.pllsrc()
            .clear_bit()
            .pllmulfct()
            .bits(6)
            .pllmulfct_h()
            .clear_bit()
            .ahbpres()
            .bits(0b0000) // /1 -> 64 MHz
            .apb1pres()
            .bits(0b101) // /4 -> 16 MHz (timers 32 MHz)
            .apb2pres()
            .bits(0b100) // /2 -> 32 MHz (timers 64 MHz)
    });

    rcc.rcc_ctrl().modify(|_, w| w.pllen().set_bit());
    while !rcc.rcc_ctrl().read().pllrdf().bit_is_set() {}

    // SAFETY: SCLKSW = 0b11 selects PLL.
    rcc.rcc_cfg()
        .modify(|_, w| unsafe { w.sclksw().bits(0b11) });
    while rcc.rcc_cfg().read().sclksts().bits() != 0b11 {}

    // TIM18CLK = 64 MHz, ADCPLLCLK = PLL / 8 (8 MHz), ADCHCLK = /1, ADC1MCLK = HSI / 16 (1 MHz).
    // SAFETY: Valid N32L403 RCC_CFG2 divider and source bitfields.
    rcc.rcc_cfg2().modify(|_, w| unsafe {
        w.timclksel()
            .clear_bit()
            .adcpllpres()
            .bits(0b10100)
            .adchpres()
            .bits(0)
            .adc1msel()
            .clear_bit()
            .adc1mpres()
            .bits(15)
    });
}

/// Configures Cortex-M `SysTick` at 1 kHz using 64 MHz `HCLK` (reload `64_000 - 1`).
pub fn init_systick(syst: &mut SYST) {
    syst.disable_counter();
    syst.set_clock_source(SystClkSource::Core);
    syst.set_reload(SYSCLK_HZ / 1_000 - 1);
    syst.clear_current();
    syst.enable_interrupt();
    syst.enable_counter();
}
