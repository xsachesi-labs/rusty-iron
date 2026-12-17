# Rusty Iron

Rust firmware for the FNIRSI HS-02A soldering iron (Nations N32L403 Cortex-M4F at 64 MHz, ST7735S 160x80 IPS LCD, KXTJ3 accelerometer, CH224K USB-PD controller, and C245 cartridges).

## Features

- Dual-gain 20 Hz integer PID controller with hold-gain transition, integral rate gating, power limiting, and 100 W thermal regulation.
- Synchronized shunt current probe (`PB1`) measuring cold tip resistance and detecting shorted cartridges before energizing the heater.
- Hardware ADC analog watchdog overcurrent latch, contact-bounce open-tip filtering, sliding-window thermal runaway detection, dual-liveness watchdog supervision, and raw-register fault cutoff on `PA8`.
- 2bpp antialiased Manrope card interface across home, soldering, sleep, settings, calibration, warning, and debug screens with dirty-column SPI updates, KXTJ3 auto-rotation, and 60 s idle display sleep.
- CRC32 ping-pong settings storage across two 2 KB flash pages (`0x0801E800` and `0x0801F000`), leaving the stock factory calibration page (`0x0801F800`) read-only.

## Interface

Pixel-exact 4x captures (640x320 from the native 160x80 2bpp RGB565 framebuffer), regenerated with `just previews`:

| Home | Soldering |
| --- | --- |
| ![Home screen](docs/previews/home.png) | ![Soldering screen](docs/previews/soldering.png) |
| Boost | Sleep |
| ![Boost screen](docs/previews/boost.png) | ![Sleep screen](docs/previews/sleep.png) |
| Settings menu | Settings editor |
| ![Settings category screen](docs/previews/settings-category.png) | ![Settings editor screen](docs/previews/settings-edit.png) |
| Voltage calibration | Debug sensors |
| ![Live Vin calibration screen](docs/previews/cal-vin.png) | ![Debug live sensors screen](docs/previews/debug.png) |
| No tip | Shorted tip |
| ![No tip screen](docs/previews/no-tip.png) | ![Shorted tip screen](docs/previews/short.png) |

## Workspace layout

- `crates/iron-core`: `no_std`, `#![forbid(unsafe_code)]` thermal model, PID controller, safety filters, settings journal, input mapper, motion tracker, and operating-mode state machine.
- `crates/iron-ui-160x80`: `no_std`, `#![forbid(unsafe_code)]` 2bpp framebuffer, dirty-column flusher, Manrope glyph tables, and screen renderers.
- `crates/board-hs02a`: N32L403 clock, GPIO, timer, ADC/DMA, SPI/ST7735S, soft-I2C KXTJ3, internal flash, and IWDG drivers.
- `crates/fw-hs02a`: RTIC firmware entry point, interrupt scheduling, fault handlers, and optional bring-up or SWD feature profiles.
- `crates/n32l403-pac`: Peripheral Access Crate generated from the patched `N32L403.svd`.
- `tools/xtask`: SVD patcher, 16-byte `bin\0` bootloader image packer with vector-table validation, and pixel-exact UI preview renderer.

## Build and test

Requires Rust with the `thumbv7em-none-eabihf` target, `arm-none-eabi-objcopy` and `arm-none-eabi-size`, `just`, and `udisksctl` (for flashing on Linux).

```bash
rustup target add thumbv7em-none-eabihf
just test
just check
just build
```

`just build` writes the flashable 16-byte headered image to `target/hs02a_firmware.bin`. Optional firmware profiles can be passed as Cargo flags:

- `just build --features stage-safe`: LCD, buttons, backlight, and LEDs only; heater `PA8` forced GPIO low.
- `just build --features stage-sensors`: adds ADC/DMA, KXTJ3 IMU, and flash diagnostics; heater `PA8` forced GPIO low.
- `just build --features power-cap-20w`: full firmware capped at 20 W for initial thermal testing.
- `just build --features swd`: keeps `PA13`/`PA14` in SWD mode, disables IWDG, and enables `defmt-rtt` logging.

## Flashing

1. Unplug the HS-02A, hold `OK`, and plug in USB-C to enter the `BOOTLOADER` USB mass-storage device (`19f5:5720`).
2. Run `just flash` before the bootloader auto-reboot timeout (~90 seconds).

The factory bootloader commits flash after the image is copied twice with `sync` between writes. `just flash` validates the `bin\0` header and 100 KB region limit, mounts the volume if needed, and performs both writes.

## Calibration

Units with a valid factory calibration page at `0x0801F800` use the factory curve directly. Units without factory calibration use the built-in curve and display `NO CAL` on the home screen until calibrated:

- Boiling water calibration: `Settings -> Advanced -> Calibrate 100C` with the tip immersed in boiling water.
- Cold junction offset: `Settings -> Advanced -> Calibrate CJC` with a cold tip at room temperature.
- Supply voltage calibration: `Settings -> Advanced -> Calibrate Vin` while comparing against a voltmeter on Vbus.

## License and credits

Licensed under the GNU General Public License v3.0 or later (see [LICENSE](LICENSE)).

- Hardware pinout and HS-02 board reverse-engineering: PanKleszcz, OK2CM, bugparty, and coldjunction.
- Control and UX design reference: IronOS by Ben V. Brown (Ralim) and contributors.
- Bundled font under SIL Open Font License 1.1: Manrope (`licenses/Manrope-OFL.txt`).
