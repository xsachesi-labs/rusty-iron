# FNIRSI HS-02A Rust firmware build, check, and flashing tasks.
#
# `build` compiles the ARM ELF and packs target/hs02a_firmware.bin; `flash` only
# validates and copies the prebuilt image onto the USB bootloader volume, so build
# and flash can run in different environments (for example container build, host flash).
#
#   just build
#   just check
#   just test
#   just flash

set shell := ["bash", "-euo", "pipefail", "-c"]

target := "thumbv7em-none-eabihf"
elf := "target/" + target + "/release/fw-hs02a"
firmware := "target/hs02a_firmware.bin"
bootloader_dev := "/dev/disk/by-label/BOOTLOADER"
max_firmware_bytes := "102416"

default:
    @just --list

# Build the release ARM firmware ELF and 16-byte headered bootloader image.
build *features:
    cargo build --release --locked -p fw-hs02a --target {{target}} {{features}}
    cargo run --locked -p xtask -- pack-firmware {{elf}} {{firmware}}

# Check formatting and clippy lints across host crates and all ARM feature profiles.
check:
    cargo fmt --all -- --check
    cargo clippy --locked --all-targets -- -D warnings
    cargo clippy --locked -p fw-hs02a --target {{target}} -- -D warnings
    cargo clippy --locked -p fw-hs02a --target {{target}} --features stage-safe -- -D warnings
    cargo clippy --locked -p fw-hs02a --target {{target}} --features stage-sensors -- -D warnings
    cargo clippy --locked -p fw-hs02a --target {{target}} --features power-cap-20w -- -D warnings
    cargo clippy --locked -p fw-hs02a --target {{target}} --features swd -- -D warnings

# Run host unit and integration tests for iron-core, iron-ui-160x80, and xtask.
test:
    cargo test --locked

# Flash the prebuilt firmware image to the HS-02A USB bootloader. Does not build.
flash:
    #!/usr/bin/env bash
    set -euo pipefail
    if [ ! -f "{{firmware}}" ]; then
        echo "error: {{firmware}} missing; run 'just build' first" >&2
        exit 1
    fi
    size="$(stat -c '%s' "{{firmware}}")"
    magic="$(od -An -tx1 -N4 "{{firmware}}" | tr -d ' \n')"
    hdr_len="$(od -An -tu4 -j4 -N4 "{{firmware}}" | tr -d ' \n')"
    if [ "$magic" != "62696e00" ] || [ "$size" -lt 24 ] || [ "$size" -gt "{{max_firmware_bytes}}" ] || [ $((size - 16)) -ne "$hdr_len" ]; then
        echo "error: {{firmware}} failed header/size validation (magic=$magic size=$size hdr_len=$hdr_len max={{max_firmware_bytes}})" >&2
        exit 1
    fi
    if [ ! -b "{{bootloader_dev}}" ]; then
        echo "error: {{bootloader_dev}} not found; hold OK while plugging in USB-C" >&2
        exit 1
    fi
    mnt="$(findmnt -n -o TARGET "{{bootloader_dev}}" || true)"
    if [ -z "$mnt" ]; then
        udisksctl mount -b "{{bootloader_dev}}"
        mnt="$(findmnt -n -o TARGET "{{bootloader_dev}}")"
    fi
    # The N32L403 USB bootloader requires two copies with sync to commit flash.
    cp "{{firmware}}" "$mnt/firmware.bin" && sync
    cp "{{firmware}}" "$mnt/firmware.bin" && sync
    echo "flashed {{firmware}} to $mnt/firmware.bin"

# Render pixel-exact 4x scaled UI preview PNGs from iron-ui-160x80 into docs/previews/.
previews:
    cargo run --locked -p xtask -- render-previews docs/previews

# Regenerate crates/n32l403-pac from the patched N32L403 SVD.
gen-pac:
    cargo run --locked -p xtask -- patch-svd
    svd2rust -i crates/n32l403-pac/svd/N32L403.patched.svd -o crates/n32l403-pac --target cortex-m --edition 2024 --reexport-core-peripherals --reexport-interrupt
    mv crates/n32l403-pac/lib.rs crates/n32l403-pac/src/lib.rs
    rustfmt --edition 2024 crates/n32l403-pac/src/lib.rs

# Remove cargo build artifacts.
clean:
    cargo clean
