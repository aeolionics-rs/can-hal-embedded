#!/bin/sh
# SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
#
# SPDX-License-Identifier: MIT OR Apache-2.0
#
# Checks the library and its programs for each chip named, or for all of them with no
# arguments: `check.sh`, `check.sh esp32c5`.
#
# For a chip it lints the library (clippy lints only a workspace's own
# packages, so it can't be done from the chip's workspace, where the library is
# a path dependency), then checks the formatting of, lints and builds the
# chip's programs. The library's lock is resolved afresh for each chip, as each
# has an esp-hal of its own.
set -eu
cd "$(dirname "$0")"
ESP_HAL_REV=30901fac5ac033b4116542d847265346eabc0052

esp32() {
    echo "== can-hal-esp-hal, ESP32 (esp toolchain, esp-hal 1.2)"
    rm -f Cargo.lock
    cargo +esp clippy --target xtensa-esp32-none-elf -Z build-std=core --features esp32 --target-dir target/lint-esp32 -- -D warnings

    echo "== programs, ESP32"
    (if [ -f "$HOME/export-esp.sh" ]; then . "$HOME/export-esp.sh"; fi; cd esp32 && cargo clippy --release -- -D warnings && cargo build --release)
    # Formatted with the same rustfmt as the others: the esp toolchain's is older.
    (cd esp32 && cargo +1.100.0 fmt --check)
}

esp32s3() {
    echo "== can-hal-esp-hal, ESP32-S3 (esp toolchain, esp-hal 1.2)"
    rm -f Cargo.lock
    cargo +esp clippy --target xtensa-esp32s3-none-elf -Z build-std=core --features esp32s3 --target-dir target/lint-esp32s3 -- -D warnings

    echo "== programs, ESP32-S3"
    # espup's environment puts the Xtensa GCC linker on PATH.
    (if [ -f "$HOME/export-esp.sh" ]; then . "$HOME/export-esp.sh"; fi; cd esp32s3 && cargo clippy --release -- -D warnings && cargo build --release)
}

esp32c5() {
    echo "== can-hal-esp-hal, ESP32-C5 (Rust 1.100, esp-hal main at $ESP_HAL_REV)"
    rm -f Cargo.lock
    cargo +1.100.0 fmt --check
    cargo +1.100.0 clippy --target riscv32imac-unknown-none-elf --features esp32c5 --target-dir target/lint-esp32c5 \
        --config 'patch.crates-io.esp-hal.git="https://github.com/esp-rs/esp-hal"' \
        --config "patch.crates-io.esp-hal.rev=\"$ESP_HAL_REV\"" -- -D warnings

    echo "== programs, ESP32-C5"
    (cd esp32c5 && cargo fmt --check && cargo clippy --release -- -D warnings && cargo build --release)
    # The S3's programs are formatted with the same rustfmt: the esp toolchain's
    # is older.
    (cd esp32s3 && cargo +1.100.0 fmt --check)
}

esp32c6() {
    echo "== can-hal-esp-hal, ESP32-C6 (Rust 1.100, esp-hal 1.2)"
    rm -f Cargo.lock
    cargo +1.100.0 clippy --target riscv32imac-unknown-none-elf --features esp32c6 --target-dir target/lint-esp32c6 -- -D warnings

    echo "== programs, ESP32-C6"
    (cd esp32c6 && cargo fmt --check && cargo clippy --release -- -D warnings && cargo build --release)
}

[ $# -gt 0 ] || set -- esp32 esp32s3 esp32c5 esp32c6
for chip in "$@"; do
    case "$chip" in
        esp32 | esp32s3 | esp32c5 | esp32c6) "$chip" ;;
        *)
            echo "unknown chip: $chip (esp32, esp32s3, esp32c5 or esp32c6)" >&2
            exit 2
            ;;
    esac
done
