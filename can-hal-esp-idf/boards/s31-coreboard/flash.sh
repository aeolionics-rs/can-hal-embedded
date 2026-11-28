#!/bin/sh
# SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
#
# SPDX-License-Identifier: MIT OR Apache-2.0
#
# The runner: flashes the ELF cargo built ($1) and monitors it, with the bootloader ESP-IDF built
# beside it, for 64 KB MMU pages (espflash 4.6's bundled one is for 32 KB). With other boards on USB,
# set ESPFLASH_PORT to the S31's port, which espflash reads; otherwise it may pick another. An
# example's ELF is in examples/, the bootloader a level up, beside the binaries'.
set -eu
elf=$1
shift
bootloader=$(ls -t "$(dirname "$elf")"/../build/esp-idf-sys-*/out/build/bootloader/bootloader.bin | head -1)
exec espflash flash --monitor --flash-size 16mb --mmu-page-size 0x10000 --bootloader "$bootloader" \
    "$elf" "$@"
