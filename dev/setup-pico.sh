#!/usr/bin/env bash
set -e

# ZeroClaw Pico Setup Script
# Compiles and flashes the GPIO Bridge firmware to a Raspberry Pi Pico.

echo "==> ZeroClaw Pico Bridge Setup"

# 1. Check/Install Rust Target
if ! rustup target list --installed | grep -q "thumbv6m-none-eabi"; then
    echo "--> Installing Rust target: thumbv6m-none-eabi..."
    rustup target add thumbv6m-none-eabi
fi

# 2. Check/Install elf2uf2-rs (Flash tool)
if ! command -v elf2uf2-rs &> /dev/null; then
    echo "--> Installing elf2uf2-rs (UF2 flashing tool)..."
    cargo install elf2uf2-rs --locked
fi

# 3. Build Firmware
echo "--> Building Firmware (Release)..."
cd "$(dirname "$0")/../firmware/pico"
cargo build --release

# 4. Flash Instructions
BINARY_PATH="target/thumbv6m-none-eabi/release/zeroclaw-pico"

echo ""
echo "--------------------------------------------------------"
echo "READY TO FLASH!"
echo "1. Unplug your Raspberry Pi Pico."
echo "2. Hold down the white BOOTSEL button."
echo "3. Plug the Pico into USB while holding the button."
echo "4. Release the button once plugged in."
echo "--------------------------------------------------------"
echo "Waiting for Pico Mass Storage device..."

# 5. Flash (elf2uf2-rs automatically finds the mounted drive)
until elf2uf2-rs "$BINARY_PATH"; do
    sleep 1
done

echo "==> Success! Pico is now a ZeroClaw Bridge."
echo "    You can configure it in config.toml with path='/dev/ttyACM0' (or similar)."