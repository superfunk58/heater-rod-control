# Agent Rules

## Never upload
Never run OTA or serial uploads to the ESP32 device (no `pio run --target upload`, no `uploadfs`, no esptool). Only test-compile with `pio run`. The user flashes manually.

## Always tell the user what to upload
After making changes, always state clearly what the user needs to flash:
- **Firmware only** — if only `src/` files changed (`pio run --target upload`)
- **Filesystem only** — if only `data/www/` files changed (`pio run --target uploadfs`)
- **Both** — if both `src/` and `data/www/` changed
