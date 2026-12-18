# Moben Gen1 BSP (`moben_gen1_bsp`)

Standalone ESP-IDF Board Support Package (BSP) for Moben Gen1 hardware (`ESP32-S3` / `ESP32-C5`).

## Modules

- **Board Facade (`moben_bsp/board.h`)**: Unified early boot pin parking, optional async `MobenEventDispatcher` injection, hardware accessors, and safe power-off sequencing (`MobenBoard::Shutdown()`).
- **Power (`moben_bsp/pmic.h`, `moben_bsp/axp2101.h`)**: AXP2101 PMIC rails (DCDC1, ALDO1 mic, ALDO3 e-paper), fuel gauge, NTC battery temperature, and IRQ handling.
- **Display (`moben_bsp/epaper_driver.h`, `moben_bsp/epaper_bus.h`)**: 3.97" 480x800 e-paper bus and auto-probed `SSD1677` / `SSD2677` drivers (full, partial, invert-partial, 4-gray).
- **Input (`moben_bsp/button.h`)**: Physical button wrapper and `PowerSaveButton` light-sleep wake control.
- **Audio (`moben_bsp/pdm_microphone.h`)**: Optional (`CONFIG_MOBEN_BSP_ENABLE_AUDIO`) 48 kHz PDM microphone PCM capture.
- **Network (`moben_bsp/wifi_modem.h`, `moben_bsp/cellular_modem.h`, `moben_bsp/modem_power.h`)**: Optional (`CONFIG_MOBEN_BSP_ENABLE_WIFI`, `CONFIG_MOBEN_BSP_ENABLE_CELLULAR`) Wi-Fi station wrapper, 4G `uart_eth_modem` wrapper with injectable SIM APN resolver, and closed-loop 4G power controller.

## Quick Start

```cpp
#include "moben_bsp/board.h"

auto& board = MobenBoard::GetInstance();
board.Init();

auto& pmic = board.GetPmic();
auto* epd = board.GetDisplay();
// ...
board.Shutdown();
```
