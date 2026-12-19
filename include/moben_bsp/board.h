/*
 * Moben Gen1 Board Facade
 *
 * Central entry point for hardware bring-up, event dispatcher injection,
 * peripheral access, and safe power-off sequencing.
 */

#pragma once

#include <functional>
#include <memory>
#include <mutex>

#include "moben_bsp/board_config.h"
#include "moben_bsp/button.h"
#include "moben_bsp/epaper_driver.h"
#include "moben_bsp/pmic.h"

#if CONFIG_MOBEN_BSP_ENABLE_AUDIO
#include "moben_bsp/pdm_microphone.h"
#endif

#if CONFIG_MOBEN_BSP_ENABLE_CELLULAR
#include "moben_bsp/modem_power.h"
#endif

struct MobenBoardConfig {
    // Optional default dispatcher used by asynchronous drivers (such as
    // CellularModem) when no per-instance dispatcher is configured.
    MobenEventDispatcher event_dispatcher;
    // Optional external 535-byte LUT waveforms for SSD2677 panels.
    // Unset (nullptr) fields fall back to the controller's built-in OTP waveform.
    Ssd2677ExternalLuts ssd2677_luts;
    // Park 4G modem control GPIOs early at boot to avoid standby leakage.
    bool prepare_modem_pins_on_boot = true;
};

struct MobenShutdownOptions {
    // Gracefully power off the 4G modem synchronously before PMIC cuts DCDC1.
    // Set false on emergency battery/thermal shutdowns where cutting power has priority.
    bool power_off_modem = true;
    // Sleep the e-paper panel and collapse its power rail before cutting DCDC1.
    // Set false if the caller's display/GUI task already owns and powered down the panel.
    bool power_off_display = true;
    // Disable the PDM microphone LDO rail before cutting DCDC1.
    bool power_off_audio = true;
};

class MobenBoard {
public:
    static MobenBoard& GetInstance();

    MobenBoard(const MobenBoard&) = delete;
    MobenBoard& operator=(const MobenBoard&) = delete;

    // Early board bring-up: installs the optional event dispatcher and parks
    // modem pins in a zero-leakage state. Safe to call more than once.
    void Init(const MobenBoardConfig& config = MobenBoardConfig{});

    // Replace or clear the default async event dispatcher.
    void SetEventDispatcher(MobenEventDispatcher dispatcher);
    MobenEventDispatcher GetEventDispatcher() const;

    // Hardware singleton accessors.
    Pmic& GetPmic();
    EPaperDriver* GetDisplay();

    // Board-level button abstraction (direct GPIO on Gen1; mixed GPIO + I2C expander on Gen2).
    std::unique_ptr<Button> CreateButton(BoardButton button,
                                         uint16_t long_press_time_ms = 0,
                                         uint16_t short_press_time_ms = 0,
                                         bool enable_power_save = false);
    bool IsButtonPressed(BoardButton button) const;

#if CONFIG_MOBEN_BSP_ENABLE_AUDIO
    PdmMicrophone& GetMicrophone();
#endif

#if CONFIG_MOBEN_BSP_ENABLE_CELLULAR
    ModemPowerController& GetModemPower();
#endif

    // Safe hardware power-off sequence:
    //   1. Optionally disable PDM mic power rail
    //   2. Optionally sleep e-paper display and collapse its rail with RES held low
    //   3. Optionally power off the 4G modem synchronously
    //   4. Cut system power via PMIC AXP2101 PowerOff()
    void Shutdown(const MobenShutdownOptions& options = MobenShutdownOptions{});

private:
    MobenBoard() = default;

    mutable std::mutex mutex_;
    MobenEventDispatcher event_dispatcher_;
    bool initialized_ = false;
};
