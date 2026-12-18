#pragma once

#include <cstdint>
#include <mutex>
#include <driver/gpio.h>
#include <esp_timer.h>
#include "moben_bsp/board_config.h"

enum class ModemPowerState : uint8_t {
    kUnknown = 0,
    kOff,
    kOn,
    kHeldInReset,
};

struct ModemPowerPins {
    gpio_num_t tx_pin = MODEM_TX_PIN;
    gpio_num_t rx_pin = MODEM_RX_PIN;
    gpio_num_t mrdy_pin = MODEM_MRDY_PIN;
    gpio_num_t srdy_pin = MODEM_SRDY_PIN;
    gpio_num_t reset_pin = MODEM_RESET_PIN;
    gpio_num_t power_pin = MODEM_POWER_PIN;
};

/**
 * Closed-loop hardware power controller for the 4G cellular modem.
 *
 * Without a dedicated STATUS pin on v1.2 hardware, the modem's actual power
 * state is probed via MAIN_TXD (rx_pin) with an internal weak pull-down,
 * combined with a brief active-low MRDY/WAKEUP pulse to distinguish a powered-
 * off module from one that is on but sleeping (VDD_EXT gated).
 *
 * Keeping RESET_N and PWRKEY released (and allowing GPIO sleep isolation so
 * external 100k pull-downs hold Q1/Q3 off) eliminates the standby leakage of
 * holding RESET_N permanently low.
 */
class ModemPowerController {
public:
    static ModemPowerController& GetInstance();

    static const char* StateToString(ModemPowerState state);

    // Ensure RESET_N and PWRKEY are released right at early boot without
    // blocking, before the application decides whether cellular is needed.
    void PreparePinsOnBoot(const ModemPowerPins& pins = ModemPowerPins{});

    // Probe current modem power state. Must only be called while UartEthModem
    // is NOT running (UART/MRDY/SRDY idle).
    ModemPowerState ProbeState(const ModemPowerPins& pins = ModemPowerPins{},
                               bool allow_mrdy_wake = true);

    // Ensure modem is powered ON and ready for UartEthModem::Start().
    // Releases both RESET_N and PWRKEY (no static sleep leakage).
    bool EnsurePowerOn(const ModemPowerPins& pins = ModemPowerPins{},
                       bool reset_if_already_on = true);

    // Ensure modem is powered OFF synchronously and park all 6 modem GPIOs at
    // zero leakage. Use this when cutting system power (e.g. before PMIC
    // PowerOff) so the modem finishes powering down before ESP32 loses power.
    // Falls back to holding RESET_N low only if PWRKEY shutdown cannot turn
    // the module off (or power_pin is GPIO_NUM_NC).
    bool EnsurePowerOff(const ModemPowerPins& pins = ModemPowerPins{},
                        bool allow_reset_fallback = true);

    // Non-blocking closed-loop power-off driven by esp_timer callbacks (< 1 ms
    // on the caller task). Runs the same probe -> 2500 ms PWRKEY -> verify ->
    // retry -> park-pins-floating sequence without blocking UI/main task.
    // Safely cancelled if EnsurePowerOn(), HardReset(), or EnsurePowerOff() is
    // called before completion.
    void RequestPowerOffAsync(const ModemPowerPins& pins = ModemPowerPins{},
                              bool allow_reset_fallback = true);

    // Perform a bounded hardware reset pulse via RESET_N and verify ON state.
    bool HardReset(const ModemPowerPins& pins = ModemPowerPins{});

    ModemPowerState GetState() const;

private:
    enum class AsyncOp : uint8_t {
        kNone = 0,
        kPowerOnPulse,
        kPowerOffColdBootWait,
        kPowerOffProbePassive,
        kPowerOffProbeWake,
        kPowerOffPulse,
        kPowerOffWaitDrop,
        kPowerOffVerifyWake,
    };

    ModemPowerController() = default;
    ModemPowerController(const ModemPowerController&) = delete;
    ModemPowerController& operator=(const ModemPowerController&) = delete;

    ModemPowerState ProbeStateLocked(const ModemPowerPins& pins, bool allow_mrdy_wake,
                                     bool verbose = true);
    bool AttemptPowerOffPulseLocked(const ModemPowerPins& pins, uint32_t pulse_ms);
    void EnsureOpTimerLocked();
    void ArmOpTimerLocked(AsyncOp op, uint64_t delay_us);
    void StartAsyncPowerOnPulseLocked(const ModemPowerPins& pins, uint32_t pulse_ms);
    void StartAsyncProbePassiveLocked();
    void StartAsyncPowerOffPulseLocked(uint32_t pulse_ms);
    void HandleAsyncPowerOffAttemptFailedLocked();
    AsyncOp CancelAsyncOperationLocked();
    static void OnOpTimer(void* arg);
    void HandleOpTimer();
    void ReleaseControlPinsLocked(const ModemPowerPins& pins);
    void ParkAllPinsForOffLocked(const ModemPowerPins& pins);
    void HoldInResetLocked(const ModemPowerPins& pins);
    void ConfigureOutputPin(gpio_num_t pin, int level, bool keep_in_sleep);
    void ParkPinFloating(gpio_num_t pin);

    mutable std::mutex mutex_;
    ModemPowerState state_ = ModemPowerState::kUnknown;
    esp_timer_handle_t op_timer_ = nullptr;
    ModemPowerPins active_pins_;
    AsyncOp async_op_ = AsyncOp::kNone;
    bool async_allow_reset_fallback_ = true;
    uint8_t async_retry_count_ = 0;
    uint32_t async_pulse_ms_ = 0;
    uint32_t async_elapsed_ms_ = 0;
    uint32_t async_stable_low_ms_ = 0;
    uint32_t async_drop_ms_ = 0;
    int async_passive_srdy_ = -1;
};
