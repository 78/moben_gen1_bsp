#include "moben_bsp/modem_power.h"

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr const char* TAG = "ModemPower";

// Lierda / Eigencomm EC718 timing parameters (NT26/NT21 platform):
// - VBAT settle before PWRKEY: >= 30 ms
// - Cold-boot auto-start VDD_EXT rise: ~100 ms
// - PWRKEY power-on low pulse: >= 500 ms (recommended 1000 ms)
// - PWRKEY power-off low pulse: >= 650 ms (some firmware revisions need ~1.5-2.5 s)
// - Power-off completion time: ~2 s
// - RESET_N low pulse: >= 300 ms
constexpr int64_t kColdBootProbeSettleUs = 250'000;
constexpr int64_t kVbatSettleBeforePwrkeyUs = 50'000;
constexpr uint32_t kPassiveProbeSettleMs = 2;
constexpr uint32_t kMrdyWakeTimeoutMs = 50;
constexpr uint32_t kMrdyWakePollMs = 5;
constexpr uint32_t kPowerOnPulseMs = 2800;
constexpr uint32_t kPowerOffPulseFirstMs = 2500;
constexpr uint32_t kPowerOffPulseRetryMs = 3500;
constexpr uint32_t kPowerOffVerifyTimeoutMs = 3500;
constexpr uint32_t kPowerOffStableLowMs = 250;
constexpr uint32_t kResetPulseMs = 350;
constexpr uint32_t kPostResetSettleMs = 150;
constexpr uint32_t kPostPowerOffCancelSettleMs = 300;
constexpr uint32_t kPostPowerOnCancelSettleMs = 150;
constexpr uint32_t kVerifyPollMs = 50;

bool IsValidPin(gpio_num_t pin) {
    return pin != GPIO_NUM_NC && GPIO_IS_VALID_GPIO(pin);
}

void ConfigureWeakPullDownInput(gpio_num_t pin) {
    if (!IsValidPin(pin)) return;
    gpio_config_t rx_conf = {};
    rx_conf.pin_bit_mask = (1ULL << pin);
    rx_conf.mode = GPIO_MODE_INPUT;
    rx_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    rx_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    rx_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&rx_conf);
}

void WaitUntilUptimeUs(int64_t target_us) {
    const int64_t now = esp_timer_get_time();
    if (now < target_us) {
        const uint32_t remain_ms = static_cast<uint32_t>((target_us - now + 999) / 1000);
        if (remain_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(remain_ms));
        }
    }
}
}  // namespace

ModemPowerController& ModemPowerController::GetInstance() {
    static ModemPowerController instance;
    return instance;
}

const char* ModemPowerController::StateToString(ModemPowerState state) {
    switch (state) {
        case ModemPowerState::kUnknown: return "UNKNOWN";
        case ModemPowerState::kOff: return "OFF";
        case ModemPowerState::kOn: return "ON";
        case ModemPowerState::kHeldInReset: return "HELD_IN_RESET";
    }
    return "INVALID";
}

ModemPowerState ModemPowerController::GetState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

void ModemPowerController::ConfigureOutputPin(gpio_num_t pin, int level, bool keep_in_sleep) {
    if (!IsValidPin(pin)) return;
    gpio_set_level(pin, level);
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << pin);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level(pin, level);
    if (keep_in_sleep) {
        gpio_sleep_sel_dis(pin);
    } else {
        gpio_sleep_sel_en(pin);
    }
}

void ModemPowerController::ParkPinFloating(gpio_num_t pin) {
    if (!IsValidPin(pin)) return;
    gpio_sleep_sel_en(pin);
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << pin);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);
}

void ModemPowerController::ReleaseControlPinsLocked(const ModemPowerPins& pins) {
    // Active mode drives 0 V to hold Q1/Q3 gates firmly off (0 uA across external
    // 100k pull-downs). Light sleep switches to Hi-Z via gpio_sleep_sel_en(),
    // letting R12/R17 hold the gates at 0 V with zero leakage.
    ConfigureOutputPin(pins.reset_pin, 0, /*keep_in_sleep=*/false);
    ConfigureOutputPin(pins.power_pin, 0, /*keep_in_sleep=*/false);
}

void ModemPowerController::ParkAllPinsForOffLocked(const ModemPowerPins& pins) {
    ParkPinFloating(pins.tx_pin);
    ParkPinFloating(pins.rx_pin);
    ParkPinFloating(pins.mrdy_pin);
    ParkPinFloating(pins.srdy_pin);
    // R17 (100k) and R12 (100k) pull Q3/Q1 gates cleanly to GND when floating.
    ParkPinFloating(pins.reset_pin);
    ParkPinFloating(pins.power_pin);
}

void ModemPowerController::HoldInResetLocked(const ModemPowerPins& pins) {
    ParkPinFloating(pins.tx_pin);
    ParkPinFloating(pins.rx_pin);
    ParkPinFloating(pins.mrdy_pin);
    ParkPinFloating(pins.srdy_pin);
    ConfigureOutputPin(pins.power_pin, 0, /*keep_in_sleep=*/false);
    ConfigureOutputPin(pins.reset_pin, 1, /*keep_in_sleep=*/true);
    state_ = ModemPowerState::kHeldInReset;
}

void ModemPowerController::EnsureOpTimerLocked() {
    if (op_timer_) return;
    esp_timer_create_args_t args = {};
    args.callback = &ModemPowerController::OnOpTimer;
    args.arg = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "modem_pwr";
    args.skip_unhandled_events = false;
    ESP_ERROR_CHECK(esp_timer_create(&args, &op_timer_));
}

void ModemPowerController::ArmOpTimerLocked(AsyncOp op, uint64_t delay_us) {
    EnsureOpTimerLocked();
    esp_timer_stop(op_timer_);
    async_op_ = op;
    esp_timer_start_once(op_timer_, delay_us > 0 ? delay_us : 1000ULL);
}

ModemPowerController::AsyncOp ModemPowerController::CancelAsyncOperationLocked() {
    const AsyncOp prev = async_op_;
    if (op_timer_) {
        esp_timer_stop(op_timer_);
    }
    async_op_ = AsyncOp::kNone;
    if (prev != AsyncOp::kNone) {
        ParkPinFloating(active_pins_.mrdy_pin);
        ParkPinFloating(active_pins_.rx_pin);
        ReleaseControlPinsLocked(active_pins_);
    }
    return prev;
}

void ModemPowerController::OnOpTimer(void* arg) {
    static_cast<ModemPowerController*>(arg)->HandleOpTimer();
}

void ModemPowerController::StartAsyncProbePassiveLocked() {
    if (!IsValidPin(active_pins_.rx_pin)) {
        async_op_ = AsyncOp::kNone;
        return;
    }
    ParkPinFloating(active_pins_.tx_pin);
    ParkPinFloating(active_pins_.srdy_pin);
    ConfigureWeakPullDownInput(active_pins_.rx_pin);
    ArmOpTimerLocked(AsyncOp::kPowerOffProbePassive,
                     static_cast<uint64_t>(kPassiveProbeSettleMs) * 1000ULL);
}

void ModemPowerController::StartAsyncPowerOffPulseLocked(uint32_t pulse_ms) {
    async_pulse_ms_ = pulse_ms;
    ESP_LOGI(TAG, "Pulsing PWRKEY low for %lu ms to power off modem (async)...",
             static_cast<unsigned long>(pulse_ms));
    ConfigureOutputPin(active_pins_.reset_pin, 0, /*keep_in_sleep=*/false);
    // Keep PWRKEY asserted during the pulse even if CPU enters light sleep;
    // the timer callback releases it to 0 V / sleep-isolated once elapsed.
    ConfigureOutputPin(active_pins_.power_pin, 1, /*keep_in_sleep=*/true);
    ArmOpTimerLocked(AsyncOp::kPowerOffPulse, static_cast<uint64_t>(pulse_ms) * 1000ULL);
}

void ModemPowerController::HandleAsyncPowerOffAttemptFailedLocked() {
    if (async_retry_count_ == 0) {
        async_retry_count_ = 1;
        StartAsyncPowerOffPulseLocked(kPowerOffPulseRetryMs);
        return;
    }

    async_op_ = AsyncOp::kNone;
    ESP_LOGW(TAG, "Closed-loop PWRKEY shutdown failed (legacy PWRKEY-grounded board or hung modem)");
    if (async_allow_reset_fallback_) {
        ESP_LOGW(TAG, "Falling back to holding RESET_N low to prevent uncontrolled modem draw");
        HoldInResetLocked(active_pins_);
    } else {
        ReleaseControlPinsLocked(active_pins_);
        state_ = ModemPowerState::kOn;
    }
}

void ModemPowerController::HandleOpTimer() {
    std::lock_guard<std::mutex> lock(mutex_);
    switch (async_op_) {
        case AsyncOp::kNone:
            return;

        case AsyncOp::kPowerOnPulse:
            async_op_ = AsyncOp::kNone;
            ReleaseControlPinsLocked(active_pins_);
            state_ = ModemPowerState::kOn;
            ESP_LOGI(TAG, "Async PWRKEY power-on pulse (%lu ms) released; control pins at 0 V / sleep-isolated",
                     static_cast<unsigned long>(kPowerOnPulseMs));
            return;

        case AsyncOp::kPowerOffColdBootWait:
            StartAsyncProbePassiveLocked();
            return;

        case AsyncOp::kPowerOffProbePassive: {
            const int passive_rx = gpio_get_level(active_pins_.rx_pin);
            async_passive_srdy_ = IsValidPin(active_pins_.srdy_pin)
                                      ? gpio_get_level(active_pins_.srdy_pin)
                                      : -1;
            if (passive_rx == 1) {
                ParkPinFloating(active_pins_.rx_pin);
                ESP_LOGI(TAG, "Probe: MAIN_TXD=1 SRDY=%d (passive) -> ON", async_passive_srdy_);
                ESP_LOGI(TAG, "Modem detected ON (reset_reason=%d); executing async closed-loop PWRKEY shutdown",
                         static_cast<int>(esp_reset_reason()));
                StartAsyncPowerOffPulseLocked(kPowerOffPulseFirstMs);
                return;
            }
            if (IsValidPin(active_pins_.mrdy_pin)) {
                ConfigureOutputPin(active_pins_.mrdy_pin, 0, /*keep_in_sleep=*/true);
                async_elapsed_ms_ = 0;
                ArmOpTimerLocked(AsyncOp::kPowerOffProbeWake,
                                 static_cast<uint64_t>(kMrdyWakePollMs) * 1000ULL);
                return;
            }
            ParkAllPinsForOffLocked(active_pins_);
            state_ = ModemPowerState::kOff;
            async_op_ = AsyncOp::kNone;
            ESP_LOGI(TAG, "Modem is OFF (reset_reason=%d); all modem pins parked floating",
                     static_cast<int>(esp_reset_reason()));
            return;
        }

        case AsyncOp::kPowerOffProbeWake: {
            async_elapsed_ms_ += kMrdyWakePollMs;
            if (gpio_get_level(active_pins_.rx_pin) == 1) {
                const int final_srdy = IsValidPin(active_pins_.srdy_pin)
                                           ? gpio_get_level(active_pins_.srdy_pin)
                                           : -1;
                ParkPinFloating(active_pins_.mrdy_pin);
                ParkPinFloating(active_pins_.rx_pin);
                ESP_LOGI(TAG, "Probe: MAIN_TXD rose to 1 after %lu ms MRDY wake (SRDY %d->%d) -> ON",
                         static_cast<unsigned long>(async_elapsed_ms_),
                         async_passive_srdy_, final_srdy);
                ESP_LOGI(TAG, "Modem detected ON (reset_reason=%d); executing async closed-loop PWRKEY shutdown",
                         static_cast<int>(esp_reset_reason()));
                StartAsyncPowerOffPulseLocked(kPowerOffPulseFirstMs);
                return;
            }
            if (async_elapsed_ms_ < kMrdyWakeTimeoutMs) {
                ArmOpTimerLocked(AsyncOp::kPowerOffProbeWake,
                                 static_cast<uint64_t>(kMrdyWakePollMs) * 1000ULL);
                return;
            }
            const int final_srdy = IsValidPin(active_pins_.srdy_pin)
                                       ? gpio_get_level(active_pins_.srdy_pin)
                                       : -1;
            ParkAllPinsForOffLocked(active_pins_);
            state_ = ModemPowerState::kOff;
            async_op_ = AsyncOp::kNone;
            ESP_LOGI(TAG, "Probe: MAIN_TXD=0 (passive+wake=1, SRDY %d->%d) -> OFF",
                     async_passive_srdy_, final_srdy);
            ESP_LOGI(TAG, "Modem is OFF (reset_reason=%d); all modem pins parked floating",
                     static_cast<int>(esp_reset_reason()));
            return;
        }

        case AsyncOp::kPowerOffPulse:
            ConfigureOutputPin(active_pins_.power_pin, 0, /*keep_in_sleep=*/false);
            ConfigureWeakPullDownInput(active_pins_.rx_pin);
            async_elapsed_ms_ = 0;
            async_stable_low_ms_ = 0;
            ArmOpTimerLocked(AsyncOp::kPowerOffWaitDrop,
                             static_cast<uint64_t>(kVerifyPollMs) * 1000ULL);
            return;

        case AsyncOp::kPowerOffWaitDrop:
            async_elapsed_ms_ += kVerifyPollMs;
            if (gpio_get_level(active_pins_.rx_pin) == 0) {
                async_stable_low_ms_ += kVerifyPollMs;
                if (async_stable_low_ms_ >= kPowerOffStableLowMs) {
                    async_drop_ms_ = async_elapsed_ms_;
                    async_passive_srdy_ = IsValidPin(active_pins_.srdy_pin)
                                              ? gpio_get_level(active_pins_.srdy_pin)
                                              : -1;
                    if (IsValidPin(active_pins_.mrdy_pin)) {
                        ConfigureOutputPin(active_pins_.mrdy_pin, 0, /*keep_in_sleep=*/true);
                        async_elapsed_ms_ = 0;
                        ArmOpTimerLocked(AsyncOp::kPowerOffVerifyWake,
                                         static_cast<uint64_t>(kMrdyWakePollMs) * 1000ULL);
                    } else {
                        ParkAllPinsForOffLocked(active_pins_);
                        state_ = ModemPowerState::kOff;
                        async_op_ = AsyncOp::kNone;
                        ESP_LOGI(TAG, "Modem power-off confirmed in %lu ms (pulse=%lu ms)",
                                 static_cast<unsigned long>(async_drop_ms_),
                                 static_cast<unsigned long>(async_pulse_ms_));
                    }
                    return;
                }
            } else {
                async_stable_low_ms_ = 0;
            }
            if (async_elapsed_ms_ < kPowerOffVerifyTimeoutMs) {
                ArmOpTimerLocked(AsyncOp::kPowerOffWaitDrop,
                                 static_cast<uint64_t>(kVerifyPollMs) * 1000ULL);
                return;
            }
            ParkPinFloating(active_pins_.rx_pin);
            ESP_LOGW(TAG, "Modem MAIN_TXD stayed high after %lu ms PWRKEY pulse",
                     static_cast<unsigned long>(async_pulse_ms_));
            HandleAsyncPowerOffAttemptFailedLocked();
            return;

        case AsyncOp::kPowerOffVerifyWake: {
            async_elapsed_ms_ += kMrdyWakePollMs;
            if (gpio_get_level(active_pins_.rx_pin) == 1) {
                ParkPinFloating(active_pins_.mrdy_pin);
                ParkPinFloating(active_pins_.rx_pin);
                ESP_LOGW(TAG, "Modem woke back up on MRDY after %lu ms PWRKEY pulse (was sleeping, not off)",
                         static_cast<unsigned long>(async_pulse_ms_));
                HandleAsyncPowerOffAttemptFailedLocked();
                return;
            }
            if (async_elapsed_ms_ < kMrdyWakeTimeoutMs) {
                ArmOpTimerLocked(AsyncOp::kPowerOffVerifyWake,
                                 static_cast<uint64_t>(kMrdyWakePollMs) * 1000ULL);
                return;
            }
            const int final_srdy = IsValidPin(active_pins_.srdy_pin)
                                       ? gpio_get_level(active_pins_.srdy_pin)
                                       : -1;
            ParkAllPinsForOffLocked(active_pins_);
            state_ = ModemPowerState::kOff;
            async_op_ = AsyncOp::kNone;
            ESP_LOGI(TAG, "Probe: MAIN_TXD=0 (passive+wake=1, SRDY %d->%d) -> OFF",
                     async_passive_srdy_, final_srdy);
            ESP_LOGI(TAG, "Modem power-off confirmed in %lu ms (pulse=%lu ms); all modem pins parked floating",
                     static_cast<unsigned long>(async_drop_ms_),
                     static_cast<unsigned long>(async_pulse_ms_));
            return;
        }
    }
}

void ModemPowerController::StartAsyncPowerOnPulseLocked(const ModemPowerPins& pins,
                                                        uint32_t pulse_ms) {
    CancelAsyncOperationLocked();
    active_pins_ = pins;
    ConfigureOutputPin(pins.reset_pin, 0, /*keep_in_sleep=*/false);
    // Keep PWRKEY asserted during the brief power-on pulse even if CPU enters
    // light sleep before the timer fires; HandleOpTimer() restores sleep
    // isolation right after releasing it.
    ConfigureOutputPin(pins.power_pin, 1, /*keep_in_sleep=*/true);
    ArmOpTimerLocked(AsyncOp::kPowerOnPulse, static_cast<uint64_t>(pulse_ms) * 1000ULL);
    state_ = ModemPowerState::kOn;
    ESP_LOGI(TAG, "Modem detected OFF; started non-blocking %lu ms PWRKEY power-on pulse",
             static_cast<unsigned long>(pulse_ms));
}

void ModemPowerController::PreparePinsOnBoot(const ModemPowerPins& pins) {
    std::lock_guard<std::mutex> lock(mutex_);
    CancelAsyncOperationLocked();
    // Make sure neither RESET_N nor PWRKEY is asserted during early boot.
    // On v1.2, R12/R17 pull Q1/Q3 gates to GND; parking them floating avoids
    // any unintended glitch while leaving modem power state untouched.
    ParkPinFloating(pins.reset_pin);
    ParkPinFloating(pins.power_pin);
    state_ = ModemPowerState::kUnknown;
}

ModemPowerState ModemPowerController::ProbeState(const ModemPowerPins& pins, bool allow_mrdy_wake) {
    std::lock_guard<std::mutex> lock(mutex_);
    return ProbeStateLocked(pins, allow_mrdy_wake, /*verbose=*/true);
}

ModemPowerState ModemPowerController::ProbeStateLocked(const ModemPowerPins& pins,
                                                       bool allow_mrdy_wake,
                                                       bool verbose) {
    if (!IsValidPin(pins.rx_pin)) {
        return ModemPowerState::kUnknown;
    }

    // Never back-feed MAIN_RXD while probing.
    ParkPinFloating(pins.tx_pin);
    ParkPinFloating(pins.srdy_pin);

    // Stage 1: passive probe on MAIN_TXD (rx_pin) with weak internal pull-down
    // (~45 kOhm). Powered-on awake modem drives MAIN_TXD high (push-pull);
    // powered-off modem leaves it Hi-Z/0 V so weak pull-down reads 0.
    gpio_config_t rx_conf = {};
    rx_conf.pin_bit_mask = (1ULL << pins.rx_pin);
    rx_conf.mode = GPIO_MODE_INPUT;
    rx_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    rx_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    rx_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&rx_conf);

    vTaskDelay(pdMS_TO_TICKS(kPassiveProbeSettleMs));
    const int passive_rx = gpio_get_level(pins.rx_pin);
    const int passive_srdy = IsValidPin(pins.srdy_pin) ? gpio_get_level(pins.srdy_pin) : -1;

    if (passive_rx == 1) {
        ParkPinFloating(pins.rx_pin);
        if (verbose) {
            ESP_LOGI(TAG, "Probe: MAIN_TXD=1 SRDY=%d (passive) -> ON", passive_srdy);
        }
        return ModemPowerState::kOn;
    }

    // Stage 2: distinguish powered-off from powered-on-in-sleep (VDD_EXT gated)
    // by pulsing MRDY/WAKEUP low (0 V cannot back-feed an unpowered module).
    bool woke = false;
    uint32_t wake_ms = 0;
    if (allow_mrdy_wake && IsValidPin(pins.mrdy_pin)) {
        ConfigureOutputPin(pins.mrdy_pin, 0, /*keep_in_sleep=*/false);
        for (uint32_t elapsed = 0; elapsed < kMrdyWakeTimeoutMs; elapsed += kMrdyWakePollMs) {
            vTaskDelay(pdMS_TO_TICKS(kMrdyWakePollMs));
            if (gpio_get_level(pins.rx_pin) == 1) {
                woke = true;
                wake_ms = elapsed + kMrdyWakePollMs;
                break;
            }
        }
        ParkPinFloating(pins.mrdy_pin);
    }

    const int final_srdy = IsValidPin(pins.srdy_pin) ? gpio_get_level(pins.srdy_pin) : -1;
    ParkPinFloating(pins.rx_pin);

    if (woke) {
        if (verbose) {
            ESP_LOGI(TAG, "Probe: MAIN_TXD rose to 1 after %lu ms MRDY wake (SRDY %d->%d) -> ON",
                     static_cast<unsigned long>(wake_ms), passive_srdy, final_srdy);
        }
        return ModemPowerState::kOn;
    }

    if (verbose) {
        ESP_LOGI(TAG, "Probe: MAIN_TXD=0 (passive+wake=%d, SRDY %d->%d) -> OFF",
                 allow_mrdy_wake ? 1 : 0, passive_srdy, final_srdy);
    }
    return ModemPowerState::kOff;
}

bool ModemPowerController::AttemptPowerOffPulseLocked(const ModemPowerPins& pins,
                                                      uint32_t pulse_ms) {
    ESP_LOGI(TAG, "Pulsing PWRKEY low for %lu ms to power off modem...",
             static_cast<unsigned long>(pulse_ms));
    ConfigureOutputPin(pins.power_pin, 1, /*keep_in_sleep=*/false);
    vTaskDelay(pdMS_TO_TICKS(pulse_ms));
    ConfigureOutputPin(pins.power_pin, 0, /*keep_in_sleep=*/false);

    // Wait for MAIN_TXD (with weak pull-down) to drop low and stay low.
    gpio_config_t rx_conf = {};
    rx_conf.pin_bit_mask = (1ULL << pins.rx_pin);
    rx_conf.mode = GPIO_MODE_INPUT;
    rx_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    rx_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    rx_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&rx_conf);

    uint32_t stable_low_ms = 0;
    uint32_t elapsed_ms = 0;
    bool dropped = false;
    while (elapsed_ms < kPowerOffVerifyTimeoutMs) {
        vTaskDelay(pdMS_TO_TICKS(kVerifyPollMs));
        elapsed_ms += kVerifyPollMs;
        if (gpio_get_level(pins.rx_pin) == 0) {
            stable_low_ms += kVerifyPollMs;
            if (stable_low_ms >= kPowerOffStableLowMs) {
                dropped = true;
                break;
            }
        } else {
            stable_low_ms = 0;
        }
    }
    ParkPinFloating(pins.rx_pin);

    if (!dropped) {
        ESP_LOGW(TAG, "Modem MAIN_TXD stayed high after %lu ms PWRKEY pulse",
                 static_cast<unsigned long>(pulse_ms));
        return false;
    }

    // Confirm the module actually powered off rather than merely sleeping.
    const ModemPowerState verified = ProbeStateLocked(pins, /*allow_mrdy_wake=*/true);
    if (verified == ModemPowerState::kOff) {
        ESP_LOGI(TAG, "Modem power-off confirmed in %lu ms (pulse=%lu ms)",
                 static_cast<unsigned long>(elapsed_ms),
                 static_cast<unsigned long>(pulse_ms));
        return true;
    }

    ESP_LOGW(TAG, "Modem woke back up on MRDY after %lu ms PWRKEY pulse (was sleeping, not off)",
             static_cast<unsigned long>(pulse_ms));
    return false;
}

void ModemPowerController::RequestPowerOffAsync(const ModemPowerPins& pins,
                                                bool allow_reset_fallback) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (async_op_ != AsyncOp::kNone && async_op_ != AsyncOp::kPowerOnPulse) {
        // An async power-off sequence is already in flight.
        async_allow_reset_fallback_ = async_allow_reset_fallback_ || allow_reset_fallback;
        return;
    }

    const AsyncOp cancelled = CancelAsyncOperationLocked();

    if (!IsValidPin(pins.power_pin)) {
        ESP_LOGI(TAG, "No MODEM_POWER_PIN configured; holding modem in reset");
        if (allow_reset_fallback) {
            HoldInResetLocked(pins);
        }
        return;
    }

    if (state_ == ModemPowerState::kHeldInReset) {
        ESP_LOGI(TAG, "Modem already held in reset (fallback state); keeping reset asserted");
        return;
    }

    active_pins_ = pins;
    async_allow_reset_fallback_ = allow_reset_fallback;
    async_retry_count_ = 0;
    ReleaseControlPinsLocked(pins);

    if (cancelled == AsyncOp::kPowerOnPulse) {
        // Give an interrupted power-on a brief window to settle so the probe
        // accurately sees whether the modem started booting.
        ArmOpTimerLocked(AsyncOp::kPowerOffColdBootWait,
                         static_cast<uint64_t>(kPostPowerOnCancelSettleMs) * 1000ULL);
        return;
    }

    if (state_ == ModemPowerState::kUnknown && esp_reset_reason() == ESP_RST_POWERON) {
        const int64_t now = esp_timer_get_time();
        if (now < kColdBootProbeSettleUs) {
            ArmOpTimerLocked(AsyncOp::kPowerOffColdBootWait,
                             static_cast<uint64_t>(kColdBootProbeSettleUs - now));
            return;
        }
    }

    StartAsyncProbePassiveLocked();
}

bool ModemPowerController::EnsurePowerOff(const ModemPowerPins& pins, bool allow_reset_fallback) {
    std::lock_guard<std::mutex> lock(mutex_);
    const AsyncOp cancelled = CancelAsyncOperationLocked();
    const esp_reset_reason_t reset_reason = esp_reset_reason();

    if (!IsValidPin(pins.power_pin)) {
        ESP_LOGI(TAG, "No MODEM_POWER_PIN configured; holding modem in reset");
        if (allow_reset_fallback) {
            HoldInResetLocked(pins);
            return true;
        }
        return false;
    }

    if (state_ == ModemPowerState::kHeldInReset) {
        ESP_LOGI(TAG, "Modem already held in reset (fallback state); keeping reset asserted");
        return true;
    }

    // Release RESET_N and PWRKEY before probing.
    ReleaseControlPinsLocked(pins);
    if (cancelled == AsyncOp::kPowerOffWaitDrop || cancelled == AsyncOp::kPowerOffVerifyWake) {
        vTaskDelay(pdMS_TO_TICKS(kPostPowerOffCancelSettleMs));
    } else if (cancelled == AsyncOp::kPowerOnPulse) {
        vTaskDelay(pdMS_TO_TICKS(kPostPowerOnCancelSettleMs));
    }

    // On a cold power-on, wait briefly so VBAT + any auto-boot VDD_EXT rise
    // (~100 ms) has settled before we trust an OFF reading.
    if (state_ == ModemPowerState::kUnknown && reset_reason == ESP_RST_POWERON) {
        WaitUntilUptimeUs(kColdBootProbeSettleUs);
    }

    const ModemPowerState detected = ProbeStateLocked(pins, /*allow_mrdy_wake=*/true);
    if (detected == ModemPowerState::kOff) {
        ParkAllPinsForOffLocked(pins);
        state_ = ModemPowerState::kOff;
        ESP_LOGI(TAG, "Modem is OFF (reset_reason=%d); all modem pins parked floating",
                 static_cast<int>(reset_reason));
        return true;
    }

    ESP_LOGI(TAG, "Modem detected ON (reset_reason=%d); executing closed-loop PWRKEY shutdown",
             static_cast<int>(reset_reason));

    if (AttemptPowerOffPulseLocked(pins, kPowerOffPulseFirstMs) ||
        AttemptPowerOffPulseLocked(pins, kPowerOffPulseRetryMs)) {
        ParkAllPinsForOffLocked(pins);
        state_ = ModemPowerState::kOff;
        return true;
    }

    ESP_LOGW(TAG, "Closed-loop PWRKEY shutdown failed (legacy PWRKEY-grounded board or hung modem)");
    if (allow_reset_fallback) {
        ESP_LOGW(TAG, "Falling back to holding RESET_N low to prevent uncontrolled modem draw");
        HoldInResetLocked(pins);
        return true;
    }

    state_ = ModemPowerState::kOn;
    return false;
}

bool ModemPowerController::EnsurePowerOn(const ModemPowerPins& pins, bool reset_if_already_on) {
    std::lock_guard<std::mutex> lock(mutex_);
    const AsyncOp cancelled = CancelAsyncOperationLocked();

    if (esp_reset_reason() == ESP_RST_POWERON) {
        WaitUntilUptimeUs(kVbatSettleBeforePwrkeyUs);
    }

    const bool was_held_in_reset = (state_ == ModemPowerState::kHeldInReset);
    ReleaseControlPinsLocked(pins);
    if (was_held_in_reset) {
        vTaskDelay(pdMS_TO_TICKS(kPostResetSettleMs));
    } else if (cancelled == AsyncOp::kPowerOffPulse ||
               cancelled == AsyncOp::kPowerOffWaitDrop ||
               cancelled == AsyncOp::kPowerOffVerifyWake) {
        // An async shutdown was interrupted mid-flight; let MAIN_TXD settle
        // briefly so the probe sees the true post-cancel state.
        vTaskDelay(pdMS_TO_TICKS(kPostPowerOffCancelSettleMs));
    }

    if (!IsValidPin(pins.power_pin)) {
        // Platforms without a controlled PWRKEY pin (e.g. ESP32-C5) only pulse RESET_N.
        ConfigureOutputPin(pins.reset_pin, 1, /*keep_in_sleep=*/false);
        vTaskDelay(pdMS_TO_TICKS(kResetPulseMs));
        ConfigureOutputPin(pins.reset_pin, 0, /*keep_in_sleep=*/false);
        vTaskDelay(pdMS_TO_TICKS(kPostResetSettleMs));
        state_ = ModemPowerState::kOn;
        ESP_LOGI(TAG, "Modem powered on via RESET_N release (no power_pin)");
        return true;
    }

    const ModemPowerState detected = ProbeStateLocked(pins, /*allow_mrdy_wake=*/true);
    if (detected == ModemPowerState::kOn) {
        ESP_LOGI(TAG, "Modem already ON (skipping PWRKEY pulse; reset=%d)",
                 reset_if_already_on ? 1 : 0);
        if (reset_if_already_on) {
            ConfigureOutputPin(pins.reset_pin, 1, /*keep_in_sleep=*/false);
            vTaskDelay(pdMS_TO_TICKS(kResetPulseMs));
            ConfigureOutputPin(pins.reset_pin, 0, /*keep_in_sleep=*/false);
            vTaskDelay(pdMS_TO_TICKS(kPostResetSettleMs));
        }
        ReleaseControlPinsLocked(pins);
        state_ = ModemPowerState::kOn;
        return true;
    }

    // Start PWRKEY low asynchronously so the UI / main task returns in < 60 ms
    // while UartEthModem::Start() runs AtDetect() in the background. The one-shot
    // timer releases PWRKEY after kPowerOnPulseMs (2800 ms) so neither GPIO18
    // nor GPIO17 leaks in sleep.
    StartAsyncPowerOnPulseLocked(pins, kPowerOnPulseMs);
    return true;
}

bool ModemPowerController::HardReset(const ModemPowerPins& pins) {
    std::lock_guard<std::mutex> lock(mutex_);
    const AsyncOp cancelled = CancelAsyncOperationLocked();

    if (!IsValidPin(pins.power_pin)) {
        ESP_LOGI(TAG, "Hard-resetting modem via %lu ms RESET_N pulse (no power_pin)...",
                 static_cast<unsigned long>(kResetPulseMs));
        ConfigureOutputPin(pins.reset_pin, 1, /*keep_in_sleep=*/false);
        vTaskDelay(pdMS_TO_TICKS(kResetPulseMs));
        ConfigureOutputPin(pins.reset_pin, 0, /*keep_in_sleep=*/false);
        vTaskDelay(pdMS_TO_TICKS(kPostResetSettleMs));
        state_ = ModemPowerState::kOn;
        return true;
    }

    ReleaseControlPinsLocked(pins);
    if (cancelled == AsyncOp::kPowerOffPulse ||
        cancelled == AsyncOp::kPowerOffWaitDrop ||
        cancelled == AsyncOp::kPowerOffVerifyWake) {
        vTaskDelay(pdMS_TO_TICKS(kPostPowerOffCancelSettleMs));
    }

    // Probe BEFORE pulsing RESET_N so we never mistake a mid-reboot boot window
    // for an OFF modem and accidentally send a PWRKEY toggle.
    if (ProbeStateLocked(pins, /*allow_mrdy_wake=*/true) == ModemPowerState::kOff) {
        ESP_LOGW(TAG, "HardReset: modem is OFF; starting %lu ms PWRKEY power-on pulse",
                 static_cast<unsigned long>(kPowerOnPulseMs));
        StartAsyncPowerOnPulseLocked(pins, kPowerOnPulseMs);
        return true;
    }

    ESP_LOGI(TAG, "Hard-resetting modem via %lu ms RESET_N pulse...",
             static_cast<unsigned long>(kResetPulseMs));
    ConfigureOutputPin(pins.reset_pin, 1, /*keep_in_sleep=*/false);
    vTaskDelay(pdMS_TO_TICKS(kResetPulseMs));
    ConfigureOutputPin(pins.reset_pin, 0, /*keep_in_sleep=*/false);
    vTaskDelay(pdMS_TO_TICKS(kPostResetSettleMs));
    ReleaseControlPinsLocked(pins);
    state_ = ModemPowerState::kOn;
    return true;
}
