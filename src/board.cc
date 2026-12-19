#include "moben_bsp/board.h"
#include "moben_bsp/ssd2677_driver.h"

#include <esp_log.h>

namespace {
constexpr const char* TAG = "MobenBoard";
}  // namespace

MobenBoard& MobenBoard::GetInstance() {
    static MobenBoard instance;
    return instance;
}

void MobenBoard::Init(const MobenBoardConfig& config) {
    bool should_prepare_modem = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (config.event_dispatcher) {
            event_dispatcher_ = config.event_dispatcher;
        }
        if (!initialized_) {
            initialized_ = true;
            should_prepare_modem = config.prepare_modem_pins_on_boot;
        }
    }

    if (config.ssd2677_luts.full_lut || config.ssd2677_luts.partial_lut) {
        Ssd2677Driver::SetExternalLuts(config.ssd2677_luts);
    }

#if CONFIG_MOBEN_BSP_ENABLE_CELLULAR
    if (should_prepare_modem) {
        ModemPowerController::GetInstance().PreparePinsOnBoot();
    }
#else
    (void)should_prepare_modem;
#endif
}

void MobenBoard::SetEventDispatcher(MobenEventDispatcher dispatcher) {
    std::lock_guard<std::mutex> lock(mutex_);
    event_dispatcher_ = std::move(dispatcher);
}

MobenEventDispatcher MobenBoard::GetEventDispatcher() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return event_dispatcher_;
}

Pmic& MobenBoard::GetPmic() {
    return Pmic::GetInstance();
}

EPaperDriver* MobenBoard::GetDisplay() {
    return EPaperDriver::GetInstance();
}

std::unique_ptr<Button> MobenBoard::CreateButton(BoardButton button,
                                                 uint16_t long_press_time_ms,
                                                 uint16_t short_press_time_ms,
                                                 bool enable_power_save) {
    gpio_num_t pin = GPIO_NUM_NC;
    switch (button) {
        case BoardButton::kVoice: pin = BOOT_BUTTON_PIN; break;
        case BoardButton::kPrev:  pin = PREV_BUTTON_PIN; break;
        case BoardButton::kNext:  pin = NEXT_BUTTON_PIN; break;
        case BoardButton::kCustom: return nullptr;
    }
    gpio_reset_pin(pin);
    return std::make_unique<Button>(pin, false, long_press_time_ms, short_press_time_ms, enable_power_save);
}

bool MobenBoard::IsButtonPressed(BoardButton button) const {
    gpio_num_t pin = GPIO_NUM_NC;
    switch (button) {
        case BoardButton::kVoice: pin = BOOT_BUTTON_PIN; break;
        case BoardButton::kPrev:  pin = PREV_BUTTON_PIN; break;
        case BoardButton::kNext:  pin = NEXT_BUTTON_PIN; break;
        case BoardButton::kCustom: return false;
    }
    return gpio_get_level(pin) == 0;
}

#if CONFIG_MOBEN_BSP_ENABLE_AUDIO
PdmMicrophone& MobenBoard::GetMicrophone() {
    return PdmMicrophone::GetInstance();
}
#endif

#if CONFIG_MOBEN_BSP_ENABLE_CELLULAR
ModemPowerController& MobenBoard::GetModemPower() {
    return ModemPowerController::GetInstance();
}
#endif

void MobenBoard::Shutdown(const MobenShutdownOptions& options) {
    auto& pmic = Pmic::GetInstance();

    if (options.power_off_audio) {
#if CONFIG_MOBEN_BSP_ENABLE_AUDIO
        auto& mic = PdmMicrophone::GetInstance();
        if (mic.IsRunning()) {
            mic.Stop();
        }
#endif
        pmic.DisablePdmPower();
    }

    if (options.power_off_display) {
        if (auto* epd = EPaperDriver::GetExistingInstance()) {
            if (epd->IsPowerEnabled()) {
                epd->Sleep();
                epd->DisablePower();
            }
        }
    }

#if CONFIG_MOBEN_BSP_ENABLE_CELLULAR
    if (options.power_off_modem) {
        ModemPowerController::GetInstance().EnsurePowerOff();
    }
#endif

    ESP_LOGI(TAG, "Calling PMIC PowerOff to shutdown system");
    pmic.PowerOff();
}
