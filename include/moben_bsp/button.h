#ifndef BUTTON_H_
#define BUTTON_H_

#include <driver/gpio.h>
#include <iot_button.h>
#include <button_types.h>
#include <button_adc.h>
#include <button_gpio.h>
#include <esp_timer.h>
#include <functional>
#include <vector>

class Button {
public:
    Button(button_handle_t button_handle);
    Button(gpio_num_t gpio_num, bool active_high = false, uint16_t long_press_time = 0, uint16_t short_press_time = 0, bool enable_power_save = false);
    ~Button();

    void OnPressDown(std::function<void()> callback);
    void OnPressUp(std::function<void()> callback);
    void OnLongPress(std::function<void()> callback);
    void OnClick(std::function<void()> callback);
    // Each short release, including rapid repeats; does not wait for multi-click detection.
    void OnShortPress(std::function<void()> callback);
    void OnDoubleClick(std::function<void()> callback);
    void OnMultipleClick(std::function<void()> callback, uint8_t click_count = 3);

    // Temporarily disable iot_button's power-save wake interrupts.
    //
    // iot_button's power-save path installs the GPIO ISR service with
    // ESP_INTR_FLAG_IRAM so a press can wake the chip from light sleep. Pause it
    // while another subsystem needs to avoid button wake ISR/timer interaction
    // with GPIO/IO mux or flash-cache-sensitive work.
    static void SuspendPowerSave();
    static void ResumePowerSave();

protected:
    gpio_num_t gpio_num_;
    button_handle_t button_handle_ = nullptr;

    std::function<void()> on_press_down_;
    std::function<void()> on_press_up_;
    std::function<void()> on_long_press_;
    std::function<void()> on_click_;
    std::function<void()> on_short_press_;
    std::function<void()> on_double_click_;
    std::function<void()> on_multiple_click_;

    uint16_t long_press_time_ms_ = 0;
    esp_timer_handle_t long_press_timer_ = nullptr;
    bool long_press_timer_running_ = false;
    bool long_press_fired_ = false;

    void StartLongPressTimer();
    void StopLongPressTimer();

private:
    // GPIO pins of every button created with power-save enabled. Used to disable
    // their wake interrupts while another subsystem needs exclusive GPIO/IO mux
    // reconfiguration access.
    static std::vector<gpio_num_t> power_save_gpios_;
    static int power_save_suspend_count_;
};

#if CONFIG_SOC_ADC_SUPPORTED
class AdcButton : public Button {
public:
    AdcButton(const button_adc_config_t& adc_config);
};
#endif

class PowerSaveButton : public Button {
public:
    PowerSaveButton(gpio_num_t gpio_num) : Button(gpio_num, false, 0, 0, true) {
    }
};

#endif // BUTTON_H_
