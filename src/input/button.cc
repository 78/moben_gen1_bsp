#include "moben_bsp/button.h"

#include <button_gpio.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <sdkconfig.h>

#define TAG "Button"

std::vector<gpio_num_t> Button::power_save_gpios_;
int Button::power_save_suspend_count_ = 0;

#if CONFIG_SOC_ADC_SUPPORTED
AdcButton::AdcButton(const button_adc_config_t& adc_config) : Button(nullptr) {
    button_config_t btn_config = {
        .long_press_time = 2000,
        .short_press_time = 0,
    };
    ESP_ERROR_CHECK(iot_button_new_adc_device(&btn_config, &adc_config, &button_handle_));
}
#endif

Button::Button(button_handle_t button_handle)
    : button_handle_(button_handle), long_press_time_ms_(CONFIG_BUTTON_LONG_PRESS_TIME_MS) {
}

Button::Button(gpio_num_t gpio_num, bool active_high, uint16_t long_press_time, uint16_t short_press_time, bool enable_power_save)
    : gpio_num_(gpio_num),
      long_press_time_ms_(long_press_time ? long_press_time : CONFIG_BUTTON_LONG_PRESS_TIME_MS) {
    if (gpio_num == GPIO_NUM_NC) {
        return;
    }
    button_config_t button_config = {
        .long_press_time = long_press_time,
        .short_press_time = short_press_time
    };
    button_gpio_config_t gpio_config = {
        .gpio_num = gpio_num,
        .active_level = static_cast<uint8_t>(active_high ? 1 : 0),
        .enable_power_save = enable_power_save,
        .disable_pull = false
    };
    ESP_ERROR_CHECK(iot_button_new_gpio_device(&button_config, &gpio_config, &button_handle_));

    if (enable_power_save) {
        // Remember this pin so we can temporarily disable its wake interrupt.
        power_save_gpios_.push_back(gpio_num);
    }
}

Button::~Button() {
    if (long_press_timer_ != nullptr) {
        StopLongPressTimer();
        esp_timer_delete(long_press_timer_);
    }
    if (button_handle_ != NULL) {
        iot_button_delete(button_handle_);
    }
}

void Button::StartLongPressTimer() {
    if (!long_press_timer_ || long_press_timer_running_) {
        return;
    }

    esp_err_t ret = esp_timer_start_once(long_press_timer_, long_press_time_ms_ * 1000ULL);
    if (ret == ESP_OK) {
        long_press_fired_ = false;
        long_press_timer_running_ = true;
    } else if (ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "Failed to start long press timer: %s", esp_err_to_name(ret));
    }
}

void Button::StopLongPressTimer() {
    if (!long_press_timer_ || !long_press_timer_running_) {
        return;
    }

    esp_err_t ret = esp_timer_stop(long_press_timer_);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "Failed to stop long press timer: %s", esp_err_to_name(ret));
    }
    long_press_timer_running_ = false;
}

void Button::OnPressDown(std::function<void()> callback) {
    if (button_handle_ == nullptr) {
        return;
    }
    on_press_down_ = callback;
    iot_button_register_cb(button_handle_, BUTTON_PRESS_DOWN, nullptr, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        button->StartLongPressTimer();
        if (button->on_press_down_) {
            button->on_press_down_();
        }
    }, this);
}

void Button::OnPressUp(std::function<void()> callback) {
    if (button_handle_ == nullptr) {
        return;
    }
    on_press_up_ = callback;
    iot_button_register_cb(button_handle_, BUTTON_PRESS_UP, nullptr, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        button->StopLongPressTimer();
        if (button->on_press_up_) {
            button->on_press_up_();
        }
    }, this);
}

void Button::OnLongPress(std::function<void()> callback) {
    if (button_handle_ == nullptr) {
        return;
    }
    on_long_press_ = callback;

    if (long_press_timer_ == nullptr) {
        esp_timer_create_args_t timer_args = {};
        timer_args.callback = [](void* arg) {
            Button* button = static_cast<Button*>(arg);
            button->long_press_timer_running_ = false;
            button->long_press_fired_ = true;
            if (button->on_long_press_) {
                button->on_long_press_();
            }
        };
        timer_args.arg = this;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "button_long_press";
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &long_press_timer_));
    }

    iot_button_register_cb(button_handle_, BUTTON_PRESS_DOWN, nullptr, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        button->StartLongPressTimer();
    }, this);

    iot_button_register_cb(button_handle_, BUTTON_PRESS_UP, nullptr, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        button->StopLongPressTimer();
    }, this);
}

void Button::OnClick(std::function<void()> callback) {
    if (button_handle_ == nullptr) {
        return;
    }
    on_click_ = callback;
    iot_button_register_cb(button_handle_, BUTTON_SINGLE_CLICK, nullptr, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        if (button->on_click_) {
            button->on_click_();
        }
    }, this);
}

void Button::OnDoubleClick(std::function<void()> callback) {
    if (button_handle_ == nullptr) {
        return;
    }
    on_double_click_ = callback;
    iot_button_register_cb(button_handle_, BUTTON_DOUBLE_CLICK, nullptr, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        if (button->on_double_click_) {
            button->on_double_click_();
        }
    }, this);
}

void Button::OnShortPress(std::function<void()> callback) {
    if (button_handle_ == nullptr) return;
    on_short_press_ = std::move(callback);
    iot_button_register_cb(button_handle_, BUTTON_PRESS_UP, nullptr, [](void* handle, void* usr_data) {
        auto* button = static_cast<Button*>(usr_data);
        if (!button->long_press_fired_ && iot_button_get_pressed_time(button->button_handle_) < button->long_press_time_ms_ &&
            button->on_short_press_) {
            button->on_short_press_();
        }
    }, this);
}

void Button::OnMultipleClick(std::function<void()> callback, uint8_t click_count) {
    if (button_handle_ == nullptr) {
        return;
    }
    on_multiple_click_ = callback;
    button_event_args_t event_args = {
        .multiple_clicks = {
            .clicks = click_count
        }
    };
    iot_button_register_cb(button_handle_, BUTTON_MULTIPLE_CLICK, &event_args, [](void* handle, void* usr_data) {
        Button* button = static_cast<Button*>(usr_data);
        if (button->on_multiple_click_) {
            button->on_multiple_click_();
        }
    }, this);
}

void Button::SuspendPowerSave() {
    if (power_save_suspend_count_++ > 0) {
        return;
    }

    // Stop the shared scan timer first so future button_cb calls cannot re-arm
    // power-save wake interrupts while another subsystem is touching GPIO/IO mux
    // state. Ignore the error code because the timer is already stopped when the
    // buttons sit in power save.
    iot_button_stop();

    for (gpio_num_t pin : power_save_gpios_) {
        gpio_intr_disable(pin);
        gpio_wakeup_disable(pin);
    }

    // esp_timer_stop() does not wait for an already-running button_cb to return.
    // Give one scan period for any in-flight callback to finish re-arming GPIO
    // wakeup before modem/OTA code enters its own GPIO critical sections.
    vTaskDelay(pdMS_TO_TICKS(CONFIG_BUTTON_PERIOD_TIME_MS + 1));

    ESP_LOGI(TAG, "Button power-save suspended (%d power-save GPIO)",
             static_cast<int>(power_save_gpios_.size()));
}

void Button::ResumePowerSave() {
    if (power_save_suspend_count_ <= 0) {
        return;
    }
    if (--power_save_suspend_count_ > 0) {
        return;
    }

    // Restart polling; iot_button re-arms each power-save wake interrupt the
    // next time the buttons go idle (button_cb -> enter_power_save).
    iot_button_resume();

    ESP_LOGI(TAG, "Button power-save resumed");
}
