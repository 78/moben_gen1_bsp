#include "moben_bsp/epaper_bus.h"
#include "moben_bsp/pmic.h"
#include <algorithm>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_sleep.h>
#include <freertos/task.h>

#define TAG "EPaperBus"

namespace {
// Leave margin for the slowest full refresh at low panel temperatures.
constexpr TickType_t kBusyTimeout = pdMS_TO_TICKS(45'000);
constexpr TickType_t kBusyPinRecheck = pdMS_TO_TICKS(500);
constexpr TickType_t kBusyPollInterval = pdMS_TO_TICKS(10);
}

void EPaperBus::EnablePower() {
    if (power_enabled_) {
        return;
    }

    // Enable PMIC power first
    Pmic::GetInstance().EnableDisplayPower();
    Delay(10);  // Wait for power stabilization

    // Disable GPIO sleep selection for RES pin (keeps pin state during light sleep)
    gpio_sleep_sel_dis(EPD_RES_PIN);

    // Initialize SPI bus and device
    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = EPD_SDA_PIN;
    buscfg.miso_io_num = GPIO_NUM_NC;
    buscfg.sclk_io_num = EPD_SCL_PIN;
    buscfg.quadwp_io_num = GPIO_NUM_NC;
    buscfg.quadhd_io_num = GPIO_NUM_NC;
    buscfg.max_transfer_sz = 4000;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {};
    devcfg.clock_speed_hz = 20000000;
    devcfg.spics_io_num = EPD_CS_PIN;
    devcfg.queue_size = 64;
    devcfg.flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_3WIRE;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &spi_handle_));

    // Config control GPIO pins as output
    gpio_config_t output = {};
    output.pin_bit_mask = (1ULL << EPD_RES_PIN) | (1ULL << EPD_DC_PIN);
    output.mode = GPIO_MODE_OUTPUT;
    output.intr_type = GPIO_INTR_DISABLE;
    output.pull_down_en = GPIO_PULLDOWN_DISABLE;
    output.pull_up_en = GPIO_PULLUP_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&output));

    // Config BUSY pin as input with pull-up
    gpio_config_t input = {};
    input.pin_bit_mask = (1ULL << EPD_BUSY_PIN);
    input.mode = GPIO_MODE_INPUT;
    input.intr_type = GPIO_INTR_DISABLE;
    input.pull_down_en = GPIO_PULLDOWN_DISABLE;
    input.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&input));

    // ALDO3 (VDDA_3V3) stays powered while the panel is in light sleep (0x10 0x01).
    // Under CONFIG_PM_SLP_DISABLE_GPIO=y, ESP32-S3 floats all unselected GPIOs
    // during light sleep, which can induce CMOS input shoot-through on a powered
    // SSD1677/SSD2677. Apply weak sleep pulls to hold CS high (deselected) and
    // DC/SCL/SDA low without driving any load.
    gpio_sleep_sel_en(EPD_CS_PIN);
    gpio_sleep_set_direction(EPD_CS_PIN, GPIO_MODE_DISABLE);
    gpio_sleep_set_pull_mode(EPD_CS_PIN, GPIO_PULLUP_ONLY);
    for (gpio_num_t pin : {EPD_DC_PIN, EPD_SCL_PIN, EPD_SDA_PIN}) {
        gpio_sleep_sel_en(pin);
        gpio_sleep_set_direction(pin, GPIO_MODE_DISABLE);
        gpio_sleep_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
    }

    power_enabled_ = true;
    ESP_LOGI(TAG, "Display power enabled");
}

void EPaperBus::DisablePower() {
    if (!power_enabled_) {
        return;
    }

    // Sleep normally waits for the internal discharge; on a BUSY timeout the
    // driver resets the panel. Disarm BUSY before its input can float.
    DisarmBusyWake();

    // Hold the controller in reset while it still has power. Reset stops the
    // source and gate drivers, so the undefined outputs that a decaying VDD would
    // otherwise produce never reach the ink. Releasing RES is what triggers an
    // OTP LUT load, and that only happens on the next power-on.
    gpio_set_level(EPD_RES_PIN, 0);
    Delay(kEpdResetHoldMs);

    // Freeing the bus leaves CS/SCL/SDA as floating inputs, which cannot
    // back-feed the controller once its rail is gone.
    spi_bus_remove_device(spi_handle_);
    spi_bus_free(SPI2_HOST);
    spi_handle_ = nullptr;

    // Release sleep pulls before cutting ALDO3 so CS pull-up cannot back-feed
    // the unpowered controller during shutdown or light sleep.
    for (gpio_num_t pin : {EPD_CS_PIN, EPD_DC_PIN, EPD_SCL_PIN, EPD_SDA_PIN}) {
        gpio_sleep_set_pull_mode(pin, GPIO_FLOATING);
    }

    // Drive DC low rather than parking it as a pulled-down input: driving low is
    // safe into an unpowered input, while a pull-up or a driven high would
    // phantom-power the controller through its protection diodes. BUSY is an
    // input with a pull-up from EnablePower(), so release that pull as well.
    gpio_set_level(EPD_DC_PIN, 0);
    ESP_ERROR_CHECK(gpio_set_pull_mode(EPD_BUSY_PIN, GPIO_FLOATING));

    // Cut the rail and let it collapse. RES and DC stay driven low throughout,
    // and stay that way until the PMIC powers the MCU itself down.
    Pmic::GetInstance().DisableDisplayPower();
    Delay(kEpdRailCollapseMs);

    power_enabled_ = false;
    ESP_LOGI(TAG, "Display power disabled");
}

void IRAM_ATTR EPaperBus::BusyReadyIsr(void* context) {
    // Ready is level-triggered so a transition during arming cannot be lost.
    // Mask the CPU interrupt until the waiting task can sample the pin again.
    gpio_intr_disable(EPD_BUSY_PIN);
    auto* bus = static_cast<EPaperBus*>(context);
    BaseType_t higher_priority_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(bus->busy_ready_, &higher_priority_task_woken);
    if (higher_priority_task_woken) portYIELD_FROM_ISR();
}

void EPaperBus::DisarmBusyWake() {
    gpio_wakeup_disable(EPD_BUSY_PIN);
    gpio_intr_disable(EPD_BUSY_PIN);
}

bool EPaperBus::WaitUntilReady(int ready_level) {
    if (gpio_get_level(EPD_BUSY_PIN) == ready_level) return true;

    TimeOut_t timeout;
    vTaskSetTimeOutState(&timeout);
    TickType_t remaining = kBusyTimeout;

    if (!busy_ready_) {
        busy_ready_ = xSemaphoreCreateBinaryStatic(&busy_ready_storage_);
        // The pin's interrupt type is disabled until the first wait arms it.
        if (gpio_isr_handler_add(EPD_BUSY_PIN, BusyReadyIsr, this) != ESP_OK) {
            busy_ready_ = nullptr;
        } else {
            gpio_intr_disable(EPD_BUSY_PIN);
        }
    }

    if (busy_ready_) {
        xSemaphoreTake(busy_ready_, 0);
        const auto ready_interrupt = ready_level ? GPIO_INTR_HIGH_LEVEL : GPIO_INTR_LOW_LEVEL;
        if (gpio_wakeup_enable(EPD_BUSY_PIN, ready_interrupt) == ESP_OK &&
            esp_sleep_enable_gpio_wakeup() == ESP_OK) {
            while (gpio_get_level(EPD_BUSY_PIN) != ready_level &&
                   !xTaskCheckForTimeOut(&timeout, &remaining)) {
                if (gpio_intr_enable(EPD_BUSY_PIN) != ESP_OK) break;
                // Recheck even if an interrupt is missed or the signal glitches.
                xSemaphoreTake(busy_ready_, std::min(remaining, kBusyPinRecheck));
            }
        }
        // Release only BUSY; the PMIC and buttons also use GPIO wakeup.
        DisarmBusyWake();
    }

    // Fall back to polling when GPIO setup fails, using the same deadline.
    while (gpio_get_level(EPD_BUSY_PIN) != ready_level) {
        if (xTaskCheckForTimeOut(&timeout, &remaining)) {
            ESP_LOGW(TAG, "Panel BUSY timeout waiting for level %d", ready_level);
            return false;
        }
        vTaskDelay(std::min(remaining, kBusyPollInterval));
    }
    return true;
}

void EPaperBus::Reset() {
    gpio_set_level(EPD_RES_PIN, 0);
    Delay(10);
    gpio_set_level(EPD_RES_PIN, 1);
    Delay(10);
}

bool EPaperBus::ReadBus(uint8_t* data, size_t size) {
    if (!data || size == 0) {
        return false;
    }

    spi_transaction_t t = {};
    t.rxlength = size * 8;
    t.rx_buffer = data;

    esp_err_t ret = spi_device_transmit(spi_handle_, &t);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to queue SPI read transaction: %s", esp_err_to_name(ret));
        return false;
    }

    return true;
}

void EPaperBus::Delay(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void EPaperBus::WriteBus(const uint8_t* data, size_t size) {
    const size_t max_chunk_size = 4000;
    size_t remaining = size;
    size_t offset = 0;

    while (remaining > 0) {
        size_t chunk_size = (remaining > max_chunk_size) ? max_chunk_size : remaining;

        spi_transaction_t t = {};
        t.length = chunk_size * 8;
        t.tx_buffer = data + offset;

        ESP_ERROR_CHECK(spi_device_transmit(spi_handle_, &t));

        remaining -= chunk_size;
        offset += chunk_size;
    }
}

void EPaperBus::WriteCommand(uint8_t command) {
    gpio_set_level(EPD_CS_PIN, 0);
    gpio_set_level(EPD_DC_PIN, 0);
    WriteBus(command);
    gpio_set_level(EPD_DC_PIN, 1);
}

void EPaperBus::WriteData(const uint8_t* data, size_t size) {
    gpio_set_level(EPD_CS_PIN, 0);
    gpio_set_level(EPD_DC_PIN, 1);
    WriteBus(data, size);
    gpio_set_level(EPD_CS_PIN, 1);
}
