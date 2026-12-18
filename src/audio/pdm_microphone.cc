#include "moben_bsp/pdm_microphone.h"
#include "moben_bsp/board_config.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <cmath>
#include <cstring>

#define TAG "PdmMicrophone"

PdmMicrophone& PdmMicrophone::GetInstance() {
    static PdmMicrophone instance;
    return instance;
}

PdmMicrophone::PdmMicrophone()
    : clk_gpio_(PDM_MIC_CLK_PIN),
      din_gpio_(PDM_MIC_DIN_PIN),
      sample_rate_(PDM_MIC_SAMPLE_RATE),
      rx_handle_(nullptr),
      is_running_(false),
      channel_(Channel::kRight) {  // Default to right channel
}

PdmMicrophone::~PdmMicrophone() {
    Stop();

    if (rx_handle_ != nullptr) {
        i2s_del_channel(rx_handle_);
        rx_handle_ = nullptr;
    }
}

bool PdmMicrophone::Init() {
    if (rx_handle_ != nullptr) {
        ESP_LOGW(TAG, "Microphone already initialized");
        return true;
    }
    
    ESP_LOGI(TAG, "Initializing PDM microphone...");
    ESP_LOGI(TAG, "CLK GPIO: %d, DIN GPIO: %d, Sample Rate: %lu Hz", clk_gpio_, din_gpio_, sample_rate_);
    
#if SOC_I2S_SUPPORTS_PDM_RX
    // 创建 I2S RX 通道
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = 160;
    esp_err_t ret = i2s_new_channel(&chan_cfg, NULL, &rx_handle_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2S channel: %s", esp_err_to_name(ret));
        return false;
    }
    
    // 配置 PDM RX 模式
    auto slot_mask = (channel_ == Channel::kLeft) 
        ? I2S_PDM_SLOT_LEFT : I2S_PDM_SLOT_RIGHT;
    ESP_LOGI(TAG, "Channel: %s", (channel_ == Channel::kLeft) ? "LEFT" : "RIGHT");
    
    i2s_pdm_rx_config_t pdm_rx_cfg = {
        .clk_cfg = { \
            .sample_rate_hz = sample_rate_, \
            .clk_src = I2S_CLK_SRC_DEFAULT, \
            .mclk_multiple = I2S_MCLK_MULTIPLE_256, \
            .dn_sample_mode = I2S_PDM_DSR_8S, \
            .bclk_div = 8, \
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_MONO,
            .slot_mask = slot_mask,
            .data_fmt = I2S_PDM_DATA_FMT_PCM,
        },
        .gpio_cfg = {
            .clk = clk_gpio_,
            .din = din_gpio_,
            .invert_flags = {
                .clk_inv = false,
            },
        },
    };
    
    ret = i2s_channel_init_pdm_rx_mode(rx_handle_, &pdm_rx_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize PDM RX mode: %s", esp_err_to_name(ret));
        i2s_del_channel(rx_handle_);
        rx_handle_ = nullptr;
        return false;
    }
    
    return true;
#else
    ESP_LOGE(TAG, "PDM RX is not supported on this chip");
    return false;
#endif
}

bool PdmMicrophone::Start() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (rx_handle_ == nullptr) {
        ESP_LOGE(TAG, "Microphone not initialized");
        return false;
    }
    
    if (is_running_) {
        ESP_LOGW(TAG, "Microphone already running");
        return true;
    }
    
    esp_err_t ret = i2s_channel_enable(rx_handle_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable I2S channel: %s", esp_err_to_name(ret));
        return false;
    }
    
    is_running_ = true;
    ESP_LOGD(TAG, "PDM microphone started");
    return true;
}

bool PdmMicrophone::Stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!is_running_) {
        return true;
    }
    
    if (rx_handle_ != nullptr) {
        esp_err_t ret = i2s_channel_disable(rx_handle_);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to disable I2S channel: %s", esp_err_to_name(ret));
            return false;
        }
    }
    
    is_running_ = false;
    ESP_LOGD(TAG, "PDM microphone stopped");
    return true;
}

bool PdmMicrophone::SetChannel(Channel channel) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (channel == channel_) {
        return true;  // No change needed
    }
    
    // If not initialized yet, just update the setting
    if (rx_handle_ == nullptr) {
        channel_ = channel;
        return true;
    }
    
#if SOC_I2S_SUPPORTS_PDM_RX
    // Remember if we were running
    bool was_running = is_running_;
    
    // Must disable channel before reconfiguring
    if (was_running) {
        esp_err_t ret = i2s_channel_disable(rx_handle_);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to disable channel for reconfig: %s", esp_err_to_name(ret));
            return false;
        }
        is_running_ = false;
    }
    
    // Reconfigure slot with new channel
    auto slot_mask = (channel == Channel::kLeft) 
        ? I2S_PDM_SLOT_LEFT : I2S_PDM_SLOT_RIGHT;
    
    i2s_pdm_rx_slot_config_t slot_cfg = {
        .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
        .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
        .slot_mode = I2S_SLOT_MODE_MONO,
        .slot_mask = slot_mask,
        .data_fmt = I2S_PDM_DATA_FMT_PCM
    };
    
    esp_err_t ret = i2s_channel_reconfig_pdm_rx_slot(rx_handle_, &slot_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reconfig PDM RX slot: %s", esp_err_to_name(ret));
        // Try to restore running state
        if (was_running) {
            i2s_channel_enable(rx_handle_);
            is_running_ = true;
        }
        return false;
    }
    
    channel_ = channel;
    ESP_LOGI(TAG, "Channel switched to: %s", (channel == Channel::kLeft) ? "LEFT" : "RIGHT");
    
    // Restore running state if needed
    if (was_running) {
        ret = i2s_channel_enable(rx_handle_);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to re-enable channel after reconfig: %s", esp_err_to_name(ret));
            return false;
        }
        is_running_ = true;
    }
    
    return true;
#else
    ESP_LOGE(TAG, "PDM RX is not supported on this chip");
    return false;
#endif
}

int PdmMicrophone::Read(int16_t* buffer, size_t samples, uint32_t timeout_ms) {
    if (rx_handle_ == nullptr) {
        ESP_LOGE(TAG, "Microphone not initialized");
        return -1;
    }
    
    if (!is_running_) {
        ESP_LOGE(TAG, "Microphone not running");
        return -1;
    }
    
    size_t bytes_to_read = samples * sizeof(int16_t);
    size_t bytes_read = 0;
    
    esp_err_t ret = i2s_channel_read(rx_handle_, buffer, bytes_to_read, &bytes_read, pdMS_TO_TICKS(timeout_ms));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read from PDM mic: %s", esp_err_to_name(ret));
        return -1;
    }
    
    return bytes_read / sizeof(int16_t);
}

PdmMicrophone::AudioStats PdmMicrophone::CalculateStats(const int16_t* buffer, size_t samples) {
    AudioStats stats = {0, 0.0f, 0.0f, INT16_MAX, INT16_MIN, 0};
    
    if (samples == 0 || buffer == nullptr) {
        return stats;
    }
    
    int32_t sum = 0;
    int64_t sum_squares = 0;
    
    for (size_t i = 0; i < samples; i++) {
        int16_t sample = buffer[i];
        sum += sample;
        sum_squares += (int64_t)sample * sample;
        
        if (sample < stats.min_val) stats.min_val = sample;
        if (sample > stats.max_val) stats.max_val = sample;
    }
    
    stats.samples = samples;
    stats.avg = (float)sum / samples;
    stats.rms = sqrt((float)sum_squares / samples);
    stats.peak_to_peak = stats.max_val - stats.min_val;
    
    return stats;
}
