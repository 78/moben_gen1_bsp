#pragma once

#include "moben_bsp/epaper_driver.h"
#include "moben_bsp/board_config.h"
#include <freertos/FreeRTOS.h>
#include <mutex>
#include <memory>
#include <optional>
#include <vector>

// SSD2677 控制器的 EP3in97 驱动类
class Ssd2677Driver : public EPaperDriver {
public:
    explicit Ssd2677Driver(EPaperBus* bus);
    ~Ssd2677Driver();

    // Register optional external 535-byte LUTs (full and/or partial). Passing
    // nullptr for either field uses the controller's built-in OTP waveform.
    // Callers may invoke this before EPaperDriver::GetInstance().
    static void SetExternalLuts(const Ssd2677ExternalLuts& luts);
    static Ssd2677ExternalLuts GetExternalLuts();

    // 实现基类虚函数
    void Reset() override;
    void Clear(int color, EPaperUpdateMode mode) override;
    bool Sleep() override;  // 进入深度睡眠 (0x07)

    /**
     * 更新显示内容
     * @param data 原始 1-bit 位图数据 (800x680, 68000 bytes)
     * @param mode 更新模式 (全刷或局刷)
     */
    bool UpdateDisplay(std::unique_ptr<std::vector<uint8_t>> data, EPaperUpdateMode mode) override;

    bool IsGoodDisplay() const override { return false; }
    const char* controller_name() const override { return "SSD2677"; }
    const char* name() const override { return "SSD2677"; }
    const char* data_format() const override { return "2-bit interleaved"; }

    // 获取最大分辨率
    uint16_t max_width() const override { return EPD_3IN97_WIDTH; }
    uint16_t max_height() const override { return EPD_3IN97_HEIGHT; }

private:
    // Returns the MCU-supplied waveform for the given update type, or nullptr to
    // use the controller's OTP waveform.
    const uint8_t* SelectLut(bool full_update) const;

    bool SetupDisplay(const uint8_t* lut);
    void WriteLut(const uint8_t* lut);
    bool ReadBusy();

    // Read the panel temperature and map it to the OTP full-refresh waveform.
    std::optional<uint8_t> GetTemperatureCompensation();

    // 转换 1-bit 数据到 SSD2677 的 2-bit 交织格式
    void InterleaveData(const uint8_t* current, const uint8_t* next, uint8_t* output, size_t pixels);

    std::unique_ptr<std::vector<uint8_t>> cached_bitmap_;
    std::unique_ptr<std::vector<uint8_t>> interleaved_buffer_;
    bool analog_enabled_ = false;
    bool sleep_enabled_ = false;
    bool display_initialized_ = false;
    // Waveform currently loaded in the controller; nullptr means OTP.
    const uint8_t* active_lut_ = nullptr;
};
