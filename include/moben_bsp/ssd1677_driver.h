#pragma once

#include "moben_bsp/epaper_driver.h"
#include "moben_bsp/board_config.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <mutex>
#include <memory>


// SSD1677 电子墨水屏驱动类
class Ssd1677Driver : public EPaperDriver {
public:

    // 1. 定义每个 Bit 的枚举常量
    enum UpdateCtrlBits : uint8_t {
        kDisableClock    = 0x01, // D0: 关闭时钟
        kDisableAnalog   = 0x02, // D1: 关闭模拟电路
        kDisplayTrigger  = 0x04, // D2: 执行显示
        kDisplayMode2Bit = 0x08, // D3: 模式选择位 (1=Mode2, 0=Mode1)
        kLoadLut         = 0x10, // D4: 加载波形表
        kLoadTemp        = 0x20, // D5: 加载温度
        kEnableAnalog    = 0x40, // D6: 开启模拟电路
        kEnableClock     = 0x80  // D7: 开启时钟
    };

    // 2. 明确定义显示模式枚举
    // Mode 1: D3=0 (通常是全刷)
    // Mode 2: D3=1 (通常是局刷/快刷)
    enum class DisplayMode {
        kMode1,  // D3=0
        kMode2   // D3=1
    };

    /**
     * 3. 封装类：UpdateSequence
     * 用于构建 0x22 命令的参数字节，采用链式调用。
     */
    class UpdateSequence {
    public:
        // 构造函数
        UpdateSequence() : command_value_(0) {}
        explicit UpdateSequence(uint8_t init_val) : command_value_(init_val) {}

        // --- 链式配置方法 ---

        UpdateSequence& EnableClock() {
            command_value_ |= kEnableClock;
            return *this;
        }

        UpdateSequence& EnableAnalog() {
            command_value_ |= kEnableAnalog;
            return *this;
        }

        UpdateSequence& LoadTemperature() {
            command_value_ |= kLoadTemp;
            return *this;
        }

        UpdateSequence& LoadLut() {
            command_value_ |= kLoadLut;
            return *this;
        }

        // 核心改进：使用 DisplayMode 枚举提高可读性
        UpdateSequence& Display(DisplayMode mode = DisplayMode::kMode1) {
            command_value_ |= kDisplayTrigger; // 必须设置 D2

            // 清除 D3 位，确保默认或 kMode1
            command_value_ &= ~kDisplayMode2Bit; 
            
            if (mode == DisplayMode::kMode2) {
                // 如果选择 kMode2，则设置 D3 位
                command_value_ |= kDisplayMode2Bit;
            }
            return *this;
        }

        UpdateSequence& DisableAnalog() {
            command_value_ |= kDisableAnalog;
            return *this;
        }

        UpdateSequence& DisableClock() {
            command_value_ |= kDisableClock;
            return *this;
        }

        // --- 获取结果 ---
        uint8_t GetValue() const {
            return command_value_;
        }
        
        void Reset() {
            command_value_ = 0;
        }

    private:
        uint8_t command_value_; 
    };


    // 构造函数
    explicit Ssd1677Driver(EPaperBus* bus);

    // 析构函数
    ~Ssd1677Driver();

    // Override pure virtual functions
    void Reset() override;
    void Clear(int color, EPaperUpdateMode mode) override;
    bool Sleep() override;  // Sleep mode (0x01), ~20μA, data preserved

    // 显示接口
    bool UpdateDisplay(std::unique_ptr<std::vector<uint8_t>> data, EPaperUpdateMode mode) override;
    bool IsGoodDisplay() const override { return is_good_display_; }

    // 获取屏幕参数
    const char* controller_name() const override { return "SSD1677"; }
    const char* name() const override { return name_; }
    const char* data_format() const override {
        return kDisplayGrayLevel == DisplayGrayLevel::k4Gray ? "4-gray 2-plane" : "1-bit monochrome";
    }

    // 获取最大分辨率
    uint16_t max_width() const override { return EPD_3IN97_WIDTH; }
    uint16_t max_height() const override { return EPD_3IN97_HEIGHT; }

private:
    bool ReadBusy();
    bool SetupDisplay();
    bool SetupGrayscaleDisplay();
    void SetUpdateRegion(unsigned int x_start, unsigned int y_start, unsigned int width, unsigned int height);

    EPaperUpdateMode update_mode_ = EPaperUpdateMode::kEpaperFullUpdate;
    char name_[16];
    bool is_good_display_ = false;
    bool analog_enabled_ = false;
    bool sleep_enabled_ = false;

    // Bitmap cache for tracking last refresh - hold unique pointer to data
    std::unique_ptr<std::vector<uint8_t>> cached_bitmap_;
};
