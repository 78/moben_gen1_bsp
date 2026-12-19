/*
 * Moben Gen1 Board Hardware Configuration
 *
 * Pure hardware pinout, panel geometry, LUT flags, and power-rail timing
 * constants for Moben Gen1 (ESP32-S3 / ESP32-C5).
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <driver/gpio.h>
#include <sdkconfig.h>

// Dispatches asynchronous driver callbacks onto a caller-owned serialized
// executor (for example, an application main task). When unset, callbacks
// execute inline on the driver's callback context.
using MobenEventDispatcher = std::function<void(std::function<void()>)>;

enum class BoardButton : uint8_t {
    kVoice = 0,
    kPrev,
    kNext,
    kCustom,
};

#ifdef CONFIG_IDF_TARGET_ESP32C5

// ==================== GPIO Configuration - 4G Modem ====================

#define MODEM_TX_PIN GPIO_NUM_0
#define MODEM_RX_PIN GPIO_NUM_1
#define MODEM_MRDY_PIN GPIO_NUM_2
#define MODEM_SRDY_PIN GPIO_NUM_3
#define MODEM_RESET_PIN GPIO_NUM_6
#define MODEM_POWER_PIN GPIO_NUM_NC
#define MODEM_BAUDRATE 3000000

// ==================== GPIO Configuration - Buttons ====================

#define BOOT_BUTTON_PIN GPIO_NUM_28
#define PREV_BUTTON_PIN GPIO_NUM_27
#define NEXT_BUTTON_PIN GPIO_NUM_26

// ==================== GPIO Configuration - Microphone ====================

#define PDM_MIC_CLK_PIN GPIO_NUM_4
#define PDM_MIC_DIN_PIN GPIO_NUM_5
// PDM microphone sample rate (48kHz; callers may resample to 16kHz for voice codecs).
// PDM Clock: 48000 * 64 = 3.072MHz
#define PDM_MIC_SAMPLE_RATE 48000

// ==================== PMIC (AXP2101) Configuration ====================

#define AXP2101_I2C_ADDR 0x34
#define PMIC_I2C_SDA_PIN GPIO_NUM_24
#define PMIC_I2C_SCL_PIN GPIO_NUM_23
#define PMIC_IRQ_PIN GPIO_NUM_25

// ==================== E-Paper Display (3.97") Configuration ====================

#define EPD_3IN97_WIDTH 480
#define EPD_3IN97_HEIGHT 800
#define EPD_3IN97_BUFFER_SIZE (EPD_3IN97_WIDTH * EPD_3IN97_HEIGHT / 8)

#define EPD_BUSY_PIN GPIO_NUM_7
#define EPD_RES_PIN GPIO_NUM_8
#define EPD_DC_PIN GPIO_NUM_9
#define EPD_CS_PIN GPIO_NUM_10
#define EPD_SCL_PIN GPIO_NUM_11
#define EPD_SDA_PIN GPIO_NUM_12

#else

// ==================== GPIO Configuration - 4G Modem ====================

#define MODEM_TX_PIN GPIO_NUM_13
#define MODEM_RX_PIN GPIO_NUM_14
#define MODEM_MRDY_PIN GPIO_NUM_12
#define MODEM_SRDY_PIN GPIO_NUM_11
#define MODEM_RESET_PIN GPIO_NUM_17
#define MODEM_POWER_PIN GPIO_NUM_18
#define MODEM_BAUDRATE 3000000

// ==================== GPIO Configuration - Buttons ====================

#define BOOT_BUTTON_PIN GPIO_NUM_0
#define PREV_BUTTON_PIN GPIO_NUM_1
#define NEXT_BUTTON_PIN GPIO_NUM_2

// ==================== GPIO Configuration - Microphone ====================

#define PDM_MIC_CLK_PIN GPIO_NUM_39
#define PDM_MIC_DIN_PIN GPIO_NUM_40
// PDM microphone sample rate (48kHz; callers may resample to 16kHz for voice codecs).
// PDM Clock: 48000 * 64 = 3.072MHz
#define PDM_MIC_SAMPLE_RATE 48000

// ==================== PMIC (AXP2101) Configuration ====================

#define AXP2101_I2C_ADDR 0x34
#define PMIC_I2C_SDA_PIN GPIO_NUM_42
#define PMIC_I2C_SCL_PIN GPIO_NUM_41
#define PMIC_IRQ_PIN GPIO_NUM_4

// ==================== E-Paper Display (3.97") Configuration ====================

#define EPD_3IN97_WIDTH 480
#define EPD_3IN97_HEIGHT 800
#define EPD_3IN97_BUFFER_SIZE (EPD_3IN97_WIDTH * EPD_3IN97_HEIGHT / 8)

#define EPD_BUSY_PIN GPIO_NUM_5
#define EPD_RES_PIN GPIO_NUM_6
#define EPD_DC_PIN GPIO_NUM_7
#define EPD_CS_PIN GPIO_NUM_8
#define EPD_SCL_PIN GPIO_NUM_9
#define EPD_SDA_PIN GPIO_NUM_10

#endif

// ==================== E-Paper Waveform & Power Timing ====================

enum class DisplayGrayLevel { kMonochrome, k4Gray };
static constexpr DisplayGrayLevel kDisplayGrayLevel = DisplayGrayLevel::kMonochrome;

// Optional external 535-byte waveform blocks for SSD2677 panels.
// Each pointer must remain valid for the lifetime of display updates (typically
// static/constexpr flash data). A nullptr entry falls back to the controller's
// built-in OTP waveform.
struct Ssd2677ExternalLuts {
    static constexpr size_t kLutSize = 535;
    const uint8_t* full_lut = nullptr;
    const uint8_t* partial_lut = nullptr;
};

// Hold RES low before cutting the display rail so decaying VDD never drives the ink.
static constexpr uint32_t kEpdResetHoldMs = 10;

// Wait for the display rail to collapse while RES stays driven low.
static constexpr uint32_t kEpdRailCollapseMs = 50;
