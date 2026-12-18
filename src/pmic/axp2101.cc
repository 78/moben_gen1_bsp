#include "moben_bsp/axp2101.h"

#include <esp_log.h>
#include <cstdio>
#include <mutex>

#define TAG "Axp2101"

namespace {
constexpr uint8_t AXP2101_REG_BAT_PARAMS = 0xA1;
constexpr uint8_t AXP2101_REG_FUEL_GAUGE_CTRL = 0xA2;
constexpr size_t AXP2101_GAUGE_DATA_SIZE = 128;
}  // namespace

Axp2101::Axp2101(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr) {
}

int Axp2101::GetBatteryCurrentDirection() {
    return (ReadReg(0x01) & 0b01100000) >> 5;
}

bool Axp2101::IsCharging() {
    return GetBatteryCurrentDirection() == 1;
}

bool Axp2101::IsDischarging() {
    return GetBatteryCurrentDirection() == 2;
}

bool Axp2101::IsChargingDone() {
    uint8_t value = ReadReg(0x01);
    return (value & 0b00000111) == 0b00000100;
}

Axp2101::PowerStatus Axp2101::ReadPowerStatus() {
    const uint8_t status = ReadReg(0x00);
    return {
        .battery_present = (status & (1 << 3)) != 0,
        .vbus_good = (status & (1 << 5)) != 0,
    };
}

bool Axp2101::IsBatteryPresent() {
    return ReadPowerStatus().battery_present;
}

bool Axp2101::IsVbusGood() {
    return ReadPowerStatus().vbus_good;
}

bool Axp2101::IsVbusPresent() {
    if (IsVbusGood()) return true;

    // Only consult the VBUS ADC fallback while REG 0x30 bit 2 (VBUS ADC) is
    // enabled; when disabled in battery-only standby, REG 0x38/0x39 can hold a
    // stale reading from before unplug.
    if ((ReadReg(0x30) & (1 << 2)) == 0) return false;

    // The ADC reports input voltage even before charge source qualification.
    // Read the high six bits first, then the low byte (1 mV per count).
    const uint8_t high = ReadReg(0x38) & 0x3f;
    const uint8_t low = ReadReg(0x39);
    const unsigned millivolts = (static_cast<unsigned>(high) << 8) | low;
    constexpr unsigned kVbusPresentMillivolts = 3900;
    return millivolts >= kVbusPresentMillivolts;
}

int Axp2101::GetBatteryLevel() {
    return ReadReg(0xA4);
}

bool Axp2101::ReadGaugeData(uint8_t* data, size_t len, bool use_sram) {
    if (data == nullptr || len != AXP2101_GAUGE_DATA_SIZE) {
        return false;
    }

    std::lock_guard<std::mutex> lock(io_mutex_);

    auto write_reg = [this](uint8_t reg, uint8_t value) {
        uint8_t buffer[2] = {reg, value};
        ESP_ERROR_CHECK(i2c_master_transmit(i2c_device_, buffer, sizeof(buffer), 1000));
    };

    auto read_reg = [this](uint8_t reg) {
        uint8_t value = 0;
        ESP_ERROR_CHECK(i2c_master_transmit_receive(i2c_device_, &reg, 1, &value, 1, 1000));
        return value;
    };

    uint8_t original_ctrl = read_reg(AXP2101_REG_FUEL_GAUGE_CTRL);
    uint8_t selected_ctrl = use_sram ? (original_ctrl | (1 << 4)) : (original_ctrl & ~(1 << 4));

    // Open the battery parameter interface. Public AXP2101 drivers do this
    // by selecting ROM/SRAM with bit4, then toggling bit0 before sequentially
    // reading/writing REG 0xA1.
    write_reg(AXP2101_REG_FUEL_GAUGE_CTRL, selected_ctrl & ~(1 << 0));
    write_reg(AXP2101_REG_FUEL_GAUGE_CTRL, selected_ctrl | (1 << 0));

    for (size_t i = 0; i < AXP2101_GAUGE_DATA_SIZE; ++i) {
        data[i] = read_reg(AXP2101_REG_BAT_PARAMS);
    }

    write_reg(AXP2101_REG_FUEL_GAUGE_CTRL, original_ctrl);
    return true;
}

namespace {
void LogGaugeDataBlock(const char* label, const uint8_t* data) {
    ESP_LOGI(TAG, "AXP2101 %s gauge data dump begin (128 bytes from REG 0xA1)", label);
    for (size_t offset = 0; offset < AXP2101_GAUGE_DATA_SIZE; offset += 16) {
        char line[16 * 5] = {};
        char* cursor = line;
        size_t remaining = sizeof(line);
        for (size_t i = 0; i < 16; ++i) {
            int written = snprintf(cursor, remaining, "%s0x%02X",
                                   i == 0 ? "" : " ", data[offset + i]);
            if (written < 0 || static_cast<size_t>(written) >= remaining) {
                break;
            }
            cursor += written;
            remaining -= written;
        }
        ESP_LOGI(TAG, "AXP2101_%s_GAUGE_DATA[%03u..%03u]: %s",
                 label,
                 static_cast<unsigned>(offset),
                 static_cast<unsigned>(offset + 15),
                 line);
    }
    ESP_LOGI(TAG, "AXP2101 %s gauge data dump end", label);
}
}  // namespace

void Axp2101::DumpGaugeData() {
    uint8_t data[AXP2101_GAUGE_DATA_SIZE] = {};
    uint8_t ctrl = ReadReg(AXP2101_REG_FUEL_GAUGE_CTRL);
    ESP_LOGI(TAG, "AXP2101 fuel gauge ctrl before dump: 0x%02X (bit4 %s)",
             ctrl, (ctrl & (1 << 4)) ? "SRAM" : "ROM");

    if (!ReadGaugeData(data, sizeof(data), false)) {
        ESP_LOGW(TAG, "Failed to dump AXP2101 ROM gauge data");
        return;
    }
    LogGaugeDataBlock("ROM", data);

    if (!ReadGaugeData(data, sizeof(data), true)) {
        ESP_LOGW(TAG, "Failed to dump AXP2101 SRAM gauge data");
        return;
    }
    LogGaugeDataBlock("SRAM", data);
}

void Axp2101::PowerOff() {
    uint8_t value = ReadReg(0x10);
    value = value | 0x01;
    WriteReg(0x10, value);
}

void Axp2101::Reset() {
    uint8_t value = ReadReg(0x10);
    value = value | 0x02;
    WriteReg(0x10, value);
}
