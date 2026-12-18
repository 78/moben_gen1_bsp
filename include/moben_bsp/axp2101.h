#ifndef __AXP2101_H__
#define __AXP2101_H__

#include "moben_bsp/i2c_device.h"
#include <cstddef>
#include <cstdint>

class Axp2101 : public I2cDevice {
public:
    Axp2101(i2c_master_bus_handle_t i2c_bus, uint8_t addr);
    bool IsCharging();
    bool IsDischarging();
    bool IsChargingDone();
    struct PowerStatus {
        bool battery_present;
        bool vbus_good;
    };
    PowerStatus ReadPowerStatus();
    bool IsBatteryPresent();
    bool IsVbusGood();
    bool IsVbusPresent();
    int GetBatteryLevel();
    bool ReadGaugeData(uint8_t* data, size_t len, bool use_sram = false);
    void DumpGaugeData();
    void PowerOff();
    void Reset();

private:
    int GetBatteryCurrentDirection();
};

#endif
