#pragma once

#include <cstddef>
#include <cstdint>
#include <driver/spi_master.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "moben_bsp/board_config.h"

// Low-level communication layer for the e-paper panel.
// Owns PMIC power gating, the SPI bus/device handle, and GPIO lines (RES/DC/BUSY).
// Shared by all concrete EPaperDriver implementations.
class EPaperBus {
public:
    EPaperBus() = default;
    ~EPaperBus() = default;

    EPaperBus(const EPaperBus&) = delete;
    EPaperBus& operator=(const EPaperBus&) = delete;

    // Power + bus lifecycle (idempotent)
    void EnablePower();
    void DisablePower();
    bool IsPowerEnabled() const { return power_enabled_; }

    // Hardware reset via the RES pin. Caller should EnablePower() first.
    void Reset();

    // Low-level SPI transactions.
    void WriteCommand(uint8_t command);
    void WriteData(const uint8_t* data, size_t size);
    void WriteData(uint8_t data) { WriteData(&data, 1); }
    bool ReadBus(uint8_t* data, size_t size);

    // The driver supplies the pin level that indicates the controller is ready.
    bool WaitUntilReady(int ready_level);

    static void Delay(uint32_t ms);

private:
    static void BusyReadyIsr(void* context);
    void DisarmBusyWake();
    void WriteBus(const uint8_t* data, size_t size);
    void WriteBus(uint8_t data) { WriteBus(&data, 1); }

    spi_device_handle_t spi_handle_ = nullptr;
    StaticSemaphore_t busy_ready_storage_{};
    SemaphoreHandle_t busy_ready_ = nullptr;
    bool power_enabled_ = false;
};
