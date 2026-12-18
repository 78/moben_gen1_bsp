#include "moben_bsp/epaper_driver.h"
#include "moben_bsp/epaper_bus.h"
#include "moben_bsp/ssd1677_driver.h"
#include "moben_bsp/ssd2677_driver.h"
#include <esp_log.h>

#define TAG "EPaperDriver"

namespace {
EPaperDriver* s_epaper_instance = nullptr;
}  // namespace

EPaperDriver* EPaperDriver::GetExistingInstance() {
    return s_epaper_instance;
}

EPaperDriver* EPaperDriver::GetInstance() {
    if (s_epaper_instance != nullptr) {
        return s_epaper_instance;
    }

    // Singleton bus shared by the detected driver instance.
    static EPaperBus bus;
    bus.EnablePower();
    bus.Reset();

    // Probe IC revision register. 0x70 does not exist on SSD1677, so the bus
    // idles high and the read returns 0xFF. On SSD2677 the register holds a
    // real revision byte. Anything other than 0xFF (including a failed read)
    // is treated as SSD2677.
    uint8_t rev = 0xFF;
    bus.WriteCommand(0x70);
    bool ok = bus.ReadBus(&rev, 1);
    ESP_LOGI(TAG, "Probe reg 0x70: ok=%d value=0x%02X", ok, rev);

    if (ok && (rev == 0xFF || rev == 0x00)) {
        ESP_LOGI(TAG, "Detected SSD1677 controller");
        s_epaper_instance = new Ssd1677Driver(&bus);
    } else {
        ESP_LOGI(TAG, "Detected SSD2677 controller");
        s_epaper_instance = new Ssd2677Driver(&bus);
    }
    return s_epaper_instance;
}

EPaperDriver::~EPaperDriver() {
}

bool EPaperDriver::WaitUntilReady(int ready_level) {
    if (bus_->WaitUntilReady(ready_level)) return true;

    Reset();
    return false;
}
