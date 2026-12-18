#include "moben_bsp/ssd1677_driver.h"
#include <esp_log.h>
#include <cstring>

#define TAG "Ssd1677Driver"

Ssd1677Driver::Ssd1677Driver(EPaperBus* bus) : EPaperDriver(bus) {
    // Initialize resolution parameters
    width_ = max_width();
    height_ = max_height();
    start_x_ = 0;
    start_y_ = 0;

    // Initialize cached bitmap to white
    cached_bitmap_ = std::make_unique<std::vector<uint8_t>>(EPD_3IN97_BUFFER_SIZE, 0xFF);

    // Read panel UserId to distinguish panel variants.
    uint8_t user_id[10] = {0};
    Reset();
    bus_->WriteCommand(0x2E);
    bus_->ReadBus(user_id, 10);
    if (user_id[0] == 0x00 && user_id[1] == 0xAF) {
        strcpy(name_, "NEW_DISPLAY");
        is_good_display_ = false;
    } else if (user_id[0] == 0x44 && user_id[1] == 0x00) {
        strcpy(name_, "GOOD_DISPLAY");
        is_good_display_ = true;
    } else {
        strcpy(name_, "UNKNOWN_DISPLAY");
        is_good_display_ = false;
    }
    ESP_LOGI(TAG, "%s UserId: %02X%02X%02X%02X%02X%02X%02X%02X%02X%02X", name_,
        user_id[0], user_id[1], user_id[2], user_id[3], user_id[4], user_id[5], user_id[6], user_id[7], user_id[8], user_id[9]);

}

Ssd1677Driver::~Ssd1677Driver() {
}

bool Ssd1677Driver::ReadBusy() {
    return WaitUntilReady(0);
}

void Ssd1677Driver::Reset() {
    // Ensure power is enabled and pins are in functional state
    bus_->EnablePower();

    // Hard reset the display
    bus_->Reset();

    // After hardware reset, analog circuit is disabled, sync software state
    analog_enabled_ = false;
    sleep_enabled_ = false;
}

bool Ssd1677Driver::SetupDisplay() {
    Reset();

    // SWRESET
    bus_->WriteCommand(0x12);
    if (!ReadBusy()) return false;

    // Temperature sensor selection (0x80: internal temperature sensor, 0x48: external temperature sensor)
    bus_->WriteCommand(0x18);
    bus_->WriteData(0x80);

    // BorderWavefrom
    bus_->WriteCommand(0x3C);
    bus_->WriteData(0x01);

    // Booster Soft Start
    bus_->WriteCommand(0x0C);
    bus_->WriteData(0xAE);
    bus_->WriteData(0xC7);
    bus_->WriteData(0xC3);
    bus_->WriteData(0xC0);
    bus_->WriteData(0x80); // 0x40: level 1, 0x80: level 2

    // Driver output control
    bus_->WriteCommand(0x01);
    bus_->WriteData((max_width() - 1) % 256);
    bus_->WriteData((max_width() - 1) / 256);
    bus_->WriteData(0x02);

    // Data entry mode settings (0x03: X increment, Y increment)
    bus_->WriteCommand(0x11);
    bus_->WriteData(0x03);

    SetUpdateRegion(0, 0, max_width(), max_height());

    // Set temperature for fast update
    if (is_good_display_) {
        bus_->WriteCommand(0x1A);
        bus_->WriteData(0x6A);
    }
    return true;
}

bool Ssd1677Driver::SetupGrayscaleDisplay() {
    Reset();

    // SWRESET
    bus_->WriteCommand(0x12);
    if (!ReadBusy()) return false;

    // Temperature sensor selection (internal)
    bus_->WriteCommand(0x18);
    bus_->WriteData(0x80);

    // BorderWaveform for grayscale
    bus_->WriteCommand(0x3C);
    bus_->WriteData(0x04);

    // Booster Soft Start
    bus_->WriteCommand(0x0C);
    bus_->WriteData(0xAE);
    bus_->WriteData(0xC7);
    bus_->WriteData(0xC3);
    bus_->WriteData(0xC0);
    bus_->WriteData(0x80);

    // Driver output control
    bus_->WriteCommand(0x01);
    bus_->WriteData((max_width() - 1) % 256);
    bus_->WriteData((max_width() - 1) / 256);
    bus_->WriteData(0x02);

    // Data entry mode settings (0x03: X increment, Y increment)
    bus_->WriteCommand(0x11);
    bus_->WriteData(0x03);

    SetUpdateRegion(0, 0, max_width(), max_height());

    // Trigger internal temperature sensor read (EnableClock + LoadTemp + DisableClock)
    bus_->WriteCommand(0x22);
    bus_->WriteData(UpdateSequence().EnableClock().LoadTemperature().DisableClock().GetValue());
    bus_->WriteCommand(0x20);
    if (!ReadBusy()) return false;
    analog_enabled_ = false;

    // Read the loaded temperature value and apply grayscale waveform offset
    uint8_t temp = 0;
    bus_->WriteCommand(0x1B);
    bus_->ReadBus(&temp, 1);
    ESP_LOGI(TAG, "Grayscale temp sensor: 0x%02X, writing 0x%02X", temp, (uint8_t)(temp + 0x50));

    bus_->WriteCommand(0x1A);
    bus_->WriteData(static_cast<uint8_t>(temp + 0x50));
    return true;
}

void Ssd1677Driver::SetUpdateRegion(unsigned int x_start, unsigned int y_start, unsigned int width, unsigned int height) {
    unsigned int x_end, y_end;

    // Calculate address range, x-axis 8-byte aligned
    x_start = x_start - x_start % 8; // x address start
    x_end = x_start + height - 1;     // x address end
    y_start = y_start;                // Y address start
    y_end = y_start + width - 1;      // Y address end

    // Set RAM x address start/end position
    bus_->WriteCommand(0x44);
    bus_->WriteData(x_start % 256);  // x address start2
    bus_->WriteData(x_start / 256);  // x address start1
    bus_->WriteData(x_end % 256);    // x address end2
    bus_->WriteData(x_end / 256);    // x address end1

    // Set RAM y address start/end position
    bus_->WriteCommand(0x45);
    bus_->WriteData(y_start % 256);  // y address start2
    bus_->WriteData(y_start / 256);  // y address start1
    bus_->WriteData(y_end % 256);    // y address end2
    bus_->WriteData(y_end / 256);    // y address end1

    // Set RAM x address count to 0
    bus_->WriteCommand(0x4E);
    bus_->WriteData(x_start % 256);  // x address start2
    bus_->WriteData(x_start / 256);  // x address start1

    // Set RAM y address count to 0
    bus_->WriteCommand(0x4F);
    bus_->WriteData(y_start % 256);  // y address start2
    bus_->WriteData(y_start / 256);  // y address start1
}

void Ssd1677Driver::Clear(int color, EPaperUpdateMode mode) {
    uint8_t fill_value = (color == EPD_BLACK) ? 0x00 : 0xFF;
    auto image = std::make_unique<std::vector<uint8_t>>(EPD_3IN97_BUFFER_SIZE, fill_value);

    UpdateDisplay(std::move(image), mode);
}

bool Ssd1677Driver::Sleep() {
    if (analog_enabled_) {
        bus_->WriteCommand(0x22);
        bus_->WriteData(UpdateSequence().DisableAnalog().DisableClock().GetValue());
        bus_->WriteCommand(0x20);
        if (!ReadBusy()) return false;
        analog_enabled_ = false;
    }

    // Sleep mode: data preserved, ~20μA, needs hard reset to wake
    // 0x01: Light sleep mode, 0x03: Deep sleep mode (all registers cleared)
    bus_->WriteCommand(0x10);
    bus_->WriteData(0x01);
    sleep_enabled_ = true;
    return true;
}

bool Ssd1677Driver::UpdateDisplay(std::unique_ptr<std::vector<uint8_t>> data, EPaperUpdateMode mode) {
    // 4-gray grayscale update path
    if (mode == EPaperUpdateMode::kEpaperGrayscaleUpdate) {
        if (data->size() != 2 * EPD_3IN97_BUFFER_SIZE) {
            ESP_LOGE(TAG, "Grayscale expects %d bytes, got %zu", 2 * EPD_3IN97_BUFFER_SIZE, data->size());
            return false;
        }

        if (!SetupGrayscaleDisplay()) return false;
        update_mode_ = mode;

        const uint8_t* plane1 = data->data();
        const uint8_t* plane2 = data->data() + EPD_3IN97_BUFFER_SIZE;

        // Write plane1 (new data) to RAM 0x24
        bus_->WriteCommand(0x24);
        bus_->WriteData(plane1, EPD_3IN97_BUFFER_SIZE);

        // Write plane2 (grayscale data) to RAM 0x26
        bus_->WriteCommand(0x26);
        bus_->WriteData(plane2, EPD_3IN97_BUFFER_SIZE);

        // Trigger grayscale display update
        // 0xD7 = EnableClock + EnableAnalog + LoadLut + Display(Mode1) + DisableAnalog + DisableClock
        // NOTE: must NOT include LoadTemperature here - it would override the manual temp+0x50 setting
        bus_->WriteCommand(0x22);
        bus_->WriteData(UpdateSequence().EnableClock().EnableAnalog().LoadLut()
            .Display(DisplayMode::kMode1).DisableAnalog().DisableClock().GetValue());
        bus_->WriteCommand(0x20);
        if (!ReadBusy()) return false;
        analog_enabled_ = false;

        // Keep the displayed image for subsequent monochrome partial updates.
        // Black and dark gray have plane1 set and map to black in the cache.
        for (size_t i = 0; i < EPD_3IN97_BUFFER_SIZE; i++) {
            (*cached_bitmap_)[i] = ~plane1[i];
        }
        return true;
    }

    // Standard B/W update path
    if (data->size() != EPD_3IN97_BUFFER_SIZE) {
        ESP_LOGE(TAG, "Invalid size: %zu", data->size());
        return false;
    }

    // Handle invert partial update mode
    bool do_invert = (mode == EPaperUpdateMode::kEpaperInvertPartialUpdate) && is_good_display_;

    // Normalize mode for internal use (invert partial -> partial)
    EPaperUpdateMode effective_mode = (mode == EPaperUpdateMode::kEpaperInvertPartialUpdate)
        ? EPaperUpdateMode::kEpaperPartialUpdate
        : mode;

    update_mode_ = effective_mode;
    if (effective_mode == EPaperUpdateMode::kEpaperFullUpdate && !SetupDisplay()) return false;

    // Enable analog if not already enabled
    if (!analog_enabled_) {
        if (sleep_enabled_) {
            Reset();

            // recover old data after reset
            if (update_mode_ == EPaperUpdateMode::kEpaperPartialUpdate) {
                bus_->WriteCommand(0x26);
                bus_->WriteData(cached_bitmap_->data(), EPD_3IN97_BUFFER_SIZE);
            }
        }

        // Enable analog circuit
        bus_->WriteCommand(0x22);
        bus_->WriteData(UpdateSequence().EnableClock().EnableAnalog().GetValue());
        bus_->WriteCommand(0x20);
        if (!ReadBusy()) return false;
        analog_enabled_ = true;
    }

    // Perform invert update first if needed (for GoodDisplay partial updates)
    if (do_invert) {
        // Write inverted data to display RAM in chunks (balance between memory and performance)
        bus_->WriteCommand(0x24);
        constexpr size_t kChunkSize = 512;
        uint8_t chunk[kChunkSize];
        for (size_t offset = 0; offset < EPD_3IN97_BUFFER_SIZE; offset += kChunkSize) {
            size_t len = std::min(kChunkSize, EPD_3IN97_BUFFER_SIZE - offset);
            for (size_t i = 0; i < len; i++) {
                chunk[i] = ~(*data)[offset + i];
            }
            bus_->WriteData(chunk, len);
        }

        // Trigger partial update display
        bus_->WriteCommand(0x22);
        bus_->WriteData(UpdateSequence().LoadLut().Display(DisplayMode::kMode2).GetValue());
        bus_->WriteCommand(0x20);
        if (!ReadBusy()) return false;
    }

    // Write normal data
    bus_->WriteCommand(0x24);
    bus_->WriteData(data->data(), EPD_3IN97_BUFFER_SIZE);

    if (update_mode_ == EPaperUpdateMode::kEpaperFullUpdate) {
        bus_->WriteCommand(0x26);
        bus_->WriteData(data->data(), EPD_3IN97_BUFFER_SIZE);
    }

    // Display
    DisplayMode display_mode = update_mode_ == EPaperUpdateMode::kEpaperFullUpdate ? DisplayMode::kMode1 : DisplayMode::kMode2;
    bus_->WriteCommand(0x22);
    if (is_good_display_) {
        bus_->WriteData(UpdateSequence().LoadLut().Display(display_mode).GetValue());
    } else {
        bus_->WriteData(UpdateSequence().LoadTemperature().LoadLut().Display(display_mode).GetValue());
    }
    bus_->WriteCommand(0x20);
    if (!ReadBusy()) return false;
    cached_bitmap_ = std::move(data);
    return true;
}
