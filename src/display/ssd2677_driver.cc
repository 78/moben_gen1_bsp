#include "moben_bsp/ssd2677_driver.h"
#include <esp_log.h>
#include <cstring>

#define TAG "Ssd2677Driver"

namespace {
// Lookup table to spread 8 bits into 16 bits (bits at even positions: 0, 2, 4, ..., 14)
const uint16_t SPREAD_LUT[256] = {
    0x0000, 0x0001, 0x0004, 0x0005, 0x0010, 0x0011, 0x0014, 0x0015,
    0x0040, 0x0041, 0x0044, 0x0045, 0x0050, 0x0051, 0x0054, 0x0055,
    0x0100, 0x0101, 0x0104, 0x0105, 0x0110, 0x0111, 0x0114, 0x0115,
    0x0140, 0x0141, 0x0144, 0x0145, 0x0150, 0x0151, 0x0154, 0x0155,
    0x0400, 0x0401, 0x0404, 0x0405, 0x0410, 0x0411, 0x0414, 0x0415,
    0x0440, 0x0441, 0x0444, 0x0445, 0x0450, 0x0451, 0x0454, 0x0455,
    0x0500, 0x0501, 0x0504, 0x0505, 0x0510, 0x0511, 0x0514, 0x0515,
    0x0540, 0x0541, 0x0544, 0x0545, 0x0550, 0x0551, 0x0554, 0x0555,
    0x1000, 0x1001, 0x1004, 0x1005, 0x1010, 0x1011, 0x1014, 0x1015,
    0x1040, 0x1041, 0x1044, 0x1045, 0x1050, 0x1051, 0x1054, 0x1055,
    0x1100, 0x1101, 0x1104, 0x1105, 0x1110, 0x1111, 0x1114, 0x1115,
    0x1140, 0x1141, 0x1144, 0x1145, 0x1150, 0x1151, 0x1154, 0x1155,
    0x1400, 0x1401, 0x1404, 0x1405, 0x1410, 0x1411, 0x1414, 0x1415,
    0x1440, 0x1441, 0x1444, 0x1445, 0x1450, 0x1451, 0x1454, 0x1455,
    0x1500, 0x1501, 0x1504, 0x1505, 0x1510, 0x1511, 0x1514, 0x1515,
    0x1540, 0x1541, 0x1544, 0x1545, 0x1550, 0x1551, 0x1554, 0x1555,
    0x4000, 0x4001, 0x4004, 0x4005, 0x4010, 0x4011, 0x4014, 0x4015,
    0x4040, 0x4041, 0x4044, 0x4045, 0x4050, 0x4051, 0x4054, 0x4055,
    0x4100, 0x4101, 0x4104, 0x4105, 0x4110, 0x4111, 0x4114, 0x4115,
    0x4140, 0x4141, 0x4144, 0x4145, 0x4150, 0x4151, 0x4154, 0x4155,
    0x4400, 0x4401, 0x4404, 0x4405, 0x4410, 0x4411, 0x4414, 0x4415,
    0x4440, 0x4441, 0x4444, 0x4445, 0x4450, 0x4451, 0x4454, 0x4455,
    0x4500, 0x4501, 0x4504, 0x4505, 0x4510, 0x4511, 0x4514, 0x4515,
    0x4540, 0x4541, 0x4544, 0x4545, 0x4550, 0x4551, 0x4554, 0x4555,
    0x5000, 0x5001, 0x5004, 0x5005, 0x5010, 0x5011, 0x5014, 0x5015,
    0x5040, 0x5041, 0x5044, 0x5045, 0x5050, 0x5051, 0x5054, 0x5055,
    0x5100, 0x5101, 0x5104, 0x5105, 0x5110, 0x5111, 0x5114, 0x5115,
    0x5140, 0x5141, 0x5144, 0x5145, 0x5150, 0x5151, 0x5154, 0x5155,
    0x5400, 0x5401, 0x5404, 0x5405, 0x5410, 0x5411, 0x5414, 0x5415,
    0x5440, 0x5441, 0x5444, 0x5445, 0x5450, 0x5451, 0x5454, 0x5455,
    0x5500, 0x5501, 0x5504, 0x5505, 0x5510, 0x5511, 0x5514, 0x5515,
    0x5540, 0x5541, 0x5544, 0x5545, 0x5550, 0x5551, 0x5554, 0x5555
};

constexpr size_t LUT_SIZE = Ssd2677ExternalLuts::kLutSize;

std::mutex s_external_luts_mutex;
Ssd2677ExternalLuts s_external_luts{};
}

// SSD2677 specific constants based on user snippet
#define EPD_3IN97_HEIGHT 800
#define EPD_3IN97_WIDTH 480
#define SSD2677_DATA_SIZE (EPD_3IN97_WIDTH * EPD_3IN97_HEIGHT * 2 / 8)
#define SSD2677_1BIT_SIZE (EPD_3IN97_WIDTH * EPD_3IN97_HEIGHT / 8)

Ssd2677Driver::Ssd2677Driver(EPaperBus* bus) : EPaperDriver(bus) {
    width_ = EPD_3IN97_WIDTH;
    height_ = EPD_3IN97_HEIGHT;

    // Initialize cached bitmap to white
    cached_bitmap_ = std::make_unique<std::vector<uint8_t>>(SSD2677_1BIT_SIZE, 0xFF);
    interleaved_buffer_ = std::make_unique<std::vector<uint8_t>>(SSD2677_DATA_SIZE);
}

Ssd2677Driver::~Ssd2677Driver() {
}

bool Ssd2677Driver::ReadBusy() {
    return WaitUntilReady(1);
}

void Ssd2677Driver::Reset() {
    // Ensure power is enabled and pins are in functional state
    bus_->EnablePower();

    bus_->Reset();

    // After hardware reset, analog circuit is disabled, sync software state
    analog_enabled_ = false;
    sleep_enabled_ = false;
    display_initialized_ = false;
    active_lut_ = nullptr;
}

void Ssd2677Driver::SetExternalLuts(const Ssd2677ExternalLuts& luts) {
    std::lock_guard<std::mutex> lock(s_external_luts_mutex);
    s_external_luts = luts;
}

Ssd2677ExternalLuts Ssd2677Driver::GetExternalLuts() {
    std::lock_guard<std::mutex> lock(s_external_luts_mutex);
    return s_external_luts;
}

const uint8_t* Ssd2677Driver::SelectLut(bool full_update) const {
    const auto luts = GetExternalLuts();
    return full_update ? luts.full_lut : luts.partial_lut;
}

bool Ssd2677Driver::SetupDisplay(const uint8_t* lut) {
    Reset();
    if (!ReadBusy()) return false;

    bus_->WriteCommand(0x00);
    bus_->WriteData(0x2F);
    // LUT_EN selects where the analog settings and waveform come from on
    // PON/DRF: the MCU when an external LUT is supplied, otherwise the
    // temperature-selected OTP waveform.
    bus_->WriteData(lut != nullptr ? 0x8E : 0x0E);
    if (!ReadBusy()) return false;

    if (lut != nullptr) {
        bus_->WriteCommand(0x01); // PER Power setting Register
        bus_->WriteData(0x07);
        bus_->WriteData(lut[0]);
        bus_->WriteData(lut[1]);
        bus_->WriteData(lut[3]);
        bus_->WriteData(lut[2]);
        bus_->WriteData(lut[4]);

        bus_->WriteCommand(0x82); // VCOM DC setting
        bus_->WriteData(lut[5]);
    }

    bus_->WriteCommand(0x06); // BTST Booster Soft Start
    bus_->WriteData(0x0F);
    bus_->WriteData(0x8B);
    bus_->WriteData(0x93);
    bus_->WriteData(0xC1);

    bus_->WriteCommand(0xE7);
    bus_->WriteData(0xC1);

    bus_->WriteCommand(0x30);
    bus_->WriteData(0x08);

    bus_->WriteCommand(0x50); // CDI
    bus_->WriteData(0x77);

    bus_->WriteCommand(0x62); // HTOTAL
    bus_->WriteData(0x76);
    bus_->WriteData(0x76);
    bus_->WriteData(0x76);
    bus_->WriteData(0x5A);
    bus_->WriteData(0x9D);
    bus_->WriteData(0x8A);
    bus_->WriteData(0x76);
    bus_->WriteData(0x62);

    bus_->WriteCommand(0x61); // Resolution setting
    bus_->WriteData(height_ >> 8);
    bus_->WriteData(height_ & 0xFF);
    bus_->WriteData(680 >> 8);
    bus_->WriteData(680 & 0xFF);

    bus_->WriteCommand(0xE0);
    bus_->WriteData(0x10);

    bus_->WriteCommand(0x65);
    bus_->WriteData(0x00);
    bus_->WriteData(0x00);
    bus_->WriteData(0x00);
    bus_->WriteData(0x00);

    bus_->WriteCommand(0xE9);
    bus_->WriteData(0x01);
    if (!ReadBusy()) return false;

    if (lut != nullptr) {
        WriteLut(lut);
    }

    display_initialized_ = true;
    active_lut_ = lut;
    return true;
}

void Ssd2677Driver::WriteLut(const uint8_t* lut) {
    bus_->WriteCommand(0x20);
    bus_->WriteData(lut, LUT_SIZE);
}

std::optional<uint8_t> Ssd2677Driver::GetTemperatureCompensation() {
    bus_->WriteCommand(0x40); // Read temperature command
    if (!ReadBusy()) return std::nullopt;

    uint8_t temp_raw;
    if (!bus_->ReadBus(&temp_raw, 1)) {
        ESP_LOGE(TAG, "Failed to read temperature");
        return 0;
    }

    uint8_t comp_val;
    if (temp_raw <= 5) comp_val = 232;
    else if (temp_raw <= 10) comp_val = 235;
    else if (temp_raw <= 20) comp_val = 238;
    else if (temp_raw <= 30) comp_val = 241;
    else if (temp_raw <= 127) comp_val = 244;
    else comp_val = 232;

    return comp_val;
}

bool Ssd2677Driver::Sleep() {
    if (analog_enabled_) {
        // PSR is deliberately left alone here. SetupDisplay() already put byte B
        // at 0x0E (0x8E with an external LUT), which is the active discharge
        // configuration: NORG=1 ties VCOM to GND before power off, TIEG=1 ties VGL
        // to GND after the booster stops, and VC_LUTZ=0 leaves VCOM alone. Byte B
        // bits per rev 1.0 p16: [7] LUT_EN, [6:5] FOPT, [4] VCMZ, [3] TS_AUTO,
        // [2] TIEG, [1] NORG, [0] VC_LUTZ.
        //
        // The vendor's variant below does two independent things: FOPT=01 scans an
        // extra frame reproducing the last LUT output, and VC_LUTZ=1 / NORG=0 /
        // TIEG=0 leave VCOM and VGL floating. It was tested against the power-down
        // graying and changed nothing, so it stays disabled rather than costing an
        // extra ReadBusy. Note that 0x2E would keep FOPT=01 while still tying the
        // rails to GND, which is a combination that has not been tried yet.
        // bus_->WriteCommand(0x00);
        // bus_->WriteData(0x2F);
        // bus_->WriteData(0x29);
        // ReadBusy();

        bus_->WriteCommand(0x02);
        bus_->WriteData(0x00);
        if (!ReadBusy()) return false;
        analog_enabled_ = false;
    }

    if (!sleep_enabled_) {
        bus_->WriteCommand(0x07); // Deep sleep
        bus_->WriteData(0xA5);
        sleep_enabled_ = true;
        display_initialized_ = false;
        active_lut_ = nullptr;
    }
    return true;
}

void Ssd2677Driver::InterleaveData(const uint8_t* current, const uint8_t* next, uint8_t* output, size_t pixels) {
    size_t byte_count = pixels / 8;
    for (size_t i = 0; i < byte_count; i++) {
        uint16_t res = (uint16_t)((SPREAD_LUT[current[i]] << 1) | SPREAD_LUT[next[i]]);
        output[i * 2] = (uint8_t)(res >> 8);
        output[i * 2 + 1] = (uint8_t)(res & 0xFF);
    }
}

bool Ssd2677Driver::UpdateDisplay(std::unique_ptr<std::vector<uint8_t>> data, EPaperUpdateMode mode) {
    if (data->size() != SSD2677_1BIT_SIZE) {
        ESP_LOGE(TAG, "Invalid buffer size: %zu", data->size());
        return false;
    }

    const bool full_update = mode == EPaperUpdateMode::kEpaperFullUpdate;
    const uint8_t* previous = full_update ? data->data() : cached_bitmap_->data();
    InterleaveData(previous, data->data(), interleaved_buffer_->data(), width_ * height_);

    const uint8_t* lut = SelectLut(full_update);
    const bool needs_setup = !display_initialized_ ||
        active_lut_ != lut ||
        sleep_enabled_ ||
        (full_update && lut == nullptr);
    if (needs_setup && !SetupDisplay(lut)) return false;
    if (full_update && lut == nullptr) {
        // Override the temperature sensor so the controller loads the matching
        // full-refresh waveform from OTP. This must be skipped when the MCU
        // supplies the waveform, because 0xA5 reloads the LUT from OTP and would
        // discard it.
        const auto comp = GetTemperatureCompensation();
        if (!comp) return false;
        bus_->WriteCommand(0xE0);
        bus_->WriteData(0x12);
        bus_->WriteCommand(0xE6);
        bus_->WriteData(*comp);
        bus_->WriteCommand(0xA5);
        if (!ReadBusy()) return false;
    }

    bus_->WriteCommand(0x10);
    if (!ReadBusy()) return false;
    bus_->WriteData(interleaved_buffer_->data(), interleaved_buffer_->size());

    if (!analog_enabled_) {
        bus_->WriteCommand(0x04);
        if (!ReadBusy()) return false;
        analog_enabled_ = true;
    }

    // Start display
    bus_->WriteCommand(0x12);
    bus_->WriteData(0x00);
    if (!ReadBusy()) return false;

    // The OTP override above leaves the temperature sensor fixed and the
    // full-refresh waveform loaded. Undo it here only when no later update will
    // reconfigure the controller anyway; switching between two different LUTs
    // already forces a full re-setup.
    if (full_update && lut == nullptr && SelectLut(false) == nullptr) {
        if (!SetupDisplay(nullptr)) return false;
        bus_->WriteCommand(0xE0);
        bus_->WriteData(0x10);
        bus_->WriteCommand(0xA5);
        if (!ReadBusy()) return false;
    }
    cached_bitmap_ = std::move(data);
    return true;
}

void Ssd2677Driver::Clear(int color, EPaperUpdateMode mode) {
    uint8_t fill_val = (color == EPD_BLACK) ? 0x00 : 0xFF;
    auto image = std::make_unique<std::vector<uint8_t>>(SSD2677_1BIT_SIZE, fill_val);
    UpdateDisplay(std::move(image), mode);
}
