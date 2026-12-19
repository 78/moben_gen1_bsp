#pragma once

#include <memory>
#include <vector>
#include <cstdint>
#include "moben_bsp/epaper_bus.h"
#include "moben_bsp/board_config.h"

// Color definitions
#define EPD_BLACK 0
#define EPD_WHITE 1

enum class EPaperUpdateMode {
    kEpaperFullUpdate,
    kEpaperPartialUpdate,
    kEpaperInvertPartialUpdate,  // Invert display first, then normal update (for GoodDisplay)
    kEpaperGrayscaleUpdate,      // Grayscale full update (Gen1: 4-gray 2-plane; Gen2: 16-gray 4bpp)
};

#ifndef MOBEN_EPAPER_PIXEL_FORMAT_DEFINED
#define MOBEN_EPAPER_PIXEL_FORMAT_DEFINED
enum class EPaperPixelFormat : uint8_t {
    kTransposed1Bpp = 0,         // Gen1 monochrome: 1bpp transposed, 1=white
    kTransposed2Plane4Gray = 1,  // Gen1 4-gray: two transposed 1bpp planes
    kLinear4Bpp16Gray = 2,       // Gen2 16-gray: portrait linear 4bpp, high nibble first (0x0=black..0xF=white)
};
#endif

// EPaper driver base class
class EPaperDriver {
protected:
    // Low-level bus shared with every concrete driver. Non-owning pointer;
    // the singleton lives for the lifetime of the process inside GetInstance().
    EPaperBus* bus_ = nullptr;

    // Dynamic resolution support
    uint16_t width_ = 0;
    uint16_t height_ = 0;
    uint16_t start_x_ = 0;
    uint16_t start_y_ = 0;

    explicit EPaperDriver(EPaperBus* bus) : bus_(bus) {}
    virtual ~EPaperDriver();

    // Recover the panel after a stuck BUSY signal so the caller can abort the frame.
    bool WaitUntilReady(int ready_level);

public:
    // Get singleton instance (powers on and probes the panel on first call)
    static EPaperDriver* GetInstance();

    // Return the already-created singleton without powering on the panel.
    static EPaperDriver* GetExistingInstance();

    // Pure virtual functions - subclass must implement
    virtual void Reset() = 0;        // Hard reset
    virtual void Clear(int color, EPaperUpdateMode mode) = 0;
    virtual bool Sleep() = 0;

    // Streaming display interface
    virtual bool UpdateDisplay(std::unique_ptr<std::vector<uint8_t>> data, EPaperUpdateMode mode) = 0;
    virtual bool IsGoodDisplay() const = 0;

    // Screen parameter getters
    virtual const char* controller_name() const = 0;
    virtual const char* name() const = 0;
    virtual const char* data_format() const = 0;
    virtual uint16_t max_width() const = 0;
    virtual uint16_t max_height() const = 0;
    virtual EPaperPixelFormat pixel_format(EPaperUpdateMode mode) const {
        return mode == EPaperUpdateMode::kEpaperGrayscaleUpdate
            ? EPaperPixelFormat::kTransposed2Plane4Gray
            : EPaperPixelFormat::kTransposed1Bpp;
    }
    virtual int gray_levels() const {
        return kDisplayGrayLevel == DisplayGrayLevel::k4Gray ? 4 : 2;
    }

    uint16_t width() const { return width_; }
    uint16_t height() const { return height_; }

    // Power management is delegated to the bus on Gen1 and to TPS651851 on Gen2.
    virtual void EnablePower() { bus_->EnablePower(); }
    virtual void DisablePower() { bus_->DisablePower(); }
    virtual bool IsPowerEnabled() const { return bus_->IsPowerEnabled(); }
};
