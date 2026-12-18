#include "moben_bsp/pmic.h"
#include <cmath>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <driver/gpio.h>
#include <driver/uart.h>

#define TAG "PMIC"

// 静态成员变量初始化
Pmic* Pmic::instance_ = nullptr;
i2c_master_bus_handle_t Pmic::i2c_bus_ = nullptr;
bool Pmic::initialized_ = false;

/**
 * 获取PMIC单例实例
 */
Pmic& Pmic::GetInstance() {
    if (!initialized_) {
        if (!InitI2cBus()) {
            ESP_LOGE(TAG, "Failed to initialize I2C bus for PMIC, aborting...");
            abort();
        }

        instance_ = new Pmic(i2c_bus_, AXP2101_I2C_ADDR);
        initialized_ = true;
        ESP_LOGI(TAG, "PMIC singleton initialized successfully");
    }
    return *instance_;
}

/**
 * 初始化I2C总线
 */
bool Pmic::InitI2cBus() {
    if (i2c_bus_ != nullptr) {
        return true; // 已初始化
    }

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PMIC_I2C_SDA_PIN,
        .scl_io_num = PMIC_I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = 1,
            .allow_pd = 0,
        },
    };

    if (i2c_new_master_bus(&bus_config, &i2c_bus_) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C bus for PMIC");
        return false;
    }

    return true;
}

Pmic::Pmic(i2c_master_bus_handle_t i2c_bus, uint8_t addr) 
    : Axp2101(i2c_bus, addr), event_group_handle_(nullptr), irq_task_handle_(nullptr), irq_callback_(nullptr), cached_state_events_(0) {
    event_group_handle_ = xEventGroupCreate();

    // ** EFUSE defaults **

    WriteReg(0x22, 0b110); // PWRON > OFFLEVEL as POWEROFF Source enable

    // REG 0x27: [5:4] IRQLEVEL=1s, [3:2] OFFLEVEL=6s, [1:0] ONLEVEL=1s.
    WriteReg(0x27, 0x06);
    
    // Disable all LDOs
    WriteReg(0x90, 0);
    WriteReg(0x91, 0);

    // ALDO voltage encoding is 500 mV + 100 mV per step. 0x1C is 3300 mV.
    WriteReg(0x92, 0x1C); // ALDO1: PDM microphone
    WriteReg(0x94, 0x1C); // ALDO3: e-paper display

    // Pin DCDC1 to 3.3V explicitly. REG 0x82[4:0] = 1.5+N*0.1V, so 0x12 -> 3.3V.
    // Without this we would inherit the EFUSE default which can vary across
    // AXP2101 lots and produce unexpected IO/USB rail voltage.
    WriteReg(0x82, 0x12); // DCDC1 = 3.3V

    // Enable DCDC1 only
    WriteReg(0x80, 0x01);

    // Enable ADC channels for diagnostics: VBAT, TS, VBUS, VSYS, die temperature.
    // POR default only enables VBAT+TS; explicitly setting all of them lets
    // callers inspect input/system rails and chip temp.
    WriteReg(0x30, 0x1F);

    WriteReg(0x64, 0x03); // CV charger voltage setting to 4.2V

    WriteReg(0x61, 0x05); // set Main battery precharge current to 125mA
    WriteReg(0x62, 0x0B); // set Main battery charger current to 500mA ( 0x08-200mA, 0x09-300mA, 0x0A-400mA )
    // Termination current: cell spec defines full-charge condition as CV down
    // to 0.02C = 20mA. Closest selectable step is 25mA (REG63[3:0]=0001) with
    // termination enable (REG63[4]=1). Previous 125mA was terminating CV stage
    // too early so the cell never reached full charge.
    WriteReg(0x63, 0x11); // [4]=1 termination enable, [3:0]=0001 -> 25mA term current

    // REG 0x14[6:4] is the Linear Charger VSYS DPM threshold:
    //   formula 4.1+N*0.1V, range 4.1V~4.8V, POR default 110b (4.7V).
    // 0x00 -> 4.1V keeps the VSYS regulation point as low as the chip allows
    // so the buck has more headroom on weak USB cables before the charger
    // throttles back. Going lower (3.2V etc.) is NOT supported by this part.
    WriteReg(0x14, 0x00); // minimum VSYS DPM 4.1V, max headroom for weak USB
    // REG 0x15[3:0] VINDPM: 3.88+N*0.08V, range 3.88V~5.08V, POR default 0110b
    // (4.36V). 4.36V matches USB-IF BC1.2 minimum VBUS so we don't yank the
    // bus below spec under load.
    WriteReg(0x15, 0x06); // VINDPM 4.36V (USB-IF compliant)
    // REG 0x16[2:0] input current limit. 0x03 -> 1000mA. Steady-state load
    // (500mA charge + ~300mA system) ~= 800mA fits within 1A; 4G transmit
    // bursts up to ~2A are supplemented from the battery via supplement mode
    // (cell rated 1C max discharge = 1000mA, so brief bursts are within spec).
    // 1A is friendlier to USB-IF compliance than 2A and tolerates SDP/CDP/DCP
    // adapters. Note: device must have a healthy battery; bare-USB operation
    // can brown out during 4G bursts and is not a supported workflow.
    WriteReg(0x16, 0x03); // input current limit 1000mA

    // VSYS power-off threshold: cell cut-off voltage is 3.0V. Setting the
    // threshold to 3.1V leaves ~100mV headroom for internal resistance IR drop,
    // so the system shuts down before the cell is driven into deep discharge.
    WriteReg(0x24, (3.1f - 2.6f) / 0.1f); // 0x05 -> Vsys PWROFF threshold 3.1V

    // Charger safety timers: a 1000mAh cell charged at 0.5C reaches full in
    // ~3.5h, so the default 12h fast-charge timeout is too lax. Tighten it
    // to 5h while keeping the 60min pre-charge timeout and the slow-down
    // during DPM/thermal regulation:
    //   bit7=1   safety timer slowed during DPM/thermal regulation
    //   bit6=1   charge done safety timer enable
    //   bit5:4=00  charge done safety timer = 5 hours
    //   bit2=1   pre-charge safety timer enable
    //   bit1:0=10  pre-charge safety timer = 60 minutes
    WriteReg(0x67, 0xC6);

    // Battery temperature protection via TS pin (NTC 10k/B3380).
    // REG 0x50:
    //   bit4=0: TS pin works as battery temperature sensor (affects charger)
    //   bit3:2=10: TS current source on ONLY while TS ADC channel is actively
    //              converting (saves ~35-45 uA in standby while keeping all
    //              thermal IRQs, JEITA, and GetBatteryTemperature() intact)
    //   bit1:0=10: 50uA source current (matches 10k@25C NTC)
    WriteReg(0x50, 0x0A);
    // Use the AXP2101 Table 6-3 TS-voltage table for low-temperature thresholds.
    // The NTC B value is specified as B25/50, so extrapolating it directly to
    // 0C/-15C overestimated the cold-side TS voltage in chamber tests.
    WriteReg(0x54, 0x29); // VLTF_CHG  ~  0C  (low-temp charge cutoff,  N*32mV)
    WriteReg(0x55, 0x7B); // VHTF_CHG  ~ 45C  (high-temp charge cutoff, N*2mV)
    WriteReg(0x56, 0x4E); // VLTF_WORK ~-15C  (low-temp work cutoff,    N*32mV)
                          //   Cell spec allows discharge down to -20C;
                          //   -15C leaves a 5C safety margin for cold use.
    WriteReg(0x57, 0x58); // VHTF_WORK ~ 55C  (high-temp work cutoff,   N*2mV)
    // TS hysteresis: avoid charger oscillation around the cutoff temperature.
    //   REG 0x52 LSB=16mV (cold->normal), 0x05 -> 80mV (~5C) hysteresis
    //   REG 0x53 LSB=4mV  (hot->normal),  0x05 -> 20mV (~2.5C) hysteresis
    WriteReg(0x52, 0x05);
    WriteReg(0x53, 0x05);

    // Die thermal regulation threshold: start derating charge current at 80C
    // (vs. POR default 100C). Plastic-enclosed product, so be conservative.
    // REG 0x65[1:0]: 00=60C, 01=80C, 10=100C, 11=120C
    WriteReg(0x65, 0x01);

    // SOC warning thresholds (REG 0x1A):
    //   [7:4] warning level 2 (5-20%, 1010b=15%) -> SOCWL2_IRQ "warning"
    //   [3:0] warning level 1 (0-15%, 0011b=3%)  -> SOCWL1_IRQ "shutdown"
    // Callers can use SOCWL2 for low-battery warnings and SOCWL1 to initiate
    // a protective shutdown.
    WriteReg(0x1A, 0xA3);

    // CHGLED pin is not connected on this board: explicitly disable to keep
    // the pin in Hi-Z regardless of the EFUSE charging-LED preset.
    WriteReg(0x69, 0x00);

    // JEITA 4-zone temperature protection (REG 0x58[0]=1). Cool zone (T2 ~10C)
    // halves charge current and warm zone (T3 ~45C) drops CV by one notch
    // (4.2V -> 4.1V) per REG 0x59 POR default 0x14, which we keep. T2/T3
    // (REG 0x5A/0x5B) also keep POR defaults; absolute trigger temp will be
    // a few degrees off vs. the B=3380 NTC but is acceptable in practice.
    WriteReg(0x58, 0x01);

    // Enable the AXP2101 fuel gauge module explicitly. REG 0x18[3] controls
    // gauge calculation; REG 0x18[1] is cell charging and is managed later by
    // the caller according to runtime policy.
    uint8_t charge_gauge_ctrl = ReadReg(0x18);
    WriteReg(0x18, charge_gauge_ctrl | (1 << 3));

    // Wait for at least one TS ADC conversion cycle, then log raw TS voltage
    // and the derived battery temperature for bring-up diagnostics.
    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t ts_h = ReadReg(0x36);
    uint8_t ts_l = ReadReg(0x37);
    uint16_t ts_raw = ((ts_h & 0x3F) << 8) | ts_l;
    float ts_mv = ts_raw * 0.5f;
    ESP_LOGI(TAG, "TS ADC raw=0x%04X (%.1f mV), battery temperature=%.2f C",
             ts_raw, ts_mv, GetBatteryTemperature());

    // Boot diagnostics: log how the device powered on and why it powered off
    // last time. Useful for bring-up and power diagnostics.
    //   REG 0x20 PWRON status: bit5=EN-high, bit4=BatGood, bit3=ChargedTo3V3,
    //                          bit2=VbusGood, bit1=IRQpinLow, bit0=POKlow
    //   REG 0x21 PWROFF status: bit7=DieOT, bit6=DCDC OVP, bit5=DCDC UVP,
    //                           bit4=VBUS OVP, bit3=VSYS UVP, bit2=PWRON-LOW,
    //                           bit1=Software, bit0=PWRON OFFLEVEL
    uint8_t pwron_status = ReadReg(0x20);
    uint8_t pwroff_status = ReadReg(0x21);
    ESP_LOGI(TAG, "PWRON src=0x%02X, last PWROFF src=0x%02X",
             pwron_status, pwroff_status);

    // Battery presence check: log a warning if the cell is missing. We do
    // not block boot here because the user may legitimately run the unit on
    // bench with no battery during repair, but the warning makes the situation
    // visible in the boot log.
    if (!IsBatteryPresent()) {
        ESP_LOGW(TAG, "Battery not detected (REG 0x00 bit3=0). "
                      "Charging will be disabled until a cell is inserted.");
    }

    uint8_t irq_en_0 = 0;
    irq_en_0 |= (1 << 7);  // Enable SOC drop to Warning Level IRQ
    irq_en_0 |= (1 << 6);  // Enable SOC drop to Shutdown Level IRQ
    irq_en_0 |= (1 << 5);  // Enable Gauge Watchdog Timeout IRQ
    irq_en_0 |= (1 << 4);  // Enable Gauge New SOC IRQ
    irq_en_0 |= (1 << 3);  // Enable Battery Over Temperature in Charge mode IRQ
    irq_en_0 |= (1 << 2);  // Enable Battery Under Temperature in Charge mode IRQ
    irq_en_0 |= (1 << 1);  // Enable Battery Over Temperature in Work mode IRQ
    irq_en_0 |= (1 << 0);  // Enable Battery Under Temperature in Work mode IRQ
    WriteReg(0x40, irq_en_0);

    uint8_t irq_en_1 = 0;
    irq_en_1 |= (1 << 7);  // Enable VBUS insert IRQ
    irq_en_1 |= (1 << 6);  // Enable VBUS remove IRQ
    irq_en_1 |= (1 << 5);  // Enable Battery Insert IRQ
    irq_en_1 |= (1 << 4);  // Enable Battery Remove IRQ
    irq_en_1 |= (1 << 3);  // Enable POWERON Short PRESS IRQ
    irq_en_1 |= (1 << 2);  // Enable POWERON Long PRESS IRQ
    WriteReg(0x41, irq_en_1);

    uint8_t irq_en_2 = 0;
    irq_en_2 |= (1 << 6);  // Enable LDO Over Current IRQ
    irq_en_2 |= (1 << 4);  // Enable Battery charge done IRQ
    irq_en_2 |= (1 << 3);  // Enable Charger start IRQ
    irq_en_2 |= (1 << 2);  // Enable DIE Over Temperature level1 IRQ
    irq_en_2 |= (1 << 1);  // Enable Charger Safety Timer1/2 expire IRQ
    irq_en_2 |= (1 << 0);  // Enable Battery Over Voltage Protection IRQ
    WriteReg(0x42, irq_en_2);

    ESP_LOGI(TAG, "IRQ_EN_0: 0x%02X", ReadReg(0x40));
    ESP_LOGI(TAG, "IRQ_EN_1: 0x%02X", ReadReg(0x41));
    ESP_LOGI(TAG, "IRQ_EN_2: 0x%02X", ReadReg(0x42));

    // Clear irq status registers
    WriteReg(0x48, 0xFF);
    WriteReg(0x49, 0xFF);
    WriteReg(0x4A, 0xFF);
}

Pmic::~Pmic() {
    // Clean up IRQ resources if initialized
    if (event_group_handle_ != nullptr) {
        // Remove IRQ pin ISR handler
        gpio_isr_handler_remove(PMIC_IRQ_PIN);
        
        // Delete task if exists
        if (irq_task_handle_) {
            vTaskDelete(irq_task_handle_);
            irq_task_handle_ = nullptr;
        }
        
        // Delete event group
        vEventGroupDelete(event_group_handle_);
        event_group_handle_ = nullptr;
    }
}

void Pmic::EnablePdmPower() {
    uint8_t value = ReadReg(0x90); // XPOWERS_AXP2101_LDO_ONOFF_CTRL0
    value = value | 0x01; // set bit 1 (ALDO1)
    WriteReg(0x90, value);  // and power channels now enabled
}

void Pmic::DisablePdmPower() {
    uint8_t value = ReadReg(0x90); // XPOWERS_AXP2101_LDO_ONOFF_CTRL0
    value = value & ~0x01; // clear bit 1 (ALDO1)
    WriteReg(0x90, value);  // and power channels now enabled
}

void Pmic::EnableCellCharge() {
    uint8_t value = ReadReg(0x18); // CHARGER_CONTROL_1
    value |= 0x02; // set bit 1 to enable cell charge
    WriteReg(0x18, value);
}

void Pmic::DisableCellCharge() {
    uint8_t value = ReadReg(0x18); // CHARGER_CONTROL_1
    value &= ~0x02; // clear bit 1 to disable cell charge
    WriteReg(0x18, value);
}

void Pmic::EnableDisplayPower() {
    uint8_t value = ReadReg(0x90); // XPOWERS_AXP2101_LDO_ONOFF_CTRL0
    value = value | 0x04; // set bit 2 (ALDO3)
    WriteReg(0x90, value);
}

void Pmic::DisableDisplayPower() {
    uint8_t value = ReadReg(0x90); // XPOWERS_AXP2101_LDO_ONOFF_CTRL0
    value = value & ~0x04; // clear bit 2 (ALDO3)
    WriteReg(0x90, value);
}

void Pmic::SetDiagnosticAdcsEnabled(bool enabled) {
    if (diagnostic_adcs_enabled_ == enabled) {
        return;
    }
    // 0x1F: VBAT, TS, VBUS, VSYS, Tdie (full diagnostics while VBUS present).
    // 0x03: VBAT + TS only (POR default; preserves fuel gauge & thermal IRQs
    // while avoiding continuous VBUS/VSYS/Tdie ADC draw in battery standby).
    WriteReg(0x30, enabled ? 0x1F : 0x03);
    diagnostic_adcs_enabled_ = enabled;
    ESP_LOGI(TAG, "AXP2101 ADC channels set to 0x%02X (diagnostic=%d)",
             enabled ? 0x1F : 0x03, enabled ? 1 : 0);
}

float Pmic::GetBatteryTemperature() {
    // Datasheet 6.10: read high byte first, then low byte.
    uint8_t hi = ReadReg(0x36) & 0x3F;
    uint8_t lo = ReadReg(0x37);
    uint16_t raw = (static_cast<uint16_t>(hi) << 8) | lo;
    if (raw == 0 || raw >= 0x3FFF) {
        return NAN;  // shorted to GND or rails high (TS floating)
    }
    // TS ADC LSB = 0.5 mV (datasheet Table 6-7).
    float v_mv = raw * 0.5f;
    // Configured 50uA source: R[Ohm] = V[mV] * 1000 / 50 = V[mV] * 20.
    float r_ohm = v_mv * 20.0f;

    // Beta equation: 1/T = 1/T0 + ln(R/R0) / B
    constexpr float kT0K = 298.15f;     // 25 C
    constexpr float kR0 = 10000.0f;     // 10 kOhm @ 25 C
    constexpr float kBeta = 3380.0f;    // 10k NTC B25/50 value
    float t_kelvin = 1.0f / (1.0f / kT0K + logf(r_ohm / kR0) / kBeta);
    return t_kelvin - 273.15f;
}

bool Pmic::InitIrqPin() {
    // Configure IRQ pin as input with interrupt disabled initially
    gpio_config_t irq_config = {};
    irq_config.pin_bit_mask = (1ULL << PMIC_IRQ_PIN);
    irq_config.mode = GPIO_MODE_INPUT;
    irq_config.pull_up_en = GPIO_PULLUP_DISABLE;
    irq_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    irq_config.intr_type = GPIO_INTR_DISABLE;  // Disable interrupt during config
    esp_err_t ret = gpio_config(&irq_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure IRQ pin: %s", esp_err_to_name(ret));
        return false;
    }

    // Enable GPIO wakeup
    ret = gpio_wakeup_enable(PMIC_IRQ_PIN, GPIO_INTR_LOW_LEVEL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable GPIO wakeup: %s", esp_err_to_name(ret));
        gpio_reset_pin(PMIC_IRQ_PIN);
        return false;
    }

    ret = esp_sleep_enable_gpio_wakeup();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register GPIO sleep wakeup: %s", esp_err_to_name(ret));
        gpio_wakeup_disable(PMIC_IRQ_PIN);
        gpio_reset_pin(PMIC_IRQ_PIN);
        return false;
    }

    // Add ISR handler for IRQ pin
    ret = gpio_isr_handler_add(PMIC_IRQ_PIN, IrqPinIsrHandler, this);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR handler: %s", esp_err_to_name(ret));
        gpio_wakeup_disable(PMIC_IRQ_PIN);
        gpio_reset_pin(PMIC_IRQ_PIN);
        return false;
    }

    // Create IRQ handling task
    BaseType_t task_ret = xTaskCreate([](void* arg) {
        auto pmic = static_cast<Pmic*>(arg);
        pmic->IrqTask();
        vTaskDelete(NULL);
    }, "pmic_irq", 3072, this, 1, &irq_task_handle_);
    
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create IRQ task");
        gpio_isr_handler_remove(PMIC_IRQ_PIN);
        gpio_wakeup_disable(PMIC_IRQ_PIN);
        gpio_reset_pin(PMIC_IRQ_PIN);
        return false;
    }

    // Enable interrupt after task is created and ready to handle it
    ret = gpio_set_intr_type(PMIC_IRQ_PIN, GPIO_INTR_LOW_LEVEL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set interrupt type: %s", esp_err_to_name(ret));
        vTaskDelete(irq_task_handle_);
        gpio_isr_handler_remove(PMIC_IRQ_PIN);
        gpio_wakeup_disable(PMIC_IRQ_PIN);
        gpio_reset_pin(PMIC_IRQ_PIN);
        return false;
    }
    gpio_intr_enable(PMIC_IRQ_PIN);

    ESP_LOGI(TAG, "IRQ pin initialized: GPIO%d", PMIC_IRQ_PIN);
    return true;
}

void Pmic::SetIrqCallback(PmicIrqCallback callback) {
    irq_callback_ = callback;
}

void Pmic::ClearIrqCallback() {
    irq_callback_ = nullptr;
}

void Pmic::IrqTask() {
    while (true) {
        // Wait for IRQ pin interrupt event
        auto bits = xEventGroupWaitBits(
            event_group_handle_,
            PMIC_EVENT_IRQ_PIN_INT,
            pdTRUE,  // Clear bits on exit
            pdFALSE,
            portMAX_DELAY
        );

        if (bits & PMIC_EVENT_IRQ_PIN_INT) {
            // Read IRQ status registers: 0x48, 0x49, 0x4A
            uint8_t irq_status_0x48 = ReadReg(0x48);
            uint8_t irq_status_0x49 = ReadReg(0x49);
            uint8_t irq_status_0x4A = ReadReg(0x4A);

            // Clear irq status registers by writing back the read values
            if (irq_status_0x48 != 0) {
                WriteReg(0x48, irq_status_0x48);
            }
            if (irq_status_0x49 != 0) {
                WriteReg(0x49, irq_status_0x49);
            }
            if (irq_status_0x4A != 0) {
                WriteReg(0x4A, irq_status_0x4A);
            }

            // Combine IRQ status registers into event mask
            // REG 48H (bits 0-7) -> events bits 0-7
            // REG 49H (bits 0-7) -> events bits 8-15
            // REG 4AH (bits 0-7) -> events bits 16-23
            PmicIrqEvents events = 0;
            
            // Map REG 48H bits to events (bits 0-7)
            if (irq_status_0x48 & (1 << 7)) events |= PMIC_IRQ_SOCWL2_IRQ;
            if (irq_status_0x48 & (1 << 6)) events |= PMIC_IRQ_SOCWL1_IRQ;
            if (irq_status_0x48 & (1 << 5)) events |= PMIC_IRQ_GWDT_IRQ;
            if (irq_status_0x48 & (1 << 4)) events |= PMIC_IRQ_LOWSOC_IRQ;
            if (irq_status_0x48 & (1 << 3)) events |= PMIC_IRQ_BCOT_IRQ;
            if (irq_status_0x48 & (1 << 2)) events |= PMIC_IRQ_BCUT_IRQ;
            if (irq_status_0x48 & (1 << 1)) events |= PMIC_IRQ_BWOT_IRQ;
            if (irq_status_0x48 & (1 << 0)) events |= PMIC_IRQ_BWUT_IRQ;
            
            // Map REG 49H bits to events (bits 8-15)
            if (irq_status_0x49 & (1 << 7)) events |= PMIC_IRQ_VINSERT_IRQ;
            if (irq_status_0x49 & (1 << 6)) events |= PMIC_IRQ_VREMOVE_IRQ;
            if (irq_status_0x49 & (1 << 5)) events |= PMIC_IRQ_BINSERT_IRQ;
            if (irq_status_0x49 & (1 << 4)) events |= PMIC_IRQ_BREMOVE_IRQ;
            if (irq_status_0x49 & (1 << 3)) events |= PMIC_IRQ_PONSP_IRQ;
            if (irq_status_0x49 & (1 << 2)) events |= PMIC_IRQ_PONLP_IRQ;
            if (irq_status_0x49 & (1 << 1)) events |= PMIC_IRQ_PONNE_IRQ;
            if (irq_status_0x49 & (1 << 0)) events |= PMIC_IRQ_PONPE_IRQ;
            
            // Map REG 4AH bits to events (bits 16-23)
            if (irq_status_0x4A & (1 << 7)) events |= PMIC_IRQ_WDEXP_IRQ;
            if (irq_status_0x4A & (1 << 6)) events |= PMIC_IRQ_LDOOC_IRQ;
            // Bit 5 is reserved, skip
            if (irq_status_0x4A & (1 << 4)) events |= PMIC_IRQ_CHGDN_IRQ;
            if (irq_status_0x4A & (1 << 3)) events |= PMIC_IRQ_CHGST_IRQ;
            if (irq_status_0x4A & (1 << 2)) events |= PMIC_IRQ_DOTL1_IRQ;
            if (irq_status_0x4A & (1 << 1)) events |= PMIC_IRQ_CHGTE_IRQ;
            if (irq_status_0x4A & (1 << 0)) events |= PMIC_IRQ_BOVP_IRQ;

            // Define state events that should be deduplicated (persistent status events)
            // These events represent ongoing states rather than transient triggers
            constexpr PmicIrqEvents STATE_EVENTS_MASK = 
                PMIC_IRQ_CHGDN_IRQ |   // Charging done state
                PMIC_IRQ_CHGST_IRQ |   // Charging start state
                PMIC_IRQ_BINSERT_IRQ | // Battery inserted state
                PMIC_IRQ_BREMOVE_IRQ;  // Battery removed state
            
            // Report every VBUS edge. A single IRQ can latch both edges and
            // the application needs to sample VBUS again after each batch.
            PmicIrqEvents current_state_events = events & STATE_EVENTS_MASK;
            PmicIrqEvents transient_events = events & ~STATE_EVENTS_MASK;
            
            // Calculate changed state events (newly set or newly cleared)
            PmicIrqEvents changed_state_events = current_state_events ^ (cached_state_events_ & STATE_EVENTS_MASK);
            // Only include state events that are newly set (not just changed)
            PmicIrqEvents new_state_events = changed_state_events & current_state_events;
            
            // Update cached state events
            cached_state_events_ = current_state_events;
            
            // Final events to report: transient events + newly triggered state events
            PmicIrqEvents events_to_report = transient_events | new_state_events;

            // Handle VBUS remove IRQ: re-enable charger start IRQ when received
            if (irq_status_0x49 & (1 << 6)) {
                // Re-enable charger start IRQ by setting bit 3 in IRQ_EN_2 register (0x42)
                uint8_t irq_en_2 = ReadReg(0x42);
                irq_en_2 |= (1 << 3);  // Set bit 3 to enable charger start IRQ
                WriteReg(0x42, irq_en_2);
                ESP_LOGI(TAG, "VBUS remove IRQ received, re-enabled charger start IRQ. IRQ_EN_2: 0x%02X", irq_en_2);
            }

            // if (events_to_report > 0) {
            //     // Print IRQ status to console
            //     ESP_LOGI(TAG, "PMIC IRQ triggered - Status registers:");
            //     ESP_LOGI(TAG, "  0x48: 0x%02X", irq_status_0x48);
            //     ESP_LOGI(TAG, "  0x49: 0x%02X", irq_status_0x49);
            //     ESP_LOGI(TAG, "  0x4A: 0x%02X", irq_status_0x4A);
            // }

            // Call callback function if registered and there are new events to report
            if (irq_callback_ && events_to_report != 0) {
                irq_callback_(events_to_report);
            }
            
            gpio_intr_enable(PMIC_IRQ_PIN);
        }
    }
}

void IRAM_ATTR Pmic::IrqPinIsrHandler(void* arg) {
    Pmic* pmic = static_cast<Pmic*>(arg);
    // Disable interrupt
    gpio_intr_disable(PMIC_IRQ_PIN);
    // Notify the task to handle the interrupt
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xEventGroupSetBitsFromISR(pmic->event_group_handle_, PMIC_EVENT_IRQ_PIN_INT, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
