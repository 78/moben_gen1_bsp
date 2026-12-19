/*
 * Cellular Modem Driver
 * 
 * Provides network connectivity via 4G cellular module.
 * Implements NetworkModem interface using uart_eth_modem driver.
 * Pure event-driven design - no blocking tasks.
 */

#pragma once

#include <string>
#include <string_view>
#include <memory>
#include <optional>
#include <functional>
#include <driver/gpio.h>
#include <esp_pm.h>
#include <esp_timer.h>
#include "moben_bsp/network_modem.h"
#include "moben_bsp/board_config.h"

// Include driver header for event type
#include "uart_eth_modem.h"

// Optional SIM-specific PDP context override returned by an application policy.
struct CellularPdpContext {
    const char* apn = nullptr;  // nullptr leaves the modem default APN unchanged
    const char* pdp_type = "IP";
};

using CellularApnResolver =
    std::function<CellularPdpContext(std::string_view imsi, std::string_view iccid)>;

// Cellular modem configuration
struct CellularModemConfig {
    gpio_num_t tx_pin = MODEM_TX_PIN;
    gpio_num_t rx_pin = MODEM_RX_PIN;
    gpio_num_t mrdy_pin = MODEM_MRDY_PIN;
    gpio_num_t srdy_pin = MODEM_SRDY_PIN;
    gpio_num_t reset_pin = MODEM_RESET_PIN;
    gpio_num_t power_pin = MODEM_POWER_PIN;
    int baudrate = MODEM_BAUDRATE;
    // Registration timeout is owned by the top-level network policy. Kept for
    // source compatibility with older callers; zero disables the legacy timer.
    int network_ready_timeout_ms = 0;
    // Optional product-specific SIM APN resolver (kept out of the generic BSP).
    CellularApnResolver apn_resolver;
};

enum class CellularRetryPreparation {
    Ready,
    RecoveryStarted,
    Failed,
};

/**
 * CellularModem - 4G Cellular Modem driver class
 * 
 * This class provides network connectivity via 4G cellular module.
 * It wraps the UartEthModem driver and implements the NetworkModem interface.
 * 
 * Pure event-driven design:
 * - No blocking wait loops
 * - Uses esp_timer for network ready timeout
 * - All state changes reported via unified callback
 */
class CellularModem : public NetworkModem {
public:
    CellularModem();
    ~CellularModem() override;

    // ==================== NetworkModem Interface Implementation ====================

    NetworkType GetNetworkType() const override { return NetworkType::CELLULAR_4G; }

    /**
     * Initialize the modem (uses default configuration)
     */
    bool Initialize() override;

    /**
     * Initialize the modem with the given configuration
     * Non-blocking: starts the driver and triggers callbacks on state changes.
     * @param start_mode Start mode for the underlying UartEthModem.
     */
    bool Initialize(const CellularModemConfig& config,
                    UartEthModem::StartMode start_mode = UartEthModem::StartMode::kNormal);

    /**
     * Set unified event callback for all modem events
     */
    void SetNetworkEventCallback(NetworkModemEventCallback callback) override;

    /**
     * Optionally override the serialized callback dispatcher for this instance.
     * If unset, falls back to MobenBoard::GetInstance().GetEventDispatcher(),
     * or executes inline if no board dispatcher is registered.
     */
    void SetEventDispatcher(MobenEventDispatcher dispatcher);

    bool IsInitialized() const override;

    int GetSignalStrength() override;
    int GetRawSignalValue() override;

    std::string GetDeviceId() const override;
    std::string GetNetworkId() const override;
    std::string GetNetworkProvider() override;
    std::string GetModuleRevision() const override;

    // Explicitly stop before deletion. A timeout retains driver and power;
    // retry Shutdown() after the worker has completed cleanup.
    // timeout_ms is the driver cleanup budget; graceful RF/AT preparation has
    // separate bounded waits and runs only on the first request.
    bool Shutdown(uint32_t timeout_ms = 5000);
    bool IsShutdownRequested() const { return alive_token_->load(); }
    void Reboot() override;
    bool SetPowerLevel(ModemPowerSaveLevel level) override;

    // ==================== 4G-Specific Methods ====================

    using CellInfo = UartEthModem::CellInfo;
    using CellInfoResult = UartEthModem::CellInfoResult;

    struct IdleStatus {
        int state = -1;
        uint32_t retries = 0, stalls = 0;
        bool stalled = false, cpu_locked = false;
    };
    IdleStatus GetIdleStatus() const;
    bool RecoverStalledIdle();
    int GetCsq();
    std::string GetImei() const;
    std::string GetIccid() const;
    std::string GetCarrierName();
    /** Query fresh CEREG cell data without falling back to an older cache. */
    [[nodiscard]] CellInfoResult QueryCellInfo();
    esp_err_t RestartRegistration();
    /** Diagnose passive-URC loss before a retained-audio retry. */
    CellularRetryPreparation PrepareDataPathForRetry(std::string* detail = nullptr);
    esp_netif_t* GetNetif() const;
    // Non-waking snapshot of the UART-ETH transport state (no AT traffic).
    std::optional<UartEthModem::WorkingState> GetWorkingState() const;

    const CellularModemConfig& GetConfig() const { return config_; }
    void SetDebug(bool enabled);

    // ==================== NVS 缓存方法 (静态) ====================
    // 这些方法可以在任何时候调用，即使在Wi-Fi模式下也能获取上次保存的modem信息
    
    static std::string GetCachedImei();
    static std::string GetCachedIccid();
    static std::string GetCachedModuleRevision();
    static std::string GetCachedCarrierName();

private:
    bool InitModemHardware();
    static void OnNetworkReadyTimeoutCallback(void* arg);
    void NotifyEvent(NetworkModemEvent event, const std::string& data = "");
    void HandleDriverEvent(UartEthModem::UartEthModemEvent event, const std::string& detail);
    void RecoverFromUnexpectedReset(const std::string& detail);
    bool RestartDriverWithFullInitialization(bool request_cfun0,
                                             const std::string& reason);
    void ConfigurePdpContextForSim();
    bool StopDriver();
    void SaveModemInfoToNvs();
    static std::string ReadStringFromNvs(const char* key);

    // Configuration
    CellularModemConfig config_;
    UartEthModem::StartMode start_mode_ = UartEthModem::StartMode::kNormal;
    
    // Internal driver
    std::unique_ptr<UartEthModem> driver_;
    
    // Network ready timeout timer
    esp_timer_handle_t network_ready_timer_ = nullptr;
    
    // Cached values
    mutable std::string imei_;
    mutable std::string iccid_;
    mutable std::string module_revision_;
    std::string carrier_name_;

    // Unified event callback & optional per-instance dispatcher
    NetworkModemEventCallback event_callback_;
    MobenEventDispatcher event_dispatcher_;

    // Power management lock
    esp_pm_lock_handle_t pm_lock_cpu_max_ = nullptr;
    ModemPowerSaveLevel current_power_level_ = ModemPowerSaveLevel::kLowPower;

    // Lifetime token: reset in destructor so any in-flight driver callbacks
    // or already-scheduled lambdas on the main task can detect destruction
    // via weak_ptr::expired() and bail out safely (prevents use-after-free
    // when driver emits events during Stop() while we tear down).
    // Existing lifetime sentinel also stores the shutdown latch; no new SRAM field.
    std::shared_ptr<std::atomic<bool>> alive_token_;
};
