/*
 * Cellular Modem Driver Implementation
 * 
 * Wraps UartEthModem driver to implement NetworkModem interface.
 * Pure event-driven design - no blocking tasks.
 */

#include "moben_bsp/cellular_modem.h"
#include "moben_bsp/board.h"
#include "moben_bsp/modem_power.h"
#include "moben_bsp/button.h"
#include "uart_eth_modem.h"
#include <esp_log.h>
#include <nvs_flash.h>

#define TAG "CellularModem"

namespace {
constexpr uint32_t kModemIdleTimeoutActiveMs = 500;
constexpr uint32_t kModemIdleTimeoutLowPowerMs = 60;
constexpr const char* kNvsModemNamespace = "modem_info";
constexpr const char* kNvsKeyModemImei = "modem_imei";
constexpr const char* kNvsKeyModemIccid = "modem_iccid";
constexpr const char* kNvsKeyModemRevision = "modem_rev";
constexpr const char* kNvsKeyModemCarrier = "modem_carrier";

class ButtonPowerSaveGuard {
public:
    ButtonPowerSaveGuard() { Button::SuspendPowerSave(); }
    ~ButtonPowerSaveGuard() { Button::ResumePowerSave(); }
};

ModemPowerPins MakeModemPowerPins(const CellularModemConfig& config) {
    ModemPowerPins pins;
    pins.tx_pin = config.tx_pin;
    pins.rx_pin = config.rx_pin;
    pins.mrdy_pin = config.mrdy_pin;
    pins.srdy_pin = config.srdy_pin;
    pins.reset_pin = config.reset_pin;
    pins.power_pin = config.power_pin;
    return pins;
}
} // namespace

CellularModem::CellularModem() {
    // Lifetime sentinel used by async callbacks to detect destruction
    alive_token_ = std::make_shared<std::atomic<bool>>(false);

    // Create PM lock handle
    esp_err_t ret = esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "cell_cpu", &pm_lock_cpu_max_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create CPU_MAX PM lock: %s", esp_err_to_name(ret));
    }
    
    // Create network ready timeout timer.
    // skip_unhandled_events = false so the timer can wake the CPU from light
    // sleep on its own; pm_lock_cpu_max_ above is ESP_PM_CPU_FREQ_MAX which
    // can be released during registration. Without this timer the timeout
    // could be deferred indefinitely until some unrelated interrupt fires.
    // See esp_timer_get_next_alarm_for_wake_up in components/esp_timer/src/esp_timer.c.
    esp_timer_create_args_t timer_args = {
        .callback = OnNetworkReadyTimeoutCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "cell_net_timer",
        .skip_unhandled_events = false
    };
    esp_timer_create(&timer_args, &network_ready_timer_);
}

CellularModem::~CellularModem() {
    // Normal owners successfully Shutdown before deletion. Shutdown latches
    // the callback guard before waiting; destruction cannot retain a live worker.
    ESP_ERROR_CHECK(Shutdown() ? ESP_OK : ESP_ERR_TIMEOUT);
    alive_token_.reset();

    // Release any held PM locks before destruction
    if (current_power_level_ != ModemPowerSaveLevel::kLowPower) {
        SetPowerLevel(ModemPowerSaveLevel::kLowPower);
    }
    
    // Stop and delete timer
    if (network_ready_timer_) {
        esp_timer_stop(network_ready_timer_);
        esp_timer_delete(network_ready_timer_);
        network_ready_timer_ = nullptr;
    }

    // Delete PM lock handle
    if (pm_lock_cpu_max_) {
        esp_pm_lock_delete(pm_lock_cpu_max_);
        pm_lock_cpu_max_ = nullptr;
    }
}

bool CellularModem::Shutdown(uint32_t timeout_ms) {
    const bool first_request = !alive_token_->exchange(true);
    const bool had_driver = (driver_ != nullptr);
    if (network_ready_timer_) esp_timer_stop(network_ready_timer_);
    if (first_request && driver_ && !driver_->IsStopping() && !driver_->IsStopped()) {
        // Graceful RF shutdown has its own bounded AT/barrier waits. timeout_ms
        // below is the driver stop/cleanup budget, not the RF command budget.
        const esp_err_t prepared = driver_->PrepareForShutdown();
        if (prepared == ESP_OK && driver_->IsInitialized()) {
            if (start_mode_ == UartEthModem::StartMode::kRfTest) {
                driver_->ExitRfTestMode();
            } else {
                std::string response;
                driver_->SendAt("AT+CFUN=0", response, 3000);
            }
        }
    }
    if (driver_) {
        const esp_err_t ret = driver_->Stop(timeout_ms);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Modem stop incomplete (%s); retaining driver and power", esp_err_to_name(ret));
            return false;
        }
        driver_.reset();
    }
    SetPowerLevel(ModemPowerSaveLevel::kLowPower);
    if (had_driver || first_request) {
        // Non-blocking PWRKEY shutdown so switching 4G -> Wi-Fi never freezes
        // the UI/main task for 2.8-6.5 s. Normal device power-off calls
        // synchronous EnsurePowerOff() before PMIC cuts ESP32 power.
        ModemPowerController::GetInstance().RequestPowerOffAsync(MakeModemPowerPins(config_));
    }
    return true;
}

bool CellularModem::Initialize() {
    CellularModemConfig default_config;
    return Initialize(default_config);
}

bool CellularModem::InitModemHardware() {
    ESP_LOGI(TAG, "Initializing Modem Hardware...");
    const bool ok = ModemPowerController::GetInstance().EnsurePowerOn(
        MakeModemPowerPins(config_), /*reset_if_already_on=*/true);
    if (ok) {
        ESP_LOGI(TAG, "Modem hardware initialized");
    }
    return ok;
}

bool CellularModem::Initialize(const CellularModemConfig& config, UartEthModem::StartMode start_mode) {
    if (driver_) return false;  // Never overwrite a live/stopping driver.
    alive_token_->store(false);
    config_ = config;
    start_mode_ = start_mode;
    esp_netif_init();

    ButtonPowerSaveGuard button_power_save_guard;
    
    // Initialize hardware first (power on modem)
    if (!InitModemHardware()) {
        ESP_LOGE(TAG, "Failed to initialize modem hardware");
        NotifyEvent(NetworkModemEvent::ErrorInitFailed, "无法初始化4G模组硬件");
        return false;
    }
    
    // Create UartEthModem driver
    UartEthModem::Config driver_config = {
        .uart_num = UART_NUM_1,
        .baud_rate = config_.baudrate,
        .tx_pin = config_.tx_pin,
        .rx_pin = config_.rx_pin,
        .mrdy_pin = config_.mrdy_pin,
        .srdy_pin = config_.srdy_pin,
        .rx_buffer_count = 12,
        .rx_buffer_size = 512,
        .tx_queue_depth = 32,
        .use_psram = true,
    };
    
    driver_ = std::make_unique<UartEthModem>(driver_config);
    driver_->SetDebug(false);
    
    // Schedule state-changing events onto the main task. PDP configuration is
    // the exception: the driver requests it synchronously after querying SIM
    // identity and immediately before ConfigurePdp(), so it must be handled in
    // this callback to affect the current initialization sequence.
    // weak_alive is a lifetime guard: driver_->Stop() (from our destructor)
    // may emit events that end up queued on the main task AFTER we are
    // destroyed. The expired() check on the main task ensures we don't
    // dereference a dangling `this`.
    std::weak_ptr<std::atomic<bool>> weak_alive = alive_token_;
    driver_->SetNetworkEventCallback([this, weak_alive](UartEthModem::UartEthModemEvent event,
                                                        const std::string& detail) {
        if (weak_alive.expired() || IsShutdownRequested()) return;
        if (event == UartEthModem::UartEthModemEvent::RequestingPdpContext) {
            ConfigurePdpContextForSim();
            return;
        }

        auto task = [this, event, detail, weak_alive]() {
            if (weak_alive.expired() || IsShutdownRequested()) return;
            HandleDriverEvent(event, detail);
        };
        MobenEventDispatcher dispatcher =
            event_dispatcher_ ? event_dispatcher_
                              : MobenBoard::GetInstance().GetEventDispatcher();
        if (dispatcher) {
            dispatcher(std::move(task));
        } else {
            task();
        }
    });
    
    esp_err_t ret = driver_->Start(start_mode_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start UartEthModem driver: %s", esp_err_to_name(ret));
        NotifyEvent(NetworkModemEvent::ErrorInitFailed, "无法启动4G模组驱动");
        if (driver_->Stop() == ESP_OK) driver_.reset();
        return false;
    }
    
    if (start_mode_ == UartEthModem::StartMode::kNormal) {
        // Start network ready timeout timer (not needed in flight mode)
        if (config_.network_ready_timeout_ms > 0) {
            esp_timer_start_once(network_ready_timer_, 
                static_cast<uint64_t>(config_.network_ready_timeout_ms) * 1000ULL);
        }
        // Notify connecting state
        NotifyEvent(NetworkModemEvent::Connecting, "正在初始化4G模组...");
    } else if (start_mode_ == UartEthModem::StartMode::kRfTest) {
        NotifyEvent(NetworkModemEvent::Connecting, "正在进入4G RF测试模式...");
    }

    return true;
}

void CellularModem::SetNetworkEventCallback(NetworkModemEventCallback callback) {
    event_callback_ = callback;
}

void CellularModem::SetEventDispatcher(MobenEventDispatcher dispatcher) {
    event_dispatcher_ = std::move(dispatcher);
}

void CellularModem::NotifyEvent(NetworkModemEvent event, const std::string& data) {
    if (event_callback_) {
        event_callback_(event, data);
    }
}

void CellularModem::OnNetworkReadyTimeoutCallback(void* arg) {
    auto* self = static_cast<CellularModem*>(arg);
    ESP_LOGW(TAG, "Network ready timeout");
    self->NotifyEvent(NetworkModemEvent::ErrorTimeout, "网络连接超时，请检查信号是否良好");
}

bool CellularModem::IsInitialized() const {
    return driver_ && driver_->IsInitialized();
}

int CellularModem::GetSignalStrength() {
    int csq = GetCsq();
    if (csq == 99 || csq < 0) return -1;
    return (csq * 100) / 31;
}

int CellularModem::GetRawSignalValue() {
    return GetCsq();
}

std::string CellularModem::GetDeviceId() const {
    return GetImei();
}

std::string CellularModem::GetNetworkId() const {
    return GetIccid();
}

std::string CellularModem::GetNetworkProvider() {
    return GetCarrierName();
}

std::string CellularModem::GetModuleRevision() const {
    if (!driver_) return {};
    if (!module_revision_.empty()) return module_revision_;
    module_revision_ = const_cast<UartEthModem*>(driver_.get())->GetModuleRevision();
    return module_revision_;
}

void CellularModem::Reboot() {
    ESP_LOGI(TAG, "Rebooting modem...");
    
    // Stop timer
    esp_timer_stop(network_ready_timer_);
    
    // Do not touch reset/power pins until all old workers have stopped.
    if (!StopDriver()) return;

    ModemPowerController::GetInstance().HardReset(MakeModemPowerPins(config_));

    // Reinitialize driver
    if (driver_) {
        start_mode_ = UartEthModem::StartMode::kNormal;
        driver_->Start(UartEthModem::StartMode::kNormal);
        
        // Restart timeout timer
        if (config_.network_ready_timeout_ms > 0) {
            esp_timer_start_once(network_ready_timer_, 
                static_cast<uint64_t>(config_.network_ready_timeout_ms) * 1000ULL);
        }
    }
}

CellularModem::IdleStatus CellularModem::GetIdleStatus() const {
    if (!driver_) return {};
    esp_pm_lock_instance_stats_t pm{};
    const bool locked = pm_lock_cpu_max_ &&
        esp_pm_lock_get_stats(pm_lock_cpu_max_, &pm) == ESP_OK && pm.acquired;
    return {static_cast<int>(driver_->GetWorkingState()), 0, 0, false, locked};
}

bool CellularModem::RecoverStalledIdle() {
    // uart-eth-modem >= 0.7.4 fixes the idle handshake timestamp underflow
    // directly without stalled-handshake counters; keep hook for callers.
    return false;
}

int CellularModem::GetCsq() {
    if (!driver_) return 99;
    return driver_->GetSignalStrength();
}

std::string CellularModem::GetImei() const {
    if (!driver_) return {};
    if (!imei_.empty()) return imei_;
    imei_ = const_cast<UartEthModem*>(driver_.get())->GetImei();
    return imei_;
}

std::string CellularModem::GetIccid() const {
    if (!driver_) return {};
    if (!iccid_.empty()) return iccid_;
    iccid_ = const_cast<UartEthModem*>(driver_.get())->GetIccid();
    return iccid_;
}

std::string CellularModem::GetCarrierName() {
    if (!driver_) return {};
    carrier_name_ = driver_->GetCarrierName();
    return carrier_name_;
}

CellularModem::CellInfoResult CellularModem::QueryCellInfo() {
    if (!driver_) return std::unexpected(ESP_ERR_INVALID_STATE);
    return driver_->QueryCellInfo();
}

void CellularModem::SetDebug(bool enabled) {
    if (driver_) {
        driver_->SetDebug(enabled);
    }
}

std::optional<UartEthModem::WorkingState> CellularModem::GetWorkingState() const {
    if (!driver_) return std::nullopt;
    return driver_->GetWorkingState();
}

bool CellularModem::SetPowerLevel(ModemPowerSaveLevel level) {
    const uint32_t target_idle_ms = (level == ModemPowerSaveLevel::kLowPower)
                                        ? kModemIdleTimeoutLowPowerMs
                                        : kModemIdleTimeoutActiveMs;
    if (driver_ && driver_->IsInitialized()) {
        driver_->SetIdleTimeoutMs(target_idle_ms);
    }
    if (level == current_power_level_) return true;
    
    // Release previous lock if held
    if (current_power_level_ == ModemPowerSaveLevel::kBalanced ||
        current_power_level_ == ModemPowerSaveLevel::kPerformance) {
        if (pm_lock_cpu_max_) {
            esp_pm_lock_release(pm_lock_cpu_max_);
        }
    }
    
    // Acquire lock for BALANCED or PERFORMANCE
    if (level == ModemPowerSaveLevel::kBalanced || level == ModemPowerSaveLevel::kPerformance) {
        if (pm_lock_cpu_max_) {
            esp_pm_lock_acquire(pm_lock_cpu_max_);
            ESP_LOGI(TAG, "Power level set to %s (CPU_FREQ_MAX lock acquired, idle=%lums)",
                     level == ModemPowerSaveLevel::kBalanced ? "BALANCED" : "PERFORMANCE",
                     static_cast<unsigned long>(target_idle_ms));
        }
    } else {
        ESP_LOGI(TAG, "Power level set to LOW_POWER (no PM locks held, idle=%lums)",
                 static_cast<unsigned long>(target_idle_ms));
    }
    
    current_power_level_ = level;
    return true;
}

void CellularModem::HandleDriverEvent(UartEthModem::UartEthModemEvent event, const std::string& detail) {
    // Runs in the caller's serialized dispatcher context when configured.
    ESP_LOGD(TAG, "Handling driver event: %s%s%s", UartEthModem::GetNetworkEventName(event),
             detail.empty() ? "" : " - ", detail.c_str());
    
    switch (event) {
        case UartEthModem::UartEthModemEvent::Connected:
            // Stop timeout timer on successful connection
            esp_timer_stop(network_ready_timer_);
            if (driver_) {
                driver_->SetIdleTimeoutMs(current_power_level_ == ModemPowerSaveLevel::kLowPower
                                              ? kModemIdleTimeoutLowPowerMs
                                              : kModemIdleTimeoutActiveMs);
            }
            // Save modem info to NVS for offline access (e.g., in Wi-Fi mode)
            SaveModemInfoToNvs();
            NotifyEvent(NetworkModemEvent::Connected);
            break;
            
        case UartEthModem::UartEthModemEvent::Disconnected:
            NotifyEvent(NetworkModemEvent::Disconnected);
            break;

        case UartEthModem::UartEthModemEvent::ModemReset:
            RecoverFromUnexpectedReset(detail);
            break;
            
        case UartEthModem::UartEthModemEvent::ErrorNoSim:
            esp_timer_stop(network_ready_timer_);
            // Keep the driver's AT channel for SIM queries/recovery. Explicit
            // shutdown or network policy still owns the decision to stop it.
            NotifyEvent(NetworkModemEvent::ErrorNoSim, "未检测到SIM卡，请检查SIM卡是否正确插入");
            break;
            
        case UartEthModem::UartEthModemEvent::ErrorRegistrationDenied:
            if (IsInitialized()) {
                ESP_LOGW(TAG, "Registration denied but modem is already initialized, ignoring");
                break;
            }
            esp_timer_stop(network_ready_timer_);
            StopDriver();
            NotifyEvent(NetworkModemEvent::ErrorRegistrationDenied, "网络注册被拒绝，请检查SIM卡是否有效");
            break;
            
        case UartEthModem::UartEthModemEvent::Connecting:
            // Still waiting, keep timer running
            NotifyEvent(NetworkModemEvent::Connecting, "正在搜索网络...");
            break;
            
        case UartEthModem::UartEthModemEvent::ErrorInitFailed:
        case UartEthModem::UartEthModemEvent::ErrorNoCarrier:
            esp_timer_stop(network_ready_timer_);
            StopDriver();
            // Forward the concrete failure reason reported by the driver so the
            // user can see why init failed without checking the serial log.
            // Fall back to a generic message when no detail is available.
            NotifyEvent(NetworkModemEvent::ErrorInitFailed,
                        detail.empty() ? "ErrorInitFailed" : detail);
            break;
            
        case UartEthModem::UartEthModemEvent::InFlightMode:
            ESP_LOGI(TAG, "In flight mode, modem info ready, saving to NVS");
            SaveModemInfoToNvs();
            NotifyEvent(NetworkModemEvent::FlightModeReady);
            break;

        case UartEthModem::UartEthModemEvent::RfTestReady:
            ESP_LOGI(TAG, "RF test mode ready");
            NotifyEvent(NetworkModemEvent::RfTestReady);
            break;

        case UartEthModem::UartEthModemEvent::RequestingPdpContext:
            // Handled synchronously in the driver callback registered by
            // Initialize(); this case remains for exhaustive enum handling.
            break;

        case UartEthModem::UartEthModemEvent::RegistrationLost:
            NotifyEvent(NetworkModemEvent::RegistrationLost, detail);
            break;

        case UartEthModem::UartEthModemEvent::PlmnSearchFallback:
            NotifyEvent(NetworkModemEvent::PlmnSearchFallback, detail);
            break;
    }
}

void CellularModem::RecoverFromUnexpectedReset(const std::string& detail) {
    // Driver callbacks are routed through the configured event dispatcher before
    // they arrive here. Stopping is therefore safe: this is not the driver's RX or
    // control task, both of which Stop() must join before resources are reused.
    ESP_LOGW(TAG, "Recovering from unexpected modem reset: %s",
             detail.empty() ? "ECRDY" : detail.c_str());
    RestartDriverWithFullInitialization(false, "unexpected ECRDY");
}

esp_err_t CellularModem::RestartRegistration() {
    return driver_ ? driver_->RestartRegistration() : ESP_ERR_INVALID_STATE;
}

CellularRetryPreparation CellularModem::PrepareDataPathForRetry(std::string* detail) {
    if (!driver_) {
        if (detail) *detail = "cellular driver is unavailable";
        return CellularRetryPreparation::Failed;
    }

    const auto diagnostic = driver_->DiagnoseDataPath();
    if (detail) *detail = diagnostic.detail;

    switch (diagnostic.status) {
        case UartEthModem::DataPathDiagnosticStatus::Healthy:
            return CellularRetryPreparation::Ready;

        case UartEthModem::DataPathDiagnosticStatus::RegistrationUnavailable: {
            ESP_LOGW(TAG, "Retry diagnostic found CEREG stat=%d; restarting registration",
                     diagnostic.cereg_stat);
            const esp_err_t ret = RestartRegistration();
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Retry registration recovery failed: %s",
                         esp_err_to_name(ret));
                if (detail) {
                    *detail += "; CFUN=0/1 failed: ";
                    *detail += esp_err_to_name(ret);
                }
                return CellularRetryPreparation::Failed;
            }
            return CellularRetryPreparation::RecoveryStarted;
        }

        case UartEthModem::DataPathDiagnosticStatus::NeedsReinitialization:
            ESP_LOGW(TAG, "Retry diagnostic requires full software reinitialization: %s",
                     diagnostic.detail.c_str());
            return RestartDriverWithFullInitialization(true, diagnostic.detail)
                ? CellularRetryPreparation::RecoveryStarted
                : CellularRetryPreparation::Failed;

        case UartEthModem::DataPathDiagnosticStatus::ControlUnavailable:
            // Deliberately stop here for the first implementation. A hardware
            // reset fallback can be added later after its board-level timing
            // and power interactions have been validated.
            ESP_LOGE(TAG, "Retry diagnostic cannot reach the AT control channel");
            return CellularRetryPreparation::Failed;
    }

    return CellularRetryPreparation::Failed;
}

bool CellularModem::RestartDriverWithFullInitialization(
        bool request_cfun0, const std::string& reason) {
    esp_timer_stop(network_ready_timer_);

    // Invalidate the active route before tearing down the stale netif. Driver
    // and manager callbacks are serialized by the caller's event dispatcher.
    NotifyEvent(NetworkModemEvent::Disconnected,
                "4G数据通道异常，正在重新初始化");

    if (!driver_) {
        if (!request_cfun0) {
            NotifyEvent(NetworkModemEvent::ErrorInitFailed,
                        "4G软件恢复失败：驱动不存在");
        }
        return false;
    }

    ESP_LOGW(TAG, "Starting full cellular software reinitialization: %s",
             reason.c_str());
    const esp_err_t prepared = driver_->PrepareForShutdown();
    if (prepared == ESP_OK && request_cfun0 && driver_->IsInitialized()) {
        std::string response;
        const esp_err_t cfun0 = driver_->SendAt("AT+CFUN=0", response, 3000);
        if (cfun0 != ESP_OK) {
            // The active AT probe succeeded before this path was selected, so
            // still rebuild the UART/netif state and let normal init issue
            // CFUN=1. No board-level reset is attempted here.
            ESP_LOGW(TAG, "CFUN=0 before software reinit returned %s",
                     esp_err_to_name(cfun0));
        }
    }

    if (!StopDriver()) return false;
    start_mode_ = UartEthModem::StartMode::kNormal;
    const esp_err_t ret = driver_->Start(start_mode_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Full cellular software reinitialization failed: %s",
                 esp_err_to_name(ret));
        if (!request_cfun0) {
            NotifyEvent(NetworkModemEvent::ErrorInitFailed,
                        "4G软件恢复失败：无法重新启动驱动");
        }
        return false;
    }

    if (config_.network_ready_timeout_ms > 0) {
        esp_timer_start_once(
            network_ready_timer_,
            static_cast<uint64_t>(config_.network_ready_timeout_ms) * 1000ULL);
    }
    NotifyEvent(NetworkModemEvent::Connecting, "4G模组正在重新初始化");
    return true;
}

esp_netif_t* CellularModem::GetNetif() const {
    return driver_ ? driver_->GetNetif() : nullptr;
}

void CellularModem::ConfigurePdpContextForSim() {
    if (!driver_ || !config_.apn_resolver) return;

    // QueryModemInfo() runs before RequestingPdpContext, so these getters
    // normally return the driver's cached values. If either initial query
    // failed, the getter safely retries the corresponding AT command.
    const std::string iccid = driver_->GetIccid();
    const std::string imsi = driver_->GetImsi();
    const auto pdp = config_.apn_resolver(imsi, iccid);
    if (!pdp.apn) {
        ESP_LOGD(TAG, "SIM has no APN override; using modem default APN");
        return;
    }

    ESP_LOGI(TAG, "SIM requests PDP type %s with APN %s", pdp.pdp_type, pdp.apn);
    driver_->SetPdpContext(pdp.apn, pdp.pdp_type);
}

bool CellularModem::StopDriver() {
    ESP_LOGI(TAG, "Stopping driver");
    const esp_err_t ret = driver_ ? driver_->Stop() : ESP_OK;
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Driver stop incomplete: %s; retry before restarting", esp_err_to_name(ret));
        return false;
    }
    return true;
}

// ==================== NVS 缓存方法实现 ====================

void CellularModem::SaveModemInfoToNvs() {
    // Get current modem info
    const std::string imei = GetImei();
    const std::string iccid = GetIccid();
    const std::string revision = GetModuleRevision();
    const std::string carrier = GetCarrierName();
    
    // Read existing NVS values once for comparison
    // (avoid unnecessary writes - NOR flash has limited write/erase cycles)
    const std::string old_imei = ReadStringFromNvs(kNvsKeyModemImei);
    const std::string old_iccid = ReadStringFromNvs(kNvsKeyModemIccid);
    const std::string old_revision = ReadStringFromNvs(kNvsKeyModemRevision);
    const std::string old_carrier = ReadStringFromNvs(kNvsKeyModemCarrier);
    
    // Determine which entries need updating (non-empty and changed)
    const bool update_imei = !imei.empty() && imei != old_imei;
    const bool update_iccid = !iccid.empty() && iccid != old_iccid;
    const bool update_revision = !revision.empty() && revision != old_revision;
    const bool update_carrier = !carrier.empty() && carrier != old_carrier;
    
    if (!update_imei && !update_iccid && !update_revision && !update_carrier) {
        ESP_LOGD(TAG, "Modem info unchanged, skipping NVS write");
        return;
    }
    
    // Open NVS handle
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(kNvsModemNamespace, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace '%s': %s", 
                 kNvsModemNamespace, esp_err_to_name(err));
        return;
    }
    
    // Only write entries that actually changed
    if (update_imei)     nvs_set_str(nvs_handle, kNvsKeyModemImei, imei.c_str());
    if (update_iccid)    nvs_set_str(nvs_handle, kNvsKeyModemIccid, iccid.c_str());
    if (update_revision) nvs_set_str(nvs_handle, kNvsKeyModemRevision, revision.c_str());
    if (update_carrier)  nvs_set_str(nvs_handle, kNvsKeyModemCarrier, carrier.c_str());
    
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit NVS: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Modem info updated in NVS (IMEI: %s, ICCID: %s)", 
                 imei.c_str(), iccid.c_str());
    }
    
    nvs_close(nvs_handle);
}

std::string CellularModem::ReadStringFromNvs(const char* key) {
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(kNvsModemNamespace, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) {
        return {};
    }
    
    // Get required size
    size_t required_size = 0;
    err = nvs_get_str(nvs_handle, key, nullptr, &required_size);
    if (err != ESP_OK || required_size == 0) {
        nvs_close(nvs_handle);
        return {};
    }
    
    // Allocate and read
    std::string value(required_size - 1, '\0');
    err = nvs_get_str(nvs_handle, key, value.data(), &required_size);
    nvs_close(nvs_handle);
    
    if (err != ESP_OK) {
        return {};
    }
    
    return value;
}

std::string CellularModem::GetCachedImei() {
    return ReadStringFromNvs(kNvsKeyModemImei);
}

std::string CellularModem::GetCachedIccid() {
    return ReadStringFromNvs(kNvsKeyModemIccid);
}

std::string CellularModem::GetCachedModuleRevision() {
    return ReadStringFromNvs(kNvsKeyModemRevision);
}

std::string CellularModem::GetCachedCarrierName() {
    return ReadStringFromNvs(kNvsKeyModemCarrier);
}
