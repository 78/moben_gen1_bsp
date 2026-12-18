#include "moben_bsp/wifi_modem.h"

#include <esp_log.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <nvs_flash.h>

namespace {
constexpr const char* TAG = "WifiModem";
constexpr int kMaxImmediateReconnects = 1;
constexpr uint64_t kMinScanRetryDelayUs = 10ULL * 1000 * 1000;
}

WifiModem::WifiModem() : scan_retry_delay_us_(kMinScanRetryDelayUs) {
    esp_timer_create_args_t timeout_args = {
        .callback = OnConnectTimeoutCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_connect_timeout",
        .skip_unhandled_events = false,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timeout_args, &connect_timer_));

    esp_timer_create_args_t reconnect_args = {
        .callback = OnReconnectCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_reconnect",
        .skip_unhandled_events = false,
    };
    ESP_ERROR_CHECK(esp_timer_create(&reconnect_args, &reconnect_timer_));

    esp_timer_create_args_t operation_args = {
        .callback = OnOperationRetryCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_operation_retry",
        .skip_unhandled_events = false,
    };
    ESP_ERROR_CHECK(esp_timer_create(&operation_args, &operation_timer_));
}

WifiModem::~WifiModem() {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        shutting_down_ = true;
    }

    if (wifi_event_instance_) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_instance_);
        wifi_event_instance_ = nullptr;
    }
    if (ip_event_instance_) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_event_instance_);
        ip_event_instance_ = nullptr;
    }

    if (connect_timer_) {
        esp_timer_stop(connect_timer_);
        esp_timer_delete(connect_timer_);
        connect_timer_ = nullptr;
    }
    if (reconnect_timer_) {
        esp_timer_stop(reconnect_timer_);
        esp_timer_delete(reconnect_timer_);
        reconnect_timer_ = nullptr;
    }
    if (operation_timer_) {
        esp_timer_stop(operation_timer_);
        esp_timer_delete(operation_timer_);
        operation_timer_ = nullptr;
    }

    if (wifi_started_) {
        esp_wifi_scan_stop();
        esp_wifi_disconnect();
        esp_wifi_stop();
        wifi_started_ = false;
    }
    if (station_netif_) {
        esp_netif_destroy_default_wifi(station_netif_);
        station_netif_ = nullptr;
    }
    if (wifi_driver_initialized_) {
        esp_wifi_deinit();
        wifi_driver_initialized_ = false;
    }
}

bool WifiModem::Initialize() {
    return Initialize(WifiModemConfig{});
}

bool WifiModem::Initialize(const WifiModemConfig& config) {
    config_ = config;
    ESP_LOGI(TAG, "Initializing ESP-IDF Wi-Fi station");

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS initialization failed: %s", esp_err_to_name(err));
        return false;
    }
    if (!LoadSavedNetworks()) {
        ESP_LOGW(TAG, "Could not load saved Wi-Fi credentials");
    }

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "event loop initialization failed: %s", esp_err_to_name(err));
        return false;
    }

    wifi_init_config_t wifi_init = WIFI_INIT_CONFIG_DEFAULT();
    wifi_init.nvs_enable = false;
    err = esp_wifi_init(&wifi_init);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
        return false;
    }
    wifi_driver_initialized_ = true;

    station_netif_ = esp_netif_create_default_wifi_sta();
    if (!station_netif_) {
        ESP_LOGE(TAG, "Failed to create station netif");
        return false;
    }

    err = esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, WifiEventHandler, this, &wifi_event_instance_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register Wi-Fi events: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, IpEventHandler, this, &ip_event_instance_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register IP events: %s", esp_err_to_name(err));
        return false;
    }

    if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK ||
        (err = esp_wifi_start()) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start Wi-Fi station: %s", esp_err_to_name(err));
        return false;
    }
    wifi_started_ = true;
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
    err = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable dual-band Wi-Fi: %s", esp_err_to_name(err));
        return false;
    }
#endif
    initialized_ = true;
    if (config_.auto_connect_on_initialize) {
        StartConnection();
    }
    return true;
}

void WifiModem::SetNetworkEventCallback(NetworkModemEventCallback callback) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    event_callback_ = std::move(callback);
}

void WifiModem::NotifyEvent(NetworkModemEvent event, const std::string& data) {
    NetworkModemEventCallback callback;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        callback = event_callback_;
    }
    if (callback) {
        callback(event, data);
    }
}

void WifiModem::WifiEventHandler(void* arg, esp_event_base_t, int32_t event_id, void* event_data) {
    static_cast<WifiModem*>(arg)->HandleWifiEvent(event_id, event_data);
}

void WifiModem::IpEventHandler(void* arg, esp_event_base_t, int32_t, void* event_data) {
    static_cast<WifiModem*>(arg)->HandleGotIp(event_data);
}

void WifiModem::HandleWifiEvent(int32_t event_id, void* event_data) {
    if (event_id == WIFI_EVENT_SCAN_DONE) {
        HandleScanDone(event_data);
        return;
    }
    if (event_id != WIFI_EVENT_STA_DISCONNECTED) {
        return;
    }

    auto* disconnected = static_cast<wifi_event_sta_disconnected_t*>(event_data);
    bool notify_disconnected = false;
    bool retry_now = false;
    bool try_next_auto_candidate = false;
    bool scan_saved_networks = false;
    bool run_pending_manual = false;
    bool suppress_reconnect = false;
    bool retry_without_pinned_bssid = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        connected_ = false;
        connection_attempt_active_ = false;
        notify_disconnected = was_connected_;
        was_connected_ = false;
        recovering_from_disconnect_ = recovering_from_disconnect_ || notify_disconnected;
        run_pending_manual = pending_manual_connection_;
        suppress_reconnect = suppress_disconnect_reconnect_ || run_pending_manual;
        suppress_disconnect_reconnect_ = false;
        if (!suppress_reconnect && !shutting_down_ && !current_ssid_.empty()) {
            retry_now = reconnect_count_++ < kMaxImmediateReconnects;
            if (!retry_now && current_connection_bssid_pinned_) {
                // Give the strongest AP one quick retry, then remove the
                // transient pin so another same-SSID AP can take over.
                retry_without_pinned_bssid = true;
            } else if (!retry_now && !manual_connection_) {
                try_next_auto_candidate = !auto_connect_candidates_.empty();
                if (!try_next_auto_candidate) {
                    current_ssid_.clear();
                    scan_saved_networks = recovering_from_disconnect_;
                    recovering_from_disconnect_ = false;
                }
            }
        }
    }

    ESP_LOGW(TAG, "Disconnected from Wi-Fi, reason=%d", disconnected->reason);
    if (notify_disconnected) {
        NotifyEvent(NetworkModemEvent::Disconnected, std::to_string(disconnected->reason));
    }
    bool scan_active = false;
    bool retry_pending_scan = false;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        scan_active = scan_in_progress_;
        retry_pending_scan = scan_in_progress_ && scan_waiting_for_idle_;
    }
    if (run_pending_manual) {
        TryStartPendingManualConnection();
    } else if (retry_pending_scan) {
        TryStartScan();
    } else if (suppress_reconnect) {
        return;
    } else if (scan_active) {
        // Starting a connection aborts an in-flight scan in ESP-IDF. Let the
        // user-visible scan finish; normal reconnect policy resumes later.
        ScheduleReconnect();
    } else if (retry_now) {
        if (esp_wifi_connect() != ESP_OK) {
            ScheduleReconnect();
        } else {
            std::lock_guard<std::mutex> lock(state_mutex_);
            connection_attempt_active_ = true;
        }
    } else if (retry_without_pinned_bssid) {
        if (!RetryWithoutPinnedBssid()) {
            ScheduleReconnect();
        }
    } else if (try_next_auto_candidate) {
        ConnectNextAutoCandidate();
    } else if (scan_saved_networks) {
        // The one quick reconnect failed and there is no remaining candidate
        // from a previous scan. Scan immediately; exponential backoff begins
        // only if this scan finds no usable saved network.
        StartConnection();
    } else {
        ScheduleReconnect();
    }
}

void WifiModem::HandleGotIp(void* event_data) {
    auto* event = static_cast<ip_event_got_ip_t*>(event_data);
    char ip[16] = {};
    esp_ip4addr_ntoa(&event->ip_info.ip, ip, sizeof(ip));

    std::string ssid;
    bool accept_connection = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        accept_connection = !shutting_down_ && !current_ssid_.empty();
        if (accept_connection) {
            connected_ = true;
            was_connected_ = true;
            connection_attempt_active_ = false;
            // A manual choice is sticky only until it succeeds. Future real
            // disconnects return to the saved-network failover policy.
            manual_connection_ = false;
            recovering_from_disconnect_ = false;
            suppress_disconnect_reconnect_ = false;
            reconnect_count_ = 0;
            scan_retry_delay_us_ = kMinScanRetryDelayUs;
            ip_address_ = ip;
            ssid = current_ssid_;
        }
    }
    if (!accept_connection) {
        // A GOT_IP event can already be queued when the active credential is
        // deleted. Do not resurrect that connection after deletion.
        esp_wifi_disconnect();
        return;
    }
    esp_timer_stop(connect_timer_);
    esp_timer_stop(reconnect_timer_);
    wifi_ap_record_t ap = {};
    const bool have_ap_info = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    const uint8_t channel = have_ap_info ? ap.primary : 0;
    const bool committed_new_network = CommitPendingNetworkOnSuccess(ssid, channel);
    if (!committed_new_network && channel != 0) {
        RememberConnectedChannel(ssid, channel);
    }
    if (have_ap_info) {
        ESP_LOGI(TAG,
                 "Connected to %s, BSSID=%02X:%02X:%02X:%02X:%02X:%02X, "
                 "RSSI=%d dBm, channel=%u, IP=%s",
                 ssid.c_str(), ap.bssid[0], ap.bssid[1], ap.bssid[2],
                 ap.bssid[3], ap.bssid[4], ap.bssid[5], ap.rssi,
                 static_cast<unsigned>(ap.primary), ip);
    } else {
        ESP_LOGI(TAG, "Connected to %s, IP=%s", ssid.c_str(), ip);
    }
    NotifyEvent(NetworkModemEvent::Connected, ssid);
}

bool WifiModem::IsNetworkReady() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return connected_;
}

int WifiModem::GetSignalStrength() {
    int rssi = GetRssi();
    if (rssi == 0) return -1;
    if (rssi >= -30) return 100;
    if (rssi <= -100) return 0;
    return (rssi + 100) * 100 / 70;
}

int WifiModem::GetRawSignalValue() {
    return GetRssi();
}

std::string WifiModem::GetDeviceId() const {
    return GetMacAddress();
}

std::string WifiModem::GetNetworkId() const {
    return GetSsid();
}

std::string WifiModem::GetNetworkProvider() {
    return GetSsid();
}

std::string WifiModem::GetModuleRevision() const {
    return esp_get_idf_version();
}

bool WifiModem::SetPowerLevel(ModemPowerSaveLevel level) {
    wifi_ps_type_t power_save = WIFI_PS_NONE;
    if (level == ModemPowerSaveLevel::kLowPower) {
        power_save = WIFI_PS_MAX_MODEM;
    } else if (level == ModemPowerSaveLevel::kBalanced) {
        power_save = WIFI_PS_MIN_MODEM;
    }
    return esp_wifi_set_ps(power_save) == ESP_OK;
}

void WifiModem::Reboot() {
    if (!initialized_) return;
    esp_timer_stop(connect_timer_);
    esp_timer_stop(reconnect_timer_);
    esp_timer_stop(operation_timer_);
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        auto_reconnect_enabled_ = true;
        manual_connection_ = false;
        recovering_from_disconnect_ = false;
        connection_attempt_active_ = false;
        pending_manual_connection_ = false;
        pending_manual_attempts_ = 0;
        pending_save_on_success_ = false;
        pending_save_network_ = {};
        suppress_disconnect_reconnect_ = true;
        current_connection_bssid_pinned_ = false;
        auto_connect_candidates_.clear();
        current_ssid_.clear();
        connected_ = false;
        reconnect_count_ = 0;
        scan_retry_delay_us_ = kMinScanRetryDelayUs;
    }
    esp_wifi_disconnect();
    StartConnection();
}

std::string WifiModem::GetSsid() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_ssid_;
}

int WifiModem::GetRssi() const {
    if (!IsNetworkReady()) return 0;
    wifi_ap_record_t info = {};
    return esp_wifi_sta_get_ap_info(&info) == ESP_OK ? info.rssi : 0;
}

int WifiModem::GetChannel() const {
    if (!IsNetworkReady()) return 0;
    wifi_ap_record_t info = {};
    return esp_wifi_sta_get_ap_info(&info) == ESP_OK ? info.primary : 0;
}

std::string WifiModem::GetIpAddress() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return ip_address_;
}

std::string WifiModem::GetMacAddress() const {
    uint8_t mac[6] = {};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        return "";
    }
    char text[18] = {};
    snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return text;
}

void WifiModem::SetRoutePriority(int priority) {
    if (station_netif_) {
        esp_netif_set_route_prio(station_netif_, priority);
    }
}
