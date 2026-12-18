#include "moben_bsp/wifi_modem.h"

#include <algorithm>
#include <cstring>

#include <esp_log.h>
#include <esp_wifi.h>

namespace {
constexpr const char* TAG = "WifiModem";
constexpr int kMaxOperationStartAttempts = 25;
constexpr uint64_t kMinScanRetryDelayUs = 10ULL * 1000 * 1000;
constexpr uint64_t kMaxScanRetryDelayUs = 300ULL * 1000 * 1000;
constexpr uint64_t kOperationRetryDelayUs = 200ULL * 1000;
}

bool WifiModem::ConnectTo(
    const SavedNetwork& network, bool restart_timeout, bool automatic) {
    if (!initialized_ || network.ssid.empty() || network.ssid.size() > 32 ||
        network.password.size() > 63) {
        return false;
    }

    if (!automatic) {
        return QueueManualConnection(network);
    }
    return StartConnectionNow(network, restart_timeout, true) == ESP_OK;
}

esp_err_t WifiModem::StartConnectionNow(
    const SavedNetwork& network, bool restart_timeout, bool automatic) {

    wifi_config_t wifi_config = {};
    std::memcpy(wifi_config.sta.ssid, network.ssid.data(), network.ssid.size());
    std::memcpy(wifi_config.sta.password, network.password.data(), network.password.size());
    wifi_config.sta.scan_method = network.preferred_channel != 0
        ? WIFI_FAST_SCAN : WIFI_ALL_CHANNEL_SCAN;
    wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    wifi_config.sta.channel = network.preferred_channel;
    wifi_config.sta.bssid_set = network.bssid_set;
    if (network.bssid_set) {
        std::copy(network.bssid.begin(), network.bssid.end(), wifi_config.sta.bssid);
    }
    wifi_config.sta.failure_retry_cnt = config_.policy_managed ? 0 : 3;
    wifi_config.sta.listen_interval = 10;

    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure SSID %s: %s",
                 network.ssid.c_str(), esp_err_to_name(err));
        return err;
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        auto_reconnect_enabled_ = true;
        manual_connection_ = !automatic;
        if (!automatic) {
            auto_connect_candidates_.clear();
        }
        current_ssid_ = network.ssid;
        connected_ = false;
        connection_attempt_active_ = true;
        current_connection_bssid_pinned_ = network.bssid_set;
        reconnect_count_ = 0;
    }

    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to connect to %s: %s", network.ssid.c_str(), esp_err_to_name(err));
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            connection_attempt_active_ = false;
            current_connection_bssid_pinned_ = false;
        }
        return err;
    }
    if (restart_timeout) {
        esp_timer_stop(connect_timer_);
        esp_timer_start_once(connect_timer_,
            static_cast<uint64_t>(config_.connect_timeout_ms) * 1000ULL);
    }
    NotifyEvent(NetworkModemEvent::Connecting, network.ssid);
    return ESP_OK;
}

bool WifiModem::RetryWithoutPinnedBssid() {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // Clear this before touching the asynchronous driver. Even if the
        // fallback cannot be started, a later event must not loop back into
        // the same unavailable BSSID.
        current_connection_bssid_pinned_ = false;
    }
    wifi_config_t wifi_config = {};
    esp_err_t err = esp_wifi_get_config(WIFI_IF_STA, &wifi_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to read Wi-Fi config for BSSID fallback: %s",
                 esp_err_to_name(err));
        return false;
    }

    wifi_config.sta.bssid_set = false;
    std::memset(wifi_config.sta.bssid, 0, sizeof(wifi_config.sta.bssid));
    wifi_config.sta.channel = 0;
    wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to configure Wi-Fi BSSID fallback: %s",
                 esp_err_to_name(err));
        return false;
    }

    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to start Wi-Fi BSSID fallback: %s",
                 esp_err_to_name(err));
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        connection_attempt_active_ = true;
        reconnect_count_ = 0;
    }
    ESP_LOGI(TAG, "Pinned BSSID unavailable; retrying by strongest signal");
    return true;
}

bool WifiModem::QueueManualConnection(const SavedNetwork& network) {
    bool wifi_busy = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (shutting_down_) {
            return false;
        }
        pending_manual_network_ = network;
        pending_manual_connection_ = true;
        pending_manual_attempts_ = 0;
        manual_connection_ = true;
        recovering_from_disconnect_ = false;
        auto_reconnect_enabled_ = true;
        auto_connect_candidates_.clear();
        suppress_disconnect_reconnect_ = true;
        wifi_busy = connected_ || connection_attempt_active_;
        if (wifi_busy) {
            // The explicitly selected hand-off starts now, even though the
            // driver's DISCONNECTED event arrives asynchronously. Do not let
            // the UI keep reporting the old link as ready in that interval,
            // and reject a stale GOT_IP event from the superseded attempt.
            connected_ = false;
            ip_address_.clear();
            current_ssid_.clear();
        }
    }

    esp_timer_stop(connect_timer_);
    esp_timer_stop(reconnect_timer_);

    bool scan_active = false;
    std::function<void(std::vector<WifiNetworkInfo>)> cancelled_scan_callback;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (scan_in_progress_ && scan_waiting_for_idle_) {
            // No driver scan has started yet, so there will be no SCAN_DONE
            // event to release a pending manual connection. Cancel this queued
            // scan and let the explicit user selection take priority.
            cancelled_scan_callback = std::move(scan_callback_);
            scan_in_progress_ = false;
            scan_waiting_for_idle_ = false;
            auto_connect_scan_requested_ = false;
            scan_start_attempts_ = 0;
        } else {
            scan_active = scan_in_progress_;
        }
    }
    if (cancelled_scan_callback) {
        cancelled_scan_callback({});
    }
    if (scan_active) {
        esp_wifi_scan_stop();
    }
    if (wifi_busy) {
        // A successful disconnect always completes asynchronously through
        // WIFI_EVENT_STA_DISCONNECTED, which starts the queued connection.
        // Do not also call TryStartPendingManualConnection() here: it would
        // issue a second disconnect that can race with and cancel the new
        // esp_wifi_connect() started by the event callback.
        const esp_err_t err = esp_wifi_disconnect();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to stop current Wi-Fi for manual reconnect: %s",
                     esp_err_to_name(err));
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                connection_attempt_active_ = false;
            }
            ScheduleOperationRetry();
        }
        return true;
    }

    TryStartPendingManualConnection();
    return true;
}

void WifiModem::TryStartPendingManualConnection() {
    bool scan_active = false;
    std::function<void(std::vector<WifiNetworkInfo>)> cancelled_scan_callback;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (scan_in_progress_ && scan_waiting_for_idle_) {
            cancelled_scan_callback = std::move(scan_callback_);
            scan_in_progress_ = false;
            scan_waiting_for_idle_ = false;
            auto_connect_scan_requested_ = false;
            scan_start_attempts_ = 0;
        } else {
            scan_active = scan_in_progress_;
        }
    }
    if (cancelled_scan_callback) {
        cancelled_scan_callback({});
    }
    if (scan_active) {
        esp_wifi_scan_stop();
        ScheduleOperationRetry();
        return;
    }

    SavedNetwork network;
    bool wifi_busy = false;
    int attempts = 0;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (shutting_down_ || !pending_manual_connection_) {
            return;
        }
        wifi_busy = connected_ || connection_attempt_active_;
        network = pending_manual_network_;
    }
    if (wifi_busy) {
        esp_wifi_disconnect();
        ScheduleOperationRetry();
        return;
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!pending_manual_connection_) {
            return;
        }
        attempts = ++pending_manual_attempts_;
        // Clear the hand-off marker before esp_wifi_connect(). A failed
        // association may post DISCONNECTED immediately on another task; that
        // event must be handled as the new attempt, not the old connection.
        pending_manual_connection_ = false;
        suppress_disconnect_reconnect_ = false;
    }

    esp_err_t err = StartConnectionNow(network, true, false);
    if (err == ESP_OK) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        pending_manual_attempts_ = 0;
        return;
    }

    const bool transient = err == ESP_ERR_WIFI_STATE || err == ESP_ERR_WIFI_CONN ||
                           err == ESP_FAIL;
    if (transient && attempts < kMaxOperationStartAttempts) {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            pending_manual_network_ = network;
            pending_manual_connection_ = true;
            suppress_disconnect_reconnect_ = true;
        }
        ScheduleOperationRetry();
        return;
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        pending_manual_connection_ = false;
        pending_manual_attempts_ = 0;
        suppress_disconnect_reconnect_ = false;
        connection_attempt_active_ = false;
    }
    NotifyEvent(NetworkModemEvent::ErrorInitFailed, esp_err_to_name(err));
}

void WifiModem::ScheduleOperationRetry() {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (shutting_down_) {
            return;
        }
    }
    esp_timer_stop(operation_timer_);
    esp_timer_start_once(operation_timer_, kOperationRetryDelayUs);
}

void WifiModem::ScheduleReconnect() {
    bool should_reconnect = false;
    bool manual_connection = false;
    uint64_t delay_us = kMinScanRetryDelayUs;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        should_reconnect = !shutting_down_ && auto_reconnect_enabled_ &&
                           !pending_manual_connection_ && !saved_networks_.empty() &&
                           !config_.policy_managed;
        manual_connection = manual_connection_ && !current_ssid_.empty();
        if (!manual_connection) {
            delay_us = scan_retry_delay_us_;
            scan_retry_delay_us_ = std::min(scan_retry_delay_us_ * 2,
                                            kMaxScanRetryDelayUs);
        }
    }
    if (!should_reconnect) {
        return;
    }
    ESP_LOGI(TAG, "%s retry in %llu seconds",
             manual_connection ? "Selected Wi-Fi" : "Saved Wi-Fi scan",
             static_cast<unsigned long long>(delay_us / 1000000ULL));
    esp_timer_stop(reconnect_timer_);
    esp_timer_start_once(reconnect_timer_, delay_us);
}

void WifiModem::OnConnectTimeoutCallback(void* arg) {
    auto* self = static_cast<WifiModem*>(arg);
    ESP_LOGW(TAG, "Wi-Fi connection timeout");
    self->NotifyEvent(NetworkModemEvent::ErrorTimeout, "Connection timeout");
}

void WifiModem::OnReconnectCallback(void* arg) {
    auto* self = static_cast<WifiModem*>(arg);
    bool reconnect_exact = false;
    {
        std::lock_guard<std::mutex> lock(self->state_mutex_);
        if (self->shutting_down_ || !self->auto_reconnect_enabled_ ||
            self->pending_manual_connection_ || self->saved_networks_.empty()) {
            return;
        }
        self->reconnect_count_ = 0;
        reconnect_exact = self->manual_connection_ && !self->current_ssid_.empty();
    }
    if (reconnect_exact) {
        if (esp_wifi_connect() != ESP_OK) {
            self->ScheduleReconnect();
        } else {
            std::lock_guard<std::mutex> lock(self->state_mutex_);
            self->connection_attempt_active_ = true;
        }
    } else {
        self->StartConnection();
    }
}

void WifiModem::OnOperationRetryCallback(void* arg) {
    auto* self = static_cast<WifiModem*>(arg);
    bool pending_manual = false;
    {
        std::lock_guard<std::mutex> lock(self->state_mutex_);
        if (self->shutting_down_) {
            return;
        }
        pending_manual = self->pending_manual_connection_;
    }
    if (pending_manual) {
        self->TryStartPendingManualConnection();
        return;
    }
    self->TryStartScan();
}
