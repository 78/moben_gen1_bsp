#include "moben_bsp/wifi_modem.h"

#include <algorithm>

#include <esp_log.h>
#include <esp_wifi.h>

namespace {
constexpr const char* TAG = "WifiModem";
constexpr int kMaxOperationStartAttempts = 25;
}

void WifiModem::HandleScanDone(void* event_data) {
    auto* scan_done = static_cast<wifi_event_sta_scan_done_t*>(event_data);
    if (scan_done && scan_done->status != 0) {
        bool pending_manual = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            pending_manual = pending_manual_connection_;
        }
        if (!pending_manual) {
            bool retry = false;
            {
                std::lock_guard<std::mutex> lock(scan_callback_mutex_);
                retry = scan_in_progress_ &&
                        scan_start_attempts_ < kMaxOperationStartAttempts;
                scan_waiting_for_idle_ = retry;
            }
            if (retry) {
                ESP_LOGI(TAG, "Wi-Fi scan was interrupted; retrying");
                ScheduleOperationRetry();
                return;
            }
            FinishScanFailure(ESP_FAIL);
            return;
        }
    }

    uint16_t count = 0;
    std::vector<WifiNetworkInfo> networks;
    std::vector<WifiNetworkInfo> observed_channels;
    esp_err_t err = esp_wifi_scan_get_ap_num(&count);
    if (err == ESP_OK && count > 0) {
        std::vector<wifi_ap_record_t> records(count);
        err = esp_wifi_scan_get_ap_records(&count, records.data());
        if (err == ESP_OK) {
            std::sort(records.begin(), records.begin() + count,
                      [](const wifi_ap_record_t& left, const wifi_ap_record_t& right) {
                          return left.rssi > right.rssi;
                      });
            networks.reserve(count);
            for (uint16_t i = 0; i < count; ++i) {
                std::string ssid(reinterpret_cast<const char*>(records[i].ssid));
                if (ssid.empty()) {
                    continue;
                }
                WifiNetworkInfo network{
                    ssid,
                    records[i].rssi,
                    records[i].authmode != WIFI_AUTH_OPEN,
                    records[i].primary,
                };
                std::copy_n(records[i].bssid, network.bssid.size(), network.bssid.begin());
                network.bssid_set = true;
                observed_channels.push_back(network);
                auto duplicate = std::find_if(
                    networks.begin(), networks.end(), [&ssid](const WifiNetworkInfo& item) {
                        return item.ssid == ssid;
                    });
                if (duplicate == networks.end()) {
                    // Records are sorted by RSSI, so the first occurrence is
                    // the strongest BSSID for this SSID in the current scan.
                    networks.push_back(std::move(network));
                }
            }
        }
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to read scan results: %s", esp_err_to_name(err));
    }
    // A user-initiated full scan is also our opportunity to learn every
    // channel used by a saved mesh SSID. Passive policy scans remain confined
    // to this learned set and therefore do not need a BSSID.
    if (!observed_channels.empty()) {
        RememberVisibleSavedChannels(observed_channels);
    }

    std::function<void(std::vector<WifiNetworkInfo>)> callback;
    bool auto_connect = false;
    bool continue_passive_scan = false;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (passive_saved_scan_requested_) {
            for (const auto& item : networks) {
                auto existing = std::find_if(
                    accumulated_scan_results_.begin(), accumulated_scan_results_.end(),
                    [&item](const WifiNetworkInfo& candidate) {
                        return candidate.ssid == item.ssid;
                    });
                if (existing == accumulated_scan_results_.end()) {
                    accumulated_scan_results_.push_back(item);
                } else if (item.rssi > existing->rssi) {
                    *existing = item;
                }
            }
            ++scan_channel_index_;
            if (scan_channel_index_ < scan_channels_.size()) {
                scan_waiting_for_idle_ = true;
                scan_start_attempts_ = 0;
                continue_passive_scan = true;
            } else {
                networks = accumulated_scan_results_;
            }
        }
        if (continue_passive_scan) {
            // Keep ownership of the callback and scan state until the final
            // saved channel has been listened to.
        } else {
            callback = std::move(scan_callback_);
            auto_connect = auto_connect_scan_requested_;
            auto_connect_scan_requested_ = false;
            passive_saved_scan_requested_ = false;
            scan_in_progress_ = false;
            scan_waiting_for_idle_ = false;
            scan_start_attempts_ = 0;
            scan_channels_.clear();
            scan_channel_index_ = 0;
            accumulated_scan_results_.clear();
        }
    }
    if (continue_passive_scan) {
        TryStartScan();
        return;
    }
    if (callback) {
        callback(networks);
    }

    bool pending_manual = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        pending_manual = pending_manual_connection_;
        if (!pending_manual) {
            suppress_disconnect_reconnect_ = false;
        }
    }
    if (pending_manual) {
        TryStartPendingManualConnection();
        return;
    }
    if (auto_connect) {
        HandleAutoScanResults(networks);
    }
}

void WifiModem::StartConnection() {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!initialized_ || !auto_reconnect_enabled_) {
            return;
        }
        if (saved_networks_.empty()) {
            ESP_LOGI(TAG, "No saved Wi-Fi network");
            return;
        }
        manual_connection_ = false;
        auto_connect_candidates_.clear();
    }
    NotifyEvent(NetworkModemEvent::Connecting, "scanning");
    StartScan(true, nullptr, config_.policy_managed);
}

void WifiModem::StartScan(
    bool auto_connect,
    std::function<void(std::vector<WifiNetworkInfo>)> callback,
    bool passive_saved_channels) {
    if (!initialized_) {
        if (callback) callback({});
        return;
    }

    std::vector<uint8_t> passive_channels;
    if (passive_saved_channels) {
        uint16_t channels_2g = 0;
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
        uint32_t channels_5g = 0;
#endif
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            for (const auto& network : saved_networks_) {
                channels_2g |= network.channels_2g;
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
                channels_5g |= network.channels_5g;
#endif
            }
        }
        for (uint8_t bit = 0; bit < 14; ++bit) {
            if (channels_2g & (uint16_t{1} << bit)) passive_channels.push_back(bit + 1);
        }
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
        for (uint8_t bit = 1; bit <= 28; ++bit) {
            if (channels_5g & (uint32_t{1} << bit)) {
                passive_channels.push_back(BIT_NUMBER_TO_CHANNEL(bit, WIFI_BAND_5G));
            }
        }
#endif
        if (passive_channels.empty()) {
            ESP_LOGI(TAG, "No learned Wi-Fi channel; skipping passive discovery");
            if (callback) callback({});
            return;
        }
    }

    bool callback_busy = false;
    bool start_scan = false;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (callback) {
            callback_busy = static_cast<bool>(scan_callback_);
            if (!callback_busy) {
                scan_callback_ = std::move(callback);
            }
        }
        auto_connect_scan_requested_ = auto_connect_scan_requested_ || auto_connect;
        if (!scan_in_progress_) {
            scan_in_progress_ = true;
            passive_saved_scan_requested_ = passive_saved_channels;
            scan_waiting_for_idle_ = true;
            scan_start_attempts_ = 0;
            scan_channels_ = std::move(passive_channels);
            scan_channel_index_ = 0;
            accumulated_scan_results_.clear();
            start_scan = true;
        }
    }

    if (callback_busy) {
        callback({});
    }
    if (!start_scan) {
        return;
    }

    TryStartScan();
}

void WifiModem::TryStartScan() {
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (!scan_in_progress_ || !scan_waiting_for_idle_) {
            return;
        }
        ++scan_start_attempts_;
    }

    wifi_scan_config_t scan_config = {};
    scan_config.show_hidden = false;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (passive_saved_scan_requested_) {
            scan_config.scan_type = WIFI_SCAN_TYPE_PASSIVE;
            scan_config.scan_time.passive = 120;
            scan_config.channel = scan_channels_[scan_channel_index_];
            ESP_LOGI(TAG, "Passive Wi-Fi discovery on saved channel %u",
                     static_cast<unsigned>(scan_config.channel));
        } else {
            scan_config.scan_type = WIFI_SCAN_TYPE_ACTIVE;
        }
    }
    esp_err_t err = esp_wifi_scan_start(&scan_config, false);
    if (err == ESP_OK) {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        scan_waiting_for_idle_ = false;
        return;
    }

    int attempts = 0;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        attempts = scan_start_attempts_;
    }
    if (err == ESP_ERR_WIFI_STATE && attempts < kMaxOperationStartAttempts) {
        ESP_LOGI(TAG, "Wi-Fi is busy; retrying scan after connection stops");
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            suppress_disconnect_reconnect_ = true;
        }
        esp_wifi_disconnect();
        ScheduleOperationRetry();
        return;
    }

    FinishScanFailure(err);
}

void WifiModem::FinishScanFailure(esp_err_t error) {
    ESP_LOGW(TAG, "Failed to start Wi-Fi scan: %s", esp_err_to_name(error));
    std::function<void(std::vector<WifiNetworkInfo>)> failed_callback;
    bool retry_auto_scan = false;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        failed_callback = std::move(scan_callback_);
        retry_auto_scan = auto_connect_scan_requested_;
        auto_connect_scan_requested_ = false;
        passive_saved_scan_requested_ = false;
        scan_in_progress_ = false;
        scan_waiting_for_idle_ = false;
        scan_start_attempts_ = 0;
        scan_channels_.clear();
        scan_channel_index_ = 0;
        accumulated_scan_results_.clear();
    }
    if (failed_callback) {
        failed_callback({});
    }
    if (retry_auto_scan && !config_.policy_managed) {
        ScheduleReconnect();
    }
}

void WifiModem::HandleAutoScanResults(const std::vector<WifiNetworkInfo>& networks) {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (shutting_down_ || !auto_reconnect_enabled_ || connected_ || manual_connection_) {
            return;
        }

        auto_connect_candidates_.clear();
        for (const auto& visible : networks) {
            auto saved = std::find_if(
                saved_networks_.begin(), saved_networks_.end(),
                [&visible](const SavedNetwork& item) { return item.ssid == visible.ssid; });
            if (saved != saved_networks_.end()) {
                ESP_LOGI(TAG,
                         "Saved Wi-Fi candidate: %s, RSSI=%d dBm, "
                         "BSSID=%02X:%02X:%02X:%02X:%02X:%02X",
                         visible.ssid.c_str(), visible.rssi,
                         visible.bssid[0], visible.bssid[1], visible.bssid[2],
                         visible.bssid[3], visible.bssid[4], visible.bssid[5]);
                SavedNetwork candidate = *saved;
                candidate.preferred_channel = visible.channel;
                candidate.bssid = visible.bssid;
                candidate.bssid_set = visible.bssid_set;
                auto_connect_candidates_.push_back(std::move(candidate));
            }
        }
        if (auto_connect_candidates_.empty()) {
            current_ssid_.clear();
        }
    }

    if (!ConnectNextAutoCandidate()) {
        ESP_LOGI(TAG, "No saved Wi-Fi network is currently visible");
    }
}

bool WifiModem::ConnectNextAutoCandidate() {
    while (true) {
        SavedNetwork candidate;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (shutting_down_ || !auto_reconnect_enabled_ || manual_connection_) {
                return false;
            }
            if (auto_connect_candidates_.empty()) {
                current_ssid_.clear();
                break;
            }
            candidate = auto_connect_candidates_.front();
            auto_connect_candidates_.erase(auto_connect_candidates_.begin());
        }
        if (ConnectTo(candidate, true, true)) {
            return true;
        }
    }
    if (!config_.policy_managed) {
        ScheduleReconnect();
    }
    return false;
}

void WifiModem::ScanNetworks(std::function<void(std::vector<WifiNetworkInfo>)> callback) {
    StartScan(false, std::move(callback));
}

void WifiModem::DiscoverSavedNetworksPassive(
    std::function<void(std::vector<WifiNetworkInfo>)> callback) {
    NotifyEvent(NetworkModemEvent::Connecting, "passive saved-channel discovery");
    StartScan(true, std::move(callback), true);
}

void WifiModem::CancelBackgroundDiscovery() {
    std::function<void(std::vector<WifiNetworkInfo>)> callback;
    bool stop_driver_scan = false;
    {
        std::lock_guard<std::mutex> lock(scan_callback_mutex_);
        if (!scan_in_progress_ || !passive_saved_scan_requested_) {
            return;
        }
        stop_driver_scan = !scan_waiting_for_idle_;
        callback = std::move(scan_callback_);
        scan_in_progress_ = false;
        auto_connect_scan_requested_ = false;
        passive_saved_scan_requested_ = false;
        scan_waiting_for_idle_ = false;
        scan_start_attempts_ = 0;
        scan_channels_.clear();
        scan_channel_index_ = 0;
        accumulated_scan_results_.clear();
    }
    if (stop_driver_scan) {
        esp_wifi_scan_stop();
    }
    if (callback) callback({});
}
