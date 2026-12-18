#include "moben_bsp/wifi_modem.h"

#include <algorithm>

#include <esp_log.h>
#include <esp_wifi.h>
#include <nvs.h>

namespace {
constexpr const char* TAG = "WifiModem";
constexpr const char* kNvsNamespace = "wifi";
constexpr int kMaxSavedNetworks = 10;

std::string IndexedKey(const char* base, int index) {
    return index == 0 ? std::string(base) : std::string(base) + std::to_string(index);
}

bool HasSupportedChannel(uint16_t channels_2g, uint32_t channels_5g) {
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
    return channels_2g != 0 || channels_5g != 0;
#else
    (void)channels_5g;
    return channels_2g != 0;
#endif
}

uint32_t ChannelBit(uint8_t channel) {
    const uint8_t bit_number = CHANNEL_TO_BIT_NUMBER(channel);
    return bit_number == 0 ? 0 : uint32_t{1} << bit_number;
}
}

bool WifiModem::LoadSavedNetworks() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    saved_networks_.clear();
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READONLY, &nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return true;
    }
    if (err != ESP_OK) {
        return false;
    }

    for (int i = 0; i < kMaxSavedNetworks; ++i) {
        char ssid[33] = {};
        char password[65] = {};
        size_t ssid_size = sizeof(ssid);
        size_t password_size = sizeof(password);
        const std::string ssid_key = IndexedKey("ssid", i);
        const std::string password_key = IndexedKey("password", i);
        const std::string channels_2g_key = IndexedKey("channels", i);
        const std::string channels_5g_key = IndexedKey("channels_5g", i);
        if (nvs_get_str(nvs, ssid_key.c_str(), ssid, &ssid_size) == ESP_OK &&
            nvs_get_str(nvs, password_key.c_str(), password, &password_size) == ESP_OK &&
            ssid[0] != '\0') {
            uint16_t channels_2g = 0;
            uint32_t channels_5g = 0;
            nvs_get_u16(nvs, channels_2g_key.c_str(), &channels_2g);
            nvs_get_u32(nvs, channels_5g_key.c_str(), &channels_5g);
            uint8_t preferred_channel = 0;
            for (uint8_t bit = 0; bit < 14 && preferred_channel == 0; ++bit) {
                if (channels_2g & (uint16_t{1} << bit)) preferred_channel = bit + 1;
            }
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
            for (uint8_t bit = 1; bit <= 28 && preferred_channel == 0; ++bit) {
                if (channels_5g & (uint32_t{1} << bit)) {
                    preferred_channel = BIT_NUMBER_TO_CHANNEL(bit, WIFI_BAND_5G);
                }
            }
#endif
            saved_networks_.push_back(
                {ssid, password, channels_2g, channels_5g, preferred_channel});
        }
    }
    nvs_close(nvs);
    return true;
}

bool WifiModem::SaveNetworks() const {
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open Wi-Fi NVS: %s", esp_err_to_name(err));
        return false;
    }
    for (int i = 0; i < kMaxSavedNetworks; ++i) {
        const std::string ssid_key = IndexedKey("ssid", i);
        const std::string password_key = IndexedKey("password", i);
        const std::string channels_2g_key = IndexedKey("channels", i);
        const std::string channels_5g_key = IndexedKey("channels_5g", i);
        if (i < static_cast<int>(saved_networks_.size())) {
            err = nvs_set_str(nvs, ssid_key.c_str(), saved_networks_[i].ssid.c_str());
            if (err == ESP_OK) {
                err = nvs_set_str(nvs, password_key.c_str(), saved_networks_[i].password.c_str());
            }
            if (err == ESP_OK) {
                err = nvs_set_u16(nvs, channels_2g_key.c_str(),
                                  saved_networks_[i].channels_2g);
            }
            if (err == ESP_OK) {
                err = nvs_set_u32(nvs, channels_5g_key.c_str(),
                                  saved_networks_[i].channels_5g);
            }
        } else {
            nvs_erase_key(nvs, ssid_key.c_str());
            nvs_erase_key(nvs, password_key.c_str());
            nvs_erase_key(nvs, channels_2g_key.c_str());
            nvs_erase_key(nvs, channels_5g_key.c_str());
        }
        if (err != ESP_OK) {
            break;
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save Wi-Fi credentials: %s", esp_err_to_name(err));
    }
    return err == ESP_OK;
}

void WifiModem::AddOrUpdateNetwork(const std::string& ssid, const std::string& password) {
    auto it = std::find_if(saved_networks_.begin(), saved_networks_.end(),
                           [&ssid](const SavedNetwork& item) { return item.ssid == ssid; });
    if (it != saved_networks_.end()) {
        SavedNetwork updated{
            ssid, password, it->channels_2g, it->channels_5g, it->preferred_channel};
        saved_networks_.erase(it);
        saved_networks_.insert(saved_networks_.begin(), std::move(updated));
    } else {
        if (saved_networks_.size() >= kMaxSavedNetworks) {
            saved_networks_.pop_back();
        }
        saved_networks_.insert(saved_networks_.begin(),
                               {ssid, password, 0, 0, 0, {}, false});
    }
}

bool WifiModem::HasSavedSsid() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return !saved_networks_.empty();
}

bool WifiModem::HasSavedChannel() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return std::any_of(saved_networks_.begin(), saved_networks_.end(),
                       [](const SavedNetwork& network) {
                           return HasSupportedChannel(network.channels_2g,
                                                      network.channels_5g);
                       });
}

bool WifiModem::HasSavedSsidInStorage() {
    nvs_handle_t nvs;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &nvs) != ESP_OK) {
        return false;
    }
    bool found = false;
    for (int i = 0; i < kMaxSavedNetworks && !found; ++i) {
        char ssid[33] = {};
        size_t size = sizeof(ssid);
        const auto key = IndexedKey("ssid", i);
        found = nvs_get_str(nvs, key.c_str(), ssid, &size) == ESP_OK && ssid[0] != '\0';
    }
    nvs_close(nvs);
    return found;
}

bool WifiModem::HasSavedChannelInStorage() {
    nvs_handle_t nvs;
    const esp_err_t err = nvs_open(kNvsNamespace, NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        return false;
    }

    bool found = false;
    for (int i = 0; i < kMaxSavedNetworks && !found; ++i) {
        char ssid[33] = {};
        size_t ssid_size = sizeof(ssid);
        const std::string ssid_key = IndexedKey("ssid", i);
        const std::string channels_2g_key = IndexedKey("channels", i);
        const std::string channels_5g_key = IndexedKey("channels_5g", i);
        uint16_t channels_2g = 0;
        uint32_t channels_5g = 0;
        const bool has_ssid = nvs_get_str(nvs, ssid_key.c_str(), ssid, &ssid_size) == ESP_OK &&
                              ssid[0] != '\0';
        if (has_ssid) {
            nvs_get_u16(nvs, channels_2g_key.c_str(), &channels_2g);
            nvs_get_u32(nvs, channels_5g_key.c_str(), &channels_5g);
            found = HasSupportedChannel(channels_2g, channels_5g);
        }
    }
    nvs_close(nvs);
    return found;
}

std::vector<std::string> WifiModem::GetSavedSsids() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::vector<std::string> ssids;
    ssids.reserve(saved_networks_.size());
    for (const auto& network : saved_networks_) {
        ssids.push_back(network.ssid);
    }
    return ssids;
}

bool WifiModem::SaveAndConnect(const std::string& ssid, const std::string& password) {
    if (!initialized_ || ssid.empty() || ssid.size() > 32 || password.size() > 63) {
        return false;
    }
    SavedNetwork network{ssid, password, 0, 0, 0, {}, false};
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // A newly entered credential remains volatile until association and
        // DHCP both succeed. This prevents failed passwords from surviving a
        // reboot merely because the user had not left the failure screen yet.
        pending_save_network_ = network;
        pending_save_on_success_ = true;
    }
    if (ConnectTo(network, true, false)) {
        return true;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (pending_save_on_success_ && pending_save_network_.ssid == ssid) {
        pending_save_on_success_ = false;
        pending_save_network_ = {};
    }
    return false;
}

bool WifiModem::CommitPendingNetworkOnSuccess(
    const std::string& ssid, uint8_t channel) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!pending_save_on_success_ || pending_save_network_.ssid != ssid) {
        return false;
    }

    const auto previous_networks = saved_networks_;
    AddOrUpdateNetwork(pending_save_network_.ssid, pending_save_network_.password);
    auto saved = std::find_if(saved_networks_.begin(), saved_networks_.end(),
                              [&ssid](const SavedNetwork& item) {
                                  return item.ssid == ssid;
                              });
    if (saved != saved_networks_.end()) {
        const uint32_t bit = ChannelBit(channel);
        if (channel >= 1 && channel <= 14) {
            saved->channels_2g |= static_cast<uint16_t>(uint16_t{1} << (channel - 1));
            saved->preferred_channel = channel;
        } else if (bit != 0) {
            saved->channels_5g |= bit;
            saved->preferred_channel = channel;
        }
    }

    if (!SaveNetworks()) {
        saved_networks_ = previous_networks;
        ESP_LOGE(TAG, "Connected to %s but failed to persist its credential", ssid.c_str());
    } else {
        ESP_LOGI(TAG, "Saved Wi-Fi credential after successful connection: %s", ssid.c_str());
    }
    pending_save_on_success_ = false;
    pending_save_network_ = {};
    return true;
}

void WifiModem::RememberConnectedChannel(const std::string& ssid, uint8_t channel) {
    const uint16_t channel_2g_bit = channel >= 1 && channel <= 14
        ? static_cast<uint16_t>(uint16_t{1} << (channel - 1)) : 0;
    const uint32_t channel_5g_bit = channel > 14 ? ChannelBit(channel) : 0;
    if (channel_2g_bit == 0 && channel_5g_bit == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto network = std::find_if(saved_networks_.begin(), saved_networks_.end(),
                                [&ssid](const SavedNetwork& item) {
                                    return item.ssid == ssid;
                                });
    if (network == saved_networks_.end()) {
        return;
    }
    const bool already_saved = channel_2g_bit != 0
        ? (network->channels_2g & channel_2g_bit) != 0
        : (network->channels_5g & channel_5g_bit) != 0;
    if (already_saved && network->preferred_channel == channel) {
        return;
    }
    network->channels_2g |= channel_2g_bit;
    network->channels_5g |= channel_5g_bit;
    network->preferred_channel = channel;
    if (!SaveNetworks()) {
        ESP_LOGW(TAG, "Failed to persist channel %u for %s",
                 static_cast<unsigned>(channel), ssid.c_str());
    } else {
        ESP_LOGI(TAG, "Remembered channel %u for saved Wi-Fi %s",
                 static_cast<unsigned>(channel), ssid.c_str());
    }
}

void WifiModem::RememberVisibleSavedChannels(
    const std::vector<WifiNetworkInfo>& networks) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    bool changed = false;
    for (const auto& visible : networks) {
        const uint16_t channel_2g_bit = visible.channel >= 1 && visible.channel <= 14
            ? static_cast<uint16_t>(uint16_t{1} << (visible.channel - 1)) : 0;
        const uint32_t channel_5g_bit = visible.channel > 14
            ? ChannelBit(visible.channel) : 0;
        if (channel_2g_bit == 0 && channel_5g_bit == 0) continue;
        auto saved = std::find_if(saved_networks_.begin(), saved_networks_.end(),
                                  [&visible](const SavedNetwork& item) {
                                      return item.ssid == visible.ssid;
                                  });
        if (saved == saved_networks_.end()) continue;
        const bool new_channel = channel_2g_bit != 0
            ? (saved->channels_2g & channel_2g_bit) == 0
            : (saved->channels_5g & channel_5g_bit) == 0;
        if (new_channel) {
            saved->channels_2g |= channel_2g_bit;
            saved->channels_5g |= channel_5g_bit;
            if (saved->preferred_channel == 0) saved->preferred_channel = visible.channel;
            changed = true;
        }
    }
    if (changed && !SaveNetworks()) {
        ESP_LOGW(TAG, "Failed to persist channels learned from Wi-Fi scan");
    }
}

bool WifiModem::CancelConnectionAttempt(
    const std::string& ssid, bool forget_network) {
    if (!initialized_ || ssid.empty()) {
        return false;
    }

    bool restart_saved_scan = false;
    bool credentials_saved = true;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const bool targets_current = current_ssid_ == ssid;
        const bool targets_pending = pending_manual_connection_ &&
                                     pending_manual_network_.ssid == ssid;
        const bool targets_staged = pending_save_on_success_ &&
                                    pending_save_network_.ssid == ssid;
        if (!targets_current && !targets_pending && !targets_staged) {
            return false;
        }

        if (forget_network) {
            auto it = std::find_if(
                saved_networks_.begin(), saved_networks_.end(),
                [&ssid](const SavedNetwork& item) { return item.ssid == ssid; });
            if (it != saved_networks_.end()) {
                saved_networks_.erase(it);
                // Keep the in-memory credential removed even if persistence
                // fails: a cancellation must not immediately reconnect to the
                // network the user just left.
                credentials_saved = SaveNetworks();
            }
        }

        current_ssid_.clear();
        ip_address_.clear();
        connected_ = false;
        was_connected_ = false;
        auto_reconnect_enabled_ = true;
        manual_connection_ = false;
        recovering_from_disconnect_ = false;
        connection_attempt_active_ = false;
        current_connection_bssid_pinned_ = false;
        suppress_disconnect_reconnect_ = true;
        pending_manual_connection_ = false;
        pending_manual_attempts_ = 0;
        pending_manual_network_ = {};
        if (targets_staged) {
            pending_save_on_success_ = false;
            pending_save_network_ = {};
        }
        auto_connect_candidates_.clear();
        reconnect_count_ = 0;
        restart_saved_scan = !saved_networks_.empty();
    }

    esp_timer_stop(connect_timer_);
    esp_timer_stop(reconnect_timer_);
    esp_timer_stop(operation_timer_);
    esp_wifi_scan_stop();
    esp_err_t err = esp_wifi_disconnect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_CONNECT) {
        ESP_LOGW(TAG, "Failed to stop cancelled Wi-Fi connection: %s",
                 esp_err_to_name(err));
    }

    if (restart_saved_scan) {
        StartConnection();
    }
    return credentials_saved;
}

bool WifiModem::ConnectSavedSsid(int index) {
    SavedNetwork network;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!initialized_ || index < 0 || index >= static_cast<int>(saved_networks_.size())) {
            return false;
        }
        network = saved_networks_[index];
    }
    // An explicit user action is allowed to spend the extra scan time. Do not
    // reuse a stale or reboot-derived channel hint: compare every visible
    // same-SSID AP and let ESP-IDF connect the strongest one.
    network.preferred_channel = 0;
    network.bssid_set = false;
    return ConnectTo(network, true, false);
}

bool WifiModem::RemoveSavedSsid(int index) {
    bool remove_current = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (index < 0 || index >= static_cast<int>(saved_networks_.size())) {
            return false;
        }

        SavedNetwork removed = saved_networks_[index];
        saved_networks_.erase(saved_networks_.begin() + index);
        if (!SaveNetworks()) {
            saved_networks_.insert(saved_networks_.begin() + index, std::move(removed));
            return false;
        }

        remove_current = removed.ssid == current_ssid_;
        if (remove_current) {
            // Clear the target before esp_wifi_disconnect() posts its event so
            // HandleWifiEvent() cannot reconnect to a credential just removed.
            current_ssid_.clear();
            ip_address_.clear();
            connected_ = false;
            auto_reconnect_enabled_ = false;
            manual_connection_ = false;
            recovering_from_disconnect_ = false;
            connection_attempt_active_ = false;
            current_connection_bssid_pinned_ = false;
            pending_manual_connection_ = false;
            pending_manual_attempts_ = 0;
            auto_connect_candidates_.clear();
            reconnect_count_ = 0;
        }
    }

    if (remove_current) {
        esp_timer_stop(connect_timer_);
        esp_timer_stop(reconnect_timer_);
        esp_timer_stop(operation_timer_);
        esp_err_t err = esp_wifi_disconnect();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to disconnect removed Wi-Fi network: %s",
                     esp_err_to_name(err));
            bool notify_disconnected = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                notify_disconnected = was_connected_;
                was_connected_ = false;
            }
            if (notify_disconnected) {
                NotifyEvent(NetworkModemEvent::Disconnected, "credential removed");
            }
        }
    }
    return true;
}
