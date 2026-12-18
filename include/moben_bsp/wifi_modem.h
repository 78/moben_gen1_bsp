/*
 * Wi-Fi Station Driver
 *
 * Lightweight ESP-IDF station-mode wrapper for on-device provisioning flows
 * that do not need a SoftAP or web portal.
 */

#pragma once

#include <array>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include <esp_event.h>
#include <esp_netif.h>
#include <esp_timer.h>

#include "moben_bsp/network_modem.h"

struct WifiModemConfig {
    int connect_timeout_ms = 60000;
    // The top-level policy starts background discovery explicitly. Keeping
    // this false prevents Wi-Fi from running its old five-minute retry loop.
    bool policy_managed = false;
    bool auto_connect_on_initialize = true;
};

struct WifiNetworkInfo {
    std::string ssid;
    int rssi = 0;
    bool secured = true;
    uint8_t channel = 0;
    // BSSID is intentionally transient. It identifies the strongest AP seen
    // in this scan but is never written to the saved credential store.
    std::array<uint8_t, 6> bssid{};
    bool bssid_set = false;
};

class WifiModem : public NetworkModem {
public:
    WifiModem();
    ~WifiModem() override;

    NetworkType GetNetworkType() const override { return NetworkType::WIFI; }
    bool Initialize() override;
    bool Initialize(const WifiModemConfig& config);
    void SetNetworkEventCallback(NetworkModemEventCallback callback) override;
    bool IsInitialized() const override { return initialized_; }
    bool IsNetworkReady() const;

    int GetSignalStrength() override;
    int GetRawSignalValue() override;
    std::string GetDeviceId() const override;
    std::string GetNetworkId() const override;
    std::string GetNetworkProvider() override;
    std::string GetModuleRevision() const override;
    bool SetPowerLevel(ModemPowerSaveLevel level) override;
    void Reboot() override;

    bool HasSavedSsid() const;
    bool HasSavedChannel() const;
    static bool HasSavedChannelInStorage();
    static bool HasSavedSsidInStorage();
    void ScanNetworks(std::function<void(std::vector<WifiNetworkInfo>)> callback);
    // Listen only on channels learned from successful saved-network
    // connections. This scan sends no probe requests and never falls back to
    // an all-channel scan.
    void DiscoverSavedNetworksPassive(
        std::function<void(std::vector<WifiNetworkInfo>)> callback);
    void CancelBackgroundDiscovery();
    std::vector<std::string> GetSavedSsids() const;
    bool SaveAndConnect(const std::string& ssid, const std::string& password);
    bool CancelConnectionAttempt(const std::string& ssid, bool forget_network);
    bool ConnectSavedSsid(int index);
    bool RemoveSavedSsid(int index);

    std::string GetSsid() const;
    int GetRssi() const;
    int GetChannel() const;
    std::string GetIpAddress() const;
    std::string GetMacAddress() const;
    esp_netif_t* GetNetif() const { return station_netif_; }
    void SetRoutePriority(int priority);

    const WifiModemConfig& GetConfig() const { return config_; }

private:
    struct SavedNetwork {
        std::string ssid;
        std::string password;
        uint16_t channels_2g = 0;
        uint32_t channels_5g = 0;
        uint8_t preferred_channel = 0;
        std::array<uint8_t, 6> bssid{};
        bool bssid_set = false;
    };

    static void WifiEventHandler(void* arg, esp_event_base_t event_base,
                                 int32_t event_id, void* event_data);
    static void IpEventHandler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data);
    static void OnConnectTimeoutCallback(void* arg);
    static void OnReconnectCallback(void* arg);
    static void OnOperationRetryCallback(void* arg);

    void HandleWifiEvent(int32_t event_id, void* event_data);
    void HandleGotIp(void* event_data);
    void HandleScanDone(void* event_data);
    void StartConnection();
    void StartScan(bool auto_connect,
                   std::function<void(std::vector<WifiNetworkInfo>)> callback = nullptr,
                   bool passive_saved_channels = false);
    void TryStartScan();
    void FinishScanFailure(esp_err_t error);
    void HandleAutoScanResults(const std::vector<WifiNetworkInfo>& networks);
    bool ConnectNextAutoCandidate();
    bool ConnectTo(const SavedNetwork& network, bool restart_timeout, bool automatic);
    esp_err_t StartConnectionNow(
        const SavedNetwork& network, bool restart_timeout, bool automatic);
    bool RetryWithoutPinnedBssid();
    bool QueueManualConnection(const SavedNetwork& network);
    void TryStartPendingManualConnection();
    void ScheduleOperationRetry();
    void ScheduleReconnect();
    void NotifyEvent(NetworkModemEvent event, const std::string& data = "");

    bool LoadSavedNetworks();
    bool SaveNetworks() const;
    void AddOrUpdateNetwork(const std::string& ssid, const std::string& password);
    bool CommitPendingNetworkOnSuccess(const std::string& ssid, uint8_t channel);
    void RememberConnectedChannel(const std::string& ssid, uint8_t channel);
    void RememberVisibleSavedChannels(const std::vector<WifiNetworkInfo>& networks);

    WifiModemConfig config_;
    bool initialized_ = false;
    bool wifi_driver_initialized_ = false;
    bool wifi_started_ = false;
    bool connected_ = false;
    bool was_connected_ = false;
    bool shutting_down_ = false;
    bool auto_reconnect_enabled_ = true;
    bool manual_connection_ = false;
    bool connection_attempt_active_ = false;
    bool recovering_from_disconnect_ = false;
    bool suppress_disconnect_reconnect_ = false;
    bool current_connection_bssid_pinned_ = false;
    bool pending_manual_connection_ = false;
    int pending_manual_attempts_ = 0;
    int reconnect_count_ = 0;
    uint64_t scan_retry_delay_us_ = 0;

    esp_netif_t* station_netif_ = nullptr;
    esp_event_handler_instance_t wifi_event_instance_ = nullptr;
    esp_event_handler_instance_t ip_event_instance_ = nullptr;
    esp_timer_handle_t connect_timer_ = nullptr;
    esp_timer_handle_t reconnect_timer_ = nullptr;
    esp_timer_handle_t operation_timer_ = nullptr;

    mutable std::mutex state_mutex_;
    std::vector<SavedNetwork> saved_networks_;
    std::vector<SavedNetwork> auto_connect_candidates_;
    SavedNetwork pending_manual_network_;
    SavedNetwork pending_save_network_;
    bool pending_save_on_success_ = false;
    std::string current_ssid_;
    std::string ip_address_;

    NetworkModemEventCallback event_callback_;
    std::function<void(std::vector<WifiNetworkInfo>)> scan_callback_;
    std::mutex scan_callback_mutex_;
    bool scan_in_progress_ = false;
    bool auto_connect_scan_requested_ = false;
    bool passive_saved_scan_requested_ = false;
    bool scan_waiting_for_idle_ = false;
    int scan_start_attempts_ = 0;
    std::vector<uint8_t> scan_channels_;
    size_t scan_channel_index_ = 0;
    std::vector<WifiNetworkInfo> accumulated_scan_results_;
};
