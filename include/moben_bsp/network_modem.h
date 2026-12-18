/*
 * Network Modem Abstract Interface
 * 
 * Provides a common interface for different network modems (4G, Wi-Fi, etc.)
 * This allows the application to switch between network types dynamically.
 * Pure event-driven design.
 */

#pragma once

#include <string>
#include <functional>

// Modem power save level (independent of any transport library)
enum class ModemPowerSaveLevel {
    kLowPower,
    kBalanced,
    kPerformance,
};

// Network type enumeration
enum class NetworkType {
    NONE,
    WIFI,
    CELLULAR_4G,
};

// Network modem events - unified event type for all modems
enum class NetworkModemEvent {
    Connecting,         // Network is connecting/searching
    Connected,          // Network connected successfully
    Disconnected,       // Network disconnected
    
    // 4G-specific non-error events
    FlightModeReady,    // 4G only: modem in flight mode, IMEI/ICCID/Revision are available
    RfTestReady,        // 4G only: RF lab test mode sequence completed
    RegistrationLost,   // 4G only: CEREG reports not registered/unknown
    PlmnSearchFallback, // 4G only: app-managed search unsupported, modem default is active

    // Error events
    ErrorNoSim,         // No SIM card detected (4G only)
    ErrorRegistrationDenied,  // Network registration denied
    ErrorTimeout,       // Connection timeout
    ErrorInitFailed,    // Modem initialization failed
};

// Network event callback with optional message data
using NetworkModemEventCallback = std::function<void(NetworkModemEvent event, const std::string& data)>;

/**
 * NetworkModem - Abstract interface for network modems
 * 
 * This interface defines common operations for network connectivity
 * across different network types (Wi-Fi, 4G, etc.)
 * 
 * Pure event-driven design:
 * - No blocking wait methods
 * - All state changes reported via SetNetworkEventCallback
 */
class NetworkModem {
public:
    virtual ~NetworkModem() = default;

    /**
     * Get the network type
     * @return Network type (WIFI, CELLULAR_4G, etc.)
     */
    virtual NetworkType GetNetworkType() const = 0;

    /**
     * Initialize the modem
     * @return true if initialization successful, false otherwise
     */
    virtual bool Initialize() = 0;

    /**
     * Set unified event callback for all modem events
     * @param callback Function to call when events occur
     */
    virtual void SetNetworkEventCallback(NetworkModemEventCallback callback) = 0;

    /**
     * Check if modem is initialized
     * @return true if initialized, false otherwise
     */
    virtual bool IsInitialized() const = 0;

    /**
     * Get signal strength (normalized to 0-100)
     * For 4G: CSQ converted to percentage
     * For Wi-Fi: RSSI converted to percentage
     * @return Signal strength percentage (0-100), -1 for unknown
     */
    virtual int GetSignalStrength() = 0;

    /**
     * Get raw signal value
     * For 4G: CSQ value (0-31, 99 for unknown)
     * For Wi-Fi: RSSI value (dBm)
     * @return Raw signal value
     */
    virtual int GetRawSignalValue() = 0;

    /**
     * Get device identifier
     * For 4G: IMEI
     * For Wi-Fi: MAC address
     * @return Device identifier string
     */
    virtual std::string GetDeviceId() const = 0;

    /**
     * Get network identifier
     * For 4G: ICCID
     * For Wi-Fi: Connected SSID
     * @return Network identifier string
     */
    virtual std::string GetNetworkId() const = 0;

    /**
     * Get network provider/carrier name
     * For 4G: Carrier name (e.g., "China Mobile")
     * For Wi-Fi: SSID
     * @return Network provider name
     */
    virtual std::string GetNetworkProvider() = 0;

    /**
     * Get module/driver version or revision
     * @return Version/revision string
     */
    virtual std::string GetModuleRevision() const = 0;

    /**
     * Set power save level
     * @param level Power save level (kLowPower, kBalanced, kPerformance)
     * @return true if successful, false otherwise
     */
    virtual bool SetPowerLevel(ModemPowerSaveLevel level) = 0;

    /**
     * Reboot the modem
     */
    virtual void Reboot() = 0;
};
