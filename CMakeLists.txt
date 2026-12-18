set(BSP_SRCS
    "src/board.cc"
    "src/common/i2c_device.cc"
    "src/pmic/axp2101.cc"
    "src/pmic/pmic.cc"
    "src/display/epaper_bus.cc"
    "src/display/epaper_driver.cc"
    "src/display/ssd1677_driver.cc"
    "src/display/ssd2677_driver.cc"
    "src/input/button.cc"
)

set(BSP_REQUIRES
    esp_driver_gpio
    esp_driver_i2c
    esp_driver_spi
    esp_timer
    esp_pm
    esp_netif
    esp_event
    espressif__button
)

set(BSP_PRIV_REQUIRES
    nvs_flash
    esp_driver_uart
)

if(CMAKE_BUILD_EARLY_EXPANSION OR CONFIG_MOBEN_BSP_ENABLE_AUDIO)
    list(APPEND BSP_SRCS "src/audio/pdm_microphone.cc")
    list(APPEND BSP_REQUIRES esp_driver_i2s)
endif()

if(CMAKE_BUILD_EARLY_EXPANSION OR CONFIG_MOBEN_BSP_ENABLE_WIFI)
    list(APPEND BSP_SRCS
        "src/network/wifi_modem.cc"
        "src/network/wifi_modem_connection.cc"
        "src/network/wifi_modem_credentials.cc"
        "src/network/wifi_modem_scan.cc"
    )
    list(APPEND BSP_REQUIRES esp_wifi)
endif()

if(CMAKE_BUILD_EARLY_EXPANSION OR CONFIG_MOBEN_BSP_ENABLE_CELLULAR)
    list(APPEND BSP_SRCS
        "src/network/modem_power.cc"
        "src/network/cellular_modem.cc"
    )
    list(APPEND BSP_REQUIRES 78__uart-eth-modem)
endif()

idf_component_register(
    SRCS ${BSP_SRCS}
    INCLUDE_DIRS "include"
    REQUIRES ${BSP_REQUIRES}
    PRIV_REQUIRES ${BSP_PRIV_REQUIRES}
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    target_compile_options(${COMPONENT_LIB} PRIVATE
        -Werror=frame-larger-than=1536
        -Werror=vla
        -Werror=alloca
        $<$<COMPILE_LANG_AND_ID:C,GNU>:-fstack-usage>
        $<$<COMPILE_LANG_AND_ID:CXX,GNU>:-fstack-usage>)
endif()
