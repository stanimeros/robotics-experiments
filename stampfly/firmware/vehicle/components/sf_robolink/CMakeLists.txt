# RoboLink: the phone app link (docs/robolink-protocol.md). robolink.cpp runs everywhere (also in the SILS);
# robolink_ble.cpp is the Bluetooth side and compiles to nothing unless NimBLE is enabled (sdkconfig.defaults).
idf_component_register(
    SRCS "robolink.cpp" "robolink_ble.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sf_core sf_state sf_blackbox sf_comm esp_timer bt
)
