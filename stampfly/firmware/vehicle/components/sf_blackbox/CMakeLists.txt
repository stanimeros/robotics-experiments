# Black box: records each flight at 25 Hz into the blackbox partition; read over the WiFi CLI (`bb`, `bb get <slot>`).
# `ota` (ota.cpp): firmware update over WiFi from the CLI. No web server: it hung on battery boots and took the recorder with it (2026-12-17).
idf_component_register(
    SRCS "blackbox.cpp" "ota.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sf_core sf_state esp_timer spiffs esp_partition app_update lwip
)
