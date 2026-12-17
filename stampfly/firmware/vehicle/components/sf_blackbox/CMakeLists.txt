# Black box: records each flight in RAM (25 Hz) and saves it to the storage partition after landing; serves the
# saved flights and takes firmware updates over WiFi (blackbox_http.cpp, hardware only).
idf_component_register(
    SRCS "blackbox.cpp" "blackbox_http.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sf_core sf_state esp_timer spiffs esp_http_server app_update esp_netif esp_wifi
)
