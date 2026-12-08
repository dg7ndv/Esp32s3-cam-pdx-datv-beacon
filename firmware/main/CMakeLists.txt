idf_component_register(SRCS "main.c" "rf_s3.c" "sym_player.c" "cam_bench.c" "beacon_cfg.c" "web_ui.c" "dvbs2_enc.c" "s2_test.c" "ts_mux.c" "live_tx.c" "overlay.c" "cam_live.c" "media_store.c" "led_status.c" "chip_temp.c" "rx_s3.c" "s2rx.c" "parrot_pip.c" "subtone_det.c" "tele_audio.c" "tele_cfg.c" "tele_cmd.c" "station_seq.c" "xtal_cal.c" "sd_store.c" "ext_cfg.c" "pdx_time.c" "qso_auto.c"
                       REQUIRES espressif__esp_audio_codec esp_http_server esp_netif esp_driver_gpio esp_partition esp_phy esp_wifi nvs_flash esp_rom esp_timer esp_driver_uart esp_driver_usb_serial_jtag esp_hw_support esp_driver_rmt esp_driver_tsens fatfs sdmmc esp_driver_sdmmc)

# web page compressed with gzip (v1.3.0: 12 languages, ~245 KB -> ~60 KB in the firmware), served with Content-Encoding: gzip
idf_build_get_property(python PYTHON)
set(PAGE_GZ "${CMAKE_CURRENT_BINARY_DIR}/index.html.gz")
add_custom_command(OUTPUT "${PAGE_GZ}"
                   COMMAND "${python}" "${CMAKE_CURRENT_SOURCE_DIR}/web/gzip_page.py"
                           "${CMAKE_CURRENT_SOURCE_DIR}/web/index.html" "${PAGE_GZ}"
                   DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/web/index.html" "${CMAKE_CURRENT_SOURCE_DIR}/web/gzip_page.py"
                   VERBATIM)
add_custom_target(beacon_page_gz DEPENDS "${PAGE_GZ}")
add_dependencies(${COMPONENT_LIB} beacon_page_gz)
target_add_binary_data(${COMPONENT_LIB} "${PAGE_GZ}" BINARY)
