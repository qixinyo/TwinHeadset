set(SOURCES
    "main.cc"
    "audio/call/call_audio.cc"
    "audio/call/call_downlink.cc"
    "audio/call/call_uplink.cc"
    "audio/call/local_ringtone.cc"
    "audio/codecs/audio_codec.cc"
    "audio/codecs/audio_codec_type.cc"
    "audio/codecs/audio_i2c_bus.cc"
    "audio/codecs/es7243e_audio_codec.cc"
    "audio/codecs/es8311_audio_codec.cc"
    "audio/codecs/es8374_audio_codec.cc"
    "audio/codecs/es8388_audio_codec.cc"
    "audio/codecs/es8389_audio_codec.cc"
    "audio/codecs/i2s_rx_overflow.cc"
    "audio/codecs/no_audio_codec.cc"
    "audio/io/audio_input.cc"
    "audio/io/audio_output.cc"
    "audio/playback/audio_playback.cc"
    "audio/processing/audio_resampler.cc"
    "audio/processing/msbc_codec.cc"
    "audio/prompt/audio_prompt.cc"
    "boards/board.cc"
    "bt_sink/bt_sink.cc"
    "bt_sink/bt_gap.cc"
    "bt_sink/bt_a2dp_sink.cc"
    "bt_sink/bt_avrcp.cc"
    "bt_sink/bt_hf_client.cc"
    "bt_sink/bt_control.cc"
)

set(INCLUDE_DIRS
    "."
    "boards"
    "bt_sink"
)

set(BOARD_DIR "")

if(CONFIG_BOARD_TYPE_ESP32_LYRAT_MINI)
    set(BOARD_DIR "esp32-lyrat-mini")
endif()

# Kconfig values are empty during the early CMake expansion pass.
if(CMAKE_BUILD_EARLY_EXPANSION AND NOT BOARD_DIR)
    set(BOARD_DIR "esp32-lyrat-mini")
endif()

if(NOT CMAKE_BUILD_EARLY_EXPANSION AND NOT BOARD_DIR)
    message(FATAL_ERROR "未选择开发板。请在 menuconfig 中打开 TwinA2DPSink -> Target Board。")
endif()

file(GLOB BOARD_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD_DIR}/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD_DIR}/*.cc
    ${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD_DIR}/*.c
)
list(APPEND SOURCES ${BOARD_SOURCES})
list(APPEND INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD_DIR})

idf_component_register(
    SRCS ${SOURCES}
    INCLUDE_DIRS ${INCLUDE_DIRS}
    EMBED_FILES
        assets/pairing_code_prefix.ogg
        assets/bt_connected.ogg
        assets/bt_disconnected.ogg
        assets/0.ogg
        assets/1.ogg
        assets/2.ogg
        assets/3.ogg
        assets/4.ogg
        assets/5.ogg
        assets/6.ogg
        assets/7.ogg
        assets/8.ogg
        assets/9.ogg
    PRIV_REQUIRES
        esp_adc
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_i2s
        esp_driver_dac
        esp_ringbuf
        bt
        nvs_flash
        esp_timer
        esp_codec_dev
        esp_audio_codec
    WHOLE_ARCHIVE
)

# The resampler runs for every output sample, so optimize it in debug builds too.
set_source_files_properties(audio/processing/audio_resampler.cc
    PROPERTIES COMPILE_OPTIONS "-O2")

# bt_gap.cc observes raw HCI events by wrapping the VHCI callback registration.
# The other three keep this device slave on every link; see "Stay slave" there.
target_link_options(${COMPONENT_LIB} INTERFACE
    "-Wl,--wrap=esp_vhci_host_register_callback"
    "-Wl,--wrap=btsnd_hcic_accept_conn"
    "-Wl,--wrap=BTM_SwitchRole"
    "-Wl,--wrap=bta_av_link_role_ok")
