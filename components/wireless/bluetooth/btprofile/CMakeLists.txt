sdk_add_include_directories(include/bluetooth)
sdk_add_static_library(lib/libbtprofile.a)

# The binary profile calls these across archive members (avdtp/avrcp -> a2dp).
if(CONFIG_BT_A2DP_SOURCE)
    sdk_generate_library(btprofile_status)
    sdk_library_add_sources(player_status.c)
    sdk_add_link_options(-Wl,--wrap=bt_a2dp_set_player_status)
    sdk_add_link_options_ifdef(CONFIG_BT_AVRCP -Wl,--wrap=bt_a2dp_get_player_status)
endif()
