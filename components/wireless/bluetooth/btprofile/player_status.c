#include <stdint.h>

/* libbtprofile.a: avdtp_sep_set_state publishes the transport state before
 * the application can start the stream. Keep the profile's own state intact. */
extern void __real_bt_a2dp_set_player_status(uint8_t status);

__attribute__((weak)) void bt_a2dp_transport_changed(uint8_t status)
{
    (void)status;
}

void __wrap_bt_a2dp_set_player_status(uint8_t status)
{
    __real_bt_a2dp_set_player_status(status);
    bt_a2dp_transport_changed(status);
}

#ifdef CONFIG_BT_AVRCP
/* avrcp_hdl_reg_play_status asks A2DP for the initial notification value.
 * Default to transport state unless the player supplies independent status. */
extern uint8_t __real_bt_a2dp_get_player_status(void);

__attribute__((weak)) uint8_t bt_avrcp_get_playback_status(void)
{
    return __real_bt_a2dp_get_player_status();
}

uint8_t __wrap_bt_a2dp_get_player_status(void)
{
    return bt_avrcp_get_playback_status();
}
#endif
