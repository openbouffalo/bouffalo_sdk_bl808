#ifndef __BL_HCI_WRAPPER_H__
#define __BL_HCI_WRAPPER_H__

#include "net/buf.h"
#include "bluetooth.h"

typedef enum {
  DATA_TYPE_COMMAND = 1,
  DATA_TYPE_ACL     = 2,
  DATA_TYPE_SCO     = 3,
  DATA_TYPE_EVENT   = 4
} serial_data_type_t;

uint8_t bl_onchiphci_interface_init(void);
void bl_onchiphci_interface_deinit(void);
void bl_trigger_queued_msg(void);
/* Override to signal recovery after loss of ACL data or a required event.
 * Called from the controller or RX buffer release path; must not block. */
void bl_hci_report_rx_loss(void);
/* Optional observer of HCI command completions. The buffer is borrowed only
 * for this call; do not block or submit commands from the controller task. */
void bl_hci_command_complete(uint16_t opcode, const uint8_t *data, uint8_t bytes);
#ifdef CONFIG_BT_A2DP_SOURCE
/* SBC packet starts accepted by the controller since boot, modulo 2^32.
 * This does not indicate delivery to the sink. */
uint32_t bl_hci_get_sbc_packets(void);
#endif
int bl_onchiphci_send_2_controller(struct net_buf *buf);

#endif //__BL_CONTROLLER_H__