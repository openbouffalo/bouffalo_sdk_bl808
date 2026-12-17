/*****************************************************************************************
*
* @file bl_hci_wrapper.c
*
* @brief Bouffalo Lab hci wrapper functions
*
* Copyright (C) Bouffalo Lab 2018
*
* History: 2018-08 crealted by llgong @ Shanghai
*
*****************************************************************************************/

#include <string.h>
#include <bt_log.h>
#include "hci_host.h"
#include "bl_hci_wrapper.h"
#include "hci_driver.h"
#include <bt_errno.h>
#include <hci_err.h>
#include "byteorder.h"
#include "hci_onchip.h"
#include <FreeRTOS.h>
#include <queue.h>

/* Only ordinary events can wait for an RX buffer. HCI parameter lengths
 * are one octet (Core Vol 4, Part E, 5.4.4). */
#define PENDING_EVENT_COUNT 10U
#if defined(CONFIG_BT_BREDR)
/* Keep room for a page completion and disconnect per ACL even if the
 * ordinary deferred-event backlog is saturated. Preserve their RX order. */
#define LINK_EVENT_RESERVE (2U * CONFIG_BT_MAX_CONN)
#else
#define LINK_EVENT_RESERVE 0U
#endif
#define PENDING_CAPACITY (PENDING_EVENT_COUNT + LINK_EVENT_RESERVE)
static struct pending_event {
    uint8_t code;
    uint8_t len;
    uint8_t param[UINT8_MAX];
} pending[PENDING_CAPACITY];
static unsigned int pending_head, pending_count;
static bool draining;

extern struct k_fifo recv_fifo;
#if defined(BFLB_BLE_NOTIFY_ADV_DISCARDED)
extern void ble_controller_notify_adv_discarded(uint8_t *adv_bd_addr, uint8_t adv_type);
#endif

__attribute__((weak)) void bl_hci_report_rx_loss(void)
{
}

__attribute__((weak)) void bl_hci_command_complete(uint16_t opcode, const uint8_t *data, uint8_t bytes)
{
    (void)opcode;
    (void)data;
    (void)bytes;
}

#ifdef CONFIG_BT_A2DP_SOURCE
static uint32_t sbc_packets;

uint32_t bl_hci_get_sbc_packets(void)
{
    return __atomic_load_n(&sbc_packets, __ATOMIC_RELAXED);
}

/* libbtprofile.a sends RTP v2 payload type 96, a one-byte A2DP SBC media
 * header and the SBC syncword. Only count the first ACL fragment. */
static bool is_sbc_packet(const bl_hci_acl_data_tx *acl)
{
    const unsigned int l2cap_header_bytes = 4;
    const unsigned int rtp_header_bytes = 12;
    if (!acl->buffer || (acl->pb_bc_flag & 3U) == BT_ACL_CONT || acl->len < l2cap_header_bytes + rtp_header_bytes + 2U) {
        return false;
    }
    const uint8_t *rtp = acl->buffer + l2cap_header_bytes;
    return rtp[0] == 0x80 && rtp[1] == 96 && rtp[rtp_header_bytes + 1] == 0x9c;
}
#endif

int bl_onchiphci_send_2_controller(struct net_buf *buf)
{
    uint16_t opcode;
    uint16_t dest_id = 0x00;
    uint8_t buf_type;
    uint8_t pkt_type;
    hci_pkt_struct pkt;

    buf_type = bt_buf_get_type(buf);
    switch(buf_type)
    {
        case BT_BUF_CMD:
        {
            struct bt_hci_cmd_hdr *chdr;

            if(buf->len < sizeof(struct bt_hci_cmd_hdr))
            {
                return -EINVAL;
            }

            chdr = (void *)buf->data;

            if(buf->len < chdr->param_len)
            {
                return -EINVAL;
            }

            pkt_type = BT_HCI_CMD;
            opcode = sys_le16_to_cpu(chdr->opcode);
            //move buf to the payload
            net_buf_pull(buf, sizeof(struct bt_hci_cmd_hdr));
            pkt.p.hci_cmd.opcode = opcode;
            pkt.p.hci_cmd.param_len = chdr->param_len;
            pkt.p.hci_cmd.params = buf->data;
		
            break;
        }

        case BT_BUF_ACL_OUT:
        {
            struct bt_hci_acl_hdr *acl;
            //connhandle +l2cap field
            uint16_t connhdl_l2cf, tlt_len;

            if(buf->len < sizeof(struct bt_hci_acl_hdr))
            {
                return -EINVAL;
            }
		
            pkt_type = BT_HCI_ACL_DATA;
            acl = (void *)buf->data;
            tlt_len = sys_le16_to_cpu(acl->len);
            connhdl_l2cf = sys_le16_to_cpu(acl->handle);
            //move buf to the payload
            net_buf_pull(buf, sizeof(struct bt_hci_acl_hdr));

            if(buf->len < tlt_len)
            {
                return -EINVAL;
            }

            //get connection_handle
            dest_id = bt_acl_handle(connhdl_l2cf);
            pkt.p.acl_data.conhdl = dest_id;
            pkt.p.acl_data.pb_bc_flag = bt_acl_flags(connhdl_l2cf);
            pkt.p.acl_data.len = tlt_len;
            pkt.p.acl_data.buffer = (uint8_t *)buf->data;

            break;
        }
	
        default:
            return -EINVAL;
    }

#ifdef CONFIG_BT_A2DP_SOURCE
    /* Inspect the payload before handing ownership to the controller. */
    bool media = pkt_type == BT_HCI_ACL_DATA && is_sbc_packet(&pkt.p.acl_data);
#endif
    int result = bt_onchiphci_send(pkt_type, dest_id, &pkt);
#ifdef CONFIG_BT_A2DP_SOURCE
    if (!result && media) {
        __atomic_fetch_add(&sbc_packets, 1U, __ATOMIC_RELAXED);
    }
#endif
    return result;
}

static void drop_rx(struct net_buf *buf, bool discardable)
{
    if (buf) {
        net_buf_unref(buf);
    }
    if (!discardable) {
        bl_hci_report_rx_loss();
    }
}

/* bl_port.c implements k_fifo_put with portMAX_DELAY and an assertion.
 * The on-chip driver receives pointers to single, unfragmented net_bufs. */
static void submit_rx(struct net_buf *buf, bool discardable)
{
    if (bt_buf_get_type(buf) == BT_BUF_EVT && bt_hci_evt_is_prio(buf->data[0])) {
        bt_recv_prio(buf);
    } else if (!recv_fifo._queue.hdl || xQueueSend(recv_fifo._queue.hdl, &buf, 0) != pdPASS) {
        drop_rx(buf, discardable);
    }
}

/* Check and take under the same port critical section as the event drain.
 * bt_buf_get_rx_avail_cnt counts only the shared HCI RX pool. */
static struct net_buf *get_unreserved_rx(enum bt_buf_type type)
{
#if defined(CONFIG_BT_HCI_ACL_FLOW_CONTROL)
    if (type == BT_BUF_ACL_IN) {
        return bt_buf_get_rx(type, K_NO_WAIT);
    }
#endif
    struct net_buf *buf = NULL;
    unsigned int key = irq_lock();
    if (!pending_count && !draining && bt_buf_get_rx_avail_cnt() > CONFIG_BT_RX_BUF_RSV_COUNT) {
        buf = bt_buf_get_rx(type, K_NO_WAIT);
    }
    irq_unlock(key);
    return buf;
}

#if defined(CONFIG_BT_CONN)
/* The controller task owns the scratch buffer. The controller copies before
 * returning a length, even if the configured host buffer is smaller. */
#if defined(CONFIG_BT_BREDR)
#define MAX_ACL_PAYLOAD_BYTES 1021U /* Core Vol 2, Part B, 3-DH5 */
#else
#define MAX_ACL_PAYLOAD_BYTES 251U /* Core Vol 6, Part B, LE Data Length Extension */
#endif
static uint8_t acl_packet[BT_HCI_ACL_HDR_SIZE + MAX_ACL_PAYLOAD_BYTES];

static void receive_acl(uint8_t *param)
{
    /* This consumes the EM descriptor and needs the header preceding param.
     * Always call once on the original message, even when the pool is full. */
#if defined(BL808) && defined(CONFIG_BT_BREDR)
    /* Pine64 hci_build_acl_data copies the descriptor length before returning
     * it. Consume invalid descriptors with a zero payload to free EM safely. */
    uint8_t *length = param + offsetof(struct bt_hci_acl_hdr, len);
    if (sys_get_le16(length) > MAX_ACL_PAYLOAD_BYTES) {
        sys_put_le16(0, length);
        bt_onchiphci_handle_rx_acl(param, acl_packet);
        bl_hci_report_rx_loss();
        return;
    }
#endif
    uint16_t len = bt_onchiphci_handle_rx_acl(param, acl_packet);
    if (len < BT_HCI_ACL_HDR_SIZE || len > sizeof(acl_packet) || len > CONFIG_BT_RX_BUF_LEN ||
        sys_get_le16(acl_packet + offsetof(struct bt_hci_acl_hdr, len)) != len - BT_HCI_ACL_HDR_SIZE) {
        bl_hci_report_rx_loss();
        return;
    }

    struct net_buf *buf = get_unreserved_rx(BT_BUF_ACL_IN);
    if (!buf || net_buf_tailroom(buf) < len) {
        drop_rx(buf, false);
        return;
    }
    bt_buf_set_rx_adv(buf, false);
    net_buf_add_mem(buf, acl_packet, len);
    submit_rx(buf, false);
}
#endif

static void receive_command_event(uint8_t type, uint16_t opcode, uint8_t *param, uint8_t len)
{
    bool complete = type == BT_HCI_CMD_CMP_EVT;
    /* A malformed command response must still retire the outstanding
     * command and return its single credit. Synthesize failure, not success. */
    struct net_buf *buf = bt_buf_get_cmd_complete(K_NO_WAIT);
    unsigned int size = complete ? BT_HCI_EVT_CC_PARAM_OFFSET + len : BT_HCI_CSEVT_LEN;
    uint8_t failure = BT_HCI_ERR_UNSPECIFIED;
    if (!buf || net_buf_tailroom(buf) < BT_HCI_CSEVT_LEN) {
        drop_rx(buf, false);
        return;
    }
    if (!param || !len || (complete && len > UINT8_MAX - BT_HCI_CCEVT_HDR_PARLEN) || net_buf_tailroom(buf) < size) {
        bl_hci_report_rx_loss();
        complete = false;
        param = &failure;
        size = BT_HCI_CSEVT_LEN;
    }
    bt_buf_set_rx_adv(buf, false);
    net_buf_add_u8(buf, complete ? BT_HCI_EVT_CMD_COMPLETE : BT_HCI_EVT_CMD_STATUS);
    net_buf_add_u8(buf, size - BT_HCI_EVT_HDR_SIZE);
    if (!complete) {
        net_buf_add_u8(buf, param[0]);
    }
    net_buf_add_u8(buf, 1); /* One HCI command credit. */
    net_buf_add_le16(buf, opcode);
    if (complete) {
        bl_hci_command_complete(opcode, param, len);
        net_buf_add_mem(buf, param, len);
    }
    bt_recv_prio(buf);
}

static bool copy_event(struct net_buf *buf, uint8_t code, const uint8_t *param, uint8_t len)
{
    if (net_buf_tailroom(buf) < sizeof(struct bt_hci_evt_hdr) + len) {
        return false;
    }
    bt_buf_set_rx_adv(buf, code == BT_HCI_EVT_LE_META_EVENT && len && param[0] == BT_HCI_EVT_LE_ADVERTISING_REPORT);
    net_buf_add_u8(buf, code);
    net_buf_add_u8(buf, len);
    if (len) {
        net_buf_add_mem(buf, param, len);
    }
    return true;
}

void bl_trigger_queued_msg(void)
{
    /* net_buf_unref calls back here, including on failed delivery. Keep a
     * single consumer, but never call the host or loss hook under this lock. */
    unsigned int key = irq_lock();
    if (draining || !pending_count) {
        irq_unlock(key);
        return;
    }
    draining = true;
    while (pending_count) {
        struct net_buf *buf = bt_buf_get_rx(BT_BUF_EVT, K_NO_WAIT);
        if (!buf) {
            break;
        }
        struct pending_event *event = &pending[pending_head];
        bool copied = copy_event(buf, event->code, event->param, event->len);
        memset(event->param, 0, event->len);
        pending_head = (pending_head + 1) % PENDING_CAPACITY;
        pending_count--;
        irq_unlock(key);
        if (copied) {
            submit_rx(buf, false);
        } else {
            drop_rx(buf, false);
        }
        key = irq_lock();
    }
    draining = false;
    irq_unlock(key);
}

/* Return a buffer for immediate delivery, or NULL after deferral or loss.
 * Publish the slot before a concurrent buffer release can run the drain. */
static struct net_buf *get_event_or_defer(uint8_t code, const uint8_t *param, uint8_t len)
{
    unsigned int key = irq_lock();
    if (!pending_count && !draining) {
        struct net_buf *buf = bt_buf_get_rx(BT_BUF_EVT, K_NO_WAIT);
        if (buf) {
            irq_unlock(key);
            return buf;
        }
    }
    bool link_event = code == BT_HCI_EVT_CONN_COMPLETE || code == BT_HCI_EVT_DISCONN_COMPLETE;
    if (pending_count >= (link_event ? PENDING_CAPACITY : PENDING_EVENT_COUNT)) {
        irq_unlock(key);
        bl_hci_report_rx_loss();
        return NULL;
    }
    struct pending_event *event = &pending[(pending_head + pending_count) % PENDING_CAPACITY];
    event->code = code;
    event->len = len;
    if (len) {
        memcpy(event->param, param, len);
    }
    pending_count++;
    irq_unlock(key);
    return NULL;
}

static void bl_onchiphci_rx_packet_handler(uint8_t pkt_type, uint16_t src_id, uint8_t *param, uint8_t param_len)
{
    uint8_t code;
    bool discardable = false;
#if defined(BL808) && defined(CONFIG_BT_BREDR)
    /* The Pine64 controller's debug event uses the host's synchronous-data slot. */
    if (pkt_type > BT_HCI_EVT) {
        return;
    }
#endif
    if (!param && pkt_type != BT_HCI_CMD_CMP_EVT && pkt_type != BT_HCI_CMD_STAT_EVT &&
        (param_len || pkt_type != BT_HCI_EVT)) {
        bl_hci_report_rx_loss();
        return;
    }

    switch (pkt_type) {
#if defined(CONFIG_BT_CONN)
    case BT_HCI_ACL_DATA:
        receive_acl(param);
        return;
#endif
    case BT_HCI_CMD_CMP_EVT:
    case BT_HCI_CMD_STAT_EVT:
        receive_command_event(pkt_type, src_id, param, param_len);
        return;
    case BT_HCI_LE_EVT:
        if (!param_len) {
            bl_hci_report_rx_loss();
            return;
        }
        code = BT_HCI_EVT_LE_META_EVENT;
        discardable = param[0] == BT_HCI_EVT_LE_ADVERTISING_REPORT ||
                      param[0] == BT_HCI_EVT_LE_DIRECT_ADV_REPORT ||
                      param[0] == BT_HCI_EVT_LE_EXT_ADVERTISING_REPORT;
        break;
    case BT_HCI_EVT:
        code = src_id;
#if defined(BFLB_BLE_NOT_ALLOCATE_RX_NETBUF_FOR_NUM_OF_COMPLETED_PKTS_EVT)
        if (code == BT_HCI_EVT_NUM_COMPLETED_PACKETS) {
            extern void hci_num_completed_packets(struct bt_hci_evt_num_completed_packets *evt);
            struct bt_hci_evt_num_completed_packets *evt = (void *)param;
            if (param_len < sizeof(*evt) || param_len < sizeof(*evt) + evt->num_handles * sizeof(evt->h[0])) {
                bl_hci_report_rx_loss();
                return;
            }
            hci_num_completed_packets(evt);
            return;
        }
#endif
        discardable = code == BT_HCI_EVT_INQUIRY_RESULT_WITH_RSSI || code == BT_HCI_EVT_EXTENDED_INQUIRY_RESULT;
        break;
#if !defined(BL702) && !defined(BL602)
    case BT_HCI_DBG_EVT:
        code = BT_HCI_EVT_VENDOR;
        discardable = true;
        break;
#endif
    default:
        return;
    }

    struct net_buf *buf = discardable ? get_unreserved_rx(BT_BUF_EVT) : get_event_or_defer(code, param, param_len);
    if (!buf) {
#if defined(BFLB_BLE_NOTIFY_ADV_DISCARDED)
        if (code == BT_HCI_EVT_LE_META_EVENT && param_len >= 4 + sizeof(bt_addr_t) &&
            param[0] == BT_HCI_EVT_LE_ADVERTISING_REPORT) {
            ble_controller_notify_adv_discarded(&param[4], param[2]);
        }
#endif
        return;
    }
    if (copy_event(buf, code, param, param_len)) {
        submit_rx(buf, discardable);
    } else {
        drop_rx(buf, discardable);
    }
}

uint8_t bl_onchiphci_interface_init(void)
{
    return bt_onchiphci_interface_init(bl_onchiphci_rx_packet_handler);
}

void bl_onchiphci_interface_deinit(void)
{
    unsigned int key = irq_lock();
    memset(pending, 0, sizeof(pending));
    pending_head = 0;
    pending_count = 0;
    irq_unlock(key);
}
