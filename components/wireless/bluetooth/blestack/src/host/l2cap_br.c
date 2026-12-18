/* l2cap_br.c - L2CAP BREDR oriented handling */

/*
 * Copyright (c) 2016 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr.h>
#include <string.h>
#include <bt_errno.h>
#include <atomic.h>
#include <byteorder.h>
#include <util.h>
#include <FreeRTOS.h>
#include <queue.h>
#include <task.h>

#include <hci_host.h>
#include <bluetooth.h>
#include <conn.h>
#include <hci_driver.h>

#define BT_DBG_ENABLED IS_ENABLED(CONFIG_BT_DEBUG_L2CAP)
#define LOG_MODULE_NAME bt_l2cap_br
#include "bt_log.h"

#include "hci_core.h"
#include "conn_internal.h"
#include "l2cap_internal.h"
#if defined(BFLB_BLE) && !defined(CONFIG_BT_HOST_HCI_TL)
#include "bl_hci_wrapper.h"
#endif
#include "sdp.h"
#include "a2dp.h"
#include "hfp_hf.h"
#include "spp.h"
#include "avctp.h"
#include "avrcp.h"
#include "rfcomm.h"

#define BR_CHAN(_ch) CONTAINER_OF(_ch, struct bt_l2cap_br_chan, chan)
#define BR_CHAN_RTX(_w) CONTAINER_OF(_w, struct bt_l2cap_br_chan, chan.rtx_work)

#define L2CAP_BR_PSM_START	0x0001
#define L2CAP_BR_PSM_END	0xffff

#define L2CAP_BR_CID_DYN_START	0x0040
#define L2CAP_BR_CID_DYN_END	0xffff
#define L2CAP_BR_CID_IS_DYN(_cid) \
	(_cid >= L2CAP_BR_CID_DYN_START && _cid <= L2CAP_BR_CID_DYN_END)

#define L2CAP_BR_MIN_MTU	48
#define L2CAP_BR_DEFAULT_MTU	672
#define L2CAP_BR_CONF_CONTINUATION	BIT(0)

#define L2CAP_BR_PSM_SDP	0x0001

#define L2CAP_BR_SIG_ALLOC_TIMEOUT	K_MSEC(20)
#define L2CAP_BR_INFO_TIMEOUT		K_SECONDS(4)
#define L2CAP_BR_CFG_TIMEOUT		K_SECONDS(4)
#define L2CAP_BR_DISCONN_TIMEOUT	K_SECONDS(1)
#define L2CAP_BR_CONN_TIMEOUT		K_SECONDS(40)

/*
 * L2CAP extended feature mask:
 * BR/EDR fixed channel support enabled
 */
#define L2CAP_FEAT_FIXED_CHAN_MASK	0x00000080

enum {
	/* Connection oriented channels flags */
	L2CAP_FLAG_CONN_LCONF_DONE,	/* local config accepted by remote */
	L2CAP_FLAG_CONN_RCONF_DONE,	/* remote config accepted by local */
	L2CAP_FLAG_CONN_ACCEPTOR,	/* getting incoming connection req */
	L2CAP_FLAG_CONN_PENDING,	/* outgoing request awaiting security */

	/* Signaling channel flags */
	L2CAP_FLAG_SIG_INFO_PENDING,	/* retrieving remote l2cap info */
	L2CAP_FLAG_SIG_INFO_DONE,	/* remote l2cap info is done */

	/* fixed channels flags */
	L2CAP_FLAG_FIXED_CONNECTED,		/* fixed connected */

	L2CAP_FLAG_CONF_MTU_PENDING,	/* MTU in an earlier config fragment */
	L2CAP_FLAG_CONN_REQ_SENT,	/* awaiting a matching connection response */
};

static sys_slist_t br_servers;
static uint8_t ident;
#if defined(BFLB_BR_DISABLE_STATIC_CHANNEL)
static sys_slist_t br_channels;
#endif

/* Pool for outgoing BR/EDR signaling packets, min MTU is 48 */
#if !defined(BFLB_DYNAMIC_ALLOC_MEM)
NET_BUF_POOL_FIXED_DEFINE(br_sig_pool, CONFIG_BT_MAX_CONN,
			  BT_L2CAP_BUF_SIZE(L2CAP_BR_MIN_MTU), NULL);
#else
struct net_buf_pool br_sig_pool;
#endif

/* BR/EDR L2CAP signalling channel specific context */
struct bt_l2cap_br {
	/* The channel this context is associated with */
	struct bt_l2cap_br_chan	chan;
	uint8_t			info_ident;
	uint8_t			info_fixed_chan;
	uint32_t			info_feat_mask;
};

static struct bt_l2cap_br bt_l2cap_br_pool[CONFIG_BT_MAX_CONN];

struct bt_l2cap_chan *bt_l2cap_br_lookup_rx_cid(struct bt_conn *conn,
						uint16_t cid)
{
	struct bt_l2cap_chan *chan;

	SYS_SLIST_FOR_EACH_CONTAINER(&conn->channels, chan, node) {
		if (BR_CHAN(chan)->rx.cid == cid) {
			return chan;
		}
	}

	return NULL;
}

struct bt_l2cap_chan *bt_l2cap_br_lookup_tx_cid(struct bt_conn *conn,
						uint16_t cid)
{
	struct bt_l2cap_chan *chan;

	SYS_SLIST_FOR_EACH_CONTAINER(&conn->channels, chan, node) {
		if (BR_CHAN(chan)->tx.cid == cid) {
			return chan;
		}
	}

	return NULL;
}

static struct bt_l2cap_br_chan*
l2cap_br_chan_alloc_cid(struct bt_conn *conn, struct bt_l2cap_chan *chan)
{
	struct bt_l2cap_br_chan *ch = BR_CHAN(chan);
	uint16_t cid;

	/*
	 * No action needed if there's already a CID allocated, e.g. in
	 * the case of a fixed channel.
	 */
	if (ch->rx.cid > 0) {
		return ch;
	}

	/*
	 * L2CAP_BR_CID_DYN_END is 0xffff so we don't check against it since
	 * cid is uint16_t, just check against uint16_t overflow
	 */
	for (cid = L2CAP_BR_CID_DYN_START; cid; cid++) {
		if (!bt_l2cap_br_lookup_rx_cid(conn, cid)) {
			ch->rx.cid = cid;
			return ch;
		}
	}

	return NULL;
}

/* Check list ownership as well as conn: removal precedes the disconnected
 * callback, which runs with chan->conn still set. Caller holds the lock.
 */
static bool l2cap_br_attached(struct bt_conn *conn, struct bt_l2cap_chan *chan,
			      uint16_t scid)
{
	return conn && conn->type == BT_CONN_TYPE_BR &&
	       conn->state == BT_CONN_CONNECTED &&
	       bt_l2cap_br_lookup_rx_cid(conn, scid) == chan && chan->conn == conn;
}

static void l2cap_br_chan_cleanup(struct bt_l2cap_chan *chan)
{
	taskENTER_CRITICAL();
	if (!l2cap_br_attached(chan->conn, chan, BR_CHAN(chan)->rx.cid)) {
		taskEXIT_CRITICAL();
		return;
	}
	bt_l2cap_chan_remove(chan->conn, chan);
	taskEXIT_CRITICAL();
	bt_l2cap_chan_del(chan);
}

static void l2cap_br_chan_destroy(struct bt_l2cap_chan *chan)
{
	BT_DBG("chan %p cid 0x%04x", BR_CHAN(chan), BR_CHAN(chan)->rx.cid);

	/* Cancel ongoing work */
	k_delayed_work_cancel(&chan->rtx_work);

	atomic_clear(BR_CHAN(chan)->flags);
}

static void l2cap_br_rtx_timeout(struct k_work *work)
{
	struct bt_l2cap_br_chan *chan = BR_CHAN_RTX(work);

	BT_WARN("chan %p timeout", chan);

	if (chan->rx.cid == BT_L2CAP_CID_BR_SIG) {
		BT_DBG("Skip BR/EDR signalling channel ");
		atomic_clear_bit(chan->flags, L2CAP_FLAG_SIG_INFO_PENDING);
		return;
	}

	BT_DBG("chan %p %s scid 0x%04x", chan,
	       bt_l2cap_chan_state_str(chan->chan.state),
	       chan->rx.cid);

	switch (chan->chan.state) {
	case BT_L2CAP_CONFIG:
		if (bt_l2cap_br_chan_disconnect(&chan->chan) == -ENOBUFS) {
			l2cap_br_chan_cleanup(&chan->chan);
		}
		break;
	case BT_L2CAP_DISCONNECT:
	case BT_L2CAP_CONNECT:
		l2cap_br_chan_cleanup(&chan->chan);
		break;
	default:
		break;
	}
}

static bool l2cap_br_chan_add_locked(struct bt_conn *conn, struct bt_l2cap_chan *chan,
				     bt_l2cap_chan_destroy_t destroy)
{
	if (conn->state != BT_CONN_CONNECTED ||
	    !l2cap_br_chan_alloc_cid(conn, chan)) {
		return false;
	}
	bt_l2cap_chan_add(conn, chan, destroy);
	return true;
}

static bool l2cap_br_chan_add(struct bt_conn *conn, struct bt_l2cap_chan *chan,
			      bt_l2cap_chan_destroy_t destroy)
{
	/* xTimerCreate allocates memory; initialise before taking the lock. */
	k_delayed_work_init(&chan->rtx_work, l2cap_br_rtx_timeout);
	taskENTER_CRITICAL();
	bool added = l2cap_br_chan_add_locked(conn, chan, destroy);
	taskEXIT_CRITICAL();
	if (!added) {
		k_delayed_work_del_timer(&chan->rtx_work);
	}
	return added;
}

static struct net_buf *l2cap_br_alloc_sig(bool optional)
{
	struct net_buf *buf;

	/* Optional probes may fail locally but must never block media or be
	 * mistaken for missing HCI data. Check before any wait for the pool.
	 */
	buf = bt_l2cap_create_pdu_timeout(&br_sig_pool, 0,
					  optional ? K_NO_WAIT : L2CAP_BR_SIG_ALLOC_TIMEOUT);
#if defined(BFLB_BLE) && !defined(CONFIG_BT_HOST_HCI_TL)
	if (!buf && !optional) {
		bl_hci_report_rx_loss();
	}
#endif
	return buf;
}

static struct net_buf *l2cap_br_alloc_sig_for(const struct bt_l2cap_chan *chan)
{
	return l2cap_br_alloc_sig(chan && atomic_test_bit(chan->status, BT_L2CAP_STATUS_OPTIONAL));
}

static uint8_t l2cap_br_get_ident(void)
{
	uint8_t id;

	taskENTER_CRITICAL();
	ident++;
	/* handle integer overflow (0 is not valid) */
	if (!ident) {
		ident++;
	}

	id = ident;
	taskEXIT_CRITICAL();
	return id;
}

static void l2cap_br_chan_send_req(struct bt_l2cap_br_chan *chan,
				   struct net_buf *buf, s32_t timeout)
{
	/* BLUETOOTH SPECIFICATION Version 4.2 [Vol 3, Part A] page 126:
	 *
	 * The value of this timer is implementation-dependent but the minimum
	 * initial value is 1 second and the maximum initial value is 60
	 * seconds. One RTX timer shall exist for each outstanding signaling
	 * request, including each Echo Request. The timer disappears on the
	 * final expiration, when the response is received, or the physical
	 * link is lost.
	 */
	k_delayed_work_submit(&chan->chan.rtx_work, timeout);

	bt_l2cap_send(chan->chan.conn, BT_L2CAP_CID_BR_SIG, buf);
}

static void l2cap_br_get_info(struct bt_l2cap_br *l2cap, uint16_t info_type)
{
	struct bt_l2cap_info_req *info;
	struct net_buf *buf;
	struct bt_l2cap_sig_hdr *hdr;

	BT_DBG("info type %u", info_type);

	if (atomic_test_bit(l2cap->chan.flags, L2CAP_FLAG_SIG_INFO_PENDING)) {
		return;
	}

	switch (info_type) {
	case BT_L2CAP_INFO_FEAT_MASK:
	case BT_L2CAP_INFO_FIXED_CHAN:
		break;
	default:
		BT_WARN("Unsupported info type %u", info_type);
		return;
	}

	buf = l2cap_br_alloc_sig_for(NULL);
	if (!buf) {
		l2cap->info_ident = 0U;
		return;
	}

	atomic_set_bit(l2cap->chan.flags, L2CAP_FLAG_SIG_INFO_PENDING);
	l2cap->info_ident = l2cap_br_get_ident();

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_INFO_REQ;
	hdr->ident = l2cap->info_ident;
	hdr->len = sys_cpu_to_le16(sizeof(*info));

	info = net_buf_add(buf, sizeof(*info));
	info->type = sys_cpu_to_le16(info_type);

	l2cap_br_chan_send_req(&l2cap->chan, buf, L2CAP_BR_INFO_TIMEOUT);
}

static void connect_fixed_channel(struct bt_l2cap_br_chan *chan)
{
	if (atomic_test_and_set_bit(chan->flags, L2CAP_FLAG_FIXED_CONNECTED)) {
		return;
	}

	if (chan->chan.ops && chan->chan.ops->connected) {
		chan->chan.ops->connected(&chan->chan);
	}
}

static void connect_optional_fixed_channels(struct bt_l2cap_br *l2cap)
{
	/* can be change to loop if more BR/EDR fixed channels are added */
	if (l2cap->info_fixed_chan & BIT(BT_L2CAP_CID_BR_SMP)) {
		struct bt_l2cap_chan *chan;

		chan = bt_l2cap_br_lookup_rx_cid(l2cap->chan.chan.conn,
						 BT_L2CAP_CID_BR_SMP);
		if (chan) {
			connect_fixed_channel(BR_CHAN(chan));
		}
	}
}

static int l2cap_br_info_rsp(struct bt_l2cap_br *l2cap, uint8_t ident,
			     struct net_buf *buf)
{
	struct bt_l2cap_info_rsp *rsp;
	uint16_t type, result;
	int err = 0;

	if (atomic_test_bit(l2cap->chan.flags, L2CAP_FLAG_SIG_INFO_DONE)) {
		return 0;
	}

	if (buf->len < sizeof(*rsp)) {
		BT_ERR("Too small info rsp packet size");
		return -EINVAL;
	}

	if (ident != l2cap->info_ident) {
		BT_WARN("Idents mismatch");
		return -EINVAL;
	}

	rsp = net_buf_pull_mem(buf, sizeof(*rsp));
	result = sys_le16_to_cpu(rsp->result);
	type = sys_le16_to_cpu(rsp->type);

	/* Core Vol 3, Part A, 4.11: the fixed channel mask is 8 octets,
	 * even though only the first octet is used here.
	 */
	if (result == BT_L2CAP_INFO_SUCCESS) {
		if ((type == BT_L2CAP_INFO_FEAT_MASK && buf->len != sizeof(uint32_t)) ||
		    (type == BT_L2CAP_INFO_FIXED_CHAN && buf->len != sizeof(uint64_t))) {
			BT_ERR("Invalid info rsp data length %u", buf->len);
			return -EINVAL;
		}
	} else if (buf->len) {
		BT_ERR("Unexpected data in unsuccessful info rsp");
		return -EINVAL;
	}

	if (atomic_test_and_clear_bit(l2cap->chan.flags,
				      L2CAP_FLAG_SIG_INFO_PENDING)) {
		/*
		 * Release RTX timer since got the response & there's pending
		 * command request.
		 */
		k_delayed_work_cancel(&l2cap->chan.chan.rtx_work);
	}

	if (result != BT_L2CAP_INFO_SUCCESS) {
		BT_WARN("Result unsuccessful");
		err = -EINVAL;
		goto done;
	}

	switch (type) {
	case BT_L2CAP_INFO_FEAT_MASK:
		l2cap->info_feat_mask = net_buf_pull_le32(buf);
		BT_DBG("remote info mask 0x%08x", l2cap->info_feat_mask);

		if (!(l2cap->info_feat_mask & L2CAP_FEAT_FIXED_CHAN_MASK)) {
			break;
		}

		l2cap_br_get_info(l2cap, BT_L2CAP_INFO_FIXED_CHAN);
		return 0;
	case BT_L2CAP_INFO_FIXED_CHAN:
		l2cap->info_fixed_chan = net_buf_pull_u8(buf);
		BT_DBG("remote fixed channel mask 0x%02x",
		       l2cap->info_fixed_chan);

		connect_optional_fixed_channels(l2cap);

		break;
	default:
		BT_WARN("type 0x%04x unsupported", type);
		err = -EINVAL;
		break;
	}
done:
	atomic_set_bit(l2cap->chan.flags, L2CAP_FLAG_SIG_INFO_DONE);
	l2cap->info_ident = 0U;
	return err;
}

static uint8_t get_fixed_channels_mask(void)
{
	uint8_t mask = 0U;

	#if defined(BFLB_BR_DISABLE_STATIC_CHANNEL)
	struct bt_l2cap_br_fixed_chan *fchan;
	SYS_SLIST_FOR_EACH_CONTAINER(&br_channels, fchan, node) {
	#else
	/* this needs to be enhanced if AMP Test Manager support is added */
	Z_STRUCT_SECTION_FOREACH(bt_l2cap_br_fixed_chan, fchan) {
	#endif
		mask |= BIT(fchan->cid);
	}

	return mask;
}

static int l2cap_br_info_req(struct bt_l2cap_br *l2cap, uint8_t ident,
			     struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_info_req *req = (void *)buf->data;
	struct bt_l2cap_info_rsp *rsp;
	struct net_buf *rsp_buf;
	struct bt_l2cap_sig_hdr *hdr_info;
	uint16_t type;

	if (buf->len != sizeof(*req)) {
		BT_ERR("Invalid info req packet size");
		return -EINVAL;
	}

	rsp_buf = l2cap_br_alloc_sig_for(NULL);
	if (!rsp_buf) {
		return -ENOBUFS;
	}

	type = sys_le16_to_cpu(req->type);
	BT_DBG("type 0x%04x", type);

	hdr_info = net_buf_add(rsp_buf, sizeof(*hdr_info));
	hdr_info->code = BT_L2CAP_INFO_RSP;
	hdr_info->ident = ident;

	rsp = net_buf_add(rsp_buf, sizeof(*rsp));

	switch (type) {
	case BT_L2CAP_INFO_FEAT_MASK:
		rsp->type = sys_cpu_to_le16(BT_L2CAP_INFO_FEAT_MASK);
		rsp->result = sys_cpu_to_le16(BT_L2CAP_INFO_SUCCESS);
		net_buf_add_le32(rsp_buf, L2CAP_FEAT_FIXED_CHAN_MASK);
		hdr_info->len = sys_cpu_to_le16(sizeof(*rsp) + sizeof(uint32_t));
		break;
	case BT_L2CAP_INFO_FIXED_CHAN:
		rsp->type = sys_cpu_to_le16(BT_L2CAP_INFO_FIXED_CHAN);
		rsp->result = sys_cpu_to_le16(BT_L2CAP_INFO_SUCCESS);
		/* fixed channel mask protocol data is 8 octets wide */
		(void)memset(net_buf_add(rsp_buf, 8), 0, 8);
		rsp->data[0] = get_fixed_channels_mask();

		hdr_info->len = sys_cpu_to_le16(sizeof(*rsp) + 8);
		break;
	default:
		rsp->type = req->type;
		rsp->result = sys_cpu_to_le16(BT_L2CAP_INFO_NOTSUPP);
		hdr_info->len = sys_cpu_to_le16(sizeof(*rsp));
		break;
	}

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, rsp_buf);

	return 0;
}

void bt_l2cap_br_connected(struct bt_conn *conn)
{
	struct bt_l2cap_chan *chan;

	#if defined(BFLB_BR_DISABLE_STATIC_CHANNEL)
	struct bt_l2cap_br_fixed_chan *fchan;
	SYS_SLIST_FOR_EACH_CONTAINER(&br_channels, fchan, node) {
	#else
	Z_STRUCT_SECTION_FOREACH(bt_l2cap_br_fixed_chan, fchan) {
	#endif
		struct bt_l2cap_br_chan *ch;

		if (!fchan->accept) {
			continue;
		}

		if (fchan->accept(conn, &chan) < 0) {
			continue;
		}

		ch = BR_CHAN(chan);

		ch->rx.cid = fchan->cid;
		ch->tx.cid = fchan->cid;

		if (!l2cap_br_chan_add(conn, chan, NULL)) {
			return;
		}

		/*
		 * other fixed channels will be connected after Information
		 * Response is received
		 */
		if (fchan->cid == BT_L2CAP_CID_BR_SIG) {
			struct bt_l2cap_br *sig_ch;

			connect_fixed_channel(ch);

			/* reset l2cap signaling channel identifier */
			ident = 0;
			sig_ch = CONTAINER_OF(ch, struct bt_l2cap_br, chan);
			l2cap_br_get_info(sig_ch, BT_L2CAP_INFO_FEAT_MASK);
		}
	}
}

static struct bt_l2cap_server *l2cap_br_server_lookup_psm(uint16_t psm)
{
	struct bt_l2cap_server *server;

	SYS_SLIST_FOR_EACH_CONTAINER(&br_servers, server, node) {
		if (server->psm == psm) {
			return server;
		}
	}

	return NULL;
}

static void l2cap_br_conf_add_mtu(struct net_buf *buf, const uint16_t mtu)
{
	net_buf_add_u8(buf, BT_L2CAP_CONF_OPT_MTU);
	net_buf_add_u8(buf, sizeof(mtu));
	net_buf_add_le16(buf, mtu);
}

static int l2cap_br_conf(struct bt_l2cap_chan *chan)
{
	struct bt_l2cap_sig_hdr *hdr;
	struct bt_l2cap_conf_req *conf;
	struct net_buf *buf;

	buf = l2cap_br_alloc_sig_for(chan);
	if (!buf) {
		return -ENOBUFS;
	}

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_CONF_REQ;
	hdr->ident = l2cap_br_get_ident();
	conf = net_buf_add(buf, sizeof(*conf));
	(void)memset(conf, 0, sizeof(*conf));

	conf->dcid = sys_cpu_to_le16(BR_CHAN(chan)->tx.cid);
	/*
	 * Add MTU option if app set non default BR/EDR L2CAP MTU,
	 * otherwise sent empty configuration data meaning default MTU
	 * to be used.
	 */
	if (BR_CHAN(chan)->rx.mtu != L2CAP_BR_DEFAULT_MTU) {
		l2cap_br_conf_add_mtu(buf, BR_CHAN(chan)->rx.mtu);
	}

	hdr->len = sys_cpu_to_le16(buf->len - sizeof(*hdr));

	/*
	 * TODO:
	 * might be needed to start tracking number of configuration iterations
	 * on both directions
	 */
	bt_l2cap_chan_set_state(chan, BT_L2CAP_CONFIG);
	l2cap_br_chan_send_req(BR_CHAN(chan), buf, L2CAP_BR_CFG_TIMEOUT);
	return 0;
}

enum l2cap_br_conn_security_result {
	L2CAP_CONN_SECURITY_PASSED,
	L2CAP_CONN_SECURITY_REJECT,
	L2CAP_CONN_SECURITY_PENDING
};

static bt_security_t l2cap_br_required_security(struct bt_conn *conn, bt_security_t level)
{
	/* GAP Security Mode 4 requires encryption for non-SDP services on SSP peers. */
	return level == BT_SECURITY_L1 && BT_FEAT_HOST_SSP(conn->br.features) ?
		BT_SECURITY_L2 : level;
}

static enum l2cap_br_conn_security_result
l2cap_br_conn_security(struct bt_conn *conn, bt_security_t level)
{
	/* SDP at L0 and legacy peers at L1 need no link key. */
	if (level < BT_SECURITY_L2) {
		return L2CAP_CONN_SECURITY_PASSED;
	}

	/* The HCI command can sleep past channel teardown. Only use the pinned ACL. */
	if (bt_conn_set_security(conn, level)) {
		return L2CAP_CONN_SECURITY_REJECT;
	}
	return conn->sec_level >= level ? L2CAP_CONN_SECURITY_PASSED :
		L2CAP_CONN_SECURITY_PENDING;
}

static int l2cap_br_send_conn_rsp(struct bt_conn *conn, uint16_t scid,
				  uint16_t dcid, uint8_t ident, uint16_t result)
{
	struct net_buf *buf;
	struct bt_l2cap_conn_rsp *rsp;
	struct bt_l2cap_sig_hdr *hdr;

	buf = l2cap_br_alloc_sig_for(NULL);
	if (!buf) {
		return -ENOBUFS;
	}

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_CONN_RSP;
	hdr->ident = ident;
	hdr->len = sys_cpu_to_le16(sizeof(*rsp));

	rsp = net_buf_add(buf, sizeof(*rsp));
	rsp->dcid = sys_cpu_to_le16(dcid);
	rsp->scid = sys_cpu_to_le16(scid);
	rsp->result = sys_cpu_to_le16(result);

	if (result == BT_L2CAP_BR_PENDING) {
		rsp->status = sys_cpu_to_le16(BT_L2CAP_CS_AUTHEN_PEND);
	} else {
		rsp->status = sys_cpu_to_le16(BT_L2CAP_CS_NO_INFO);
	}

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, buf);
	return 0;
}

static int l2cap_br_conn_req_reply(struct bt_l2cap_chan *chan, uint16_t result)
{
	int err;

	err = l2cap_br_send_conn_rsp(chan->conn, BR_CHAN(chan)->tx.cid,
				     BR_CHAN(chan)->rx.cid, chan->ident, result);
	/* A pending response and its final response share an identifier. */
	if (err || result != BT_L2CAP_BR_PENDING) {
		chan->ident = 0U;
	}
	if (err || result != BT_L2CAP_BR_SUCCESS) {
		return err;
	}

	return l2cap_br_conf(chan);
}

static void l2cap_br_conn_req(struct bt_l2cap_br *l2cap, uint8_t ident,
			      struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_chan *chan;
	struct bt_l2cap_server *server;
	struct bt_l2cap_conn_req *req = (void *)buf->data;
	uint16_t psm, scid, result;

	if (buf->len != sizeof(*req)) {
		BT_ERR("Invalid L2CAP conn req packet size");
		return;
	}

	psm = sys_le16_to_cpu(req->psm);
	scid = sys_le16_to_cpu(req->scid);

	BT_DBG("psm 0x%02x scid 0x%04x", psm, scid);

	/* Check if there is a server registered */
	server = l2cap_br_server_lookup_psm(psm);
	if (!server) {
		result = BT_L2CAP_BR_ERR_PSM_NOT_SUPP;
		goto no_chan;
	}

	/*
	 * Report security violation for non SDP channel without encryption when
	 * remote supports SSP.
	 */
	if (server->sec_level != BT_SECURITY_L0 &&
	    BT_FEAT_HOST_SSP(conn->br.features) && !conn->encrypt) {
		result = BT_L2CAP_BR_ERR_SEC_BLOCK;
		goto no_chan;
	}

	if (!L2CAP_BR_CID_IS_DYN(scid)) {
		result = BT_L2CAP_BR_ERR_INVALID_SCID;
		goto no_chan;
	}

	chan = bt_l2cap_br_lookup_tx_cid(conn, scid);
	if (chan) {
		/*
		 * we have a chan here but this is due to SCID being already in
		 * use so it is not channel we are suppose to pass to
		 * l2cap_br_conn_req_reply as wrong DCID would be used
		 */
		result = BT_L2CAP_BR_ERR_SCID_IN_USE;
		goto no_chan;
	}

	/*
	 * Request server to accept the new connection and allocate the
	 * channel. If no free channels available for PSM server reply with
	 * proper result and quit since chan pointer is uninitialized then.
	 */
	if (server->accept(conn, &chan) < 0) {
		result = BT_L2CAP_BR_ERR_NO_RESOURCES;
		goto no_chan;
	}

	chan->required_sec_level = l2cap_br_required_security(conn, server->sec_level);

	if (!l2cap_br_chan_add(conn, chan, l2cap_br_chan_destroy)) {
		result = BT_L2CAP_BR_ERR_NO_RESOURCES;
		goto no_chan;
	}
	BR_CHAN(chan)->tx.cid = scid;
	chan->ident = ident;
	bt_l2cap_chan_set_state(chan, BT_L2CAP_CONNECT);
	atomic_set_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_ACCEPTOR);

	/* Disable fragmentation of l2cap rx pdu */
	BR_CHAN(chan)->rx.mtu = MIN(BR_CHAN(chan)->rx.mtu,
				    CONFIG_BT_L2CAP_RX_MTU);

	switch (l2cap_br_conn_security(conn, chan->required_sec_level)) {
	case L2CAP_CONN_SECURITY_PENDING:
		result = BT_L2CAP_BR_PENDING;
		/* TODO: auth timeout */
		break;
	case L2CAP_CONN_SECURITY_PASSED:
		result = BT_L2CAP_BR_SUCCESS;
		break;
	case L2CAP_CONN_SECURITY_REJECT:
	default:
		result = BT_L2CAP_BR_ERR_SEC_BLOCK;
		break;
	}
	/* Reply on connection request as acceptor */
	if (l2cap_br_conn_req_reply(chan, result)) {
		l2cap_br_chan_cleanup(chan);
	}

	/* Disconnect link when security rules were violated */
	if (result == BT_L2CAP_BR_ERR_SEC_BLOCK) {
		if (conn->type == BT_CONN_TYPE_BR) {
			extern void bt_keys_link_key_clear_addr(const bt_addr_t *addr);
			bt_keys_link_key_clear_addr(&conn->br.dst);
		}
		bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL);
	}
	return;

no_chan:
	l2cap_br_send_conn_rsp(conn, scid, 0, ident, result);
	if (result == BT_L2CAP_BR_ERR_SEC_BLOCK)
	{
		#if DISABLE_BREDR_INVALID_ENC_KEY_TEST
		bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL);
		#endif
	}
}

struct l2cap_br_conf_opts {
	const uint8_t *mtu;
	const struct bt_l2cap_conf_opt *unknown;
};

/* Validate the entire option list before applying any channel changes. */
static bool l2cap_br_parse_conf_opts(struct net_buf *buf,
				     struct l2cap_br_conf_opts *opts)
{
	while (buf->len) {
		const struct bt_l2cap_conf_opt *opt;

		if (buf->len < sizeof(*opt)) {
			BT_ERR("Truncated L2CAP option header");
			return false;
		}

		opt = net_buf_pull_mem(buf, sizeof(*opt));
		if (buf->len < opt->len) {
			BT_ERR("Received too short option data");
			return false;
		}

		if ((opt->type & BT_L2CAP_CONF_MASK) == BT_L2CAP_CONF_OPT_MTU) {
			/* Core 4.2 [Vol 3, Part A, 5.1] */
			if (opt->len != sizeof(uint16_t) || opts->mtu) {
				BT_ERR("Invalid or duplicate MTU option");
				return false;
			}
			opts->mtu = buf->data;
		} else if (!(opt->type & BT_L2CAP_CONF_HINT) && !opts->unknown) {
			opts->unknown = opt;
		}

		net_buf_pull(buf, opt->len);
	}

	return true;
}

static void l2cap_br_conf_rsp(struct bt_l2cap_br *l2cap, uint8_t ident,
			      uint16_t len, struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_chan *chan;
	struct bt_l2cap_conf_rsp *rsp;
	struct l2cap_br_conf_opts opts = { 0 };
	uint16_t scid, result;

	if (len < sizeof(*rsp)) {
		BT_ERR("Too small L2CAP conf rsp packet size");
		return;
	}

	rsp = net_buf_pull_mem(buf, sizeof(*rsp));
	scid = sys_le16_to_cpu(rsp->scid);
	result = sys_le16_to_cpu(rsp->result);

	BT_DBG("scid 0x%04x flags 0x%02x result 0x%02x len %u", scid, sys_le16_to_cpu(rsp->flags),
		result, buf->len);

	/* Core Vol 3, Part A, 4.5: a continuation is not the final
	 * response. Keep RTX armed and do not complete configuration.
	 */
	if ((sys_le16_to_cpu(rsp->flags) & L2CAP_BR_CONF_CONTINUATION) ||
	    !l2cap_br_parse_conf_opts(buf, &opts)) {
		return;
	}

	chan = bt_l2cap_br_lookup_rx_cid(conn, scid);
	if (!chan || !L2CAP_BR_CID_IS_DYN(scid)) {
		BT_ERR("channel mismatch!");
		return;
	}

	/* A successful response alone does not finish bidirectional
	 * configuration. Keep RTX armed until the peer configures too. */
	switch (result) {
	case BT_L2CAP_CONF_PENDING:
		return;
	case BT_L2CAP_CONF_SUCCESS:
		atomic_set_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_LCONF_DONE);

		if (chan->state == BT_L2CAP_CONFIG &&
		    atomic_test_bit(BR_CHAN(chan)->flags,
				    L2CAP_FLAG_CONN_RCONF_DONE)) {
			BT_DBG("scid 0x%04x rx MTU %u dcid 0x%04x tx MTU %u",
			       BR_CHAN(chan)->rx.cid, BR_CHAN(chan)->rx.mtu,
			       BR_CHAN(chan)->tx.cid, BR_CHAN(chan)->tx.mtu);

			k_delayed_work_cancel(&chan->rtx_work);
			bt_l2cap_chan_set_state(chan, BT_L2CAP_CONNECTED);
			if (chan->ops && chan->ops->connected) {
				chan->ops->connected(chan);
			}
		}
		break;
	default:
		/* currently disconnect channel on non success result */
		if (bt_l2cap_chan_disconnect(chan) == -ENOBUFS) {
			l2cap_br_chan_cleanup(chan);
		}
		break;
	}
}

int bt_l2cap_br_server_register(struct bt_l2cap_server *server)
{
	if (server->psm < L2CAP_BR_PSM_START || !server->accept) {
		return -EINVAL;
	}

	/* PSM must be odd and lsb of upper byte must be 0 */
	if ((server->psm & 0x0101) != 0x0001) {
		return -EINVAL;
	}

	if (server->sec_level > BT_SECURITY_L4) {
		return -EINVAL;
	} else if (server->sec_level == BT_SECURITY_L0 &&
		   server->psm != L2CAP_BR_PSM_SDP) {
		server->sec_level = BT_SECURITY_L1;
	}

	/* Check if given PSM is already in use */
	if (l2cap_br_server_lookup_psm(server->psm)) {
		BT_DBG("PSM already registered");
		return -EADDRINUSE;
	}

	BT_DBG("PSM 0x%04x", server->psm);

	sys_slist_append(&br_servers, &server->node);

	return 0;
}

static void l2cap_br_send_reject(struct bt_conn *conn, uint8_t ident,
				 uint16_t reason, void *data, uint8_t data_len)
{
	struct bt_l2cap_cmd_reject *rej;
	struct bt_l2cap_sig_hdr *hdr;
	struct net_buf *buf;

	buf = l2cap_br_alloc_sig_for(NULL);
	if (!buf) {
		return;
	}

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_CMD_REJECT;
	hdr->ident = ident;
	hdr->len = sys_cpu_to_le16(sizeof(*rej) + data_len);

	rej = net_buf_add(buf, sizeof(*rej));
	rej->reason = sys_cpu_to_le16(reason);

	/*
	 * optional data if available must be already in little-endian format
	 * made by caller.and be compliant with Core 4.2 [Vol 3, Part A, 4.1,
	 * table 4.4]
	 */
	if (data) {
		net_buf_add_mem(buf, data, data_len);
	}

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, buf);
}

static void l2cap_br_conf_req(struct bt_l2cap_br *l2cap, uint8_t ident,
			      uint16_t len, struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_chan *chan;
	struct bt_l2cap_conf_req *req;
	struct bt_l2cap_sig_hdr *hdr;
	struct bt_l2cap_conf_rsp *rsp;
	struct l2cap_br_conf_opts opts = { 0 };
	uint16_t flags, dcid, result = BT_L2CAP_CONF_SUCCESS;
	uint16_t mtu = L2CAP_BR_DEFAULT_MTU;

	if (len < sizeof(*req)) {
		BT_ERR("Too small L2CAP conf req packet size");
		return;
	}

	req = net_buf_pull_mem(buf, sizeof(*req));
	flags = sys_le16_to_cpu(req->flags);
	dcid = sys_le16_to_cpu(req->dcid);

	BT_DBG("dcid 0x%04x flags 0x%02x len %u", dcid, flags, buf->len);

	chan = bt_l2cap_br_lookup_rx_cid(conn, dcid);
	if (!chan || !L2CAP_BR_CID_IS_DYN(dcid)) {
		BT_ERR("rx channel mismatch!");
		struct bt_l2cap_cmd_reject_cid_data data = {.scid = req->dcid,
							    .dcid = 0,
							   };

		l2cap_br_send_reject(conn, ident, BT_L2CAP_REJ_INVALID_CID,
				     &data, sizeof(data));
		return;
	}

	if (!l2cap_br_parse_conf_opts(buf, &opts) ||
	    (opts.mtu && atomic_test_bit(BR_CHAN(chan)->flags,
					 L2CAP_FLAG_CONF_MTU_PENDING))) {
		result = BT_L2CAP_CONF_REJECT;
	} else if (opts.unknown) {
		BT_DBG("option %u not handled", opts.unknown->type);
		result = BT_L2CAP_CONF_UNKNOWN_OPTIONS;
	} else if (opts.mtu) {
		mtu = sys_get_le16(opts.mtu);
		if (mtu < L2CAP_BR_MIN_MTU) {
			BT_DBG("tx MTU %u invalid", mtu);
			result = BT_L2CAP_CONF_UNACCEPT;
		}
	}

	buf = l2cap_br_alloc_sig_for(chan);
	if (!buf) {
		/* The peer may already have answered our request and stopped RTX. */
		if (chan->state == BT_L2CAP_CONFIG) {
			l2cap_br_chan_cleanup(chan);
		}
		return;
	}

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_CONF_RSP;
	hdr->ident = ident;
	rsp = net_buf_add(buf, sizeof(*rsp));
	(void)memset(rsp, 0, sizeof(*rsp));

	rsp->scid = sys_cpu_to_le16(BR_CHAN(chan)->tx.cid);
	rsp->flags = sys_cpu_to_le16(flags & L2CAP_BR_CONF_CONTINUATION);

	if (result == BT_L2CAP_CONF_UNACCEPT) {
		l2cap_br_conf_add_mtu(buf, L2CAP_BR_MIN_MTU);
	} else if (result == BT_L2CAP_CONF_UNKNOWN_OPTIONS) {
		size_t opt_len = sizeof(*opts.unknown) + opts.unknown->len;

		if (opt_len > net_buf_tailroom(buf)) {
			BT_WARN("L2CAP option too large for config response");
			result = BT_L2CAP_CONF_REJECT;
		} else {
			net_buf_add_mem(buf, opts.unknown, opt_len);
		}
	}

	rsp->result = sys_cpu_to_le16(result);
	hdr->len = sys_cpu_to_le16(buf->len - sizeof(*hdr));

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, buf);

	if (result != BT_L2CAP_CONF_SUCCESS) {
		atomic_clear_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONF_MTU_PENDING);
		return;
	}

	/* Options can span multiple requests. A final empty or hint-only
	 * fragment must not overwrite an MTU from an earlier fragment.
	 */
	if (flags & L2CAP_BR_CONF_CONTINUATION) {
		if (opts.mtu) {
			BR_CHAN(chan)->tx.mtu = mtu;
			atomic_set_bit(BR_CHAN(chan)->flags,
				       L2CAP_FLAG_CONF_MTU_PENDING);
		}
		return;
	}

	if (!atomic_test_and_clear_bit(BR_CHAN(chan)->flags,
				       L2CAP_FLAG_CONF_MTU_PENDING)) {
		BR_CHAN(chan)->tx.mtu = mtu;
	}
	BT_DBG("tx MTU %u", BR_CHAN(chan)->tx.mtu);
	atomic_set_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_RCONF_DONE);

	if (atomic_test_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_LCONF_DONE) &&
	    chan->state == BT_L2CAP_CONFIG) {
		BT_DBG("scid 0x%04x rx MTU %u dcid 0x%04x tx MTU %u",
		       BR_CHAN(chan)->rx.cid, BR_CHAN(chan)->rx.mtu,
		       BR_CHAN(chan)->tx.cid, BR_CHAN(chan)->tx.mtu);

		k_delayed_work_cancel(&chan->rtx_work);
		bt_l2cap_chan_set_state(chan, BT_L2CAP_CONNECTED);
		if (chan->ops && chan->ops->connected) {
			chan->ops->connected(chan);
		}
	}
}

static struct bt_l2cap_br_chan *l2cap_br_remove_tx_cid(struct bt_conn *conn,
						       uint16_t cid)
{
	struct bt_l2cap_chan *chan;
	sys_snode_t *prev = NULL;

	/* Protect fixed channels against accidental removal */
	if (!L2CAP_BR_CID_IS_DYN(cid)) {
		return NULL;
	}

	SYS_SLIST_FOR_EACH_CONTAINER(&conn->channels, chan, node) {
		if (BR_CHAN(chan)->tx.cid == cid) {
			sys_slist_remove(&conn->channels, prev, &chan->node);
			return BR_CHAN(chan);
		}

		prev = &chan->node;
	}

	return NULL;
}

static void l2cap_br_disconn_req(struct bt_l2cap_br *l2cap, uint8_t ident,
				 struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_br_chan *chan;
	struct bt_l2cap_disconn_req *req = (void *)buf->data;
	struct bt_l2cap_disconn_rsp *rsp;
	struct bt_l2cap_sig_hdr *hdr;
	uint16_t scid;
	if (buf->len != sizeof(*req)) {
		BT_ERR("Invalid disconn req packet size");
		return;
	}

	scid = sys_le16_to_cpu(req->scid);

	BT_DBG("scid 0x%04x dcid 0x%04x", scid,sys_le16_to_cpu(req->dcid));

	chan = l2cap_br_remove_tx_cid(conn, scid);
	if (!chan) {
		struct bt_l2cap_cmd_reject_cid_data data;

		data.scid = req->scid;
		data.dcid = req->dcid;
		l2cap_br_send_reject(conn, ident, BT_L2CAP_REJ_INVALID_CID,
				     &data, sizeof(data));
		return;
	}

	buf = l2cap_br_alloc_sig_for(&chan->chan);
	if (!buf) {
		bt_l2cap_chan_del(&chan->chan);
		return;
	}

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_DISCONN_RSP;
	hdr->ident = ident;
	hdr->len = sys_cpu_to_le16(sizeof(*rsp));

	rsp = net_buf_add(buf, sizeof(*rsp));
	rsp->dcid = sys_cpu_to_le16(chan->rx.cid);
	rsp->scid = sys_cpu_to_le16(chan->tx.cid);

	bt_l2cap_chan_del(&chan->chan);

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, buf);
}

static void l2cap_br_connected(struct bt_l2cap_chan *chan)
{
	BT_DBG("ch %p cid 0x%04x", BR_CHAN(chan), BR_CHAN(chan)->rx.cid);
}

static void l2cap_br_disconnected(struct bt_l2cap_chan *chan)
{
	BT_DBG("ch %p cid 0x%04x", BR_CHAN(chan), BR_CHAN(chan)->rx.cid);

	if (atomic_test_and_clear_bit(BR_CHAN(chan)->flags,
				      L2CAP_FLAG_SIG_INFO_PENDING)) {
		/* Cancel RTX work on signal channel */
		k_delayed_work_cancel(&chan->rtx_work);
	}
}

int bt_l2cap_br_chan_disconnect(struct bt_l2cap_chan *chan)
{
	struct bt_l2cap_br_chan *ch = BR_CHAN(chan);
	struct bt_conn *conn;
	struct net_buf *buf;
	struct bt_l2cap_disconn_req *req;
	struct bt_l2cap_sig_hdr *hdr;
	bt_l2cap_chan_state_t state;
	uint16_t scid, dcid;
	int err;

	taskENTER_CRITICAL();
	conn = chan->conn;
	state = chan->state;
	scid = ch->rx.cid;
	dcid = ch->tx.cid;
	if (!l2cap_br_attached(conn, chan, scid) ||
	    (state != BT_L2CAP_CONFIG && state != BT_L2CAP_CONNECTED) ||
	    dcid < L2CAP_BR_CID_DYN_START) {
		taskEXIT_CRITICAL();
		return state == BT_L2CAP_DISCONNECT ? -EALREADY : -ENOTCONN;
	}
	bt_conn_ref(conn);
	taskEXIT_CRITICAL();

	BT_DBG("chan %p scid 0x%04x dcid 0x%04x", chan, scid, dcid);
	buf = l2cap_br_alloc_sig_for(chan);

	/* RTX or peer teardown can win during allocation, even on failure. */
	taskENTER_CRITICAL();
	if (!l2cap_br_attached(conn, chan, scid) || ch->tx.cid != dcid) {
		err = -ENOTCONN;
	} else if (chan->state != state) {
		err = chan->state == BT_L2CAP_DISCONNECT ? -EALREADY : -ENOTCONN;
	} else if (!buf) {
		err = -ENOBUFS;
	} else {
		err = k_delayed_work_submit(&chan->rtx_work, L2CAP_BR_DISCONN_TIMEOUT);
		if (!err) {
			bt_l2cap_chan_set_state(chan, BT_L2CAP_DISCONNECT);
		}
	}
	taskEXIT_CRITICAL();
	if (err) {
		if (buf) {
			net_buf_unref(buf);
		}
		bt_conn_unref(conn);
		return err;
	}

	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_DISCONN_REQ;
	hdr->ident = l2cap_br_get_ident();
	hdr->len = sys_cpu_to_le16(sizeof(*req));

	req = net_buf_add(buf, sizeof(*req));
	req->dcid = sys_cpu_to_le16(dcid);
	req->scid = sys_cpu_to_le16(scid);

	err = bt_l2cap_send_cb(conn, BT_L2CAP_CID_BR_SIG, buf, NULL, NULL);
	bt_conn_unref(conn);
	return err;
}

static int l2cap_br_echo_req(struct bt_l2cap_br *l2cap, uint8_t ident,
			     struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct net_buf *rsp_buf;
	struct bt_l2cap_sig_hdr *hdr_info;

	rsp_buf = l2cap_br_alloc_sig_for(NULL);
	if (!rsp_buf) {
		return -ENOBUFS;
	}

	hdr_info = net_buf_add(rsp_buf, sizeof(*hdr_info));
	if (buf->len > net_buf_tailroom(rsp_buf)) {
		uint16_t mtu = sys_cpu_to_le16(L2CAP_BR_MIN_MTU);

		net_buf_unref(rsp_buf);
		l2cap_br_send_reject(conn, ident, BT_L2CAP_REJ_MTU_EXCEEDED,
				     &mtu, sizeof(mtu));
		return -EMSGSIZE;
	}

	hdr_info->code = BT_L2CAP_ECHO_RSP;
	hdr_info->ident = ident;
	hdr_info->len = sys_cpu_to_le16(buf->len);
	net_buf_add_mem(rsp_buf, buf->data, buf->len);

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, rsp_buf);
	return 0;
}

static int l2cap_br_echo_resp(struct bt_l2cap_br *l2cap, uint8_t ident,
              struct net_buf *buf)
{
    return 0;
}

static void l2cap_br_disconn_rsp(struct bt_l2cap_br *l2cap, uint8_t ident,
				 struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_br_chan *chan;
	struct bt_l2cap_disconn_rsp *rsp = (void *)buf->data;
	uint16_t dcid;

	if (buf->len != sizeof(*rsp)) {
		BT_ERR("Invalid disconn rsp packet size");
		return;
	}

	dcid = sys_le16_to_cpu(rsp->dcid);

	BT_DBG("dcid 0x%04x scid 0x%04x", dcid, sys_le16_to_cpu(rsp->scid));

	chan = l2cap_br_remove_tx_cid(conn, dcid);
	if (!chan) {
		BT_WARN("No dcid 0x%04x channel found", dcid);
		return;
	}

	bt_l2cap_chan_del(&chan->chan);
}

#if defined(CONFIG_BT_AVRCP)
/* libbtprofile.a (avctp.c.o) installs different ops for initiator and
 * acceptor. The initiator callbacks only check/clear the channel pointer;
 * the acceptor callbacks also dispatch the registered AVRCP chain events.
 * Reuse those on outbound channels so both directions notify the profile
 * after L2CAP configuration, not when the connection request is queued.
 */
extern void bt_avctp_l2cap_connected(struct bt_l2cap_chan *chan);
extern void bt_avctp_connected(struct bt_l2cap_chan *chan);
extern void bt_avctp_disconnected(struct bt_l2cap_chan *chan);
extern void bt_avctp_l2cap_encrypt_changed(struct bt_l2cap_chan *chan, u8_t status);
extern int bt_avctp_recv(struct bt_l2cap_chan *chan, struct net_buf *buf);

static const struct bt_l2cap_chan_ops avctp_initiator_ops = {
	.connected = bt_avctp_connected,
	.disconnected = bt_avctp_disconnected,
	.encrypt_change = bt_avctp_l2cap_encrypt_changed,
	.recv = bt_avctp_recv,
};
#endif

/* Both the command waiter and HCI event handler hold a reference to conn. */
static int l2cap_br_send_conn_req(struct bt_conn *conn, struct bt_l2cap_chan *chan,
				  uint16_t scid, uint8_t id,
				  enum l2cap_br_conn_security_result security)
{
	struct net_buf *buf = NULL;
	struct bt_l2cap_sig_hdr *hdr;
	struct bt_l2cap_conn_req *req;
	bool optional;
	int err;

	taskENTER_CRITICAL();
	if (!l2cap_br_attached(conn, chan, scid)) {
		taskEXIT_CRITICAL();
		return -ENOTCONN;
	}
	/* Encryption may complete before the command waiter resumes. Claim
	 * the request once, before either path can wait for a buffer.
	 */
	if (chan->state != BT_L2CAP_CONNECT || chan->ident != id ||
	    !atomic_test_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_PENDING)) {
		taskEXIT_CRITICAL();
		return 0;
	}
	if (security == L2CAP_CONN_SECURITY_PENDING) {
		/* Bound the wait for encryption even if no HCI event arrives.
		 * The actual connection request restarts this timer.
		 */
		err = k_delayed_work_submit(&chan->rtx_work, L2CAP_BR_CONN_TIMEOUT);
		if (err) {
			goto fail;
		}
		taskEXIT_CRITICAL();
		return 0;
	}
	atomic_clear_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_PENDING);
	if (security == L2CAP_CONN_SECURITY_REJECT) {
		err = -EIO;
		goto fail;
	}
	optional = atomic_test_bit(chan->status, BT_L2CAP_STATUS_OPTIONAL);
	taskEXIT_CRITICAL();

	buf = l2cap_br_alloc_sig(optional);
	taskENTER_CRITICAL();
	if (!l2cap_br_attached(conn, chan, scid) || chan->state != BT_L2CAP_CONNECT ||
	    chan->ident != id ||
	    atomic_test_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_ACCEPTOR)) {
		taskEXIT_CRITICAL();
		if (buf) {
			net_buf_unref(buf);
		}
		return -ENOTCONN;
	}
	if (!buf) {
		err = -ENOBUFS;
		goto fail;
	}
	if (chan->required_sec_level >= BT_SECURITY_L2 &&
	    (!conn->encrypt || conn->sec_level < chan->required_sec_level)) {
		err = -EACCES;
		goto fail;
	}
	/* Reserve one queue slot through enqueue on M0. The request is one
	 * unfragmented buffer and a NULL callback needs no TX context.
	 */
	if (!conn->tx_queue._queue.hdl || !uxQueueSpacesAvailable(conn->tx_queue._queue.hdl)) {
		err = -EAGAIN;
		goto fail;
	}
	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->code = BT_L2CAP_CONN_REQ;
	hdr->ident = id;
	hdr->len = sys_cpu_to_le16(sizeof(*req));

	req = net_buf_add(buf, sizeof(*req));
	req->psm = sys_cpu_to_le16(chan->psm);
	req->scid = sys_cpu_to_le16(scid);

	err = k_delayed_work_submit(&chan->rtx_work, L2CAP_BR_CONN_TIMEOUT);
	if (!err) {
		atomic_set_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_REQ_SENT);
		err = bt_l2cap_send_cb(conn, BT_L2CAP_CID_BR_SIG, buf, NULL, NULL);
		buf = NULL; /* Consumed even on send failure. */
	}
	if (!err) {
		taskEXIT_CRITICAL();
		return 0;
	}
fail:
	/* Remove only the validated attempt. Run disconnected callbacks unlocked. */
	bt_l2cap_chan_remove(conn, chan);
	taskEXIT_CRITICAL();
	if (buf) {
		net_buf_unref(buf);
	}
	bt_l2cap_chan_del(chan);
	return err;
}

int bt_l2cap_br_chan_connect(struct bt_conn *conn, struct bt_l2cap_chan *chan,
			     uint16_t psm)
{
	int err;

	if (!psm) {
		return -EINVAL;
	}

	if (chan->psm) {
		return -EEXIST;
	}

	/* PSM must be odd and lsb of upper byte must be 0 */
	if ((psm & 0x0101) != 0x0001) {
		return -EINVAL;
	}

	if (chan->required_sec_level > BT_SECURITY_L4) {
		return -EINVAL;
	} else if (chan->required_sec_level == BT_SECURITY_L0 &&
		   psm != L2CAP_BR_PSM_SDP) {
		chan->required_sec_level = BT_SECURITY_L1;
	}

	switch (chan->state) {
	case BT_L2CAP_CONNECTED:
		/* Already connected */
		return -EISCONN;
	case BT_L2CAP_DISCONNECTED:
		/* Can connect */
		break;
	case BT_L2CAP_CONFIG:
	case BT_L2CAP_DISCONNECT:
	default:
		/* Bad context */
		return -EBUSY;
	}

	bt_conn_ref(conn);
	k_delayed_work_init(&chan->rtx_work, l2cap_br_rtx_timeout);
	taskENTER_CRITICAL();
	if (!l2cap_br_chan_add_locked(conn, chan, l2cap_br_chan_destroy)) {
		err = conn->state == BT_CONN_CONNECTED ? -ENOMEM : -ENOTCONN;
		taskEXIT_CRITICAL();
		k_delayed_work_del_timer(&chan->rtx_work);
		bt_conn_unref(conn);
		return err;
	}

#if defined(CONFIG_BT_AVRCP)
	if (psm == BT_L2CAP_PSM_AVCTP && chan->ops &&
	    chan->ops->connected == bt_avctp_l2cap_connected) {
		chan->ops = &avctp_initiator_ops;
	}
#endif
	/* Publish a complete attempt before encryption or ACL teardown can run. */
	uint16_t scid = BR_CHAN(chan)->rx.cid;
	uint8_t id = l2cap_br_get_ident();
	bt_security_t level = l2cap_br_required_security(conn, chan->required_sec_level);
	chan->required_sec_level = level;
	chan->ident = id;
	chan->psm = psm;
	bt_l2cap_chan_set_state(chan, BT_L2CAP_CONNECT);
	atomic_set_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_PENDING);
	taskEXIT_CRITICAL();

	enum l2cap_br_conn_security_result security = l2cap_br_conn_security(conn, level);
	err = l2cap_br_send_conn_req(conn, chan, scid, id, security);
	bt_conn_unref(conn);
	return err;
}

static void l2cap_br_conn_rsp(struct bt_l2cap_br *l2cap, uint8_t ident,
			      struct net_buf *buf)
{
	struct bt_conn *conn = l2cap->chan.chan.conn;
	struct bt_l2cap_chan *chan;
	struct bt_l2cap_conn_rsp *rsp = (void *)buf->data;
	uint16_t dcid, scid, result;

	if (buf->len != sizeof(*rsp)) {
		BT_ERR("Invalid L2CAP conn rsp packet size");
		return;
	}

	dcid = sys_le16_to_cpu(rsp->dcid);
	scid = sys_le16_to_cpu(rsp->scid);
	result = sys_le16_to_cpu(rsp->result);

	BT_DBG("dcid 0x%04x scid 0x%04x result %u status %u", dcid, scid,
	       result, sys_le16_to_cpu(rsp->status));

	chan = bt_l2cap_br_lookup_rx_cid(conn, scid);
	if (!chan) {
		BT_ERR("No scid 0x%04x channel found", scid);
		return;
	}

	/* A delayed response for a reused SCID must not cancel another RTX. */
	if (chan->state != BT_L2CAP_CONNECT || chan->ident != ident ||
	    !atomic_test_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_REQ_SENT)) {
		return;
	}
	k_delayed_work_cancel(&chan->rtx_work);

	switch (result) {
	case BT_L2CAP_BR_SUCCESS:
		chan->ident = 0U;
		BR_CHAN(chan)->tx.cid = dcid;
		atomic_clear_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_REQ_SENT);
		if (l2cap_br_conf(chan)) {
			l2cap_br_chan_cleanup(chan);
		}
		break;
	case BT_L2CAP_BR_PENDING:
		k_delayed_work_submit(&chan->rtx_work, L2CAP_BR_CONN_TIMEOUT);
		break;
	default:
		l2cap_br_chan_cleanup(chan);
		break;
	}
}

int bt_l2cap_br_chan_send(struct bt_l2cap_chan *chan, struct net_buf *buf)
{
	struct bt_l2cap_br_chan *ch = BR_CHAN(chan);

	if (buf->len > ch->tx.mtu) {
		return -EMSGSIZE;
	}

	bt_l2cap_send(ch->chan.conn, ch->tx.cid, buf);

	return buf->len;
}

static int l2cap_br_try_send(struct bt_l2cap_br_chan *link, const void *data,
			     size_t len, u32_t *ticket)
{
	struct bt_conn *conn;
	struct net_buf *buf;
	int err;

	if (!link || !data || !len) {
		return -EINVAL;
	}
	if (len > UINT16_MAX) {
		return -EMSGSIZE;
	}

	buf = bt_l2cap_create_pdu_timeout(NULL, 0, K_NO_WAIT);
	if (!buf) {
		/* EAGAIN is shared by bt_errno.h and newlib; ENOBUFS is not. */
		return -EAGAIN;
	}
	if (len > net_buf_tailroom(buf)) {
		net_buf_unref(buf);
		return -EMSGSIZE;
	}
	net_buf_add_mem(buf, data, len);

	/* bl_port.c uses portMAX_DELAY for net_buf_put. On the single-core
	 * M0, reserve one queue slot through enqueue of this unfragmented
	 * buffer. A NULL callback avoids waiting for a TX context.
	 */
	taskENTER_CRITICAL();
	conn = link->chan.conn;
	if (!l2cap_br_attached(conn, &link->chan, link->rx.cid) ||
	    link->chan.state != BT_L2CAP_CONNECTED ||
	    link->rx.cid < L2CAP_BR_CID_DYN_START ||
	    link->tx.cid < L2CAP_BR_CID_DYN_START) {
		err = -ENOTCONN;
	} else if (len > link->tx.mtu) {
		err = -EMSGSIZE;
	} else if (!conn->encrypt || bt_conn_get_security(conn) <
		   MAX(BT_SECURITY_L2, link->chan.required_sec_level)) {
		err = -EACCES;
	} else if (!conn->tx_queue._queue.hdl ||
		   !uxQueueSpacesAvailable(conn->tx_queue._queue.hdl)) {
		err = -EAGAIN;
#ifdef CONFIG_BT_A2DP_SOURCE
	} else if (ticket) {
		bt_l2cap_push_header(buf, link->tx.cid);
		*ticket = bt_conn_queue_tracked(conn, buf);
		buf = NULL;
		err = 0;
#endif
	} else {
		/* bt_conn_send_cb consumes the buffer even on failure. */
		err = bt_l2cap_send_cb(conn, link->tx.cid, buf, NULL, NULL);
		buf = NULL;
	}
	taskEXIT_CRITICAL();

	if (buf) {
		net_buf_unref(buf);
	}
	return err;
}

int bt_l2cap_br_try_send(struct bt_l2cap_br_chan *link, const void *data,
			 size_t len)
{
	return l2cap_br_try_send(link, data, len, NULL);
}

#ifdef CONFIG_BT_A2DP_SOURCE
int bt_l2cap_br_try_send_tracked(struct bt_l2cap_br_chan *link,
				 const void *data, size_t len, u32_t *ticket)
{
	return ticket ? l2cap_br_try_send(link, data, len, ticket) : -EINVAL;
}
#endif

static int l2cap_br_recv(struct bt_l2cap_chan *chan, struct net_buf *buf)
{
	struct bt_l2cap_br *l2cap = CONTAINER_OF(chan, struct bt_l2cap_br, chan);
	struct bt_l2cap_sig_hdr *hdr;
	uint16_t len;

	do {
		struct net_buf_simple remaining;
		void *payload;

		if (buf->len < sizeof(*hdr)) {
			BT_ERR("Too small L2CAP signaling PDU");
			return 0;
		}

		hdr = net_buf_pull_mem(buf, sizeof(*hdr));
		len = sys_le16_to_cpu(hdr->len);

		BT_DBG("Signaling code 0x%02x ident %u len %u", hdr->code,
		       hdr->ident, len);

		if (buf->len < len) {
			BT_ERR("L2CAP length mismatch (%u != %u)", buf->len, len);
			return 0;
		}

		if (!hdr->ident) {
			BT_ERR("Invalid ident value in L2CAP PDU");
			return 0;
		}

		/* Save the next command before handlers pull from this one. */
		payload = net_buf_pull_mem(buf, len);
		remaining = buf->b;
		net_buf_simple_init_with_data(&buf->b, payload, len);

		switch (hdr->code) {
		case BT_L2CAP_INFO_RSP:
			l2cap_br_info_rsp(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_INFO_REQ:
			l2cap_br_info_req(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_DISCONN_REQ:
			l2cap_br_disconn_req(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_CONN_REQ:
			l2cap_br_conn_req(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_CONF_RSP:
			l2cap_br_conf_rsp(l2cap, hdr->ident, len, buf);
			break;
		case BT_L2CAP_CONF_REQ:
			l2cap_br_conf_req(l2cap, hdr->ident, len, buf);
			break;
		case BT_L2CAP_DISCONN_RSP:
			l2cap_br_disconn_rsp(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_CONN_RSP:
			l2cap_br_conn_rsp(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_ECHO_REQ:
			l2cap_br_echo_req(l2cap, hdr->ident, buf);
			break;
		case BT_L2CAP_ECHO_RSP:
			l2cap_br_echo_resp(l2cap, hdr->ident, buf);
			break;
		default:
			BT_WARN("Unknown/Unsupported L2CAP PDU code 0x%02x", hdr->code);
			l2cap_br_send_reject(chan->conn, hdr->ident,
					     BT_L2CAP_REJ_NOT_UNDERSTOOD, NULL, 0);
			break;
		}

		buf->b = remaining;
	} while (buf->len);

	return 0;
}

static int l2cap_br_conn_pend(struct bt_conn *conn, struct bt_l2cap_chan *chan,
			      uint8_t status)
{
	taskENTER_CRITICAL();
	uint16_t scid = BR_CHAN(chan)->rx.cid;
	if (!l2cap_br_attached(conn, chan, scid)) {
		taskEXIT_CRITICAL();
		return -ENOTCONN;
	}
	if (chan->state != BT_L2CAP_CONNECT || (!status && !conn->encrypt)) {
		taskEXIT_CRITICAL();
		return 0;
	}
	uint8_t id = chan->ident;
	bool acceptor = atomic_test_bit(BR_CHAN(chan)->flags, L2CAP_FLAG_CONN_ACCEPTOR);
	taskEXIT_CRITICAL();

	if (acceptor) {
		uint16_t result = status ? BT_L2CAP_BR_ERR_SEC_BLOCK :
					   BT_L2CAP_BR_SUCCESS;

		int err = l2cap_br_conn_req_reply(chan, result);
		if (err) {
			l2cap_br_chan_cleanup(chan);
		}
		return err;
	}

	return l2cap_br_send_conn_req(conn, chan, scid, id,
		status ? L2CAP_CONN_SECURITY_REJECT : L2CAP_CONN_SECURITY_PASSED);
}

void l2cap_br_encrypt_change(struct bt_conn *conn, uint8_t hci_status)
{
	struct bt_l2cap_chan *chan, *next;

	SYS_SLIST_FOR_EACH_CONTAINER_SAFE(&conn->channels, chan, next, node) {
		if (l2cap_br_conn_pend(conn, chan, hci_status)) {
			continue;
		}

		if (chan->ops && chan->ops->encrypt_change) {
			chan->ops->encrypt_change(chan, hci_status);
		}
	}
}

static void check_fixed_channel(struct bt_l2cap_chan *chan)
{
	struct bt_l2cap_br_chan *br_chan = BR_CHAN(chan);

	if (br_chan->rx.cid < L2CAP_BR_CID_DYN_START) {
		connect_fixed_channel(br_chan);
	}
}

void bt_l2cap_br_recv(struct bt_conn *conn, struct net_buf *buf)
{
	struct bt_l2cap_hdr *hdr;
	struct bt_l2cap_chan *chan;
	uint16_t cid;

	if (buf->len < sizeof(*hdr)) {
		BT_ERR("Too small L2CAP PDU received");
		net_buf_unref(buf);
		return;
	}

	hdr = net_buf_pull_mem(buf, sizeof(*hdr));
	cid = sys_le16_to_cpu(hdr->cid);

	chan = bt_l2cap_br_lookup_rx_cid(conn, cid);
	if (!chan) {
		BT_WARN("Ignoring data for unknown CID 0x%04x", cid);
		net_buf_unref(buf);
		return;
	}

	/*
	 * if data was received for fixed channel before Information
	 * Response we connect channel here.
	 */
	check_fixed_channel(chan);

	chan->ops->recv(chan, buf);
	net_buf_unref(buf);
}

static int l2cap_br_accept(struct bt_conn *conn, struct bt_l2cap_chan **chan)
{
	int i;
	static struct bt_l2cap_chan_ops ops = {
		.connected = l2cap_br_connected,
		.disconnected = l2cap_br_disconnected,
		.recv = l2cap_br_recv,
	};

	BT_DBG("conn %p handle %u", conn, conn->handle);

	for (i = 0; i < ARRAY_SIZE(bt_l2cap_br_pool); i++) {
		struct bt_l2cap_br *l2cap = &bt_l2cap_br_pool[i];

		if (l2cap->chan.chan.conn) {
			continue;
		}

		l2cap->chan.chan.ops = &ops;
		*chan = &l2cap->chan.chan;
		atomic_set(l2cap->chan.flags, 0);
		return 0;
	}

	BT_ERR("No available L2CAP context for conn %p", conn);

	return -ENOMEM;
}

BT_L2CAP_BR_CHANNEL_DEFINE(br_fixed_chan, BT_L2CAP_CID_BR_SIG, l2cap_br_accept);

#if defined(BFLB_BR_DISABLE_STATIC_CHANNEL)
void bt_l2cap_br_fixed_chan_register(struct bt_l2cap_fixed_chan *chan)
{
	BT_DBG("CID 0x%04x", chan->cid);
	sys_slist_append(&br_channels, &chan->node);
}
#endif

void bt_l2cap_br_init(void)
{
	#if defined(BFLB_BR_DISABLE_STATIC_CHANNEL)
	static struct bt_l2cap_br_fixed_chan chan = {
		.cid	= BT_L2CAP_CID_BR_SIG,
		.accept	= l2cap_br_accept,
	};

	bt_l2cap_br_fixed_chan_register(&chan);
	#endif

#if defined(BFLB_DYNAMIC_ALLOC_MEM)
	net_buf_init(&br_sig_pool, CONFIG_BT_MAX_CONN, BT_L2CAP_BUF_SIZE(L2CAP_BR_MIN_MTU), NULL);
#endif
	sys_slist_init(&br_servers);

	bt_sdp_init();
	/* Only one server can own PSM 3. Custom applications provide the
	 * multiplexer themselves, not the vendor SPP or Hands-Free client.
	 */
#if defined(CONFIG_BT_CUSTOM_RFCOMM)
#if defined(CONFIG_BT_SPP) || defined(CONFIG_BT_HFP)
#error "Custom RFCOMM cannot be combined with the vendor SPP or HFP profiles"
#endif
#else
	bt_rfcomm_init();
#endif

	if (IS_ENABLED(CONFIG_BT_SPP)) {
		bt_spp_init();
	}

	if (IS_ENABLED(CONFIG_BT_HFP)) {
		bt_hfp_hf_init();
	}

	if (IS_ENABLED(CONFIG_BT_A2DP)) {

		#if defined(CONFIG_BT_A2DP_SOURCE)
		bt_dev.br.a2dp_role = BT_A2DP_SOURCE_ROLE;
		#endif
		#if defined(CONFIG_BT_A2DP_SINK)
		bt_dev.br.a2dp_role = BT_A2DP_SINK_ROLE;
		#endif
		
		bt_avdtp_init();
		bt_a2dp_init();
	}

	if (IS_ENABLED(CONFIG_BT_AVRCP)) {
		bt_avctp_init();
		bt_avrcp_init();
	}

}

int bt_l2cap_br_echo_req(struct bt_conn *conn)
{
    struct net_buf *rsp_buf;
	struct bt_l2cap_sig_hdr *hdr_info;

	rsp_buf = l2cap_br_alloc_sig_for(NULL);
	if (!rsp_buf) {
		return -ENOBUFS;
	}

	hdr_info = net_buf_add(rsp_buf, sizeof(*hdr_info));
	hdr_info->code = BT_L2CAP_ECHO_REQ;
	hdr_info->ident = l2cap_br_get_ident();
	hdr_info->len = 0U;

	bt_l2cap_send(conn, BT_L2CAP_CID_BR_SIG, rsp_buf);
	return 0; 
}

