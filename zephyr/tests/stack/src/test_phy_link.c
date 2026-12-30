/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the DASH7 physical layer (platform/phy.c) on a link between an SX1276 and an SX1262.
 * The physical layer has the one, and the test drives the other as a DASH7 device does: it
 * sends and receives coded frames, floods the channel with background frames and scans it for
 * them. What one radio sends is on air for the other as it is sent.
 */

#include <string.h>

#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "crc.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "fec.h"
#include "hwradio.h"
#include "packet_queue.h"
#include "phy.h"
#include "pn9.h"

#include "MODULE_D7AP_defs.h"
#include "common.h"
#include "radio_emul.h"
#include "sub_iot_platform.h"

#define SYNC_LEN 2U
#define RSSI_DBM (-60)

/* Length of a background frame coded with FEC */
#define BG_FRAME_FEC_LEN 16U

/* Coded bytes of the longest frame of the stack, and of a flood of some 400 ms at 9.6 kbps */
#define FRAME_MAX 516U
#define FLOOD_MAX 600U

static const struct emul *const radio_emul = EMUL_DT_GET(RADIO_NODE);
static const struct emul *const peer_emul = EMUL_DT_GET(PEER_NODE);
static const struct device *const peer = DEVICE_DT_GET(PEER_NODE);

/* DLL header of the background frames */
static const uint8_t bg_header[BACKGROUND_DLL_HEADER_LENGTH] = {0x12U, 0x34U};

static const struct link_case {
	phy_channel_class_t ch_class;
	phy_coding_t coding;
} link_cases[] = {
	{PHY_CLASS_LO_RATE, PHY_CODING_PN9},
	{PHY_CLASS_LO_RATE, PHY_CODING_FEC_PN9},
	{PHY_CLASS_NORMAL_RATE, PHY_CODING_PN9},
	{PHY_CLASS_NORMAL_RATE, PHY_CODING_FEC_PN9},
	{PHY_CLASS_HI_RATE, PHY_CODING_PN9},
	{PHY_CLASS_HI_RATE, PHY_CODING_FEC_PN9},
};

/* The physical layer: arguments and result of its calls, and the packets it reports */
static struct {
	const struct link_case *link;
	uint8_t data[256];
	uint16_t len;
	uint16_t eta;
	error_t err;
	packet_t *sent;
	packet_t *received;
} node;

static K_SEM_DEFINE(node_tx_sem, 0, K_SEM_MAX_LIMIT);
static K_SEM_DEFINE(node_rx_sem, 0, K_SEM_MAX_LIMIT);

/* The other end: the coded bytes it sends after the first sync word, or has received */
static struct {
	uint8_t tx_data[FLOOD_MAX + FRAME_MAX];
	size_t tx_len;
	size_t tx_pos;
	uint8_t rx_data[FRAME_MAX];
	size_t rx_len;
	bool fec;
} other;

static K_SEM_DEFINE(peer_rx_sem, 0, K_SEM_MAX_LIMIT);

/* The transmission of the other end is over */
static struct k_poll_signal peer_tx_signal;
static bool peer_sending;

static void from_radio(const struct emul *target, uint32_t freq_hz, uint32_t bitrate,
		       const uint8_t *data, size_t len, bool end, void *user_data)
{
	ARG_UNUSED(target);
	ARG_UNUSED(end);
	ARG_UNUSED(user_data);

	(void)PEER_EMUL(air_receive)(peer_emul, 1U, freq_hz, bitrate, data, len, RSSI_DBM);
}

static void from_peer(const struct emul *target, uint32_t freq_hz, uint32_t bitrate,
		      const uint8_t *data, size_t len, bool end, void *user_data)
{
	ARG_UNUSED(target);
	ARG_UNUSED(end);
	ARG_UNUSED(user_data);

	(void)RADIO_EMUL(air_receive)(radio_emul, 1U, freq_hz, bitrate, data, len, RSSI_DBM);
}

static void lora_from_radio(const struct emul *target, uint32_t freq_hz,
			    const struct sx127x_emul_lora_params *params, const uint8_t *data,
			    size_t len, void *user_data)
{
	ARG_UNUSED(target);
	ARG_UNUSED(user_data);

	(void)PEER_EMUL(air_receive_lora)(peer_emul, 1U, freq_hz, params, data, len, RSSI_DBM);
}

static void lora_from_peer(const struct emul *target, uint32_t freq_hz,
			   const struct sx127x_emul_lora_params *params, const uint8_t *data,
			   size_t len, void *user_data)
{
	ARG_UNUSED(target);
	ARG_UNUSED(user_data);

	(void)RADIO_EMUL(air_receive_lora)(radio_emul, 1U, freq_hz, params, data, len, RSSI_DBM);
}

static uint16_t sync_word(const struct link_case *link, phy_syncword_class_t syncword_class)
{
	if (syncword_class == PHY_SYNCWORD_CLASS0) {
		return (link->coding == PHY_CODING_FEC_PN9) ? 0xf498U : 0xe6d0U;
	}

	return (link->coding == PHY_CODING_FEC_PN9) ? 0x192fU : 0x0b67U;
}

/* Code len bytes in place, as Sub-IoT does. Returns the coded length. */
static size_t code_frame(const struct link_case *link, uint8_t *data, size_t len)
{
	if (link->coding == PHY_CODING_FEC_PN9) {
		len = fec_encode(data, len);
	}

	pn9_encode(data, len);

	return len;
}

static void decode_frame(const struct link_case *link, uint8_t *data, size_t len)
{
	pn9_encode(data, len);
	if (link->coding == PHY_CODING_FEC_PN9) {
		(void)fec_decode_packet(data, len, len);
	}
}

static uint8_t frame_byte(unsigned int i)
{
	return (uint8_t)(i * 37U + 5U);
}

static void set_frame(uint8_t *data, uint16_t len)
{
	data[0] = len - 1U;
	for (unsigned int i = 1U; i < len; i++) {
		data[i] = frame_byte(i);
	}
}

static void check_frame(const uint8_t *data, uint16_t len)
{
	zassert_equal(data[0], len - 1U, "Length byte %u for %u bytes", data[0], len);
	for (unsigned int i = 1U; i < len; i++) {
		zassert_equal(data[i], frame_byte(i), "Byte %u of %u", i, len);
	}
}

/* ETA of a background frame, checked to be one */
static uint16_t check_bg_frame(const uint8_t *data)
{
	zassert_mem_equal(data, bg_header, sizeof(bg_header));
	zassert_equal(sys_get_be16(&data[4]), crc_calculate((uint8_t *)data, 4));

	return sys_get_be16(&data[2]);
}

static int peer_len_cb(const struct device *dev, const uint8_t *hdr, size_t hdr_len,
		       void *user_data)
{
	uint8_t data[4] = {0};
	int len;

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	memcpy(data, hdr, MIN(hdr_len, sizeof(data)));
	pn9_encode(data, hdr_len);
	other.rx_len = 0U;
	if (!other.fec) {
		return data[0] + 1;
	}

	len = fec_calculated_decoded_length(sub_iot_phy_fec_first_byte(data) + 1U);

	return (len <= (int)sizeof(other.rx_data)) ? len : -EMSGSIZE;
}

static void peer_drain_cb(const struct device *dev, const uint8_t *data, size_t len,
			  void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	len = MIN(len, sizeof(other.rx_data) - other.rx_len);
	memcpy(&other.rx_data[other.rx_len], data, len);
	other.rx_len += len;
}

static int peer_fill_cb(const struct device *dev, uint8_t *buf, size_t size, void *user_data)
{
	size_t len = MIN(size, other.tx_len - other.tx_pos);

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	memcpy(buf, &other.tx_data[other.tx_pos], len);
	other.tx_pos += len;

	return (int)len;
}

/* A foreground frame drained already, or a background frame */
static void peer_recv_cb(const struct device *dev, uint8_t *data, uint16_t size, int16_t rssi,
			 int8_t snr, void *user_data)
{
	bool background = POINTER_TO_UINT(user_data) != 0U;

	ARG_UNUSED(dev);
	ARG_UNUSED(rssi);
	ARG_UNUSED(snr);

	/* The first one of a flood */
	if (background && other.rx_len == 0U) {
		memcpy(other.rx_data, data, size);
		other.rx_len = size;
	}

	k_sem_give(&peer_rx_sem);
}

/* Stop the reception, or wait for the end of the transmission */
static void peer_stop(void)
{
	struct k_poll_event event = K_POLL_EVENT_INITIALIZER(
		K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY, &peer_tx_signal);
	unsigned int signaled;
	int result;

	(void)lora_recv_async(peer, NULL, NULL);
	if (!peer_sending) {
		return;
	}

	peer_sending = false;
	zassert_ok(k_poll(&event, 1, K_SECONDS(2)), "The test does not end its transmission");
	k_poll_signal_check(&peer_tx_signal, &signaled, &result);
	zassert_ok(result, "Transmission of the test failed (%d)", result);
}

/* Set the radio of the test up with the factory settings, as the physical layer does */
static void peer_config(const struct link_case *link, phy_syncword_class_t syncword_class,
			bool background)
{
	/* The classes in the order of the factory settings */
	static const uint8_t indexes[] = {
		[PHY_CLASS_LO_RATE] = 0U,
		[PHY_CLASS_NORMAL_RATE] = 1U,
		[PHY_CLASS_HI_RATE] = 2U,
	};
	uint8_t data[D7A_FILE_FACTORY_SETTINGS_SIZE];
	struct lora_modem_config_gfsk config = {0};
	uint8_t i = indexes[link->ch_class];
	uint32_t length = sizeof(data);

	zassert_equal(d7ap_fs_read_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, 0, data, &length,
					ROOT_AUTH),
		      0);

	config.frequency = 863000000U + ((link->ch_class == PHY_CLASS_LO_RATE) ? 12500U : 100000U);
	config.bandwidth = 2U * sys_get_be32(&data[1U + 4U * i]);
	config.bandwidth -= config.bandwidth / 32U;
	config.bitrate = sys_get_be32(&data[13U + 8U * i]);
	config.freq_deviation = sys_get_be32(&data[17U + 8U * i]);
	config.preamble_len = data[37U + i];
	config.preamble_detect_len = data[40U + i];
	config.preamble_detect_tol = MIN(data[43U + i], 31U);
	config.pulse_shape = LORA_GFSK_PULSE_SHAPE_BT_0_5;
	sys_put_be16(sync_word(link, syncword_class), config.sync_word);
	config.sync_word_len = SYNC_LEN;
	config.tx_power = 10;
	config.packet_crc_disable = true;
	other.fec = link->coding == PHY_CODING_FEC_PN9;
	if (background) {
		config.fixed_len = true;
		config.payload_len = other.fec ? BG_FRAME_FEC_LEN : BACKGROUND_FRAME_LENGTH;
	} else {
		config.packet_len_cb = peer_len_cb;
		config.packet_len_hdr = other.fec ? 4U : 1U;
		config.tx_fill_cb = peer_fill_cb;
		config.rx_drain_cb = peer_drain_cb;
	}

	zassert_ok(lora_config_gfsk(peer, &config));
}

static void peer_listen(const struct link_case *link, phy_syncword_class_t syncword_class)
{
	bool background = syncword_class == PHY_SYNCWORD_CLASS0;

	peer_stop();
	peer_config(link, syncword_class, background);
	other.rx_len = 0U;
	k_sem_reset(&peer_rx_sem);
	zassert_ok(lora_recv_async(peer, peer_recv_cb, UINT_TO_POINTER(background ? 1U : 0U)));
}

/* Send tx_data[], the first sync word being of the class given */
static void peer_send(const struct link_case *link, phy_syncword_class_t syncword_class)
{
	static uint8_t first[64];
	int len;

	peer_stop();
	peer_config(link, syncword_class, false);
	other.tx_pos = 0U;
	len = peer_fill_cb(peer, first, sizeof(first), NULL);
	k_poll_signal_reset(&peer_tx_signal);
	zassert_ok(lora_send_async(peer, first, len, &peer_tx_signal));
	peer_sending = true;
}

static channel_id_t node_channel(void)
{
	channel_id_t channel = {0};

	channel.channel_header.ch_coding = node.link->coding;
	channel.channel_header.ch_class = node.link->ch_class;
	channel.channel_header.ch_freq_band = PHY_BAND_868;

	return channel;
}

static void node_tx_cb(packet_t *packet)
{
	packet_queue_free_packet(packet);
	k_sem_give(&node_tx_sem);
}

static void node_rx_cb(packet_t *packet)
{
	node.received = packet;
	k_sem_give(&node_rx_sem);
}

static void node_init(void *arg)
{
	ARG_UNUSED(arg);

	packet_queue_init();
	node.err = phy_init();
}

/* Send the frame of node.data, after a flood if there is an ETA */
static void node_send(void *arg)
{
	phy_tx_config_t config = {
		.channel_id = node_channel(),
		.syncword_class = PHY_SYNCWORD_CLASS1,
		.eirp = 10,
	};
	packet_t *packet = packet_queue_alloc_packet();
	hw_radio_packet_t *hw_packet;

	ARG_UNUSED(arg);

	if (packet == NULL) {
		node.err = ENOMEM;
		return;
	}

	hw_packet = &packet->hw_radio_packet;
	hw_packet->length = node.len;
	memcpy(hw_packet->data, node.data, node.len);
	node.err = (node.eta == 0U) ? phy_send_packet(hw_packet, &config, node_tx_cb)
				    : phy_send_packet_with_advertising(hw_packet, &config,
								       (uint8_t *)bg_header,
								       node.eta, node_tx_cb);
}

static void node_listen(void *arg)
{
	channel_id_t channel = node_channel();

	ARG_UNUSED(arg);

	node.err = phy_start_rx(&channel, PHY_SYNCWORD_CLASS1, node_rx_cb);
}

static void node_scan(void *arg)
{
	phy_rx_config_t config = {
		.channel_id = node_channel(),
		.syncword_class = PHY_SYNCWORD_CLASS0,
		.rssi_thr = -100,
	};

	ARG_UNUSED(arg);

	node.err = phy_start_background_scan(&config, node_rx_cb);
}

static void node_stop(void *arg)
{
	ARG_UNUSED(arg);

	(void)phy_stop_rx();
}

static void node_free_received(void *arg)
{
	ARG_UNUSED(arg);

	packet_queue_free_packet(node.received);
	node.received = NULL;
}

static void node_run(void (*fn)(void *arg))
{
	node.err = SUCCESS;
	zassert_ok(run_on_stack(fn, NULL));
	zassert_equal(node.err, SUCCESS, "Class %d, coding %d: error %d", node.link->ch_class,
		      node.link->coding, node.err);
}

/* The physical layer sends the frame of node.data to the test */
static void check_sent(uint16_t len)
{
	set_frame(node.data, len);
	node.len = len;
	node.eta = 0U;
	peer_listen(node.link, PHY_SYNCWORD_CLASS1);
	node_run(node_send);
	zassert_ok(k_sem_take(&peer_rx_sem, K_SECONDS(1)), "Class %d, coding %d: %u bytes",
		   node.link->ch_class, node.link->coding, len);
	zassert_ok(k_sem_take(&node_tx_sem, K_SECONDS(1)));
	decode_frame(node.link, other.rx_data, other.rx_len);
	check_frame(other.rx_data, len);
}

/* The test sends a frame of len bytes, which the physical layer receives */
static void check_received(uint16_t len)
{
	set_frame(other.tx_data, len);
	other.tx_len = code_frame(node.link, other.tx_data, len);
	node_run(node_listen);
	peer_send(node.link, PHY_SYNCWORD_CLASS1);
	zassert_ok(k_sem_take(&node_rx_sem, K_SECONDS(1)), "Class %d, coding %d: %u bytes",
		   node.link->ch_class, node.link->coding, len);
	zassert_equal(node.received->hw_radio_packet.length, len);
	zassert_equal(node.received->hw_radio_packet.rx_meta.rssi, RSSI_DBM);
	check_frame(node.received->hw_radio_packet.data, len);
	node_run(node_free_received);
}

/* Frames of all rates and codings, each way and at once back, as a request and its answer */
ZTEST(sub_iot_phy_link, test_frames)
{
	static const uint16_t lengths[] = {10U, 63U, 124U, 200U, 253U};

	ARRAY_FOR_EACH_PTR(link_cases, link) {
		node.link = link;
		ARRAY_FOR_EACH(lengths, i) {
			check_sent(lengths[i]);
			check_received(lengths[i]);
			check_received(lengths[i]);
		}

		node_run(node_stop);
	}
}

/*
 * The physical layer floods the channel. The test scans it, stops at the first background frame
 * and then waits for the foreground frame.
 */
ZTEST(sub_iot_phy_link, test_flood_sent)
{
	ARRAY_FOR_EACH_PTR(link_cases, link) {
		uint16_t eta;

		node.link = link;
		node.len = 200U;
		node.eta = 400U;
		set_frame(node.data, node.len);

		peer_listen(link, PHY_SYNCWORD_CLASS0);
		node_run(node_send);

		/* As the scans of a device, in the middle of the flood */
		for (unsigned int i = 0U; i < 3U; i++) {
			k_msleep(60);
			peer_listen(link, PHY_SYNCWORD_CLASS0);
			zassert_ok(k_sem_take(&peer_rx_sem, K_MSEC(100)), "Class %d, coding %d",
				   link->ch_class, link->coding);
			peer_stop();
			decode_frame(link, other.rx_data, other.rx_len);
			eta = check_bg_frame(other.rx_data);
			/*
			 * Some milliseconds more than are left: with a tick longer than a byte, the
			 * emulator gives what it sends in stretches, late for the other radio
			 */
			zassert_between_inclusive(eta, 400U - (60U + 40U) * (i + 1U) - 30U,
						  400U - 60U * (i + 1U) + 20U, "Scan %u: ETA %u", i,
						  eta);
		}

		peer_listen(link, PHY_SYNCWORD_CLASS1);
		zassert_ok(k_sem_take(&peer_rx_sem, K_SECONDS(1)), "Class %d, coding %d",
			   link->ch_class, link->coding);
		zassert_ok(k_sem_take(&node_tx_sem, K_SECONDS(1)));
		decode_frame(link, other.rx_data, other.rx_len);
		check_frame(other.rx_data, node.len);
	}
}

/* LoRa frames, each way: one LoRa packet with the same coded bytes */
ZTEST(sub_iot_phy_link, test_lora_frames)
{
	static const struct link_case cases[] = {
		{PHY_CLASS_LORA, PHY_CODING_PN9},
		{PHY_CLASS_LORA, PHY_CODING_FEC_PN9},
	};
	static const uint16_t lengths[] = {10U, 63U, 124U};
	/* The default factory settings */
	struct lora_modem_config config = {
		.frequency = 863100000U,
		.bandwidth = BW_125_KHZ,
		.datarate = SF_9,
		.coding_rate = CR_4_5,
		.preamble_len = 8U,
		.tx_power = 10,
		.packet_crc_disable = true,
	};

	peer_stop();
	RADIO_EMUL(set_lora_tx_callback)(radio_emul, lora_from_radio, NULL);
	PEER_EMUL(set_lora_tx_callback)(peer_emul, lora_from_peer, NULL);
	ARRAY_FOR_EACH_PTR(cases, link) {
		node.link = link;
		ARRAY_FOR_EACH(lengths, i) {
			uint16_t len = lengths[i];

			set_frame(node.data, len);
			node.len = len;
			node.eta = 0U;
			config.tx = false;
			zassert_ok(lora_config(peer, &config));
			other.rx_len = 0U;
			k_sem_reset(&peer_rx_sem);
			zassert_ok(lora_recv_async(peer, peer_recv_cb, UINT_TO_POINTER(1U)));
			node_run(node_send);
			zassert_ok(k_sem_take(&peer_rx_sem, K_SECONDS(3)), "Coding %d: %u bytes",
				   link->coding, len);
			zassert_ok(k_sem_take(&node_tx_sem, K_SECONDS(1)));
			decode_frame(link, other.rx_data, other.rx_len);
			check_frame(other.rx_data, len);
			zassert_ok(lora_recv_async(peer, NULL, NULL));

			set_frame(other.tx_data, len);
			other.tx_len = code_frame(link, other.tx_data, len);
			node_run(node_listen);
			config.tx = true;
			zassert_ok(lora_config(peer, &config));
			zassert_ok(lora_send(peer, other.tx_data, other.tx_len));
			zassert_ok(k_sem_take(&node_rx_sem, K_SECONDS(1)), "Coding %d: %u bytes",
				   link->coding, len);
			zassert_equal(node.received->hw_radio_packet.length, len);
			check_frame(node.received->hw_radio_packet.data, len);
			node_run(node_free_received);
		}
	}
}

static size_t add_preamble(const struct link_case *link, phy_syncword_class_t syncword_class,
			   uint8_t *out)
{
	size_t len = (link->ch_class == PHY_CLASS_HI_RATE) ? PREAMBLE_HI_RATE_CLASS
							   : PREAMBLE_LOW_RATE_CLASS;

	memset(out, 0xaa, len);
	sys_put_be16(sync_word(link, syncword_class), &out[len]);

	return len + SYNC_LEN;
}

/* The other way round. The answer to a foreground frame comes right after it. */
ZTEST(sub_iot_phy_link, test_flood_received)
{
	ARRAY_FOR_EACH_PTR(link_cases, link) {
		uint8_t bg[BG_FRAME_FEC_LEN];
		uint16_t frames = 0U;
		uint16_t eta;
		size_t pos = 0U;

		node.link = link;

		/* Announce the number of the frame: the test sets the time */
		while (pos < FLOOD_MAX - 32U) {
			if (pos > 0U) {
				pos += add_preamble(link, PHY_SYNCWORD_CLASS0, &other.tx_data[pos]);
			}

			memcpy(bg, bg_header, sizeof(bg_header));
			sys_put_be16(++frames, &bg[2]);
			sys_put_be16(crc_calculate(bg, 4), &bg[4]);
			memcpy(&other.tx_data[pos], bg, BACKGROUND_FRAME_LENGTH);
			pos += code_frame(link, &other.tx_data[pos], BACKGROUND_FRAME_LENGTH);
		}

		pos += add_preamble(link, PHY_SYNCWORD_CLASS1, &other.tx_data[pos]);
		set_frame(&other.tx_data[pos], 200U);
		other.tx_len = pos + code_frame(link, &other.tx_data[pos], 200U);

		peer_send(link, PHY_SYNCWORD_CLASS0);
		/* The first preamble goes by before the scan starts */
		k_msleep((link->ch_class == PHY_CLASS_LO_RATE) ? 100 : 5);
		node_run(node_scan);
		zassert_ok(k_sem_take(&node_rx_sem, K_MSEC(100)), "Class %d, coding %d",
			   link->ch_class, link->coding);
		zassert_equal(node.received->type, BACKGROUND_ADV);
		eta = check_bg_frame(node.received->hw_radio_packet.data);
		zassert_true(eta > 1U && eta < frames, "Frame %u of %u", eta, frames);
		node_run(node_free_received);

		node_run(node_listen);
		zassert_ok(k_sem_take(&node_rx_sem, K_SECONDS(1)), "Class %d, coding %d",
			   link->ch_class, link->coding);
		check_frame(node.received->hw_radio_packet.data, 200U);
		node_run(node_free_received);

		check_sent(20U);
		node_run(node_stop);
	}
}

/* Bit rate of a channel class */
static uint32_t class_bitrate(phy_channel_class_t ch_class)
{
	switch (ch_class) {
	case PHY_CLASS_LO_RATE:
		return 9600U;
	case PHY_CLASS_NORMAL_RATE:
		return 55555U;
	default:
		return 166667U;
	}
}

/*
 * The signal strength of a frame is that of its sender, even if the frame is over soon after its
 * sync word
 */
ZTEST(sub_iot_phy_link, test_short_frame_rssi)
{
	static const uint8_t lengths[] = {6U, 8U, 10U, 20U};

	ARRAY_FOR_EACH_PTR(link_cases, link) {
		uint32_t freq_hz =
			863000000U + ((link->ch_class == PHY_CLASS_LO_RATE) ? 12500U : 100000U);

		node.link = link;
		ARRAY_FOR_EACH(lengths, i) {
			/* The frame starts at different times within a tick */
			for (unsigned int n = 0U; n < 10U; n++) {
				uint8_t *const data = other.tx_data;
				size_t len = add_preamble(link, PHY_SYNCWORD_CLASS1, data);

				set_frame(&data[len], lengths[i]);
				len += code_frame(link, &data[len], lengths[i]);
				node_run(node_listen);
				k_busy_wait(1000U + 37U * n);
				zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, freq_hz,
								   class_bitrate(link->ch_class),
								   data, len, RSSI_DBM));
				zassert_ok(k_sem_take(&node_rx_sem, K_SECONDS(1)),
					   "Class %d, coding %d: %u bytes", link->ch_class,
					   link->coding, lengths[i]);
				zassert_equal(node.received->hw_radio_packet.rx_meta.rssi, RSSI_DBM,
					      "Class %d, coding %d: %d dBm for %u bytes",
					      link->ch_class, link->coding,
					      node.received->hw_radio_packet.rx_meta.rssi,
					      lengths[i]);
				check_frame(node.received->hw_radio_packet.data, lengths[i]);
				node_run(node_free_received);
			}
		}

		node_run(node_stop);
	}
}

#if RADIO_IS_SX1262
#define CMD_SET_PA_CONFIG 0x95U
#define CMD_SET_TX_PARAMS 0x8EU

static void count_power_cmds(const struct emul *target, const struct sx126x_emul_cmd *cmd,
			     void *user_data)
{
	unsigned int *count = user_data;

	ARG_UNUSED(target);

	*count += (cmd->opcode == CMD_SET_PA_CONFIG || cmd->opcode == CMD_SET_TX_PARAMS) ? 1U : 0U;
}

/* From a request to its answer the transmit power is not written again: it takes time */
ZTEST(sub_iot_phy_link, test_power_kept)
{
	unsigned int count = 0U;

	node.link = &link_cases[0];
	check_sent(20U);
	sx126x_emul_set_cmd_callback(radio_emul, count_power_cmds, &count);
	check_received(20U);
	check_sent(20U);
	sx126x_emul_set_cmd_callback(radio_emul, NULL, NULL);
	zassert_equal(count, 0U, "%u commands", count);
	node_run(node_stop);
}
#endif /* RADIO_IS_SX1262 */

static void *link_setup(void)
{
	zassert_true(device_is_ready(peer), "Radio of the test not ready");
	zassert_ok(stack_wait_ready(), "Stack not started");
	zassert_ok(run_on_stack(node_init, NULL));
	zassert_equal(node.err, SUCCESS);
	k_poll_signal_init(&peer_tx_signal);

	/*
	 * Both drivers do their work on the system work queue. The wake-up of the one holds up
	 * the interrupts of the other for longer than the FIFO of the SX1276 lasts at the high
	 * rate, which two devices do not do to each other.
	 */
	zassert_ok(lora_keep_awake(peer, true));

	return NULL;
}

static void link_before(void *fixture)
{
	ARG_UNUSED(fixture);

	/*
	 * An emulator gives what it sends on ticks, which can be further apart than the bytes on
	 * air: the SX1262 is not to take the time between them for the end of the carrier
	 */
	sx126x_emul_set_idle_noise(RADIO_IS_SX1262 ? radio_emul : peer_emul, false);
	RADIO_EMUL(set_tx_callback)(radio_emul, from_radio, NULL);
	PEER_EMUL(set_tx_callback)(peer_emul, from_peer, NULL);
	k_sem_reset(&node_tx_sem);
	k_sem_reset(&node_rx_sem);
	k_sem_reset(&peer_rx_sem);
}

static void link_after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)run_on_stack(node_stop, NULL);
	peer_stop();
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	PEER_EMUL(set_tx_callback)(peer_emul, NULL, NULL);
	RADIO_EMUL(set_lora_tx_callback)(radio_emul, NULL, NULL);
	PEER_EMUL(set_lora_tx_callback)(peer_emul, NULL, NULL);
#if RADIO_IS_SX1262
	sx126x_emul_set_cmd_callback(radio_emul, NULL, NULL);
#endif
}

ZTEST_SUITE(sub_iot_phy_link, NULL, link_setup, link_before, link_after, NULL);
