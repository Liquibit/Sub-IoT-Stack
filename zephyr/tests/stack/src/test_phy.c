/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the DASH7 physical layer (platform/phy.c) on an emulated radio, SX1276 or SX1262:
 * the timing of the calls that stop the radio, and of the RSSI measurements, frames longer than
 * the radio driver holds, also with a driver that refuses them, and advertising floods.
 */

#include <string.h>

#include <zephyr/drivers/emul.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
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
#include "scheduler.h"
#include "timer.h"

#include "MODULE_D7AP_defs.h"
#include "common.h"
#include "radio_emul.h"
#include "sub_iot_platform.h"

/* Sync word, and preamble of the frames after the first one in a low rate transmission */
#define SYNC_LEN        2U
#define FG_PREAMBLE_LEN 4U

static const struct emul *const radio_emul = EMUL_DT_GET(RADIO_NODE);

/* Frame long enough to stop the radio while it is on air: about 170 ms at 9.6 kbps */
#define FRAME_LEN 200U

/* Longest time the stack may take to stop the radio while it sends that frame */
#define STOP_TX_MAX_MS 400

/* Longest time the stack may take to stop a continuous wave: one chunk and a margin */
#define STOP_CW_MAX_MS 1200

/*
 * RSSI settling time of the low rate class with the default factory settings: start-up of the
 * 10.4 kHz SX127x filter and 8 RSSI samples, or of the 23.4 kHz SX126x filter
 */
#define LO_RATE_RSSI_WAIT_US (RADIO_IS_SX1262 ? 620 : 831)

/*
 * SX127x preamble detector of the low rate class with the default factory settings: on, 3
 * bytes, 15 chip errors, as the Sub-IoT SX127x driver sets it
 */
#define REG_PREAMBLE_DETECT        0x1FU
#define LO_RATE_PREAMBLE_DETECT    0xCFU

static K_SEM_DEFINE(tx_sem, 0, K_SEM_MAX_LIMIT);
static K_SEM_DEFINE(rssi_sem, 0, 1);

static atomic_t tx_count;
static packet_t *tx_done_packet;
static int16_t scan_rssi;

struct phy_call {
	error_t err;
	packet_t *packet;
	int64_t elapsed_us;
};

/* Foreground frames on the first low rate channel of the 868 MHz band */
static phy_tx_config_t tx_config(phy_coding_t coding)
{
	phy_tx_config_t config = {
		.syncword_class = PHY_SYNCWORD_CLASS1,
		.eirp = 10,
	};

	config.channel_id.channel_header.ch_coding = coding;
	config.channel_id.channel_header.ch_class = PHY_CLASS_LO_RATE;
	config.channel_id.channel_header.ch_freq_band = PHY_BAND_868;
	config.channel_id.center_freq_index = 0;

	return config;
}

static void tx_callback(packet_t *packet)
{
	tx_done_packet = packet;
	atomic_inc(&tx_count);
	k_sem_give(&tx_sem);
}

static void rssi_callback(int16_t rssi)
{
	scan_rssi = rssi;
	k_sem_give(&rssi_sem);
}

static int64_t elapsed_us(uint64_t start_cycles)
{
	return (int64_t)k_cyc_to_us_floor64(k_cycle_get_64() - start_cycles);
}

static void phy_init_on_stack(void *arg)
{
	struct phy_call *call = arg;

	packet_queue_init();
	call->err = phy_init();
}

static void send_on_stack(void *arg)
{
	struct phy_call *call = arg;
	phy_tx_config_t config = tx_config(PHY_CODING_PN9);
	hw_radio_packet_t *hw_packet;

	call->packet = packet_queue_alloc_packet();
	if (call->packet == NULL) {
		call->err = ENOMEM;
		return;
	}

	hw_packet = &call->packet->hw_radio_packet;
	hw_packet->length = FRAME_LEN;
	hw_packet->data[0] = FRAME_LEN - 1U;
	memset(&hw_packet->data[1], 0x5a, FRAME_LEN - 1U);

	call->err = phy_send_packet(hw_packet, &config, tx_callback);
}

static void send_and_stop_on_stack(void *arg)
{
	struct phy_call *call = arg;
	uint64_t start;

	send_on_stack(call);
	if (call->err != SUCCESS) {
		return;
	}

	start = k_cycle_get_64();
	(void)hw_radio_set_idle();
	call->elapsed_us = elapsed_us(start);
}

static void free_packet_on_stack(void *arg)
{
	packet_queue_free_packet(arg);
}

static void cw_on_stack(void *arg)
{
	phy_tx_config_t config = tx_config(PHY_CODING_CW);

	phy_continuous_tx(&config, POINTER_TO_UINT(arg), tx_callback);
}

static void set_idle_on_stack(void *arg)
{
	ARG_UNUSED(arg);

	(void)hw_radio_set_idle();
}

static void energy_scan_on_stack(void *arg)
{
	struct phy_call *call = arg;
	channel_id_t channel = tx_config(PHY_CODING_PN9).channel_id;
	uint64_t start = k_cycle_get_64();

	call->err = phy_start_energy_scan(&channel, rssi_callback, 0);
	call->elapsed_us = elapsed_us(start);
}

/* The second one starts with the radio awake: its time is not the one the TCXO takes to start */
static void energy_scan_awake_on_stack(void *arg)
{
	energy_scan_on_stack(arg);
	energy_scan_on_stack(arg);
}

static void lora_energy_scan_on_stack(void *arg)
{
	struct phy_call *call = arg;
	channel_id_t channel = tx_config(PHY_CODING_PN9).channel_id;

	/* The LoRa class of Sub-IoT, which the stack only declares for its SX127x driver */
	channel.channel_header.ch_class = (phy_channel_class_t)1;
	call->err = phy_start_energy_scan(&channel, rssi_callback, 0);
}

static void free_packet(packet_t *packet)
{
	if (packet != NULL) {
		zassert_ok(run_on_stack(free_packet_on_stack, packet));
	}
}

static void *phy_setup(void)
{
	struct phy_call call = {0};

#if RADIO_IS_SX1262
	if (RADIO_TX_LEN_LIMITED) {
		sx126x_emul_set_revision(radio_emul, SX126X_EMUL_REVISION_Z);
	}
#endif

	zassert_ok(stack_wait_ready(), "Stack not started");
	zassert_ok(run_on_stack(phy_init_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "PHY initialization failed (%d)", call.err);

	return NULL;
}

static void phy_before(void *fixture)
{
	ARG_UNUSED(fixture);

	k_sem_reset(&tx_sem);
	k_sem_reset(&rssi_sem);
	atomic_clear(&tx_count);
	tx_done_packet = NULL;
}

ZTEST(sub_iot_phy, test_tx_done)
{
	struct phy_call call = {0};

	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Transmission not started (%d)", call.err);

	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "Transmission not reported");
	zassert_equal_ptr(tx_done_packet, call.packet, "Other packet reported");
	zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);

	free_packet(call.packet);
}

/* Stopping the radio waits for the end of the frame on air, not for a timeout */
ZTEST(sub_iot_phy, test_stop_during_tx)
{
	struct phy_call call = {0};

	zassert_ok(run_on_stack(send_and_stop_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Transmission not started (%d)", call.err);
	zassert_true(call.elapsed_us < (STOP_TX_MAX_MS * USEC_PER_MSEC), "Radio stopped in %lld us",
		     call.elapsed_us);
	zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);

	/* The data link layer stops the radio to remove its callback */
	k_msleep(STOP_TX_MAX_MS);
	zassert_equal(atomic_get(&tx_count), 0, "Transmission given up on reported");

	free_packet(call.packet);
}

/* A continuous wave without end leaves the stack running, which stops it */
ZTEST(sub_iot_phy, test_cw_stop)
{
	uint64_t start;
	int64_t elapsed;

	zassert_ok(run_on_stack(cw_on_stack, UINT_TO_POINTER(0)));

	/* Several chunks later, the carrier is still on air */
	k_msleep(2500);
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX, "No continuous wave");

	/* The stack runs its tasks between chunks, so it stops the carrier within one */
	start = k_cycle_get_64();
	zassert_ok(run_on_stack(set_idle_on_stack, NULL), "Stack blocked");
	elapsed = elapsed_us(start);
	zassert_true(elapsed < (STOP_CW_MAX_MS * USEC_PER_MSEC), "Stack blocked for %lld us",
		     elapsed);

	k_msleep(1);
	zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX,
			  "Continuous wave not stopped");
	zassert_equal(atomic_get(&tx_count), 0, "Stopped continuous wave reported");
}

/* A continuous wave with a time period ends by itself and is reported */
ZTEST(sub_iot_phy, test_cw_period)
{
	uint64_t start = k_cycle_get_64();
	int64_t elapsed;

	zassert_ok(run_on_stack(cw_on_stack, UINT_TO_POINTER(2)));
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(4)), "End of the continuous wave not reported");
	elapsed = elapsed_us(start);

	zassert_true(elapsed >= (2 * USEC_PER_SEC), "Continuous wave ended after %lld us", elapsed);
	zassert_is_null(tx_done_packet);
	zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);
}

/* The RSSI is read once the receiver has settled, as with the Sub-IoT SX127x driver */
ZTEST(sub_iot_phy, test_energy_scan_settling)
{
	struct phy_call call = {0};

	zassert_ok(run_on_stack(energy_scan_awake_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Energy scan failed (%d)", call.err);
	zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
	zassert_not_equal(scan_rssi, HW_RSSI_INVALID, "RSSI not read");
	zassert_true(call.elapsed_us >= LO_RATE_RSSI_WAIT_US, "RSSI read after %lld us",
		     call.elapsed_us);
}

/* A channel the radio cannot scan fails the CCA, rather than leaving the DLL waiting */
ZTEST(sub_iot_phy, test_energy_scan_unsupported_channel)
{
	struct phy_call call = {0};

	zassert_ok(run_on_stack(lora_energy_scan_on_stack, &call));
	zassert_equal(call.err, EINVAL, "Energy scan returned %d", call.err);
	zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
	zassert_equal(scan_rssi, HW_RSSI_INVALID, "RSSI %d reported", scan_rssi);
}

/* What the emulated radio sent */
#define AIR_MAX 2048U

static struct {
	uint8_t data[AIR_MAX];
	size_t len;
	unsigned int transmissions;
	uint32_t freq_hz;
	uint32_t bitrate;
} air;

static void air_cb(const struct emul *target, uint32_t freq_hz, uint32_t bitrate,
		   const uint8_t *data, size_t len, bool end, void *user_data)
{
	ARG_UNUSED(target);
	ARG_UNUSED(user_data);

	air.freq_hz = freq_hz;
	air.bitrate = bitrate;
	len = MIN(len, sizeof(air.data) - air.len);
	memcpy(&air.data[air.len], data, len);
	air.len += len;
	if (end) {
		air.transmissions++;
	}
}

static void air_listen(void)
{
	memset(&air, 0, sizeof(air));
	RADIO_EMUL(set_tx_callback)(radio_emul, air_cb, NULL);
}

/* Frame to send, and the arguments of the background advertising */
static struct {
	struct phy_call call;
	uint16_t len;
	phy_coding_t coding;
	uint8_t dll_header[2];
	uint16_t eta;
	packet_t *received;
} frame;

static K_SEM_DEFINE(rx_sem, 0, 1);

static void fill_frame(uint8_t *data)
{
	data[0] = frame.len - 1U;
	for (unsigned int i = 1U; i < frame.len; i++) {
		data[i] = (uint8_t)(i * 37U);
	}
}

static void send_frame_on_stack(void *arg)
{
	phy_tx_config_t config = tx_config(frame.coding);

	ARG_UNUSED(arg);

	frame.call.packet = packet_queue_alloc_packet();
	if (frame.call.packet == NULL) {
		frame.call.err = ENOMEM;
		return;
	}

	frame.call.packet->hw_radio_packet.length = frame.len;
	fill_frame(frame.call.packet->hw_radio_packet.data);
	if (frame.eta > 0U) {
		hw_radio_packet_t *hw_packet = &frame.call.packet->hw_radio_packet;

		frame.call.err = phy_send_packet_with_advertising(hw_packet, &config,
								  frame.dll_header, frame.eta,
								  tx_callback);
	} else {
		frame.call.err = phy_send_packet(&frame.call.packet->hw_radio_packet, &config,
						 tx_callback);
	}
}

/* Mode of the radio while the upper layer handles a frame */
static uint8_t rx_mode;

static void rx_callback(packet_t *packet)
{
	rx_mode = RADIO_EMUL(get_mode)(radio_emul);
	frame.received = packet;
	k_sem_give(&rx_sem);
}

static void start_rx_on_stack(void *arg)
{
	channel_id_t channel = tx_config(frame.coding).channel_id;

	ARG_UNUSED(arg);

	frame.call.err = phy_start_rx(&channel, PHY_SYNCWORD_CLASS1, rx_callback);
}

static void stop_rx_on_stack(void *arg)
{
	ARG_UNUSED(arg);

	(void)phy_stop_rx();
}

/* The frame as Sub-IoT codes it */
static size_t expected_frame(uint8_t *out)
{
	size_t len = frame.len;

	fill_frame(out);
	if (frame.coding == PHY_CODING_FEC_PN9) {
		len = fec_encode(out, frame.len);
	}

	pn9_encode(out, len);

	return len;
}

/* A FEC coded frame longer than the radio driver holds goes out and comes back in */
ZTEST(sub_iot_phy, test_long_fec_frame)
{
	static uint8_t expected[2U * (255U + 3U)];
	size_t len;

	/* It takes a radio that sends more than 255 bytes in a packet */
	if (RADIO_TX_LEN_LIMITED) {
		ztest_test_skip();
	}

	frame.len = 200U;
	frame.coding = PHY_CODING_FEC_PN9;
	frame.eta = 0U;
	len = expected_frame(expected);
	zassert_equal(len, fec_calculated_decoded_length(frame.len));
	zassert_true(len > 255U);

	air_listen();
	zassert_ok(run_on_stack(send_frame_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Transmission not started (%d)", frame.call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(2)), "Transmission not reported");
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	free_packet(frame.call.packet);

	/* Preamble and sync word, then the coded frame */
	zassert_equal(air.transmissions, 1U);
	zassert_true(air.len > len);
	zassert_mem_equal(&air.data[air.len - len], expected, len);

	/* Received from the air as it was sent */
	k_sem_reset(&rx_sem);
	frame.received = NULL;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);
	zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate, air.data,
					   air.len, -60));
	zassert_ok(k_sem_take(&rx_sem, K_SECONDS(2)), "Frame not received");
	zassert_ok(run_on_stack(stop_rx_on_stack, NULL));
	zassert_equal(frame.received->hw_radio_packet.length, frame.len);
	zassert_equal(frame.received->hw_radio_packet.data[0], frame.len - 1U);
	for (unsigned int i = 1U; i < frame.len; i++) {
		zassert_equal(frame.received->hw_radio_packet.data[i], (uint8_t)(i * 37U),
			      "Byte %u", i);
	}

	free_packet(frame.received);
}

/* Most bytes of a packet the PHY hands over at its start: it has more to send if it does */
#define TX_START_LEN 255U

/* The radio cannot send packets longer than that */
static bool tx_len_limited;

int __real_lora_radio_send_async(const struct device *dev, uint8_t *data_buf, uint32_t data_len,
				 struct k_poll_signal *async);
int __wrap_lora_radio_send_async(const struct device *dev, uint8_t *data_buf, uint32_t data_len,
				 struct k_poll_signal *async);

int __wrap_lora_radio_send_async(const struct device *dev, uint8_t *data_buf, uint32_t data_len,
				 struct k_poll_signal *async)
{
	if (tx_len_limited && (data_len == TX_START_LEN)) {
		return -ENOTSUP;
	}

	return __real_lora_radio_send_async(dev, data_buf, data_len, async);
}

/*
 * The DLL halts if a transmission does not start: one the radio refuses for its length starts,
 * and ends as a frame lost on air
 */
ZTEST(sub_iot_phy, test_long_frame_refused)
{
	static const struct {
		uint16_t len;
		phy_coding_t coding;
		uint16_t eta;
		unsigned int transmissions;
	} frames[] = {
		/* A frame of more than 255 coded bytes, and a flood before a short one */
		{200U, PHY_CODING_FEC_PN9, 0U, 0U},
		{10U, PHY_CODING_PN9, 500U, 0U},
		/* The radio still sends the frames that fit */
		{200U, PHY_CODING_PN9, 0U, 1U},
	};

	/* The driver of such a radio does it by itself */
	tx_len_limited = !RADIO_TX_LEN_LIMITED;
	ARRAY_FOR_EACH_PTR(frames, f) {
		frame.len = f->len;
		frame.coding = f->coding;
		frame.eta = f->eta;

		air_listen();
		zassert_ok(run_on_stack(send_frame_on_stack, NULL));
		zassert_equal(frame.call.err, SUCCESS, "Transmission not started (%d)",
			      frame.call.err);
		zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "Transmission not reported");
		zassert_equal_ptr(tx_done_packet, frame.call.packet, "Other packet reported");
		zassert_equal(air.transmissions, f->transmissions);
		RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
		free_packet(frame.call.packet);
	}

	zassert_equal(atomic_get(&tx_count), ARRAY_SIZE(frames), "Reported more than once");
	tx_len_limited = false;
	frame.eta = 0U;
}

/* Send a FEC coded frame of frame.len bytes, then receive it: NULL if the receiver drops it */
static packet_t *fec_frame_round_trip(void)
{
	frame.coding = PHY_CODING_FEC_PN9;
	frame.eta = 0U;

	air_listen();
	zassert_ok(run_on_stack(send_frame_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Transmission not started (%d)", frame.call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(2)), "Transmission not reported");
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	free_packet(frame.call.packet);

	k_sem_reset(&rx_sem);
	frame.received = NULL;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);
	zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate, air.data,
					   air.len, -60));
	(void)k_sem_take(&rx_sem, K_SECONDS(2));
	zassert_ok(run_on_stack(stop_rx_on_stack, NULL));

	return frame.received;
}

/*
 * The receiver reads what the Sub-IoT driver reads of a FEC frame: an odd length without the
 * end of its terminator, and no frame whose length byte gives more than 510 coded bytes
 */
ZTEST(sub_iot_phy, test_fec_frame_lengths)
{
	static const uint16_t lengths[] = {201U, 253U};
	packet_t *received;

	/* It takes a radio that sends more than 255 bytes in a packet */
	if (RADIO_TX_LEN_LIMITED) {
		ztest_test_skip();
	}

	ARRAY_FOR_EACH(lengths, i) {
		frame.len = lengths[i];
		received = fec_frame_round_trip();
		zassert_not_null(received, "Frame of %u bytes not received", frame.len);
		zassert_equal(received->hw_radio_packet.length, frame.len);
		for (unsigned int j = 1U; j < frame.len; j++) {
			zassert_equal(received->hw_radio_packet.data[j], (uint8_t)(j * 37U),
				      "Byte %u of %u", j, frame.len);
		}

		free_packet(received);
	}

	/* Length byte 253: 512 coded bytes, which Sub-IoT devices do not read */
	frame.len = 254U;
	received = fec_frame_round_trip();
	zassert_is_null(received, "Frame of %u bytes received", frame.len);
}

static uint8_t mode_after_idle;

static void idle_then_send_on_stack(void *arg)
{
	(void)hw_radio_set_idle();
	mode_after_idle = RADIO_EMUL(get_mode)(radio_emul);
	send_on_stack(arg);
}

static void sleep_on_stack(void *arg)
{
	ARG_UNUSED(arg);

	phy_switch_to_sleep_mode();
}

static void nothing_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
}

/* Wait until the work queue ran what it had queued: the sleep, once the stack is idle */
static void stack_flush(void)
{
	static K_WORK_DEFINE(nothing_work, nothing_work_handler);
	struct k_work_sync sync;

	(void)k_work_submit_to_queue(&sub_iot_work_q, &nothing_work);
	(void)k_work_flush(&nothing_work, &sync);
}

/*
 * The radio sleeps once the stack is idle: the DLL asks for sleep right before it transmits,
 * and the transmission starts without the start-up time of the TCXO, as with Sub-IoT
 */
ZTEST(sub_iot_phy, test_sleep_after_stack_returns)
{
	struct phy_call call = {0};

	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);

	zassert_ok(run_on_stack(idle_then_send_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Transmission not started (%d)", call.err);
	zassert_equal(mode_after_idle, RADIO_MODE_STANDBY, "Mode %u after idle", mode_after_idle);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "Transmission not reported");
	free_packet(call.packet);

	/* Asleep once the stack has returned */
	zassert_ok(run_on_stack(sleep_on_stack, NULL));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_STANDBY);
	stack_flush();
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
}

static struct phy_call posted_call;

static void posted_send_task(void *arg)
{
	ARG_UNUSED(arg);

	mode_after_idle = RADIO_EMUL(get_mode)(radio_emul);
	send_on_stack(&posted_call);
}

/* As the DLL does for a CCA, the operation comes from a timer event expiring at once */
static void idle_then_post_send_on_stack(void *arg)
{
	struct phy_call *call = arg;

	(void)hw_radio_set_idle();
	(void)sched_register_task(&posted_send_task);
	call->err = timer_post_task_delay(&posted_send_task, 0);
}

/* The radio stays awake for an operation the stack posts after it asked for sleep */
ZTEST(sub_iot_phy, test_sleep_after_stack_idle)
{
	struct phy_call call = {0};

	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);

	posted_call = (struct phy_call){0};
	zassert_ok(run_on_stack(idle_then_post_send_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Timer event not posted (%d)", call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "Transmission not reported");
	zassert_equal(posted_call.err, SUCCESS, "Transmission not started (%d)", posted_call.err);
	zassert_equal(mode_after_idle, RADIO_MODE_STANDBY, "Mode %u after idle", mode_after_idle);
	free_packet(posted_call.packet);

	zassert_ok(run_on_stack(sleep_on_stack, NULL));
	stack_flush();
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
}

/* Receiver bandwidth of the low rate class in the factory settings file */
#define LO_RATE_RX_BW_OFFSET 1U

/* Start a reception with a bandwidth that no radio has */
static void rx_error_on_stack(void *arg)
{
	uint8_t saved[sizeof(uint32_t)];
	uint8_t rx_bw[sizeof(uint32_t)];
	uint32_t length = sizeof(saved);

	frame.call.err = SUCCESS;
	if (d7ap_fs_read_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LO_RATE_RX_BW_OFFSET, saved,
			      &length, ROOT_AUTH) != 0) {
		return;
	}

	sys_put_be32(1000000U, rx_bw);
	(void)d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LO_RATE_RX_BW_OFFSET, rx_bw,
				 sizeof(rx_bw), ROOT_AUTH);
	start_rx_on_stack(arg);
	(void)d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LO_RATE_RX_BW_OFFSET, saved,
				 sizeof(saved), ROOT_AUTH);
}

/* The radio does not stay awake for a reception that did not start */
ZTEST(sub_iot_phy, test_sleep_after_rx_error)
{
	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);

	zassert_ok(run_on_stack(rx_error_on_stack, NULL));
	zassert_equal(frame.call.err, FAIL, "Reception started (%d)", frame.call.err);
	stack_flush();
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
}

/* Scans between two updates of the DLL status file */
#define STATUS_WRITE_PERIOD 100U

static unsigned int status_writes;
static uint8_t status_write_mode;

static void status_written(uint8_t file_id)
{
	ARG_UNUSED(file_id);

	status_writes++;
	status_write_mode = RADIO_EMUL(get_mode)(radio_emul);
}

/*
 * A response can come right after the request: the radio receives before the DLL status file,
 * which takes milliseconds in an EEPROM, is written
 */
ZTEST(sub_iot_phy, test_status_written_while_receiving)
{
	status_writes = 0U;
	zassert_true(d7ap_fs_register_file_modified_callback(D7A_FILE_DLL_STATUS_FILE_ID,
							     status_written));

	frame.coding = PHY_CODING_PN9;
	for (size_t i = 0; i < STATUS_WRITE_PERIOD; i++) {
		zassert_ok(run_on_stack(start_rx_on_stack, NULL));
		zassert_equal(frame.call.err, SUCCESS);
	}

	(void)d7ap_fs_unregister_file_modified_callback(D7A_FILE_DLL_STATUS_FILE_ID);
	zassert_ok(run_on_stack(set_idle_on_stack, NULL));

	zassert_equal(status_writes, 1U, "%u writes", status_writes);
	zassert_equal(status_write_mode, RADIO_MODE_RX, "Written in mode %u", status_write_mode);
}

/*
 * An advertising flood is one transmission: background frames back to back, each announcing
 * the time left until the foreground frame, which ends it.
 */
ZTEST(sub_iot_phy, test_advertising_flood)
{
	static uint8_t expected[255];
	uint8_t pn9_seq[BACKGROUND_FRAME_LENGTH] = {0};
	uint16_t last_eta = UINT16_MAX;
	unsigned int frames = 0U;
	int32_t gap;
	size_t period = 0U;
	size_t last_pos = 0U;
	size_t len;

	/* It takes a radio that sends more than 255 bytes in a packet */
	if (RADIO_TX_LEN_LIMITED) {
		ztest_test_skip();
	}

	frame.len = 10U;
	frame.coding = PHY_CODING_PN9;
	frame.dll_header[0] = 0x11U;
	frame.dll_header[1] = 0x22U;
	frame.eta = 500U;
	len = expected_frame(expected);
	pn9_encode(pn9_seq, sizeof(pn9_seq));

	air_listen();
	zassert_ok(run_on_stack(send_frame_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Advertising not started (%d)", frame.call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(3)), "Transmission not reported");
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	free_packet(frame.call.packet);
	frame.eta = 0U;

	zassert_equal(air.transmissions, 1U, "Flood sent in %u transmissions", air.transmissions);
	zassert_mem_equal(&air.data[air.len - len], expected, len);

	/* The background frames, found by their header and CRC */
	for (size_t pos = 0U; (pos + BACKGROUND_FRAME_LENGTH) <= (air.len - len); pos++) {
		uint8_t bg[BACKGROUND_FRAME_LENGTH];
		uint16_t eta;

		for (unsigned int i = 0U; i < BACKGROUND_FRAME_LENGTH; i++) {
			bg[i] = air.data[pos + i] ^ pn9_seq[i];
		}

		if ((bg[0] != frame.dll_header[0]) || (bg[1] != frame.dll_header[1]) ||
		    (sys_get_be16(&bg[4]) != crc_calculate(bg, 4))) {
			continue;
		}

		eta = sys_get_be16(&bg[2]);
		zassert_true((eta >= 1U) && (eta < last_eta), "ETA %u after %u", eta, last_eta);

		/*
		 * As the first frame of Sub-IoT, every ETA counts down to the end of Tsched:
		 * the foreground frame, its preamble of 4 bytes and sync word before it,
		 * follows the start-up time of a foreground scan and Tcalc (4 ticks) later
		 */
		gap = (int32_t)((((air.len - len - SYNC_LEN - FG_PREAMBLE_LEN) -
				  (pos + BACKGROUND_FRAME_LENGTH)) *
				 8U * 1024U) /
				air.bitrate);
		zassert_true((gap >= (int32_t)eta + BG_ADV_FG_SCAN_STARTUP_TIME + 4 - 2) &&
				     (gap <= (int32_t)eta + BG_ADV_FG_SCAN_STARTUP_TIME + 4 + 1),
			     "Foreground frame %d ticks after a frame announcing %u", gap, eta);
		if (frames == 1U) {
			period = pos - last_pos;
		} else if (frames > 1U) {
			zassert_equal(pos - last_pos, period, "Gap before frame %u", frames);
		}

		last_eta = eta;
		last_pos = pos;
		frames++;
	}

	/* About 500 ms of frames of about 13 bytes at 9.6 kbps */
	zassert_true(frames > 20U, "%u background frames", frames);
	zassert_true(last_eta < 30U, "Last ETA %u", last_eta);
}

static void bg_scan_on_stack(void *arg)
{
	phy_rx_config_t config = {
		.channel_id = tx_config(frame.coding).channel_id,
		.syncword_class = PHY_SYNCWORD_CLASS0,
		.rssi_thr = -100,
	};

	ARG_UNUSED(arg);

	frame.call.err = phy_start_background_scan(&config, rx_callback);
}

/*
 * A CCA and a background scan see the signal on the channel although they read its level right
 * after the reception starts, each time and not only the first one: a busy channel is not taken
 * for a free one, and the scan does not stop before a frame can come
 */
ZTEST(sub_iot_phy, test_scan_busy_channel)
{
	static uint8_t carrier[800];
	struct phy_call call = {0};

	/* The channel, from a frame sent on it */
	air_listen();
	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Transmission not started (%d)", call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "Transmission not reported");
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	free_packet(call.packet);

	/* No preamble and no sync word in it, for about 660 ms */
	memset(carrier, 0xff, sizeof(carrier));
	frame.coding = PHY_CODING_PN9;
	zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate, carrier,
					   sizeof(carrier), -60));
	for (unsigned int i = 0U; i < 8U; i++) {
		zassert_ok(run_on_stack(energy_scan_on_stack, &call));
		zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
		zassert_within(scan_rssi, -60, 1, "%d dBm in energy scan %u", scan_rssi, i);

		zassert_ok(run_on_stack(bg_scan_on_stack, NULL));
		zassert_equal(frame.call.err, SUCCESS, "Background scan %u stopped", i);
		zassert_ok(run_on_stack(stop_rx_on_stack, NULL));

		/* With and without the radio going to sleep in between */
		k_msleep((i % 2U) * 20);
	}

	/* The channel is free */
	k_msleep(1000);
	zassert_ok(run_on_stack(energy_scan_on_stack, &call));
	zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
	zassert_true(scan_rssi < -100, "%d dBm on a free channel", scan_rssi);
	zassert_ok(run_on_stack(bg_scan_on_stack, NULL));
	zassert_equal(frame.call.err, FAIL, "Background scan not stopped");
}

/* A background scan in the middle of a FEC coded flood receives one of its frames */
ZTEST(sub_iot_phy, test_background_scan)
{
	hw_radio_packet_t *hw_packet;
	uint16_t eta;

	/* It takes a radio that sends more than 255 bytes in a packet */
	if (RADIO_TX_LEN_LIMITED) {
		ztest_test_skip();
	}

	frame.len = 10U;
	frame.coding = PHY_CODING_FEC_PN9;
	frame.dll_header[0] = 0x33U;
	frame.dll_header[1] = 0x44U;
	frame.eta = 300U;

	air_listen();
	zassert_ok(run_on_stack(send_frame_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Advertising not started (%d)", frame.call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(3)), "Transmission not reported");
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	free_packet(frame.call.packet);
	frame.eta = 0U;
	zassert_equal(air.transmissions, 1U);

	/* The scan starts with the radio asleep, as in the stack */
	zassert_ok(run_on_stack(sleep_on_stack, NULL));
	stack_flush();
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);

	k_sem_reset(&rx_sem);
	frame.received = NULL;
	zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate, air.data,
					   air.len, -60));
	k_msleep(50);
	zassert_ok(run_on_stack(bg_scan_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Scan not started (%d)", frame.call.err);
#if !RADIO_IS_SX1262
	zassert_equal(sx127x_emul_reg_peek(radio_emul, REG_PREAMBLE_DETECT),
		      LO_RATE_PREAMBLE_DETECT, "Preamble detector not from the factory settings");
#endif
	zassert_ok(k_sem_take(&rx_sem, K_SECONDS(1)), "No background frame received");

	zassert_equal(frame.received->type, BACKGROUND_ADV);
	hw_packet = &frame.received->hw_radio_packet;
	zassert_equal(hw_packet->length, BACKGROUND_FRAME_LENGTH);
	zassert_equal(hw_packet->data[0], frame.dll_header[0]);
	zassert_equal(hw_packet->data[1], frame.dll_header[1]);
	zassert_equal(sys_get_be16(&hw_packet->data[4]), crc_calculate(hw_packet->data, 4));
	eta = sys_get_be16(&hw_packet->data[2]);
	zassert_true((eta > 0U) && (eta < 300U), "ETA %u", eta);
	free_packet(frame.received);

	/* Awake for the upper layer, which drops the frame here, then asleep */
	zassert_equal(rx_mode, RADIO_MODE_STANDBY, "Mode %u in the callback", rx_mode);
	stack_flush();
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);

	/* Let the rest of the flood go by */
	k_msleep(400);
}

ZTEST_SUITE(sub_iot_phy, NULL, phy_setup, phy_before, NULL, NULL);
