/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the DASH7 physical layer (platform/phy.c) on an emulated radio, SX1276 or SX1262:
 * the timing of the calls that stop the radio, and of the RSSI measurements, frames longer than
 * the radio driver holds, also with a driver that refuses them, advertising floods, the LoRa
 * channel class, and the RSSI offset of the factory settings.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/eeprom.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "crc.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "fec.h"
#include "fs.h"
#include "hwblockdevice.h"
#include "hwradio.h"
#include "packet_queue.h"
#include "phy.h"
#include "platform.h"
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

/* Scheduling period of the devices an advertising flood wakes up, in ticks */
#define FLOOD_TSCHED 500U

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

/*
 * What the driver sends for each LoRa configuration, also one that changes nothing: a command to an
 * SX126x that slept, a register of the SX127x
 */
#define CMD_CALIBRATE_IMAGE   0x98U
#define REG_LR_PAYLOAD_LENGTH 0x22U

static K_SEM_DEFINE(tx_sem, 0, K_SEM_MAX_LIMIT);
static K_SEM_DEFINE(rssi_sem, 0, 1);

static atomic_t tx_count;
static packet_t *tx_done_packet;
static int16_t scan_rssi;

/* Class of the channel the tests use */
static phy_channel_class_t channel_class = PHY_CLASS_LO_RATE;

struct phy_call {
	error_t err;
	packet_t *packet;
	int64_t elapsed_us;
};

/* Foreground frames on the first channel of the class in the 868 MHz band */
static phy_tx_config_t tx_config(phy_coding_t coding)
{
	phy_tx_config_t config = {
		.syncword_class = PHY_SYNCWORD_CLASS1,
		.eirp = 10,
	};

	config.channel_id.channel_header.ch_coding = coding;
	config.channel_id.channel_header.ch_class = channel_class;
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

/* Failures of the radio driver, see the wrappers of its functions */
static struct radio_fault {
	/* Receptions and transmissions that do not start, with this error */
	unsigned int rx_fails;
	unsigned int tx_fails;
	int err;
	/* Attempts to initialize the radio that fail */
	unsigned int init_fails;
	/* Transmissions start, but the driver does not tell their end */
	bool tx_end_lost;
} radio_fault;

/* Restarts of the device asked for. They return here, unlike on a device. */
static unsigned int restarts;

void __wrap_sub_iot_restart(void);

void __wrap_sub_iot_restart(void)
{
	restarts++;
}

int __real_z_impl_device_init(const struct device *dev);
int __wrap_z_impl_device_init(const struct device *dev);

int __wrap_z_impl_device_init(const struct device *dev)
{
	if (radio_fault.init_fails > 0U) {
		radio_fault.init_fails--;
		return -EIO;
	}

	return __real_z_impl_device_init(dev);
}

int __real_lora_radio_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data);
int __wrap_lora_radio_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data);

int __wrap_lora_radio_recv_async(const struct device *dev, lora_recv_cb cb, void *user_data)
{
	if ((cb != NULL) && (radio_fault.rx_fails > 0U)) {
		radio_fault.rx_fails--;
		return radio_fault.err;
	}

	return __real_lora_radio_recv_async(dev, cb, user_data);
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
	channel_class = PHY_CLASS_LO_RATE;
	radio_fault = (struct radio_fault){0};
	restarts = 0U;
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

	if (radio_fault.tx_fails > 0U) {
		radio_fault.tx_fails--;
		return radio_fault.err;
	}

	if (radio_fault.tx_end_lost) {
		return 0;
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

static void cont_tx_pn9_on_stack(void *arg)
{
	phy_tx_config_t config = tx_config(PHY_CODING_PN9);

	phy_continuous_tx(&config, POINTER_TO_UINT(arg), tx_callback);
}

/* LoRa spreading factor in the factory settings file */
#define LORA_SF_OFFSET 52U

static void invalid_lora_cont_tx_on_stack(void *arg)
{
	uint8_t invalid = 0U;
	uint8_t saved = 0U;
	uint32_t length = sizeof(saved);

	(void)d7ap_fs_read_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LORA_SF_OFFSET, &saved, &length,
				ROOT_AUTH);
	(void)d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LORA_SF_OFFSET, &invalid,
				 sizeof(invalid), ROOT_AUTH);
	channel_class = PHY_CLASS_LORA;
	cont_tx_pn9_on_stack(arg);
	(void)d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LORA_SF_OFFSET, &saved,
				 sizeof(saved), ROOT_AUTH);
}

static void set_rx_bw_on_stack(void *arg)
{
	uint8_t rx_bw[sizeof(uint32_t)];

	sys_put_be32(POINTER_TO_UINT(arg), rx_bw);
	frame.call.err = d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LO_RATE_RX_BW_OFFSET,
					    rx_bw, sizeof(rx_bw), ROOT_AUTH);
}

static void get_rx_bw_on_stack(void *arg)
{
	uint8_t rx_bw[sizeof(uint32_t)] = {0};
	uint32_t length = sizeof(rx_bw);

	frame.call.err = d7ap_fs_read_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LO_RATE_RX_BW_OFFSET,
					   rx_bw, &length, ROOT_AUTH);
	*(uint32_t *)arg = sys_get_be32(rx_bw);
}

/*
 * A reception that the radio refuses, for a bandwidth that no radio has here, does not keep it
 * awake, nor restart the device: that would not change the factory settings. It starts with the
 * settings that are right.
 */
ZTEST(sub_iot_phy, test_rx_refused)
{
	uint32_t rx_bw;

	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);

	zassert_ok(run_on_stack(get_rx_bw_on_stack, &rx_bw));
	zassert_ok(frame.call.err);
	zassert_ok(run_on_stack(set_rx_bw_on_stack, UINT_TO_POINTER(1000000U)));
	zassert_ok(frame.call.err);

	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, FAIL, "Reception started (%d)", frame.call.err);
	k_sleep(K_SECONDS(60));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
	zassert_equal(restarts, 0U);

	zassert_ok(run_on_stack(set_rx_bw_on_stack, UINT_TO_POINTER(rx_bw)));
	stack_flush();
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX, "Reception not started");

	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
}

/* A device that scans all the time would stay deaf after a reception that does not start */
ZTEST(sub_iot_phy, test_rx_retried)
{
	/* The driver can also lose its configuration, and then says that it has none */
	static const int errors[] = {-EIO, -EINVAL};

	frame.coding = PHY_CODING_PN9;
	ARRAY_FOR_EACH(errors, i) {
		radio_fault.rx_fails = 3U;
		radio_fault.err = errors[i];
		zassert_ok(run_on_stack(start_rx_on_stack, NULL));
		zassert_equal(frame.call.err, FAIL, "Reception started (%d)", frame.call.err);
		/* Long enough for a check of the reception, which ends the row of failures */
		k_sleep(K_SECONDS(15));
		zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX,
			      "Reception not started again");
		zassert_equal(radio_fault.rx_fails, 0U);
		zassert_ok(run_on_stack(set_idle_on_stack, NULL));
	}

	/* The stack no longer wants the reception */
	radio_fault.rx_fails = 1U;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
	k_sleep(K_SECONDS(30));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP, "Reception started");

	zassert_equal(restarts, 0U);
}

/*
 * The device restarts when its radio keeps failing, both to receive and to send, but not again and
 * again when that does not help: the restart asked for returns here, with a radio that still fails
 */
ZTEST(sub_iot_phy, test_radio_keeps_failing)
{
	struct phy_call call = {0};

	frame.coding = PHY_CODING_PN9;
	radio_fault.rx_fails = UINT_MAX;
	radio_fault.err = -EIO;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	k_sleep(K_SECONDS(5));
	zassert_equal(restarts, 0U, "Restarted too early");
	k_sleep(K_SECONDS(5));
	zassert_equal(restarts, 1U, "%u restarts", restarts);
	k_sleep(K_MINUTES(50));
	zassert_equal(restarts, 1U, "%u restarts", restarts);
	/* Much later, a restart gets another chance */
	k_sleep(K_MINUTES(15));
	zassert_equal(restarts, 2U, "%u restarts", restarts);

	radio_fault.rx_fails = 0U;
	k_sleep(K_SECONDS(11));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX, "Still deaf");
	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
	restarts = 0U;

	radio_fault.tx_fails = UINT_MAX;
	for (unsigned int i = 0U; i < 30U; i++) {
		zassert_equal(restarts, (i < 10U) ? 0U : 1U, "%u restarts after %u frames",
			      restarts, i);
		zassert_ok(run_on_stack(send_on_stack, &call));
		zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)));
		free_packet(call.packet);
	}

	zassert_equal(restarts, 1U, "%u restarts", restarts);
}

/* A reception that ends by itself, which the driver does not tell, starts again */
ZTEST(sub_iot_phy, test_rx_stopped)
{
	const struct device *const radio = DEVICE_DT_GET(RADIO_NODE);

	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS);

	/* Checks that the radio still receives do not disturb the reception */
	k_sleep(K_SECONDS(60));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX);

	zassert_ok(lora_recv_async(radio, NULL, NULL));
	zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX);
	k_sleep(K_SECONDS(11));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX, "Still deaf");
	zassert_equal(restarts, 0U);

	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
}

/* The DLL halts if a transmission does not start: it ends as a frame lost on air instead */
ZTEST(sub_iot_phy, test_tx_not_started)
{
	/* The driver can also lose its configuration, and then says that it has none */
	static const int errors[] = {-EIO, -EINVAL, -EBUSY};

	frame.len = 10U;
	frame.coding = PHY_CODING_PN9;
	ARRAY_FOR_EACH(errors, i) {
		/* A frame, then one with advertising before it */
		for (frame.eta = 0U; frame.eta <= 100U; frame.eta += 100U) {
			radio_fault.tx_fails = 1U;
			radio_fault.err = errors[i];
			zassert_ok(run_on_stack(send_frame_on_stack, NULL));
			zassert_equal(frame.call.err, SUCCESS, "Not accepted (%d)", frame.call.err);
			zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "End not reported");
			zassert_equal_ptr(tx_done_packet, frame.call.packet);
			free_packet(frame.call.packet);
			zassert_equal(k_sem_take(&tx_sem, K_SECONDS(1)), -EAGAIN,
				      "Reported more than once");

			air_listen();
			zassert_ok(run_on_stack(send_frame_on_stack, NULL));
			zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)));
			RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
			/* Short enough for any radio to send it as one packet */
			zassert_equal(air.transmissions, 1U);
			free_packet(frame.call.packet);
		}
	}

	frame.eta = 0U;
	zassert_equal(restarts, 0U);
}

/* The device restarts when the end of a transmission does not come, waited for or not */
ZTEST(sub_iot_phy, test_tx_end_lost)
{
	struct phy_call call = {0};

	radio_fault.tx_end_lost = true;
	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_equal(call.err, SUCCESS);
	/* Not while the driver may still be waiting for a radio that stays busy */
	k_sleep(K_SECONDS(2));
	zassert_equal(restarts, 0U, "Restarted too early");
	k_sleep(K_SECONDS(3));
	zassert_equal(restarts, 1U, "%u restarts", restarts);
	free_packet(call.packet);

	zassert_ok(run_on_stack(send_and_stop_on_stack, &call));
	zassert_equal(call.err, SUCCESS);
	zassert_equal(restarts, 2U, "%u restarts", restarts);
	free_packet(call.packet);

	/* A transmission that goes on for long is not taken for one that is lost */
	restarts = 0U;
	radio_fault.tx_end_lost = false;
	frame.len = 10U;
	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(cont_tx_pn9_on_stack, UINT_TO_POINTER(30)));
	k_sleep(K_SECONDS(29));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul),
		      RADIO_TX_LEN_LIMITED ? RADIO_MODE_SLEEP : RADIO_MODE_TX);
	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
	zassert_equal(restarts, 0U);
}

#if RADIO_IS_SX1262
/*
 * A radio that stays busy during a transmission: the driver takes its time to give up on it, and
 * the device does not restart meanwhile
 */
ZTEST(sub_iot_phy, test_tx_busy_stuck)
{
	const struct gpio_dt_spec busy = GPIO_DT_SPEC_GET(RADIO_NODE, busy_gpios);
	struct phy_call call = {0};

	/* The shortest time on air, on which the time before a restart depends */
	channel_class = PHY_CLASS_HI_RATE;
	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_equal(call.err, SUCCESS);
	/* Its end does not come, and the driver cannot ask for it either */
	RADIO_EMUL(reset)(radio_emul);
	k_msleep(5);
	zassert_ok(gpio_emul_input_set_dt(&busy, 1));
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(5)), "End not reported");
	k_sleep(K_SECONDS(5));
	zassert_equal(restarts, 0U, "%u restarts", restarts);
	free_packet(call.packet);

	zassert_ok(gpio_emul_input_set_dt(&busy, 0));
	/* The emulator does not follow the reset line */
	RADIO_EMUL(reset)(radio_emul);
	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(5)));
	zassert_equal(restarts, 0U);
	free_packet(call.packet);
}
#endif

/* A test transmission on a channel that is not valid is reported to end */
ZTEST(sub_iot_phy, test_cont_tx_refused)
{
	zassert_ok(run_on_stack(invalid_lora_cont_tx_on_stack, UINT_TO_POINTER(1)));
	zassert_ok(k_sem_take(&tx_sem, K_NO_WAIT), "End not reported");
	zassert_is_null(tx_done_packet);
}

/*
 * A radio whose initialization failed at boot is initialized again until it works. Meanwhile, the
 * device does not restart, and the stack can go on.
 */
ZTEST(sub_iot_phy, test_radio_not_ready)
{
	const struct device *const radio = DEVICE_DT_GET(RADIO_NODE);
	struct phy_call call = {0};

	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
	stack_flush();
	/* As after power-up: the emulators do not follow the reset line, which wakes the chip up */
	RADIO_EMUL(reset)(radio_emul);
	radio->state->initialized = false;
	radio->state->init_res = EIO;
	zassert_false(device_is_ready(radio));

	radio_fault.init_fails = 3U;
	zassert_ok(run_on_stack(phy_init_on_stack, &call));
	zassert_equal(call.err, FAIL, "PHY initialized (%d)", call.err);

	frame.coding = PHY_CODING_PN9;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, EOFF, "Reception started (%d)", frame.call.err);
	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_equal(call.err, EOFF, "Transmission started (%d)", call.err);
	free_packet(call.packet);

	k_sleep(K_SECONDS(45));
	zassert_equal(radio_fault.init_fails, 0U);
	zassert_true(device_is_ready(radio));
	zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX, "Reception not started");
	zassert_equal(restarts, 0U);

	zassert_ok(run_on_stack(send_on_stack, &call));
	zassert_equal(call.err, SUCCESS);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(1)), "Transmission not reported");
	free_packet(call.packet);
	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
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

static void start_rx_times(unsigned int times)
{
	for (unsigned int i = 0U; i < times; i++) {
		zassert_ok(run_on_stack(start_rx_on_stack, NULL));
		zassert_equal(frame.call.err, SUCCESS);
	}
}

#ifdef CONFIG_SUB_IOT_FS_STORAGE_EEPROM
/* The scan statistics are at the end of the DLL status file */
#define DLL_STATS_OFFSET 8U

static uint8_t dll_status[D7A_FILE_DLL_STATUS_SIZE];

static void status_read_on_stack(void *arg)
{
	uint32_t length = sizeof(dll_status);

	ARG_UNUSED(arg);

	frame.call.err = d7ap_fs_read_file(D7A_FILE_DLL_STATUS_FILE_ID, 0U, dll_status, &length,
					   ROOT_AUTH);
}

static void status_write_on_stack(void *arg)
{
	ARG_UNUSED(arg);

	frame.call.err = d7ap_fs_write_file(D7A_FILE_DLL_STATUS_FILE_ID, 0U, dll_status,
					    sizeof(dll_status), ROOT_AUTH);
}

/* The DLL status file as it is in the EEPROM */
static void eeprom_status_read(uint8_t *data)
{
	off_t offset = CONFIG_SUB_IOT_FS_EEPROM_OFFSET + persistent_files_blockdevice->offset +
		       fs_get_address(D7A_FILE_DLL_STATUS_FILE_ID) + sizeof(d7ap_fs_file_header_t);

	zassert_ok(eeprom_read(DEVICE_DT_GET(DT_CHOSEN(zephyr_sub_iot_eeprom)), offset, data,
			       D7A_FILE_DLL_STATUS_SIZE));
}

/*
 * The scan statistics are not written to the EEPROM: that stops the CPU of an STM32L0, which then
 * loses what the host or the radio sends. A read still gives the current ones, whatever part of the
 * file it asks for, and a write of the file itself is stored.
 */
ZTEST(sub_iot_phy, test_status_not_in_eeprom)
{
	uint8_t written[D7A_FILE_DLL_STATUS_SIZE];
	uint8_t stored[D7A_FILE_DLL_STATUS_SIZE];
	uint8_t part[2];
	uint32_t address = fs_get_address(D7A_FILE_DLL_STATUS_FILE_ID) +
			   sizeof(d7ap_fs_file_header_t) + DLL_STATS_OFFSET;

	for (size_t i = 0U; i < sizeof(written); i++) {
		written[i] = 0xa0U + i;
	}

	for (unsigned int i = 0U; i < 2U; i++) {
		memcpy(dll_status, written, sizeof(dll_status));
		zassert_ok(run_on_stack(status_write_on_stack, NULL));
		zassert_equal(frame.call.err, SUCCESS, "Not written (%d)", frame.call.err);
		eeprom_status_read(stored);
		zassert_mem_equal(stored, written, sizeof(stored), "Written file not stored");
		zassert_ok(run_on_stack(status_read_on_stack, NULL));
		zassert_mem_equal(dll_status, written, sizeof(dll_status), "Not read back");

		frame.coding = PHY_CODING_PN9;
		start_rx_times(STATUS_WRITE_PERIOD);
		zassert_ok(run_on_stack(set_idle_on_stack, NULL));

		eeprom_status_read(stored);
		zassert_mem_equal(stored, written, sizeof(stored), "Statistics in the EEPROM");
		zassert_ok(run_on_stack(status_read_on_stack, NULL));
		zassert_mem_equal(dll_status, written, DLL_STATS_OFFSET, "Rest of the file lost");
		/* Both ratios are 1024 at most */
		zassert_true(sys_get_be16(&dll_status[DLL_STATS_OFFSET]) <= 1024U);
		zassert_true(sys_get_be16(&dll_status[DLL_STATS_OFFSET + 2U]) <= 1024U);

		/* The middle of the statistics, and what surrounds them */
		zassert_ok(blockdevice_read(persistent_files_blockdevice, part, address + 1U, 2U));
		zassert_mem_equal(part, &dll_status[DLL_STATS_OFFSET + 1U], 2U);
		zassert_ok(blockdevice_read(persistent_files_blockdevice, part, address - 1U, 2U));
		zassert_mem_equal(part, &dll_status[DLL_STATS_OFFSET - 1U], 2U);
	}
}
#endif /* CONFIG_SUB_IOT_FS_STORAGE_EEPROM */

/*
 * A response can come right after the request: the radio receives before the DLL status file is
 * written, once every 100 scans wherever the file is stored.
 */
ZTEST(sub_iot_phy, test_status_written_while_receiving)
{
	status_writes = 0U;
	zassert_true(d7ap_fs_register_file_modified_callback(D7A_FILE_DLL_STATUS_FILE_ID,
							     status_written));

	frame.coding = PHY_CODING_PN9;
	start_rx_times(STATUS_WRITE_PERIOD);
	zassert_equal(status_writes, 1U, "%u writes", status_writes);
	zassert_equal(status_write_mode, RADIO_MODE_RX, "Written in mode %u", status_write_mode);

	start_rx_times(3U * STATUS_WRITE_PERIOD);
	zassert_equal(status_writes, 4U, "%u writes", status_writes);

	(void)d7ap_fs_unregister_file_modified_callback(D7A_FILE_DLL_STATUS_FILE_ID);
	zassert_ok(run_on_stack(set_idle_on_stack, NULL));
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
	int32_t covered;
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
	frame.eta = FLOOD_TSCHED;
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

	/*
	 * A device that scanned right before the flood scans again Tsched later, and still finds
	 * a whole frame, with 2 bytes of its preamble
	 */
	covered = (int32_t)(((last_pos - SYNC_LEN - 2U) * 8U * 1024U) / air.bitrate);
	zassert_true(covered >= (int32_t)FLOOD_TSCHED, "Last frame %d ticks after the start",
		     covered);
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

/* The first LoRa channel of the 868 MHz band, and the resolution of the SX1276 */
#define LORA_FREQ_HZ      863100000U
#define LORA_FREQ_STEP_HZ 62U

/* LoRa settings in the factory settings file: bandwidth in Hz, spreading factor */
#define LORA_SETTINGS_OFFSET 48U
#define LORA_BANDWIDTH       125000U
#define LORA_SF              9U

/* Coded bytes of the longest frame, and more */
#define LORA_CODED_MAX (2U * (255U + 3U))

static struct {
	uint32_t bandwidth;
	uint8_t sf;
} lora_factory;

/* What the emulated radio sent with its LoRa modem */
static struct {
	uint8_t data[255];
	size_t len;
	unsigned int packets;
	uint32_t freq_hz;
	struct sx127x_emul_lora_params params;
	int64_t start_us;
	/* Longest time from the start of a packet to the next one */
	int64_t period_us;
} lora_air;

static void lora_air_cb(const struct emul *target, uint32_t freq_hz,
			const struct sx127x_emul_lora_params *params, const uint8_t *data,
			size_t len, void *user_data)
{
	int64_t now_us = (int64_t)k_cyc_to_us_floor64(k_cycle_get_64());

	ARG_UNUSED(target);
	ARG_UNUSED(user_data);

	if (lora_air.packets > 0U) {
		lora_air.period_us = MAX(lora_air.period_us, now_us - lora_air.start_us);
	}
	lora_air.start_us = now_us;
	lora_air.packets++;
	lora_air.freq_hz = freq_hz;
	lora_air.params = *params;
	lora_air.len = len;
	memcpy(lora_air.data, data, len);
}

static void lora_settings_on_stack(void *arg)
{
	uint8_t data[sizeof(uint32_t) + 1U];

	ARG_UNUSED(arg);

	sys_put_be32(lora_factory.bandwidth, data);
	data[4] = lora_factory.sf;
	frame.call.err = d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, LORA_SETTINGS_OFFSET,
					    data, sizeof(data), ROOT_AUTH);
}

static void lora_settings_write(uint32_t bandwidth, uint8_t sf)
{
	lora_factory.bandwidth = bandwidth;
	lora_factory.sf = sf;
	zassert_ok(run_on_stack(lora_settings_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Settings not written (%d)", frame.call.err);
}

/* RSSI offset in the factory settings file, in dB: 5 bits in two's complement */
#define RSSI_OFFSET_OFFSET 47U

static uint8_t rssi_offset_setting;

static void rssi_offset_on_stack(void *arg)
{
	ARG_UNUSED(arg);

	frame.call.err =
		d7ap_fs_write_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, RSSI_OFFSET_OFFSET,
				   &rssi_offset_setting, sizeof(rssi_offset_setting), ROOT_AUTH);
}

static void rssi_offset_write(int8_t offset)
{
	rssi_offset_setting = (uint8_t)offset & 0x1fU;
	zassert_ok(run_on_stack(rssi_offset_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Offset not written (%d)", frame.call.err);
}

/* Noise floor of the emulators, unless a test sets another one */
#define NOISE_FLOOR_DEFAULT (-120)

/* The modulation of the LoRa class with the default factory settings */
static struct sx127x_emul_lora_params lora_params_default(void)
{
	return (struct sx127x_emul_lora_params){
		.bandwidth_hz = LORA_BANDWIDTH,
		.preamble_len = 8U,
		.spreading_factor = LORA_SF,
		.coding_rate = 1U,
		.sync_word = 0x12U,
	};
}

/* Member by member: the padding of the structure can hold anything */
static void check_lora_params(const struct sx127x_emul_lora_params *actual,
			      const struct sx127x_emul_lora_params *expected)
{
	zassert_equal(actual->bandwidth_hz, expected->bandwidth_hz, "Bandwidth %u Hz, not %u",
		      actual->bandwidth_hz, expected->bandwidth_hz);
	zassert_equal(actual->preamble_len, expected->preamble_len, "Preamble length %u, not %u",
		      actual->preamble_len, expected->preamble_len);
	zassert_equal(actual->spreading_factor, expected->spreading_factor, "SF%u, not SF%u",
		      actual->spreading_factor, expected->spreading_factor);
	zassert_equal(actual->coding_rate, expected->coding_rate, "Coding rate %u, not %u",
		      actual->coding_rate, expected->coding_rate);
	zassert_equal(actual->sync_word, expected->sync_word, "Sync word 0x%02x, not 0x%02x",
		      actual->sync_word, expected->sync_word);
	zassert_equal(actual->implicit_header, expected->implicit_header, "Implicit header %d",
		      actual->implicit_header);
	zassert_equal(actual->crc, expected->crc, "CRC %d", actual->crc);
	zassert_equal(actual->iq_inverted, expected->iq_inverted, "Inverted IQ %d",
		      actual->iq_inverted);
	zassert_equal(actual->low_data_rate_optimize, expected->low_data_rate_optimize,
		      "Low data rate optimization %d", actual->low_data_rate_optimize);
}

static void lora_before(void *fixture)
{
	phy_before(fixture);
	k_sem_reset(&rx_sem);
	channel_class = PHY_CLASS_LORA;
	frame.eta = 0U;
	frame.received = NULL;
	memset(&lora_air, 0, sizeof(lora_air));
	air_listen();
	RADIO_EMUL(set_lora_tx_callback)(radio_emul, lora_air_cb, NULL);
}

static void lora_after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)run_on_stack(set_idle_on_stack, NULL);
	lora_factory.bandwidth = LORA_BANDWIDTH;
	lora_factory.sf = LORA_SF;
	(void)run_on_stack(lora_settings_on_stack, NULL);
	rssi_offset_setting = 0U;
	(void)run_on_stack(rssi_offset_on_stack, NULL);
	RADIO_EMUL(set_noise_floor)(radio_emul, NOISE_FLOOR_DEFAULT);
	RADIO_EMUL(set_tx_callback)(radio_emul, NULL, NULL);
	RADIO_EMUL(set_lora_tx_callback)(radio_emul, NULL, NULL);
}

/* Send a frame of len bytes. The end of the transmission is always reported. */
static void send_frame(phy_coding_t coding, uint16_t len)
{
	frame.coding = coding;
	frame.len = len;
	zassert_ok(run_on_stack(send_frame_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Transmission not started (%d)", frame.call.err);
	zassert_ok(k_sem_take(&tx_sem, K_SECONDS(5)), "Transmission not reported");
	zassert_equal_ptr(tx_done_packet, frame.call.packet, "Other packet reported");
	free_packet(frame.call.packet);
}

static void start_rx(phy_coding_t coding)
{
	frame.coding = coding;
	zassert_ok(run_on_stack(start_rx_on_stack, NULL));
	zassert_equal(frame.call.err, SUCCESS, "Reception not started (%d)", frame.call.err);
}

/* Put a packet on air. Returns whether the stack gets a frame of frame.len bytes from it. */
static bool lora_received(const struct sx127x_emul_lora_params *params, const uint8_t *data,
			  size_t len)
{
	int64_t airtime_ns = RADIO_EMUL(lora_airtime_ns)(params, len);
	const hw_radio_packet_t *hw_packet;

	zassert_ok(RADIO_EMUL(air_receive_lora)(radio_emul, 1U, LORA_FREQ_HZ, params, data, len,
						-60));
	if (k_sem_take(&rx_sem, K_NSEC(airtime_ns + 20 * NSEC_PER_MSEC)) != 0) {
		return false;
	}

	hw_packet = &frame.received->hw_radio_packet;
	zassert_equal(hw_packet->length, frame.len, "%u bytes of %u", hw_packet->length, frame.len);
	zassert_equal(hw_packet->data[0], frame.len - 1U);
	for (unsigned int i = 1U; i < frame.len; i++) {
		zassert_equal(hw_packet->data[i], (uint8_t)(i * 37U), "Byte %u of %u", i,
			      frame.len);
	}
	zassert_within(hw_packet->rx_meta.rssi, -60, 1);
	free_packet(frame.received);

	return true;
}

static const phy_coding_t lora_codings[] = {PHY_CODING_PN9, PHY_CODING_FEC_PN9};

/* A frame is one LoRa packet with the coded bytes of the other classes, without a CRC of its own */
ZTEST(sub_iot_phy_lora, test_send)
{
	static const uint16_t lengths[] = {10U, 11U, 64U, 123U, 124U};
	static uint8_t expected[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	unsigned int packets = 0U;
	size_t len;

	ARRAY_FOR_EACH(lora_codings, i) {
		ARRAY_FOR_EACH(lengths, j) {
			send_frame(lora_codings[i], lengths[j]);
			len = expected_frame(expected);
			zassert_equal(lora_air.packets, ++packets);
			zassert_equal(lora_air.len, len, "%zu bytes for %u", lora_air.len,
				      frame.len);
			zassert_mem_equal(lora_air.data, expected, len);
			check_lora_params(&lora_air.params, &params);
			zassert_within(lora_air.freq_hz, LORA_FREQ_HZ, LORA_FREQ_STEP_HZ);
			zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);
		}
	}

	zassert_equal(air.len, 0U, "Bytes of the GFSK modem");
	zassert_equal(atomic_get(&tx_count), packets, "Reported more than once");
}

/* Frames one after the other in one reception, which does not end by itself */
ZTEST(sub_iot_phy_lora, test_receive)
{
	static const uint16_t lengths[] = {10U, 11U, 64U, 123U, 124U};
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	size_t len;

	ARRAY_FOR_EACH(lora_codings, i) {
		start_rx(lora_codings[i]);
		ARRAY_FOR_EACH(lengths, j) {
			k_sleep(K_SECONDS(10));
			zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX);
			frame.len = lengths[j];
			len = expected_frame(coded);
			zassert_true(lora_received(&params, coded, len), "%u bytes, coding %d",
				     frame.len, frame.coding);

			if (frame.coding != PHY_CODING_FEC_PN9) {
				continue;
			}

			/*
			 * With an odd length, the last 4 bytes sent are not in the length Sub-IoT
			 * computes. A frame without them is one as well.
			 */
			zassert_equal(len, fec_calculated_decoded_length(frame.len) +
						   ((frame.len % 2U) != 0U ? 4U : 0U));
			len = fec_calculated_decoded_length(frame.len);
			zassert_true(lora_received(&params, coded, len), "%u bytes, cut",
				     frame.len);
		}
	}
}

/* Packets of other LoRa devices, and of the other coding: their size does not fit their length */
ZTEST(sub_iot_phy_lora, test_receive_other_sizes)
{
	static const struct {
		phy_coding_t coding;
		uint16_t len;
		int8_t diff;
	} packets[] = {
		{PHY_CODING_PN9, 20U, -1},     {PHY_CODING_PN9, 20U, 1},
		{PHY_CODING_PN9, 20U, 4},      {PHY_CODING_PN9, 20U, -19},
		{PHY_CODING_FEC_PN9, 20U, -1}, {PHY_CODING_FEC_PN9, 20U, 1},
		{PHY_CODING_FEC_PN9, 20U, 3},  {PHY_CODING_FEC_PN9, 20U, 5},
		{PHY_CODING_FEC_PN9, 20U, -4}, {PHY_CODING_FEC_PN9, 20U, -41},
		{PHY_CODING_FEC_PN9, 21U, -1}, {PHY_CODING_FEC_PN9, 21U, -3},
		{PHY_CODING_FEC_PN9, 21U, 1},  {PHY_CODING_FEC_PN9, 21U, -5},
		/* Shorter than the shortest frame */
		{PHY_CODING_PN9, 2U, 0},       {PHY_CODING_PN9, 3U, 0},
	};
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	size_t len;

	ARRAY_FOR_EACH_PTR(packets, p) {
		start_rx(p->coding);
		memset(coded, 0, sizeof(coded));
		frame.len = p->len;
		len = expected_frame(coded);
		zassert_false(lora_received(&params, coded, len + p->diff),
			      "Coding %d: %u bytes and %d received", p->coding, p->len, p->diff);

		/* The reception goes on */
		zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX);
		frame.len = 20U;
		len = expected_frame(coded);
		zassert_true(lora_received(&params, coded, len));
	}

	/* A frame of the other coding */
	start_rx(PHY_CODING_PN9);
	frame.coding = PHY_CODING_FEC_PN9;
	len = expected_frame(coded);
	zassert_false(lora_received(&params, coded, len));
}

/* A frame of more than 255 coded bytes is not sent, and ends as one that is lost on air */
ZTEST(sub_iot_phy_lora, test_longest_frames)
{
	static const struct {
		phy_coding_t coding;
		uint16_t len;
		size_t coded_len;
	} frames[] = {
		{PHY_CODING_PN9, 255U, 255U},
		{PHY_CODING_FEC_PN9, 124U, 252U},
		/* 256 coded bytes, although Sub-IoT computes 252 */
		{PHY_CODING_FEC_PN9, 125U, 0U},
		{PHY_CODING_FEC_PN9, 200U, 0U},
		{PHY_CODING_FEC_PN9, 255U, 0U},
	};
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	unsigned int packets = 0U;

	ARRAY_FOR_EACH_PTR(frames, f) {
		send_frame(f->coding, f->len);
		packets += (f->coded_len != 0U) ? 1U : 0U;
		zassert_equal(lora_air.packets, packets, "Coding %d, %u bytes", f->coding, f->len);
		if (f->coded_len == 0U) {
			continue;
		}

		zassert_equal(lora_air.len, f->coded_len);
		zassert_equal(expected_frame(coded), f->coded_len);
		zassert_mem_equal(lora_air.data, coded, f->coded_len);
		start_rx(f->coding);
		zassert_true(lora_received(&params, coded, f->coded_len), "Coding %d, %u bytes",
			     f->coding, f->len);
	}

	k_msleep(100);
	zassert_equal(atomic_get(&tx_count), ARRAY_SIZE(frames), "Reported more than once");
}

/* No device can be woken up with LoRa: neither background frames nor scans for them */
ZTEST(sub_iot_phy_lora, test_no_advertising)
{
	frame.dll_header[0] = 0x11U;
	frame.dll_header[1] = 0x22U;
	ARRAY_FOR_EACH(lora_codings, i) {
		frame.eta = 500U;
		send_frame(lora_codings[i], 10U);
		k_msleep(1000);
		zassert_equal(atomic_get(&tx_count), 2 * i + 1, "Reported more than once");
		zassert_equal(lora_air.packets, i);
		zassert_equal(air.len, 0U);

		zassert_ok(run_on_stack(bg_scan_on_stack, NULL));
		zassert_equal(frame.call.err, EINVAL, "Background scan returned %d",
			      frame.call.err);
		zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_RX);

		/* Other frames are still sent */
		frame.eta = 0U;
		send_frame(lora_codings[i], 10U);
		zassert_equal(lora_air.packets, i + 1U);
	}
}

/* A CCA reads the level on the channel, right after its reception starts */
ZTEST(sub_iot_phy_lora, test_energy_scan)
{
	struct sx127x_emul_lora_params params = lora_params_default();
	static const uint8_t data[100];
	struct phy_call call = {0};

	RADIO_EMUL(set_noise_floor)(radio_emul, -95);
	for (unsigned int i = 0U; i < 4U; i++) {
		zassert_ok(run_on_stack(energy_scan_on_stack, &call));
		zassert_equal(call.err, SUCCESS, "Energy scan failed (%d)", call.err);
		zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
		zassert_within(scan_rssi, -95, 1, "%d dBm on a free channel", scan_rssi);

		zassert_ok(RADIO_EMUL(air_receive_lora)(radio_emul, 1U, LORA_FREQ_HZ, &params, data,
							sizeof(data), -60));
		zassert_ok(run_on_stack(energy_scan_on_stack, &call));
		zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
		zassert_within(scan_rssi, -60, 1, "%d dBm on a busy channel", scan_rssi);
		k_msleep(1000);
	}
	RADIO_EMUL(set_noise_floor)(radio_emul, NOISE_FLOOR_DEFAULT);
}

static int16_t energy_scan(void)
{
	struct phy_call call = {0};

	zassert_ok(run_on_stack(energy_scan_on_stack, &call));
	zassert_equal(call.err, SUCCESS, "Energy scan failed (%d)", call.err);
	zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");

	return scan_rssi;
}

/*
 * The RSSI offset of the factory settings is for the GFSK modem, in a CCA and in the frames
 * received: Sub-IoT writes it to a register that the LoRa modem does not use
 */
ZTEST(sub_iot_phy_lora, test_rssi_offset)
{
	static const int8_t offsets[] = {10, -7, 15, -16, 0};
	static uint8_t coded[LORA_CODED_MAX];
	static uint8_t carrier[100];
	struct sx127x_emul_lora_params params = lora_params_default();
	size_t len;
	int16_t rssi;

	memset(carrier, 0xff, sizeof(carrier));
	RADIO_EMUL(set_noise_floor)(radio_emul, -95);
	ARRAY_FOR_EACH(offsets, i) {
		int8_t offset = offsets[i];

		rssi_offset_write(offset);

		/* A free channel, a busy one, and a frame, whose RSSI lora_received() checks */
		channel_class = PHY_CLASS_LORA;
		rssi = energy_scan();
		zassert_within(rssi, -95, 1, "LoRa, offset %d: %d dBm", offset, rssi);
		zassert_ok(RADIO_EMUL(air_receive_lora)(radio_emul, 1U, LORA_FREQ_HZ, &params,
							carrier, sizeof(carrier), -60));
		rssi = energy_scan();
		zassert_within(rssi, -60, 1, "LoRa, offset %d: %d dBm", offset, rssi);
		k_msleep(1000);

		start_rx(PHY_CODING_PN9);
		frame.len = 20U;
		len = expected_frame(coded);
		zassert_true(lora_received(&params, coded, len), "LoRa frame not received");

		/* The same at the low rate, on the channel of the frame sent */
		channel_class = PHY_CLASS_LO_RATE;
		air_listen();
		send_frame(PHY_CODING_PN9, 20U);
		rssi = energy_scan();
		zassert_within(rssi, -95 + offset, 1, "GFSK, offset %d: %d dBm", offset, rssi);
		zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate,
						   carrier, sizeof(carrier), -60));
		rssi = energy_scan();
		zassert_within(rssi, -60 + offset, 1, "GFSK, offset %d: %d dBm", offset, rssi);
		k_msleep(1000);

		start_rx(PHY_CODING_PN9);
		zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate,
						   air.data, air.len, -60));
		zassert_ok(k_sem_take(&rx_sem, K_SECONDS(1)), "Low rate frame not received");
		rssi = frame.received->hw_radio_packet.rx_meta.rssi;
		free_packet(frame.received);
		zassert_within(rssi, -60 + offset, 1, "GFSK frame, offset %d: %d dBm", offset,
			       rssi);
	}
}

/* Longest time from the end of a LoRa packet to the radio being stopped, in microseconds */
#define LORA_STOP_MARGIN_US 20000

static void send_frame_and_stop_on_stack(void *arg)
{
	uint64_t start;

	send_frame_on_stack(arg);
	if (frame.call.err != SUCCESS) {
		return;
	}

	start = k_cycle_get_64();
	(void)hw_radio_set_idle();
	frame.call.elapsed_us = elapsed_us(start);
}

/*
 * A LoRa packet cannot be cut short: stopping the radio waits for its end, however long it is,
 * and the radio then works
 */
ZTEST(sub_iot_phy_lora, test_stop_during_long_tx)
{
	static const struct {
		uint8_t sf;
		uint16_t len;
	} cases[] = {
		/* The longest frame with the default factory settings, and one of some 3 s */
		{LORA_SF, 255U},
		{12U, 63U},
	};
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	int64_t airtime_us;
	size_t len;

	frame.coding = PHY_CODING_PN9;
	ARRAY_FOR_EACH(cases, i) {
		lora_settings_write(LORA_BANDWIDTH, cases[i].sf);
		params.spreading_factor = cases[i].sf;
		/* Symbols of more than 16 ms */
		params.low_data_rate_optimize = (cases[i].sf == 12U);
		frame.len = cases[i].len;
		airtime_us = RADIO_EMUL(lora_airtime_ns)(&params, frame.len) / NSEC_PER_USEC;
		zassert_true(airtime_us > USEC_PER_SEC, "SF%u: only %lld us on air", cases[i].sf,
			     airtime_us);

		memset(&lora_air, 0, sizeof(lora_air));
		zassert_ok(run_on_stack(send_frame_and_stop_on_stack, NULL));
		zassert_equal(frame.call.err, SUCCESS, "Transmission not started (%d)",
			      frame.call.err);
		zassert_equal(lora_air.packets, 1U);
		zassert_true(frame.call.elapsed_us <= (airtime_us + LORA_STOP_MARGIN_US),
			     "SF%u: stopped in %lld us, %lld on air", cases[i].sf,
			     frame.call.elapsed_us, airtime_us);
		zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);
		free_packet(frame.call.packet);

		/* The next operations start */
		start_rx(PHY_CODING_PN9);
		frame.len = 20U;
		len = expected_frame(coded);
		zassert_true(lora_received(&params, coded, len), "SF%u: not received", cases[i].sf);
		zassert_equal(atomic_get(&tx_count), i, "Transmission given up on reported");
		send_frame(PHY_CODING_PN9, 20U);
		zassert_equal(lora_air.packets, 2U);
	}
}

static void cont_tx_on_stack(void *arg)
{
	phy_tx_config_t config = tx_config(frame.coding);

	phy_continuous_tx(&config, POINTER_TO_UINT(arg), tx_callback);
}

/* A test transmission sends the same frame in packet after packet, for a time or until idle */
ZTEST(sub_iot_phy_lora, test_continuous_tx)
{
	static uint8_t expected[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	unsigned int packets;
	int64_t airtime_us;
	size_t len;

	ARRAY_FOR_EACH(lora_codings, i) {
		frame.coding = lora_codings[i];
		if (frame.coding == PHY_CODING_FEC_PN9) {
			expected[0] = 32U;
			for (unsigned int j = 1U; j < 32U; j++) {
				expected[j] = j - 1U;
			}
			len = fec_encode(expected, 32U);
		} else {
			memset(expected, 0xaa, 63U);
			expected[0] = 63U;
			len = 63U;
		}
		pn9_encode(expected, len);
		airtime_us = RADIO_EMUL(lora_airtime_ns)(&params, len) / NSEC_PER_USEC;

		memset(&lora_air, 0, sizeof(lora_air));
		tx_done_packet = frame.call.packet;
		zassert_ok(run_on_stack(cont_tx_on_stack, UINT_TO_POINTER(4)));
		zassert_ok(k_sem_take(&tx_sem, K_SECONDS(6)), "End not reported");
		zassert_is_null(tx_done_packet);
		packets = lora_air.packets;
		zassert_between_inclusive(packets, 4 * USEC_PER_SEC / (airtime_us + 5000),
					  4 * USEC_PER_SEC / airtime_us + 1, "%u packets", packets);
		zassert_true(packets > 5U);
		zassert_true(lora_air.period_us <= airtime_us + 5000, "%lld us between packets",
			     lora_air.period_us - airtime_us);
		zassert_equal(lora_air.len, len);
		zassert_mem_equal(lora_air.data, expected, len);
		check_lora_params(&lora_air.params, &params);
		k_msleep(1000);
		zassert_equal(lora_air.packets, packets, "Goes on after its end");

		/* Without end, until the radio is stopped */
		zassert_ok(run_on_stack(cont_tx_on_stack, UINT_TO_POINTER(0)));
		k_sleep(K_SECONDS(10));
		zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);
		zassert_true(lora_air.packets > packets + 15U, "%u packets",
			     lora_air.packets - packets);
		zassert_ok(run_on_stack(set_idle_on_stack, NULL));
		packets = lora_air.packets;
		k_msleep(1000);
		zassert_equal(lora_air.packets, packets, "Not stopped");
		zassert_equal(atomic_get(&tx_count), i + 1, "Stopped transmission reported");
		zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);
	}
}

/* As Sub-IoT: (8 + 8 + 2 * (len + 1) / 9 * 5) symbols in whole milliseconds */
ZTEST(sub_iot_phy_lora, test_tx_duration)
{
	static const struct {
		uint32_t bandwidth;
		uint8_t sf;
		phy_coding_t coding;
		uint16_t len;
		bool payload_only;
		uint16_t duration;
	} cases[] = {
		/* Symbols of 4 ms. The sync word counts, unless it is for the payload only. */
		{125000U, 9U, PHY_CODING_PN9, 20U, false, 41U * 4U},
		{125000U, 9U, PHY_CODING_PN9, 20U, true, 36U * 4U},
		{125000U, 9U, PHY_CODING_PN9, 255U, false, 301U * 4U},
		{125000U, 9U, PHY_CODING_FEC_PN9, 20U, false, 66U * 4U},
		{125000U, 9U, PHY_CODING_FEC_PN9, 21U, false, 66U * 4U},
		{125000U, 9U, PHY_CODING_FEC_PN9, 100U, false, 246U * 4U},
		{125000U, 9U, PHY_CODING_FEC_PN9, 100U, true, 241U * 4U},
		/* 32.768 ms, 0.256 ms, and 5.12 ms: from the bandwidth of the settings */
		{125000U, 12U, PHY_CODING_PN9, 20U, false, 41U * 32U},
		{500000U, 7U, PHY_CODING_PN9, 20U, false, 41U},
		{100000U, 9U, PHY_CODING_PN9, 20U, false, 41U * 5U},
		/* More than the type holds */
		{7800U, 12U, PHY_CODING_PN9, 255U, false, UINT16_MAX},
	};

	ARRAY_FOR_EACH_PTR(cases, c) {
		uint16_t duration;

		lora_settings_write(c->bandwidth, c->sf);
		duration = phy_calculate_tx_duration(PHY_CLASS_LORA, c->coding, c->len,
						     c->payload_only);
		zassert_equal(duration, c->duration, "%u ms for %u bytes, case %zu", duration,
			      c->len, (size_t)(c - cases));
	}
}

/* The radio uses the bandwidth closest to the one of the factory settings */
ZTEST(sub_iot_phy_lora, test_bandwidths)
{
	static const struct {
		uint32_t setting;
		/* What the radio calls so many kHz */
		uint32_t bandwidth;
	} cases[] = {
		{1U, 7810U},         {7800U, 7810U},      {9099U, 7810U},
		{9101U, 10420U},     {10400U, 10420U},    {15600U, 15630U},
		{20800U, 20830U},    {31250U, 31250U},    {41700U, 41670U},
		{62500U, 62500U},    {93749U, 62500U},    {93751U, 125000U},
		{100000U, 125000U},  {187499U, 125000U},  {187501U, 250000U},
		{374999U, 250000U},  {375001U, 500000U},  {500000U, 500000U},
		{1000000U, 500000U}, {UINT32_MAX, 500000U},
	};

	ARRAY_FOR_EACH_PTR(cases, c) {
		lora_settings_write(c->setting, 7U);
		send_frame(PHY_CODING_PN9, 10U);
		zassert_equal(lora_air.params.bandwidth_hz, c->bandwidth, "%u Hz for %u",
			      lora_air.params.bandwidth_hz, c->setting);
		zassert_equal(lora_air.params.spreading_factor, 7U);
	}
}

/* New settings are for the next reception and transmission */
ZTEST(sub_iot_phy_lora, test_settings_change)
{
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	size_t len;

	for (uint8_t sf = 7U; sf <= 12U; sf++) {
		uint32_t bandwidth = ((sf % 2U) != 0U) ? 250000U : 125000U;
		struct sx127x_emul_lora_params last = params;

		lora_settings_write(bandwidth, sf);
		params.bandwidth_hz = bandwidth;
		params.spreading_factor = sf;
		/* Symbols of more than 16 ms */
		params.low_data_rate_optimize = (sf == 12U);
		send_frame(PHY_CODING_FEC_PN9, 20U);
		check_lora_params(&lora_air.params, &params);

		start_rx(PHY_CODING_FEC_PN9);
		len = expected_frame(coded);
		zassert_false(lora_received(&last, coded, len), "SF%u: last settings", sf);
		zassert_true(lora_received(&params, coded, len), "SF%u", sf);
	}
}

/*
 * Without valid settings, all operations with LoRa are refused: a CCA fails, rather than leaving
 * the DLL waiting, and a frame ends as one that is lost on air. The other classes work.
 */
ZTEST(sub_iot_phy_lora, test_invalid_settings)
{
	static const struct {
		uint32_t bandwidth;
		uint8_t sf;
	} cases[] = {{0U, 9U}, {125000U, 0U}, {125000U, 6U}, {125000U, 13U}, {125000U, 255U}};
	unsigned int transmissions = 0U;
	struct phy_call call = {0};

	frame.coding = PHY_CODING_PN9;
	frame.len = 10U;
	ARRAY_FOR_EACH_PTR(cases, c) {
		lora_settings_write(c->bandwidth, c->sf);

		zassert_ok(run_on_stack(energy_scan_on_stack, &call));
		zassert_equal(call.err, EINVAL, "Energy scan returned %d", call.err);
		zassert_ok(k_sem_take(&rssi_sem, K_NO_WAIT), "RSSI not reported");
		zassert_equal(scan_rssi, HW_RSSI_INVALID, "RSSI %d reported", scan_rssi);

		zassert_ok(run_on_stack(start_rx_on_stack, NULL));
		zassert_equal(frame.call.err, EINVAL, "Reception returned %d", frame.call.err);
		zassert_ok(run_on_stack(bg_scan_on_stack, NULL));
		zassert_equal(frame.call.err, EINVAL, "Scan returned %d", frame.call.err);
		ARRAY_FOR_EACH(lora_codings, i) {
			send_frame(lora_codings[i], 10U);
			zassert_equal(k_sem_take(&tx_sem, K_MSEC(500)), -EAGAIN,
				      "Reported more than once");
			zassert_not_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_TX);
		}
		zassert_equal(lora_air.packets, 0U);
		zassert_equal(air.transmissions, transmissions);

		channel_class = PHY_CLASS_LO_RATE;
		send_frame(PHY_CODING_PN9, 10U);
		zassert_equal(air.transmissions, ++transmissions);
		channel_class = PHY_CLASS_LORA;
	}

	/* The class works again with valid ones */
	lora_settings_write(LORA_BANDWIDTH, LORA_SF);
	send_frame(PHY_CODING_PN9, 10U);
	zassert_equal(lora_air.packets, 1U);
}

static void clear_lora_configs(void)
{
#if RADIO_IS_SX1262
	sx126x_emul_clear_cmds(radio_emul);
#else
	sx127x_emul_clear_write_counts(radio_emul);
#endif
}

/* How often the radio was configured for LoRa since the last clear_lora_configs() */
static unsigned int count_lora_configs(void)
{
#if RADIO_IS_SX1262
	size_t total = sx126x_emul_get_cmd_count(radio_emul);
	struct sx126x_emul_cmd cmd;
	unsigned int count = 0U;

	zassert_true(total <= SX126X_EMUL_CMD_COUNT, "Commands lost");
	for (size_t i = 0U; i < total; i++) {
		zassert_ok(sx126x_emul_get_cmd(radio_emul, i, &cmd));
		count += (cmd.opcode == CMD_CALIBRATE_IMAGE) ? 1U : 0U;
	}

	return count;
#else
	return sx127x_emul_get_write_count(radio_emul, REG_LR_PAYLOAD_LENGTH);
#endif
}

/*
 * After the radio has slept, the first LoRa operation configures it again, on the same channel too:
 * an SX126x is calibrated for the temperature then. Not from one operation to the next.
 */
ZTEST(sub_iot_phy_lora, test_config_after_sleep)
{
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	size_t len;

	(void)energy_scan();
	frame.len = 20U;
	for (unsigned int i = 0U; i < 4U; i++) {
		zassert_ok(run_on_stack(sleep_on_stack, NULL));
		stack_flush();
		zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
		clear_lora_configs();

		if ((i % 2U) == 0U) {
			(void)energy_scan();
		} else {
			start_rx(PHY_CODING_PN9);
		}
		zassert_equal(count_lora_configs(), 1U, "%u configurations after sleep",
			      count_lora_configs());

		clear_lora_configs();
		(void)energy_scan();
		start_rx(PHY_CODING_PN9);
		zassert_equal(count_lora_configs(), 0U, "Configured again while awake");
		len = expected_frame(coded);
		zassert_true(lora_received(&params, coded, len), "Frame not received");
	}
}

/* The radio changes its modem with the class of the channel, asleep in between or not */
ZTEST(sub_iot_phy_lora, test_class_switch)
{
	static uint8_t coded[LORA_CODED_MAX];
	struct sx127x_emul_lora_params params = lora_params_default();
	size_t len;

	for (unsigned int i = 0U; i < 8U; i++) {
		phy_coding_t coding = lora_codings[(i / 2U) % 2U];

		/* A low rate frame, sent and received */
		channel_class = PHY_CLASS_LO_RATE;
		air_listen();
		send_frame(coding, 21U);
		zassert_equal(air.transmissions, 1U);
		zassert_equal(lora_air.packets, i);
		start_rx(coding);
		zassert_ok(RADIO_EMUL(air_receive)(radio_emul, 1U, air.freq_hz, air.bitrate,
						   air.data, air.len, -60));
		zassert_ok(k_sem_take(&rx_sem, K_SECONDS(1)), "Low rate frame not received");
		zassert_equal(frame.received->hw_radio_packet.length, 21U);
		free_packet(frame.received);

		if ((i % 2U) != 0U) {
			zassert_ok(run_on_stack(sleep_on_stack, NULL));
			stack_flush();
			zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
		}

		/* A LoRa one */
		channel_class = PHY_CLASS_LORA;
		start_rx(coding);
		len = expected_frame(coded);
		zassert_true(lora_received(&params, coded, len), "LoRa frame not received");
		send_frame(coding, 21U);
		zassert_equal(lora_air.packets, i + 1U);
		zassert_mem_equal(lora_air.data, coded, len);
		zassert_equal(air.transmissions, 1U);
		if ((i % 2U) != 0U) {
			zassert_ok(run_on_stack(sleep_on_stack, NULL));
			stack_flush();
			zassert_equal(RADIO_EMUL(get_mode)(radio_emul), RADIO_MODE_SLEEP);
		}
	}
}

ZTEST_SUITE(sub_iot_phy, NULL, phy_setup, phy_before, NULL, NULL);
ZTEST_SUITE(sub_iot_phy_lora, NULL, phy_setup, lora_before, lora_after, NULL);
