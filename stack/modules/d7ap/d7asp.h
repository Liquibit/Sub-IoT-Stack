/*
 * Copyright (c) 2015-2021 University of Antwerp, Aloxy NV.
 *
 * This file is part of Sub-IoT.
 * See https://github.com/Sub-IoT/Sub-IoT-Stack for further info.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*! \file d7asp.h
 * \addtogroup D7ASP
 * \ingroup D7AP
 * @{
 * \brief Session Layer Protocol APIs
 * \author	glenn.ergeerts@uantwerpen.be
 * \author	philippe.nunes@cortus.com
 */

#ifndef D7ASP_H_
#define D7ASP_H_

#include "stdint.h"
#include "stdbool.h"

#include "MODULE_D7AP_defs.h"
#include "d7ap.h"
#include "packet.h"

#define D7ASP_FIFO_CONFIG_SIZE 16

#define NO_ACTIVE_REQUEST_ID 0xFF

// index [0 ..  7] --> byte 1
// index [8 .. 15] --> byte 2
// index [16.. 23] --> byte 3
// so the byte count can be calculated as the integer quotient of the division + 1 byte
#define REQUESTS_BITMAP_BYTE_COUNT (MODULE_D7AP_FIFO_MAX_REQUESTS_COUNT/8) + 1

/**
 * /brief The state of a session FIFO
 */
typedef struct d7asp_master_session d7asp_master_session_t;

void d7asp_init();
void d7asp_stop();

/**
 * @brief Creates a session, or returns the current one when it is for the same addressee.
 *
 * There is one session. A dormant one waits for its timeout or for a request of its addressee, and its requests are only
 * completed after that. A request for the same addressee joins it and waits too, also without a dormant timeout. One for
 * another addressee is refused until the session has ended: sent early, the dormant requests would be lost when the
 * addressee only listens after its own message.
 *
 * A session which cannot be sent within 128 s, because another device keeps its dialog going, is completed as failed.
 *
 * @returns The token of the session, 0 when the request cannot be queued now
 */
uint8_t d7asp_master_session_create(d7ap_session_config_t* d7asp_master_session_config, uint8_t request_length);

uint8_t d7asp_queue_request(uint8_t session_token, uint8_t* alp_payload_buffer, uint8_t alp_payload_length, uint8_t expected_alp_response_length);

error_t d7asp_send_response(uint8_t* payload, uint8_t length);

/**
 * @brief Processes a received packet, and switch to slave state in case
 * the flag extension is set and all requests are handled.
 */
void d7asp_process_received_response(packet_t* packet, bool extension);

/**
 * @brief Whether an unsolicited request can be processed now. It cannot while requests of an own session are to be sent, or
 * while the previous one still waits for the response of the upper layer.
 */
bool d7asp_is_ready_for_request();

/**
 * @brief Processes an unsolicited incoming request
 *
 * @returns Whether or not a response is expected. If true the response will be supplied asynchronously by the client.
 */
bool d7asp_process_received_packet(packet_t* packet);

/**
 * @brief Called by DLL to signal the CSMA/CA process completed succesfully and packet can be ack-ed for QoS = None
 */
void d7asp_signal_packet_transmitted(packet_t* packet);

/**
 * @brief Called by DLL to signal the CSMA/CA process failed
 */
void d7asp_signal_transmission_failure();

/**
 * @brief Called by TP to signal the dialog is terminated
 */
void d7asp_signal_dialog_terminated();

/**
 * @brief Called by TP to signal the transaction is terminated
 */
void d7asp_signal_transaction_terminated();

/**
 * @brief Called by TP to signal that no request came in the listen period announced by another device
 */
void d7asp_signal_listen_period_expired();

#endif /* D7ASP_H_ */

/** @}*/
