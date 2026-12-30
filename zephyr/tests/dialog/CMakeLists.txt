# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sub_iot_dialog)

target_sources(app PRIVATE src/main.c)
# Internal interfaces of the network and the physical layer. The test makes the layers and the radio
# driver fail.
target_include_directories(app PRIVATE ${ZEPHYR_SUB_IOT_MODULE_DIR}/stack/modules/d7ap)
target_link_options(app PUBLIC
  -Wl,--wrap=d7anp_tx_foreground_frame
  -Wl,--wrap=phy_start_rx
  -Wl,--wrap=phy_send_packet
  -Wl,--wrap=lora_radio_recv_async
)
