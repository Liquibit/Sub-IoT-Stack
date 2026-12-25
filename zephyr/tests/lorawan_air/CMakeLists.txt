# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sub_iot_lorawan_air)

target_sources(app PRIVATE src/main.c)
# The test can let the LoRaWAN stack report that no payload fits, see test_no_room()
zephyr_ld_options(-Wl,--wrap=lorawan_get_payload_sizes)
