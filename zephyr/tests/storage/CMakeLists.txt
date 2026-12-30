# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sub_iot_storage)

target_sources(app PRIVATE src/main.c src/test_create.c)
target_sources_ifdef(CONFIG_SUB_IOT_FS_STORAGE_EEPROM app PRIVATE src/test_eeprom.c)
target_sources_ifdef(CONFIG_SUB_IOT_FS_STORAGE_NVS app PRIVATE src/test_nvs.c)

target_include_directories(app PRIVATE
  # Internal interfaces of the Sub-IoT platform layer, see src/storage.h
  ${ZEPHYR_SUB_IOT_CMAKE_DIR}/platform
  # Built into the test again, see src/test_create.c
  ${ZEPHYR_SUB_IOT_MODULE_DIR}/stack/framework/components/fs
)

# The file system has variables it does not use
set_source_files_properties(src/test_create.c PROPERTIES COMPILE_OPTIONS -Wno-unused-variable)
