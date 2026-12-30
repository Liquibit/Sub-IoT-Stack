/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Default Sub-IoT file system image. It is only read, to initialize the
 * file system storage, so it is kept in flash.
 */
SECTION_PROLOGUE(.sub_iot_fs_default,,)
{
	. = ALIGN(4);
	KEEP(*(.d7ap_fs_metadata_section))
	KEEP(*(.d7ap_fs_permanent_files_section))
	. = ALIGN(4);
} GROUP_LINK_IN(ROMABLE_REGION)
