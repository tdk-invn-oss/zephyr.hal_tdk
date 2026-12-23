/*
 * Copyright (c) 2021 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#ifndef __INV_IMU_EDMP_RAM_PATCHES_DEFS_H__
#define __INV_IMU_EDMP_RAM_PATCHES_DEFS_H__

#ifdef __cplusplus
extern "C" {
#endif

#define EDMP_RAM_PRGM_PATCHES_BASE	0x2C0
#define EDMP_RAM_PRGM_PATCHES_START_ADDR	0x2FC
#define RAM_PATCH_POINTS_MSK_HWCFG	0x1
#define RAM_PATCH_POINTS_MSK_SIGP	0x2
#define RAM_PATCH_POINTS_MSK_FSD	0x4
#define RAM_PATCH_POINTS_MSK_APEX	0x8
#define RAM_PATCH_POINTS_MSK_TRIMA	0x10
#define RAM_PATCH_POINTS_MSK_TRIMG	0x20
#define RAM_PATCH_POINTS_MSK_DATAINJ	0x40
#define RAM_PATCH_POINTS_MSK_TRIM	0x30


#ifdef __cplusplus
}
#endif

#endif /* __INV_IMU_EDMP_RAM_PATCHES_DEFS_H__ */
