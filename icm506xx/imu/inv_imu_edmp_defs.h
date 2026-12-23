/*
 * Copyright (c) 2021 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#ifndef __INV_IMU_EDMP_DEFS_H__
#define __INV_IMU_EDMP_DEFS_H__

#ifdef __cplusplus
extern "C" {
#endif

#define EDMP_ROM_SP_START_ADDR	0x40
#define EDMP_RAM_BASE	0x0
#define EDMP_ROM_DATA_SIZE	0x2BC
#define EDMP_RAM_PRGM_BASE	0x2BC
#define DEFAULT_ODR_HZ_TAP	0x190
#define DEFAULT_ODR_HZ_B2S	0x32
#define DEFAULT_ODR_HZ_AID	0x32
#define DEFAULT_ODR_HZ_TILT	0x32
#define EDMP_WOM_STATE_AXIS_X	0x1
#define EDMP_WOM_STATE_AXIS_Y	0x2
#define EDMP_WOM_STATE_AXIS_Z	0x4


#ifdef __cplusplus
}
#endif

#endif /* __INV_IMU_EDMP_DEFS_H__ */
