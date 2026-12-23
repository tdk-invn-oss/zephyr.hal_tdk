/*
 * Copyright (c) 2026 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#ifndef _INV_IMU_H_
#define _INV_IMU_H_

#ifdef __cplusplus
extern "C" {
#endif

/** @defgroup IMU IMU
 *  @brief Describes IMU
 *  @{
 */

#include <zephyr/devicetree.h>

/** @file inv_imu.h */

#if DT_HAS_COMPAT_STATUS_OKAY(invensense_icm50607)
/* Device ID */
#define ICM50607
/* Device description */
#define INV_IMU_STRING_ID            "ICM50607"
#define INV_IMU_WHOAMI               0xD4
#define INV_IMU_HIGH_FSR_SUPPORTED   0
#define INV_IMU_WEARABLE_SUPPORTED   0
#define INV_IMU_INT2_PIN_SUPPORTED   1
#define INV_IMU_BIG_ENDIAN_SUPPORTED 1

#elif DT_HAS_COMPAT_STATUS_OKAY(invensense_icm50608)
/* Device ID */
#define ICM50608
/* Device description */
#define INV_IMU_STRING_ID            "ICM50608"
#define INV_IMU_WHOAMI               0xD5
#define INV_IMU_HIGH_FSR_SUPPORTED   0
#define INV_IMU_WEARABLE_SUPPORTED   1
#define INV_IMU_INT2_PIN_SUPPORTED   1
#define INV_IMU_BIG_ENDIAN_SUPPORTED 0

#elif DT_HAS_COMPAT_STATUS_OKAY(invensense_icm50672)
/* Device ID */
#define ICM50672
/* Device description */
#define INV_IMU_STRING_ID            "ICM50672"
#define INV_IMU_WHOAMI               0xD6
#define INV_IMU_HIGH_FSR_SUPPORTED   1
#define INV_IMU_WEARABLE_SUPPORTED   1
#define INV_IMU_INT2_PIN_SUPPORTED   1
#define INV_IMU_BIG_ENDIAN_SUPPORTED 0

#elif DT_HAS_COMPAT_STATUS_OKAY(invensense_icm51607)
/* Device ID */
#define ICM51607
/* Device description */
#define INV_IMU_STRING_ID            "ICM51607"
#define INV_IMU_WHOAMI               0xD0
#define INV_IMU_HIGH_FSR_SUPPORTED   0
#define INV_IMU_WEARABLE_SUPPORTED   0
#define INV_IMU_INT2_PIN_SUPPORTED   1
#define INV_IMU_BIG_ENDIAN_SUPPORTED 1

#elif DT_HAS_COMPAT_STATUS_OKAY(invensense_icm51672)
/* Device ID */
#define ICM51672
/* Device description */
#define INV_IMU_STRING_ID            "ICM51672"
#define INV_IMU_WHOAMI               0xD2
#define INV_IMU_HIGH_FSR_SUPPORTED   1
#define INV_IMU_WEARABLE_SUPPORTED   1
#define INV_IMU_INT2_PIN_SUPPORTED   1
#define INV_IMU_BIG_ENDIAN_SUPPORTED 0

#else
#error "No compatible Invensense IMU device enabled in devicetree"
#endif


#ifdef __cplusplus
}
#endif

#endif /* #ifndef _INV_IMU_H_ */

/** @} */
