/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

/** @defgroup EDMP WEARABLE
 *  @brief API to drive eDMP Wearable features.
 *  @{
 */

/** @file inv_imu_edmp_wearable.h */

#ifndef _INV_IMU_EDMP_WEARABLE_H_
#define _INV_IMU_EDMP_WEARABLE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "icm506xx/imu/inv_imu_driver.h"
#include "icm506xx/imu/inv_imu_edmp_memmap.h"

#include <stdint.h>
#include <string.h>

/** @brief IMU Activity Inactivity Detection parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint8_t  aid_disable_multiple_output;
	uint8_t  aid_output_enable;
	uint32_t aid_updateWin;
	uint16_t aid_odr;
} inv_imu_edmp_aid_parameters_t;

/** @brief IMU Bring To See inputs parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint32_t b2s_mounting_matrix; /**< Specifies mounting matrix to be applied to  * B2S raw data
  * Set bit 2 : swap X/Y ; flip Z
  * Set bit 1 : flip X ; flip Z
  * Set bit 0 : flip Y ; flip Z
  */
	uint32_t b2s_DevNormMax;
	uint32_t b2s_SinLimit;
	uint32_t b2s_FastMotionAgeLimit;
	uint32_t b2s_FastLimit;
	uint32_t b2s_FastMotionTimeLimit;
	uint32_t b2s_BringToSeeAgeLimit;
	uint32_t b2s_StaticLimit;
	uint32_t b2s_ThrCosAng;
	uint32_t b2s_RevB2sLatencyTh;
	uint32_t b2s_RevB2s_X_Limit;
	uint16_t b2s_lOneGValue;
	uint16_t b2s_odr;
} inv_imu_edmp_b2s_parameters_t;

/** @brief Returns current EDMP parameters for Activity Inactivity Detector APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_get_aid_parameters(inv_imu_device_t *s, inv_imu_edmp_aid_parameters_t *p);

/** @brief Configures EDMP parameters for Activity Inactivity Detector APEX algorithm.
 *  @warning It it strongly advised to call this function when accel and gyro sensors are disabled.
 *  @param[in] s   Pointer to device.
 *  @param[in] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_set_aid_parameters(inv_imu_device_t *s, const inv_imu_edmp_aid_parameters_t *p);

/** @brief Returns current EDMP parameters for BringToSee APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_wearable_get_b2s_parameters(inv_imu_device_t *s, inv_imu_edmp_b2s_parameters_t *p);

/** @brief Configures EDMP parameters for BringToSee APEX algorithm.
 *  @warning This function should be called only when BringToSee algorithm is disabled.
 *  @param[in] s   Pointer to device.
 *  @param[in] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_wearable_set_b2s_parameters(inv_imu_device_t *                   s,
                                             const inv_imu_edmp_b2s_parameters_t *p);

/** @brief  Enable APEX algorithm BringToSee.
 *  @param[in] s  Pointer to device.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_wearable_enable_b2s(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm BringToSee.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_wearable_disable_b2s(inv_imu_device_t *s);

#ifdef __cplusplus
}
#endif

#endif /* _INV_IMU_EDMP_WEARABLE_H_ */

/** @} */
