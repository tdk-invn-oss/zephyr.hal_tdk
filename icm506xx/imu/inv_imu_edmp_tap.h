/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

/** @defgroup EDMP_TAP EDMP TAP feature in RAM
 *  @brief API to drive eDMP TAP feature.
 *  @{
 */

/** @file inv_imu_edmp_tap.h */

#ifndef _INV_IMU_EDMP_TAP_H_
#define _INV_IMU_EDMP_TAP_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "icm506xx/imu/inv_imu_driver.h"

/** @brief IMU TAP inputs parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint16_t tap_min_jerk;
	uint16_t tap_tmax;
	uint8_t  tap_tmin;
	uint8_t  tap_max_peak_tol;
	uint8_t  tap_smudge_reject_th;
	uint8_t  tap_tavg;
	uint8_t  tap_max_tap;
	uint8_t  tap_min_tap;
	uint16_t tap_odr;
} inv_imu_edmp_tap_parameters_t;

/** @brief Tap number definition */
typedef enum {
	INV_IMU_EDMP_TAP_TRIPLE = 0x03,
	INV_IMU_EDMP_TAP_DOUBLE = 0x02,
	INV_IMU_EDMP_TAP_SINGLE = 0x01,
} inv_imu_edmp_tap_num_t;

/** @brief Tap axis definition */
typedef enum {
	INV_IMU_EDMP_TAP_AXIS_Z = 0x02,
	INV_IMU_EDMP_TAP_AXIS_Y = 0x01,
	INV_IMU_EDMP_TAP_AXIS_X = 0x00,
} inv_imu_edmp_tap_axis_t;

/** @brief Tap direction definition */
typedef enum {
	INV_IMU_EDMP_TAP_DIR_POSITIVE = 0x01,
	INV_IMU_EDMP_TAP_DIR_NEGATIVE = 0x00,
} inv_imu_edmp_tap_dir_t;

/** @brief Tap outputs */
typedef struct {
	inv_imu_edmp_tap_num_t  num;
	inv_imu_edmp_tap_axis_t axis;
	inv_imu_edmp_tap_dir_t  direction;
	uint16_t                double_tap_timing;
	uint16_t                triple_tap_timing;
} inv_imu_edmp_tap_data_t;

/** @brief Returns current EDMP parameters for TAP APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_tap_get_parameters(inv_imu_device_t *s, inv_imu_edmp_tap_parameters_t *p);

/** @brief Configures EDMP parameters for TAP APEX algorithm.
 *  @warning This function should be called only when TAP algorithm is disabled.
 *  @param[in] s  Pointer to device.
 *  @param[in] p  The requested input parameters.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_tap_set_parameters(inv_imu_device_t *s, const inv_imu_edmp_tap_parameters_t *p);

/** @brief  Enable APEX algorithm Tap.
 *  @param[in] s  Pointer to device.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_tap_enable(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm Tap.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_tap_disable(inv_imu_device_t *s);

/** @brief Retrieve APEX Tap outputs.
 *  @param[in] s      Pointer to device.
 *  @param[out] data  Tap number and direction.
 *  @return           0 on success, negative value on error.
 */
int icm506xx_edmp_tap_get_data(inv_imu_device_t *s, inv_imu_edmp_tap_data_t *data);

/** @brief Load RAM Image into EDMP SRAM.
 *  @param[in] s            Pointer to device.
 *  @return                 0 on success, negative value on error.
 */
int icm506xx_edmp_tap_load_ram_image(inv_imu_device_t *s);

#ifdef __cplusplus
}
#endif

#endif /* _INV_IMU_EDMP_TAP_H_ */

/** @} */
