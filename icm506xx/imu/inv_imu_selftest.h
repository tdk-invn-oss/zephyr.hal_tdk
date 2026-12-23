/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

/** @defgroup selftest Self-test
 *  @brief    API to execute self-test procedure.
 *  @{
 */

/** @file icm506xx_selftest.h */

#ifndef _INV_IMU_SELFTEST_H_
#define _INV_IMU_SELFTEST_H_

#include <stdint.h>

#include "icm506xx/imu/inv_imu_driver_advanced.h"

#ifdef __cplusplus
extern "C" {
#endif

/* STC status codes */
#define INV_IMU_ST_STATUS_SUCCESS 1 /**< Indicates test is successful */
#define INV_IMU_ST_STATUS_FAIL    -1 /**< Indicates test is failing */
#define INV_IMU_ST_STATUS_NOT_RUN 0 /**< Indicates test has not run */

typedef enum {
	SELFTEST_AVG_TIME_10_MS  = 10,
	SELFTEST_AVG_TIME_20_MS  = 20,
	SELFTEST_AVG_TIME_40_MS  = 40,
	SELFTEST_AVG_TIME_80_MS  = 80,
	SELFTEST_AVG_TIME_160_MS = 160,
	SELFTEST_AVG_TIME_320_MS = 320
} selftest_average_time_t;

typedef enum {
	SELFTEST_ACCEL_THRESHOLD_5_PERCENT  = 5,
	SELFTEST_ACCEL_THRESHOLD_10_PERCENT = 10,
	SELFTEST_ACCEL_THRESHOLD_15_PERCENT = 15,
	SELFTEST_ACCEL_THRESHOLD_20_PERCENT = 20,
	SELFTEST_ACCEL_THRESHOLD_25_PERCENT = 25,
	SELFTEST_ACCEL_THRESHOLD_30_PERCENT = 30,
	SELFTEST_ACCEL_THRESHOLD_40_PERCENT = 40,
	SELFTEST_ACCEL_THRESHOLD_50_PERCENT = 50
} selftest_accel_threshold_t;

typedef enum {
	SELFTEST_GYRO_THRESHOLD_5_PERCENT  = 5,
	SELFTEST_GYRO_THRESHOLD_10_PERCENT = 10,
	SELFTEST_GYRO_THRESHOLD_15_PERCENT = 15,
	SELFTEST_GYRO_THRESHOLD_20_PERCENT = 20,
	SELFTEST_GYRO_THRESHOLD_25_PERCENT = 25,
	SELFTEST_GYRO_THRESHOLD_30_PERCENT = 30,
	SELFTEST_GYRO_THRESHOLD_40_PERCENT = 40,
	SELFTEST_GYRO_THRESHOLD_50_PERCENT = 50
} selftest_gyro_threshold_t;

/** Self-Test parameters */
typedef struct {
	/** If set, enable accel self-test */
	uint8_t accel_en;

	/** If set, enable gyro self-test */
	uint8_t gyro_en;

	/** Averaging time used to perform self-test */
	selftest_average_time_t avg_time;

	/** Tolerance between factory trim and accel self-test response */
	selftest_accel_threshold_t accel_limit;

	/** Tolerance between factory trim and gyro self-test response */
	selftest_gyro_threshold_t gyro_limit;

} inv_imu_selftest_parameters_t;

/** Self-test outputs */
typedef struct {
	/** Global accel self-test status. 1 for success, 0 otherwise. */
	int8_t accel_status;

	/** Global gyro self-test status. 1 for success, 0 otherwise. */
	int8_t gyro_status;

	/** AX self-test status. 1 for success, 0 otherwise. */
	int8_t ax_status;

	/** AY self-test status. 1 for success, 0 otherwise. */
	int8_t ay_status;

	/** AZ self-test status. 1 for success, 0 otherwise. */
	int8_t az_status;

	/** GX self-test status. 1 for success, 0 otherwise. */
	int8_t gx_status;

	/** GY self-test status. 1 for success, 0 otherwise. */
	int8_t gy_status;

	/** GZ self-test status. 1 for success, 0 otherwise. */
	int8_t gz_status;
} inv_imu_selftest_output_t;

/** @brief Provide recommended parameters to execute self-test.
 *  @param[in] s          Pointer to device.
 *  @param[in] st_params  Structure filled with recommended params.
 *  @return               0 on success, negative value on error.
 */
int icm506xx_selftest_init_params(inv_imu_device_t *s, inv_imu_selftest_parameters_t *st_params);

/** @brief Perform host-based self-test for Accel and/or Gyro.
 *  @param[in] s            Pointer to device.
 *  @param[in] st_params    Self-test parameters to be used.
 *  @param[out] st_output   Output from Self-test operation.
 *  @return                 0 on success, negative value on error.
 */
int icm506xx_selftest(inv_imu_device_t *s, const inv_imu_selftest_parameters_t *st_params,
                     inv_imu_selftest_output_t *st_output);

#ifdef __cplusplus
}
#endif

#endif /* _INV_IMU_SELFTEST_H_ */

/** @} */
