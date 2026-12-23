/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

/** @defgroup DriverAdv Driver Advanced
 *  @brief    High-level API for advanced functionalities.
 *  @{
 */

/** @file inv_imu_driver_advanced.h */

#ifndef _INV_IMU_DRIVER_ADVANCED_H_
#define _INV_IMU_DRIVER_ADVANCED_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "icm506xx/imu/inv_imu_driver.h"

#include <stdint.h>
#include <string.h>

/** @brief Maximum buffer size mirrored from FIFO in bytes */
#define FIFO_MIRRORING_SIZE 8 * 128 /* packet size * max_count = 1kB */

/*
 * Driver's structures definitions
 */

/** @brief Sensor event structure definition */
typedef struct {
	/** Specifies which sensors are available in the event	 * (defined by inv_imu_sensor_id_t as a mask)
	 */
	int sensor_mask;

	/** Accel raw data */
	int16_t accel[3];

	/** Gyro raw data */
	int16_t gyro[3];

	/** Temperature raw data */
	int16_t temperature;

} inv_imu_sensor_event_t;

/** @brief Definition of extended variables */
typedef struct {
	/** @brief Callback executed when a new sensor event is available.
	 *  @param[in] event  Pointer to the sensor event.
	 */
	void (*sensor_event_cb)(inv_imu_sensor_event_t *event);

	/* The following fields will be initialized by icm506xx_adv_init() */
	uint8_t fifo_is_used; /**< Keeps track of FIFO usage */

} inv_imu_adv_var_t;

/** @brief Sensor identifier enumeration */
typedef enum {
	INV_SENSOR_ACCEL,
	INV_SENSOR_GYRO,
	INV_SENSOR_TEMPERATURE,
	INV_SENSOR_MAX
} inv_imu_sensor_id_t;

/*
 * API definitions
 */

/** @brief Initializes device.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_init(inv_imu_device_t *s);

/** @brief Performs a soft reset of the device.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_device_reset(inv_imu_device_t *s);

/** @brief Enable accel in low power mode
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_enable_accel_lp(inv_imu_device_t *s);

/** @brief Enable accel in low noise mode
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_enable_accel_ln(inv_imu_device_t *s);

/** @brief Disable accel.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_disable_accel(inv_imu_device_t *s);

/** @brief Enable gyro in low noise mode.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_enable_gyro_ln(inv_imu_device_t *s);

/** @brief Disable gyro
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_disable_gyro(inv_imu_device_t *s);

/** @brief Read all registers containing data (temperature, accelerometer and gyroscope). *         It will then call `sensor_event_cb` function provided *         in the `inv_imu_device_t` for each packet.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_get_data_from_registers(inv_imu_device_t *s);

/** @brief reset IMU fifo
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_adv_reset_fifo(inv_imu_device_t *s);

/** @brief Read as many packets from the FIFO as fifo_data can contain.
 *  @param[in] s				Pointer to device.
 *  @param[out] fifo_data		Pointer to FIFO data buffer.
 *  @param[in] fifo_data_size	The size of the FIFO data buffer in bytes.
 *  @param[out] fifo_count		Number of packets read in FIFO.
 *  @return						0 on success, negative value on error.
 */
int icm506xx_adv_get_data_from_fifo(inv_imu_device_t *s, uint8_t *fifo_data, uint16_t fifo_data_size,
                                   uint8_t *fifo_count);

/** @brief Parse packets from FIFO buffer. For each packet function builds a
 *         sensor event containing packet data and validity information. Then it calls *         sensor_event_cb funtion passed in parameter of inv_imu_init function for each *         packet.
 *  @param[in] s           Pointer to device.
 *  @param[in] fifo_data   Pointer to FIFO data buffer.
 *  @param[in] fifo_count  Number of packet read in FIFO.
 *  @return                0 on success, negative value on error.
 */
int icm506xx_adv_parse_fifo_data(inv_imu_device_t *s, const uint8_t *fifo_data,
                                const uint8_t fifo_count);

/** @brief Converts accel_config0_accel_odr_t or gyro_config0_gyro_odr_t enums to period expressed in us
 *  @param[in] odr_bitfield An accel_config0_accel_odr_t or gyro_config0_gyro_odr_t enum
 *  @return The corresponding period expressed in us
 */
uint32_t icm506xx_adv_convert_odr_bitfield_to_us(uint32_t odr_bitfield);

/** @brief Access accel full scale range
 *  @param[in] s           Pointer to device.
 *  @param[out] accel_fsr  Current full scale range.
 *  @return                0 on success, negative value on error.
 */
int icm506xx_adv_get_accel_fsr(inv_imu_device_t *s, accel_config0_ap_accel_fs_sel_t *accel_fsr);

/** @brief Access gyro full scale range
 *  @param[in] s          Pointer to device.
 *  @param[out] gyro_fsr  Current full scale range.
 *  @return               0 on success, negative value on error.
 */
int icm506xx_adv_get_gyro_fsr(inv_imu_device_t *s, gyro_config0_ap_gyro_fs_sel_t *gyro_fsr);

#ifdef __cplusplus
}
#endif

#endif /* _INV_IMU_DRIVER_ADVANCED_H_ */

/** @} */
