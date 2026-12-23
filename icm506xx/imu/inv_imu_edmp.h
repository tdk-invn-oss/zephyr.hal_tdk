/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

/** @defgroup EDMP EDMP
 *  @brief API to drive eDMP features.
 *  @{
 */

/** @file inv_imu_edmp.h */

#ifndef _INV_IMU_EDMP_H_
#define _INV_IMU_EDMP_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "icm506xx/imu/inv_imu_driver.h"
#include "icm506xx/imu/inv_imu_edmp_memmap.h"

#include <stdint.h>
#include <string.h>

/** @brief Writes in EDMP SRAM
 *  @param[in] s     Pointer to device.
 *  @param[in] name  Name of the parameter.
 *  @param[in] val   Value to be written.
 *  @return          0 on success, negative value on error.
 */
#define INV_IMU_WRITE_EDMP_SRAM(s, name, val)                                                      \
	icm506xx_write_sram(s, (uint32_t)name, name##_SIZE, val)

/** @brief Reads in EDMP SRAM
 *  @param[in] s     Pointer to device.
 *  @param[in] name  Name of the parameter.
 *  @param[in] val   Value to be read.
 *  @return          0 on success, negative value on error.
 */
#define INV_IMU_READ_EDMP_SRAM(s, name, val) icm506xx_read_sram(s, (uint32_t)name, name##_SIZE, val)

/** @brief APEX interrupts definition */
typedef struct {
#if INV_IMU_HIGH_FSR_SUPPORTED
	uint8_t INV_EHIGHG;
#endif
	uint8_t INV_HIGHG;
	uint8_t INV_LOWG;
	uint8_t INV_FF;

	uint8_t INV_B2S;
	uint8_t INV_B2S_REV;

	uint8_t INV_ACTIVITY;
	uint8_t INV_INACTIVITY;
	uint8_t INV_WOM;

	uint8_t INV_TILT;

	uint8_t INV_TAP;

} inv_imu_edmp_int_state_t;

/** Registers to retrieve interrupts status for APEX. */
typedef struct {
	edmp_apex_status0_t edmp_apex_status0;
	edmp_apex_status1_t edmp_apex_status1;
} edmp_apex_statusx_t;

/** @brief IMU Freefall inputs parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint16_t lowg_peak_th;
	uint16_t lowg_peak_th_hyst;
	uint16_t lowg_time_th;
	uint16_t highg_peak_th;
	uint16_t highg_peak_th_hyst;
	uint16_t highg_time_th;
	uint32_t ff_min_duration;
	uint32_t ff_max_duration;
	uint32_t ff_debounce_duration;
} inv_imu_edmp_ff_parameters_t;

#if INV_IMU_HIGH_FSR_SUPPORTED
/** @brief IMU Extended HighG inputs parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint16_t ehighg_peak_th;
	uint16_t ehighg_peak_th_hyst;
	uint16_t ehighg_time_th;
} inv_imu_edmp_ehighg_parameters_t;
#endif

/** @brief IMU Wake On Motion parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint8_t  wom_andorlogic;
	uint16_t wom_threshold_wom_x;
	uint16_t wom_threshold_wom_y;
	uint16_t wom_threshold_wom_z;
	uint16_t wom_wait_time;
} inv_imu_edmp_wom_parameters_t;

/** @brief IMU Tilt parameters definition
 *  @note Refer to the datasheet for details on how to configure these parameters.
 */
typedef struct {
	uint16_t tilt_wait_time;
	int32_t  tilt_angle;
	uint16_t tilt_odr;
} inv_imu_edmp_tilt_parameters_t;

/** @brief EDMP WOM outputs, 1 status byte per axis */
typedef struct {
	uint8_t x_status;
	uint8_t y_status;
	uint8_t z_status;
} inv_imu_edmp_wom_data_t;

/** @brief WOM interrupt mode values for wom_andorlogic parameter */
typedef enum {
	WOM_ANDORLOGIC_INT_ANDED = 0x00,
	WOM_ANDORLOGIC_INT_ORED  = 0x01,
} inv_imu_edmp_wom_andorlogic_t;

/** @brief WOM interrupt duration values for wom_wait_time parameter */
typedef enum {
	WOM_WAIT_TIME_INT_DUR_1_SMPL = 0x01,
	WOM_WAIT_TIME_INT_DUR_2_SMPL = 0x02,
	WOM_WAIT_TIME_INT_DUR_3_SMPL = 0x03,
	WOM_WAIT_TIME_INT_DUR_4_SMPL = 0x04,
} inv_imu_edmp_wom_wait_time_t;

/** @brief Initialize EDMP APEX algorithms. This function should be called before
 *         calling any other function.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error or if EDMP is enabled.
 */
int icm506xx_edmp_init_apex(inv_imu_device_t *s);

/** @brief Returns current EDMP parameters for FreeFall APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_get_ff_parameters(inv_imu_device_t *s, inv_imu_edmp_ff_parameters_t *p);

#if INV_IMU_HIGH_FSR_SUPPORTED
/** @brief Returns current EDMP parameters for Extended High-G APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_get_ehighg_parameters(inv_imu_device_t *s, inv_imu_edmp_ehighg_parameters_t *p);
#endif

/** @brief Returns current EDMP parameters for Wake-On-Motion APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_get_wom_parameters(inv_imu_device_t *s, inv_imu_edmp_wom_parameters_t *p);

/** @brief Returns current EDMP parameters for Tilt APEX algorithm.
 *  @param[in] s   Pointer to device.
 *  @param[out] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_get_tilt_parameters(inv_imu_device_t *s, inv_imu_edmp_tilt_parameters_t *p);

/** @brief Configures EDMP parameters for FreeFall APEX algorithm.
 *  @warning This function should be called only when FreeFall algorithm is disabled.
 *  @param[in] s  Pointer to device.
 *  @param[in] p  The requested input parameters.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_set_ff_parameters(inv_imu_device_t *s, const inv_imu_edmp_ff_parameters_t *p);

#if INV_IMU_HIGH_FSR_SUPPORTED
/** @brief Configures EDMP parameters for Extended High-G APEX algorithm.
 *  @warning This function should be called only when Extended High-G algorithm is disabled.
 *  @param[in] s   Pointer to device.
 *  @param[in] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_set_ehighg_parameters(inv_imu_device_t *                      s,
                                       const inv_imu_edmp_ehighg_parameters_t *p);
#endif

/** @brief Configures EDMP parameters for Wake-On-Motion APEX algorithm.
 *  @warning It it strongly advised to call this function when accel and gyro sensors are disabled.
 *  @param[in] s   Pointer to device.
 *  @param[in] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_set_wom_parameters(inv_imu_device_t *s, const inv_imu_edmp_wom_parameters_t *p);

/** @brief Configures EDMP parameters for Tilt APEX algorithm.
 *  @warning This function should be called only when Tilt algorithm is disabled.
 *  @param[in] s   Pointer to device.
 *  @param[in] p  The current parameters read from registers.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_set_tilt_parameters(inv_imu_device_t *s, const inv_imu_edmp_tilt_parameters_t *p);

/** @brief  Enable APEX algorithm Free Fall.
 *  @param[in] s  Pointer to device.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_enable_ff(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm Free Fall.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_disable_ff(inv_imu_device_t *s);

#if INV_IMU_HIGH_FSR_SUPPORTED
/** @brief  Enable APEX algorithm Extended High Gee.
 *  @param[in] s  Pointer to device.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_enable_ehighg(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm Extended High Gee.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_disable_ehighg(inv_imu_device_t *s);
#endif

/** @brief  Enable APEX algorithm High G.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_enable_highg(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm High G.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_disable_highg(inv_imu_device_t *s);

/** @brief  Enable APEX algorithm Low G.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_enable_lowg(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm Low G.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_disable_lowg(inv_imu_device_t *s);

/** @brief  Enable APEX algorithm Wake On Motion.
 *  @param[in] s  Pointer to device.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_enable_wom(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm Wake On Motion.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_disable_wom(inv_imu_device_t *s);

/** @brief  Enable APEX algorithm Tilt.
 *  @param[in] s  Pointer to device.
 *  @return        0 on success, negative value on error.
 */
int icm506xx_edmp_enable_tilt(inv_imu_device_t *s);

/** @brief  Disable APEX algorithm Tilt.
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_disable_tilt(inv_imu_device_t *s);

/** @brief Read APEX interrupt status.
 *  @param[in] s    Pointer to device.
 *  @param[out] it  Status of each APEX interrupt.
 *  @return         0 on success, negative value on error.
 */
int icm506xx_edmp_get_int_apex_status(inv_imu_device_t *s, inv_imu_edmp_int_state_t *it);

/** @brief Retrieve APEX free fall outputs and format them.
 *  @param[in] s                   Pointer to device.
 *  @param[out] freefall_duration  Duration in number of sample.
 *  @return                        0 on success, negative value on error.
 */
int icm506xx_edmp_get_ff_data(inv_imu_device_t *s, uint16_t *freefall_duration);

/** @brief Retrieve APEX WOM outputs.
 *  @param[in] s      Pointer to device.
 *  @param[out] data  WOM Axis triggered.
 *  @return           0 on success, negative value on error.
 */
int icm506xx_edmp_get_wom_data(inv_imu_device_t *s, inv_imu_edmp_wom_data_t *data);

/** @brief Run EDMP using the on-demand mechanism.
 *  @param[in] s            Pointer to device.
 *  @return                 0 on success, negative value on error.
 */
int icm506xx_edmp_run_ondemand(inv_imu_device_t *s);

/** @brief Wait until EDMP idle bit is set (means EDMP execution is completed).
 *  @param[in] s  Pointer to device.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_wait_for_idle(inv_imu_device_t *s);

/** @brief Get eDMP mode status.
 *  @param[in] s  Pointer to device.
 *  @param[out] edmp_status  Current eDMP mode status.
 *  @return       0 on success, negative value on error.
 */
int icm506xx_edmp_get_status(inv_imu_device_t *s, inv_imu_edmp_mode_status_t *edmp_status);

/** @brief Clear the SRAM used by eDMP for running APEX algorithms.
 *  @param[in] s         Pointer to device.
 *  @return              0 on success, negative value on error.
 */
int icm506xx_edmp_clear_apex_sram(inv_imu_device_t *s);

#ifdef __cplusplus
}
#endif

#endif /* _INV_IMU_EDMP_H_ */

/** @} */
