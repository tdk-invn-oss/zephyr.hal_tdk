/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#include "icm506xx/imu/inv_imu_edmp.h"
#include "icm506xx/imu/inv_imu_edmp_tap.h"
#include "icm506xx/imu/inv_imu_edmp_defs.h"
#include "icm506xx/imu/inv_imu_edmp_ram_feature_defs.h"

int icm506xx_edmp_tap_get_parameters(inv_imu_device_t *s, inv_imu_edmp_tap_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_ODR_TAP_HZ, (uint8_t *)&p->tap_odr);
	if (p->tap_odr == 0)
		p->tap_odr = DEFAULT_ODR_HZ_TAP;
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_TMAX, (uint8_t *)&p->tap_tmax);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_TMIN, (uint8_t *)&p->tap_tmin);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_MAX_PEAK_TOL, (uint8_t *)&p->tap_max_peak_tol);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_TAVG, (uint8_t *)&p->tap_tavg);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_MIN_JERK, (uint8_t *)&p->tap_min_jerk);
	status |=
	    INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_SMUDGE_REJECT_THR, (uint8_t *)&p->tap_smudge_reject_th);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_MAX, (uint8_t *)&p->tap_max_tap);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_MIN, (uint8_t *)&p->tap_min_tap);

	return status;
}

int icm506xx_edmp_tap_set_parameters(inv_imu_device_t *s, const inv_imu_edmp_tap_parameters_t *p)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;
	int32_t            force_odr_config = -1;

	/* DMP cannot be configured if it is running, hence make sure TAP APEX algorithm is off */
	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	if (edmp_apex_config.rsvd_det_en)
		return INV_IMU_ERROR;

	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_ODR_TAP_HZ, (uint8_t *)&p->tap_odr);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_MIN_JERK, (uint8_t *)&p->tap_min_jerk);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_TMAX, (uint8_t *)&p->tap_tmax);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_TMIN, (uint8_t *)&p->tap_tmin);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_SMUDGE_REJECT_THR, (uint8_t *)&p->tap_smudge_reject_th);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_MAX_PEAK_TOL, (uint8_t *)&p->tap_max_peak_tol);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_TAVG, (uint8_t *)&p->tap_tavg);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_SMUDGE_REJECT_THR, (uint8_t *)&p->tap_smudge_reject_th);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_MAX, (uint8_t *)&p->tap_max_tap);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TAP_MIN, (uint8_t *)&p->tap_min_tap);

	/* Force APEX reconfiguration in DMP even if accel ODR is the same one */
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FORCE_ALGO_ODR_UPDATE, (uint8_t *)&force_odr_config);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FORCE_APEX_ODR_UPDATE, (uint8_t *)&force_odr_config);

	return status;
}

int icm506xx_edmp_tap_enable(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.rsvd_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_tap_disable(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.rsvd_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_tap_get_data(inv_imu_device_t *s, inv_imu_edmp_tap_data_t *data)
{
	int     status = INV_IMU_OK;
	uint8_t tap_duration;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_NUM, (uint8_t *)&(data->num));
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_AXIS, (uint8_t *)&(data->axis));
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TAP_DIR, (uint8_t *)&(data->direction));

	tap_duration = 0;
	if (data->num == INV_IMU_EDMP_TAP_DOUBLE)
		status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_DOUBLE_TAP_TIMING, &tap_duration);
	data->double_tap_timing = (uint16_t)tap_duration * 16;

	tap_duration = 0;
	if (data->num == INV_IMU_EDMP_TAP_TRIPLE)
		status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TRIPLE_TAP_TIMING, &tap_duration);
	data->triple_tap_timing = (uint16_t)tap_duration * 16;

	return status;
}

int icm506xx_edmp_tap_load_ram_image(inv_imu_device_t *s)
{
	int     status        = INV_IMU_OK;
	uint8_t ram_feature[] = {
#include "icm506xx/imu/edmp_prgm_ram_feature.h"
	};

	status |= icm506xx_write_sram(s, EDMP_RAM_PRGM_FEATURE_BASE, sizeof(ram_feature), ram_feature);
	return status;
}
