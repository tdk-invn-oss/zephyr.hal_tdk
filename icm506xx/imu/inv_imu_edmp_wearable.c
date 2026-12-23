/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#include "icm506xx/imu/inv_imu_edmp_wearable.h"
#include "icm506xx/imu/inv_imu_edmp.h"
#include "icm506xx/imu/inv_imu_edmp_defs.h"
#include "icm506xx/imu/inv_imu_edmp_memmap.h"

int icm506xx_edmp_get_aid_parameters(inv_imu_device_t *s, inv_imu_edmp_aid_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_AID_DISABLE_MULTIPLE_OUTPUT,
	                                 (uint8_t *)&p->aid_disable_multiple_output);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_AID_ENABLE_OUTPUT, (uint8_t *)&p->aid_output_enable);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_AID_UPDATEWIN, (uint8_t *)&p->aid_updateWin);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_ODR_AID, (uint8_t *)&p->aid_odr);
	if (p->aid_odr == 0)
		p->aid_odr = DEFAULT_ODR_HZ_AID;

	return status;
}

int icm506xx_edmp_set_aid_parameters(inv_imu_device_t *s, const inv_imu_edmp_aid_parameters_t *p)
{
	int     status           = INV_IMU_OK;
	int32_t force_odr_config = -1;

	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_AID_DISABLE_MULTIPLE_OUTPUT,
	                                  (uint8_t *)&p->aid_disable_multiple_output);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_AID_ENABLE_OUTPUT, (uint8_t *)&p->aid_output_enable);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_AID_UPDATEWIN, (uint8_t *)&p->aid_updateWin);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_ODR_AID, (uint8_t *)&p->aid_odr);

	/* Force APEX reconfiguration in DMP even if accel ODR is the same one */
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FORCE_ALGO_ODR_UPDATE, (uint8_t *)&force_odr_config);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FORCE_APEX_ODR_UPDATE, (uint8_t *)&force_odr_config);

	return status;
}

int icm506xx_edmp_wearable_get_b2s_parameters(inv_imu_device_t *s, inv_imu_edmp_b2s_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |=
	    INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_MOUNTING_MATRIX, (uint8_t *)&p->b2s_mounting_matrix);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_DEV_NORM_MAX, (uint8_t *)&p->b2s_DevNormMax);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_SIN_LIMIT, (uint8_t *)&p->b2s_SinLimit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_FAST_MOTION_AGE_LIMIT,
	                                 (uint8_t *)&p->b2s_FastMotionAgeLimit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_FAST_LIMIT, (uint8_t *)&p->b2s_FastLimit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_FAST_MOTION_TIME_LIMIT,
	                                 (uint8_t *)&p->b2s_FastMotionTimeLimit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_AGE_LIMIT, (uint8_t *)&p->b2s_BringToSeeAgeLimit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_STATIC_LIMIT, (uint8_t *)&p->b2s_StaticLimit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_THR_COS_ANGLE, (uint8_t *)&p->b2s_ThrCosAng);
	status |=
	    INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_REVB2S_LATENCY_THR, (uint8_t *)&p->b2s_RevB2sLatencyTh);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_REVB2S_X_LIMIT, (uint8_t *)&p->b2s_RevB2s_X_Limit);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_B2S_L_ONEG_VALUE, (uint8_t *)&p->b2s_lOneGValue);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_ODR_B2S, (uint8_t *)&p->b2s_odr);
	if (p->b2s_odr == 0)
		p->b2s_odr = DEFAULT_ODR_HZ_B2S;

	return status;
}

int icm506xx_edmp_wearable_set_b2s_parameters(inv_imu_device_t *                   s,
                                             const inv_imu_edmp_b2s_parameters_t *p)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	/* DMP cannot be configured if it is running, hence make sure B2S APEX algorithm is off */
	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	if (edmp_apex_config.b2s_det_en)
		return INV_IMU_ERROR;

	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_MOUNTING_MATRIX, (uint8_t *)&p->b2s_mounting_matrix);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_DEV_NORM_MAX, (uint8_t *)&p->b2s_DevNormMax);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_SIN_LIMIT, (uint8_t *)&p->b2s_SinLimit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_FAST_MOTION_AGE_LIMIT,
	                                  (uint8_t *)&p->b2s_FastMotionAgeLimit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_FAST_LIMIT, (uint8_t *)&p->b2s_FastLimit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_FAST_MOTION_TIME_LIMIT,
	                                  (uint8_t *)&p->b2s_FastMotionTimeLimit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_AGE_LIMIT, (uint8_t *)&p->b2s_BringToSeeAgeLimit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_STATIC_LIMIT, (uint8_t *)&p->b2s_StaticLimit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_THR_COS_ANGLE, (uint8_t *)&p->b2s_ThrCosAng);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_REVB2S_LATENCY_THR, (uint8_t *)&p->b2s_RevB2sLatencyTh);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_REVB2S_X_LIMIT, (uint8_t *)&p->b2s_RevB2s_X_Limit);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_B2S_L_ONEG_VALUE, (uint8_t *)&p->b2s_lOneGValue);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_ODR_B2S, (uint8_t *)&p->b2s_odr);

	return status;
}

int icm506xx_edmp_wearable_enable_b2s(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.b2s_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_wearable_disable_b2s(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.b2s_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}
