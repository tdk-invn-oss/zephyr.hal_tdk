/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#include "icm506xx/imu/inv_imu_edmp.h"
#include "icm506xx/imu/inv_imu_edmp_defs.h"
#include "icm506xx/imu/inv_imu_edmp_memmap.h"
#include "icm506xx/imu/inv_imu_edmp_ram_feature_defs.h"
#include "icm506xx/imu/inv_imu_edmp_ram_patches_defs.h"

int icm506xx_edmp_get_ff_parameters(inv_imu_device_t *s, inv_imu_edmp_ff_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_LOWG_PEAK_TH, (uint8_t *)&p->lowg_peak_th);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_LOWG_PEAK_TH_HYST, (uint8_t *)&p->lowg_peak_th_hyst);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_LOWG_TIME_TH, (uint8_t *)&p->lowg_time_th);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_HIGHG_PEAK_TH, (uint8_t *)&p->highg_peak_th);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_HIGHG_PEAK_TH_HYST, (uint8_t *)&p->highg_peak_th_hyst);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_HIGHG_TIME_TH, (uint8_t *)&p->highg_time_th);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_FF_MIN_DURATION, (uint8_t *)&p->ff_min_duration);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_FF_MAX_DURATION, (uint8_t *)&p->ff_max_duration);
	status |=
	    INV_IMU_READ_EDMP_SRAM(s, EDMP_FF_DEBOUNCE_DURATION, (uint8_t *)&p->ff_debounce_duration);

	return status;
}

#if INV_IMU_HIGH_FSR_SUPPORTED
int icm506xx_edmp_get_ehighg_parameters(inv_imu_device_t *s, inv_imu_edmp_ehighg_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_EHIGHG_PEAK_TH, (uint8_t *)&p->ehighg_peak_th);
	status |=
	    INV_IMU_READ_EDMP_SRAM(s, EDMP_EHIGHG_PEAK_TH_HYST, (uint8_t *)&p->ehighg_peak_th_hyst);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_EHIGHG_TIME_TH, (uint8_t *)&p->ehighg_time_th);

	return status;
}
#endif

int icm506xx_edmp_get_wom_parameters(inv_imu_device_t *s, inv_imu_edmp_wom_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_WOM_ANDORLOGIC, (uint8_t *)&p->wom_andorlogic);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_WOM_THRESHOLD_X, (uint8_t *)&p->wom_threshold_wom_x);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_WOM_THRESHOLD_Y, (uint8_t *)&p->wom_threshold_wom_y);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_WOM_THRESHOLD_Z, (uint8_t *)&p->wom_threshold_wom_z);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_WOM_WAIT_TIME, (uint8_t *)&p->wom_wait_time);

	return status;
}

int icm506xx_edmp_get_tilt_parameters(inv_imu_device_t *s, inv_imu_edmp_tilt_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TILT_WAIT_TIME, (uint8_t *)&p->tilt_wait_time);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_TILT_ANGLE_TH, (uint8_t *)&p->tilt_angle);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_ODR_TILT, (uint8_t *)&p->tilt_odr);
	if (p->tilt_odr == 0)
		p->tilt_odr = DEFAULT_ODR_HZ_TILT;

	return status;
}

int icm506xx_edmp_set_ff_parameters(inv_imu_device_t *s, const inv_imu_edmp_ff_parameters_t *p)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	/* DMP cannot be configured if it is running, hence make sure FF APEX algorithm is off */
	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	if (edmp_apex_config.ff_det_en)
		return INV_IMU_ERROR;

	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_LOWG_PEAK_TH, (uint8_t *)&p->lowg_peak_th);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_LOWG_PEAK_TH_HYST, (uint8_t *)&p->lowg_peak_th_hyst);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_LOWG_TIME_TH, (uint8_t *)&p->lowg_time_th);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_HIGHG_PEAK_TH, (uint8_t *)&p->highg_peak_th);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_HIGHG_PEAK_TH_HYST, (uint8_t *)&p->highg_peak_th_hyst);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_HIGHG_TIME_TH, (uint8_t *)&p->highg_time_th);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FF_MIN_DURATION, (uint8_t *)&p->ff_min_duration);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FF_MAX_DURATION, (uint8_t *)&p->ff_max_duration);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FF_DEBOUNCE_DURATION, (uint8_t *)&p->ff_debounce_duration);

	return status;
}

#if INV_IMU_HIGH_FSR_SUPPORTED
int icm506xx_edmp_set_ehighg_parameters(inv_imu_device_t *                      s,
                                       const inv_imu_edmp_ehighg_parameters_t *p)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	/* DMP cannot be configured if it is running, hence make sure extended HighG APEX algorithm is off */
	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	if (edmp_apex_config.ehighg_det_en)
		return INV_IMU_ERROR;

	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_EHIGHG_PEAK_TH, (uint8_t *)&p->ehighg_peak_th);
	status |=
	    INV_IMU_WRITE_EDMP_SRAM(s, EDMP_EHIGHG_PEAK_TH_HYST, (uint8_t *)&p->ehighg_peak_th_hyst);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_EHIGHG_TIME_TH, (uint8_t *)&p->ehighg_time_th);

	return status;
}
#endif

int icm506xx_edmp_set_wom_parameters(inv_imu_device_t *s, const inv_imu_edmp_wom_parameters_t *p)
{
	int status = INV_IMU_OK;

	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_WOM_ANDORLOGIC, (uint8_t *)&p->wom_andorlogic);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_WOM_THRESHOLD_X, (uint8_t *)&p->wom_threshold_wom_x);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_WOM_THRESHOLD_Y, (uint8_t *)&p->wom_threshold_wom_y);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_WOM_THRESHOLD_Z, (uint8_t *)&p->wom_threshold_wom_z);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_WOM_WAIT_TIME, (uint8_t *)&p->wom_wait_time);

	return status;
}

int icm506xx_edmp_set_tilt_parameters(inv_imu_device_t *s, const inv_imu_edmp_tilt_parameters_t *p)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;
	int32_t            force_odr_config = -1;

	/* DMP cannot be configured if it is running, hence make sure Tilt APEX algorithm is off */
	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	if (edmp_apex_config.tilt_det_en)
		return INV_IMU_ERROR;

	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TILT_WAIT_TIME, (uint8_t *)&p->tilt_wait_time);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_TILT_ANGLE_TH, (uint8_t *)&p->tilt_angle);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_ODR_TILT, (uint8_t *)&p->tilt_odr);

	/* Force APEX reconfiguration in DMP even if accel ODR is the same one */
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FORCE_ALGO_ODR_UPDATE, (uint8_t *)&force_odr_config);
	status |= INV_IMU_WRITE_EDMP_SRAM(s, EDMP_FORCE_APEX_ODR_UPDATE, (uint8_t *)&force_odr_config);

	return status;
}

int icm506xx_edmp_enable_ff(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.ff_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_disable_ff(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.ff_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_enable_wom(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.wom_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_disable_wom(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.wom_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_enable_ehighg(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.ehighg_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_disable_ehighg(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.ehighg_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_enable_highg(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.highg_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_disable_highg(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.highg_det_en = INV_IMU_DISABLE; /* Mask HighG Detect */
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_enable_lowg(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.lowg_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_disable_lowg(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.lowg_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_enable_tilt(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.tilt_det_en = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_disable_tilt(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	edmp_apex_config_t edmp_apex_config;

	status |= icm506xx_read_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);
	edmp_apex_config.tilt_det_en = INV_IMU_DISABLE;
	status |= icm506xx_write_reg(s, EDMP_APEX_CONFIG, 1, (uint8_t *)&edmp_apex_config);

	return status;
}

int icm506xx_edmp_get_int_apex_status(inv_imu_device_t *s, inv_imu_edmp_int_state_t *it)
{
	int                 status = INV_IMU_OK;
	edmp_apex_statusx_t apex_status;

	/* Read APEX interrupt status */
	status |= icm506xx_read_reg(s, EDMP_APEX_STATUS0, 2, (uint8_t *)&apex_status);

#if INV_IMU_HIGH_FSR_SUPPORTED
	it->INV_EHIGHG = apex_status.edmp_apex_status0.ehighg_apex_status;
#endif
	it->INV_HIGHG = apex_status.edmp_apex_status0.highg_apex_status;
	it->INV_LOWG  = apex_status.edmp_apex_status0.lowg_apex_status;
	it->INV_FF    = apex_status.edmp_apex_status0.ff_apex_status;
#ifdef INV_IMU_WEARABLE_SUPPORTED
	it->INV_B2S        = apex_status.edmp_apex_status0.b2s_apex_status;
	it->INV_B2S_REV    = apex_status.edmp_apex_status0.rev_b2s_apex_status;
	it->INV_INACTIVITY = apex_status.edmp_apex_status0.inactive_apex_status;
	it->INV_ACTIVITY   = apex_status.edmp_apex_status0.active_apex_status;
#endif
	it->INV_WOM  = apex_status.edmp_apex_status1.wom_apex_status;
	it->INV_TILT = apex_status.edmp_apex_status1.tilt_apex_status;
	it->INV_TAP  = apex_status.edmp_apex_status1.rsvd_apex_status;

	return status;
}

int icm506xx_edmp_get_ff_data(inv_imu_device_t *s, uint16_t *freefall_duration)
{
	int     status = INV_IMU_OK;
	uint8_t data1[2];
	uint8_t data2[2];

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_FF_DURATION, data1);
	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_FF_DURATION, data2);
	if ((data1[0] == data2[0]) && (data1[1] == data2[1])) {
		*freefall_duration = (data1[1] << 8) | data1[0];
		return status;
	} else {
		*freefall_duration = 0;
		return INV_IMU_ERROR_EDMP_RAM_KO;
	}
}

int icm506xx_edmp_get_wom_data(inv_imu_device_t *s, inv_imu_edmp_wom_data_t *data)
{
	int     status = INV_IMU_OK;
	uint8_t wom_state;

	status |= INV_IMU_READ_EDMP_SRAM(s, EDMP_WOM_STATE, &wom_state);
	if (wom_state & EDMP_WOM_STATE_AXIS_X)
		data->x_status = 1;
	else
		data->x_status = 0;
	if (wom_state & EDMP_WOM_STATE_AXIS_Y)
		data->y_status = 1;
	else
		data->y_status = 0;
	if (wom_state & EDMP_WOM_STATE_AXIS_Z)
		data->z_status = 1;
	else
		data->z_status = 0;

	return status;
}

int icm506xx_edmp_run_ondemand(inv_imu_device_t *s)
{
	int        status = INV_IMU_OK;
	edmp_cfg_t edmp_on_demand;

	/* Trigger EDMP with on-demand mode */
	status |= icm506xx_read_reg(s, EDMP_CFG, 1, (uint8_t *)&edmp_on_demand);
	edmp_on_demand.forced_odr = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_CFG, 1, (uint8_t *)&edmp_on_demand);

	return status;
}

int icm506xx_edmp_wait_for_idle(inv_imu_device_t *s)
{
	int                        status     = INV_IMU_OK;
	int                        timeout_us = 1000000; /* 1 sec */
	inv_imu_edmp_mode_status_t edmp_status;

	/* Wait for Busy == 0 (indicates EDMP is not running, e.g execution is completed) */
	while (status == INV_IMU_OK) {
		status |= icm506xx_edmp_get_status(s, &edmp_status);
		if (!edmp_status.edmp_busy)
			break;

		icm506xx_sleep_us(s, 5);
		timeout_us -= 5;

		if (timeout_us <= 0)
			return INV_IMU_ERROR_TIMEOUT;
	}

	return status;
}

int icm506xx_edmp_get_status(inv_imu_device_t *s, inv_imu_edmp_mode_status_t *edmp_status)
{
	int                status = INV_IMU_OK;
	edmp_mode_status_t edmp_mode;

	status |= icm506xx_read_reg(s, EDMP_MODE_STATUS, 1, (uint8_t *)&edmp_mode);
	edmp_status->fifo_mode = (fifo_config0_fifo_mode_t)edmp_mode.edmp_fifo_mode;
	edmp_status->edmp_busy = edmp_mode.edmp_busy;

	return status;
}

int icm506xx_edmp_clear_apex_sram(inv_imu_device_t *s)
{
	int     status = INV_IMU_OK;
	uint8_t value;

	/* Clear SRAM */
	value = 0;
	for (int i = 0; i < EDMP_ROM_DATA_SIZE; i++)
		status |= icm506xx_write_sram(s, (uint32_t)EDMP_RAM_BASE + i, 1, &value);

	return status;
}

int icm506xx_edmp_init_apex(inv_imu_device_t *s)
{
	int               status = INV_IMU_OK;
	edmp_cfg_t        reg_edmp_cfg;
	edmp_int_enable_t edmp_int_en;

	/* Enable on demand and ODR interrupts */
	status |= icm506xx_read_reg(s, EDMP_INT_ENABLE, 1, (uint8_t *)&edmp_int_en);
	edmp_int_en.edmp_int_en_odr_event     = INV_IMU_ENABLE;
	edmp_int_en.edmp_int_en_on_demand_req = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_INT_ENABLE, 1, (uint8_t *)&edmp_int_en);

	/* Clear SRAM */
	for (int i = 0; i < EDMP_ROM_DATA_SIZE; i++) {
		uint8_t value = 0;
		status |= icm506xx_write_sram(s, (uint32_t)EDMP_RAM_BASE + i, 1, &value);
	}

	/* Request to execute init procedure */
	status |= icm506xx_read_reg(s, EDMP_CFG, 1, (uint8_t *)&reg_edmp_cfg);
	reg_edmp_cfg.edmp_init = INV_IMU_ENABLE;
	status |= icm506xx_write_reg(s, EDMP_CFG, 1, (uint8_t *)&reg_edmp_cfg);

	/* Wait 200 us to give enough time for EMDP to start running */
	icm506xx_sleep_us(s, 200);

	/* Wait for DMP execution to complete */
	status |= icm506xx_edmp_wait_for_idle(s);

	return status;
}
