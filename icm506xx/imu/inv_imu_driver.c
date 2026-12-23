/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#include "icm506xx/imu/inv_imu_driver.h"
#include "icm506xx/imu/inv_imu_version.h"

#ifndef INV_IMU_POST_RESET_HOOK
#define INV_IMU_POST_RESET_HOOK(s) INV_IMU_OK
#endif

void icm506xx_sleep_us(inv_imu_device_t *s, uint32_t us)
{
	if (s->transport.sleep_us != NULL)
		s->transport.sleep_us(us);
}

int icm506xx_soft_reset(inv_imu_device_t *s)
{
	int            status = INV_IMU_OK;
	intf_config0_t intf_config0;
	pad_slew0_t    pad_slew0;
	pad_slew1_t    pad_slew1;
	reg_misc2_t    reg_misc2 = { 0 };

	if (s->transport.configure_host_interface != NULL)
		s->transport.configure_host_interface(s->transport.serif_type);

	/* Save INTF_CONFIG0 register */
	status |= icm506xx_read_reg(s, INTF_CONFIG0, 1, (uint8_t *)&intf_config0);
	/* Save PAD_SLEW0 and PAD_SLEW1 registers */
	status |= icm506xx_read_reg(s, PAD_SLEW0, 1, (uint8_t *)&pad_slew0);
	status |= icm506xx_read_reg(s, PAD_SLEW1, 1, (uint8_t *)&pad_slew1);

	/* Trigger soft reset */
	reg_misc2.soft_rst = 1;
	status |= icm506xx_write_reg(s, REG_MISC2, 1, (uint8_t *)&reg_misc2);

	/* Wait 1 ms for soft reset to be effective */
	icm506xx_sleep_us(s, 1000);

	if (s->transport.configure_host_interface != NULL)
		s->transport.configure_host_interface(s->transport.serif_type);

	/* Restore PAD_SLEW0 and PAD_SLEW1 registers */
	status |= icm506xx_write_reg(s, PAD_SLEW0, 1, (uint8_t *)&pad_slew0);
	status |= icm506xx_write_reg(s, PAD_SLEW1, 1, (uint8_t *)&pad_slew1);

	/* Restore INTF_CONFIG0 register */
	status |= icm506xx_write_reg(s, INTF_CONFIG0, 1, (uint8_t *)&intf_config0);

	status |= INV_IMU_POST_RESET_HOOK(s);

	return status;
}

int icm506xx_get_who_am_i(inv_imu_device_t *s, uint8_t *who_am_i)
{
	int status;

	status = icm506xx_read_reg(s, WHOAMI, 1, who_am_i);

	return status;
}

int icm506xx_set_accel_mode(inv_imu_device_t *s, pwr_mgmt0_accel_mode_t accel_mode)
{
	int         status = INV_IMU_OK;
	pwr_mgmt0_t pwr_mgmt0;

	status |= icm506xx_get_endianness(s);

	status |= icm506xx_read_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);
	pwr_mgmt0.accel_mode = accel_mode;
	status |= icm506xx_write_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);

	return status;
}

int icm506xx_set_gyro_mode(inv_imu_device_t *s, pwr_mgmt0_gyro_mode_t gyro_mode)
{
	int         status = INV_IMU_OK;
	pwr_mgmt0_t pwr_mgmt0;

	status |= icm506xx_get_endianness(s);

	status |= icm506xx_read_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);
	pwr_mgmt0.gyro_mode = gyro_mode;
	status |= icm506xx_write_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);

	return status;
}

int icm506xx_set_accel_frequency(inv_imu_device_t *s, const accel_config0_accel_odr_t frequency)
{
	int             status = INV_IMU_OK;
	accel_config0_t acc_config;

	status |= icm506xx_read_reg(s, ACCEL_CONFIG0, 1, (uint8_t *)&acc_config);
	acc_config.accel_odr = frequency;
	status |= icm506xx_write_reg(s, ACCEL_CONFIG0, 1, (uint8_t *)&acc_config);

	return status;
}

int icm506xx_set_gyro_frequency(inv_imu_device_t *s, const gyro_config0_gyro_odr_t frequency)
{
	int            status = INV_IMU_OK;
	gyro_config0_t gyr_config;

	status |= icm506xx_read_reg(s, GYRO_CONFIG0, 1, (uint8_t *)&gyr_config);
	gyr_config.gyro_odr = frequency;
	status |= icm506xx_write_reg(s, GYRO_CONFIG0, 1, (uint8_t *)&gyr_config);

	return status;
}

int icm506xx_set_accel_fsr(inv_imu_device_t *s, accel_config0_ap_accel_fs_sel_t accel_fsr)
{
	int             status = INV_IMU_OK;
	accel_config0_t acc_config;

	status |= icm506xx_read_reg(s, ACCEL_CONFIG0, 1, (uint8_t *)&acc_config);
	acc_config.sreg_ui_accel_fs_sel = accel_fsr;
	status |= icm506xx_write_reg(s, ACCEL_CONFIG0, 1, (uint8_t *)&acc_config);

	return status;
}

int icm506xx_set_gyro_fsr(inv_imu_device_t *s, gyro_config0_ap_gyro_fs_sel_t gyro_fsr)
{
	int            status = INV_IMU_OK;
	gyro_config0_t gyr_config;

	status |= icm506xx_read_reg(s, GYRO_CONFIG0, 1, (uint8_t *)&gyr_config);
	gyr_config.sreg_ui_gyro_fs_sel = gyro_fsr;
	status |= icm506xx_write_reg(s, GYRO_CONFIG0, 1, (uint8_t *)&gyr_config);

	return status;
}

int icm506xx_set_gyro_ln_bw(inv_imu_device_t *s, ipreg_sys1_reg_9_gyro_lpfbw_sel_t gyr_bw)
{
	int status = INV_IMU_OK;

	ipreg_sys1_reg_9_t ipreg_sys1_reg_9;

	status |= icm506xx_read_reg(s, IPREG_SYS1_REG_9, 1, (uint8_t *)&ipreg_sys1_reg_9);
	ipreg_sys1_reg_9.gyro_lpf_bw_sel = gyr_bw;
	status |= icm506xx_write_reg(s, IPREG_SYS1_REG_9, 1, (uint8_t *)&ipreg_sys1_reg_9);

	return status;
}

int icm506xx_set_accel_lp_avg(inv_imu_device_t *s, ipreg_sys2_reg_8_accel_lp_avg_sel_t acc_avg)
{
	int                status = INV_IMU_OK;
	ipreg_sys2_reg_8_t ipreg_sys2_reg_8;

	status |= icm506xx_read_reg(s, IPREG_SYS2_REG_8, 1, (uint8_t *)&ipreg_sys2_reg_8);
	ipreg_sys2_reg_8.accel_lp_avg_sel = acc_avg;
	status |= icm506xx_write_reg(s, IPREG_SYS2_REG_8, 1, (uint8_t *)&ipreg_sys2_reg_8);

	return status;
}

int icm506xx_set_accel_ln_bw(inv_imu_device_t *s, ipreg_sys2_reg_6_accel_ui_lpfbw_t acc_bw)
{
	int status = INV_IMU_OK;

	ipreg_sys2_reg_6_t ipreg_sys2_reg_6;

	status |= icm506xx_read_reg(s, IPREG_SYS2_REG_6, 1, (uint8_t *)&ipreg_sys2_reg_6);
	ipreg_sys2_reg_6.accel_lpf_bw_sel = (uint8_t)acc_bw;
	status |= icm506xx_write_reg(s, IPREG_SYS2_REG_6, 1, (uint8_t *)&ipreg_sys2_reg_6);

	return status;
}

int icm506xx_set_selected_register_data(inv_imu_device_t *s, uint8_t sreg_config0_sreg_rd_cfg)
{
	int            status = INV_IMU_OK;
	sreg_config0_t sreg_config;

	status |= icm506xx_read_reg(s, SREG_CONFIG0, 1, (uint8_t *)&sreg_config);
	sreg_config.sreg_rd_cfg = sreg_config0_sreg_rd_cfg;
	status |= icm506xx_write_reg(s, SREG_CONFIG0, 1, (uint8_t *)&sreg_config);

	return status;
}

int icm506xx_get_register_data(inv_imu_device_t *s, inv_imu_sensor_data_t *data)
{
	int            status = INV_IMU_OK;
	uint8_t        sensor_data[ACCEL_DATA_SIZE + GYRO_DATA_SIZE + TEMP_DATA_SIZE];
	sreg_config0_t sreg_config;
	uint8_t        sensor_data_size = 0;
	uint8_t        sensor_data_ctr  = 0;

	status |= icm506xx_read_reg(s, SREG_CONFIG0, 1, (uint8_t *)&sreg_config);

	/* Compute data size to be read */
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_AX_EN)
		sensor_data_size += 2;
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_AY_EN)
		sensor_data_size += 2;
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_AZ_EN)
		sensor_data_size += 2;
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_GX_EN)
		sensor_data_size += 2;
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_GY_EN)
		sensor_data_size += 2;
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_GZ_EN)
		sensor_data_size += 2;
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_TEMP_EN)
		sensor_data_size += 2;

	status |= icm506xx_read_reg(s, SREG_DATA, sensor_data_size, sensor_data);

	/* Format accel data from sensor registers. */
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_AX_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->accel_data[0]);
		sensor_data_ctr += 2;
	} else {
		data->accel_data[0] = INVALID_VALUE_SREG;
	}
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_AY_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->accel_data[1]);
		sensor_data_ctr += 2;
	} else {
		data->accel_data[1] = INVALID_VALUE_SREG;
	}
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_AZ_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->accel_data[2]);
		sensor_data_ctr += 2;
	} else {
		data->accel_data[2] = INVALID_VALUE_SREG;
	}
	/* Format gyro data from sensor registers. */
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_GX_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->gyro_data[0]);
		sensor_data_ctr += 2;
	} else {
		data->gyro_data[0] = INVALID_VALUE_SREG;
	}
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_GY_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->gyro_data[1]);
		sensor_data_ctr += 2;
	} else {
		data->gyro_data[1] = INVALID_VALUE_SREG;
	}
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_GZ_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->gyro_data[2]);
		sensor_data_ctr += 2;
	} else {
		data->gyro_data[2] = INVALID_VALUE_SREG;
	}
	/* Format temperature data from sensor registers. */
	if (sreg_config.sreg_rd_cfg & SREG_CONFIG0_SREG_RD_CFG_TEMP_EN) {
		FORMAT_16_BITS_DATA(s->endianness_data, (uint8_t *)&sensor_data[sensor_data_ctr],
		                    &data->temp_data);
		sensor_data_ctr += 2;
	} else {
		data->temp_data = INVALID_VALUE_SREG;
	}
	return status;
}

int icm506xx_set_fifo_config(inv_imu_device_t *s, const inv_imu_fifo_config_t *fifo_config)
{
	int                status = INV_IMU_OK;
	fifo_config_t      cfg;
	edmp_mode_status_t edmp_mode;
	int                timeout_us = 1000000; /* 1 sec */

	status |= icm506xx_read_reg(s, FIFO_CONFIG0, 1, (uint8_t *)&cfg.fifo_config0);
	status |= icm506xx_read_reg(s, FIFO_CONFIG1, 1, (uint8_t *)&cfg.fifo_config1);
	status |= icm506xx_read_reg(s, FIFO_CONFIG2, 1, (uint8_t *)&cfg.fifo_config2);
	status |= icm506xx_read_reg(s, FSD_CONFIG0, 1, (uint8_t *)&cfg.fsd_config0);
	status |= icm506xx_read_reg(s, EDMP_CFG_MISC, 1, (uint8_t *)&cfg.edmp_cfg);
	status |= icm506xx_read_reg(s, ODR_DECIMATE_CONFIG, 1, (uint8_t *)&cfg.odr_dec_cfg);

	/* Disable FIFO to safely apply configuration */

	cfg.fsd_config0.fifo_mode = FIFO_CONFIG0_FIFO_MODE_BYPASS;
	status |= icm506xx_write_reg(s, FSD_CONFIG0, 1, (uint8_t *)&cfg.fsd_config0);
	status |= icm506xx_flush_fifo(s);
	icm506xx_sleep_us(s, 1000);

	/* Set FIFO depth */
	cfg.fifo_config0.fifo_depth = fifo_config->fifo_depth;

	/* Set WM */
	cfg.fifo_config1.fifo_wm_th = fifo_config->fifo_wm_th;

	/* Set fifo WM triggering condition: interrupts when equal or greater than threshold */
	cfg.fifo_config2.fifo_wr_wm_gt_th = FIFO_CONFIG2_FIFO_WR_WM_EQ_OR_GT_TH;

	/* Set which sensors go to FIFO */
	cfg.edmp_cfg.fifo_gyro_en  = fifo_config->gyro_en;
	cfg.edmp_cfg.fifo_accel_en = fifo_config->accel_en;

	cfg.odr_dec_cfg.accel_fifo_odr_dec = fifo_config->accel_dec;
	cfg.odr_dec_cfg.gyro_fifo_odr_dec  = fifo_config->gyro_dec;

	/* Apply configuration */
	status |= icm506xx_write_reg(s, FIFO_CONFIG0, 1, (uint8_t *)&cfg.fifo_config0);
	status |= icm506xx_write_reg(s, FIFO_CONFIG1, 1, (uint8_t *)&cfg.fifo_config1);
	status |= icm506xx_write_reg(s, FIFO_CONFIG2, 1, (uint8_t *)&cfg.fifo_config2);
	status |= icm506xx_write_reg(s, EDMP_CFG_MISC, 1, (uint8_t *)&cfg.edmp_cfg);
	status |= icm506xx_write_reg(s, ODR_DECIMATE_CONFIG, 1, (uint8_t *)&cfg.odr_dec_cfg);

	/* Set fifo_mode */
	cfg.fsd_config0.fifo_mode = fifo_config->fifo_mode;
	status |= icm506xx_write_reg(s, FSD_CONFIG0, 1, (uint8_t *)&cfg.fsd_config0);

	s->fifo_frame_size = FIFO_FRAME_SIZE;

	/* Wait for EDMP to acknowledge this FIFO config update */
	while (status == INV_IMU_OK) {
		status |= icm506xx_read_reg(s, EDMP_MODE_STATUS, 1, (uint8_t *)&edmp_mode);
		if (edmp_mode.edmp_fifo_mode == cfg.fsd_config0.fifo_mode)
			break;

		icm506xx_sleep_us(s, 100);
		timeout_us -= 100;

		if (timeout_us <= 0) {
			status = INV_IMU_ERROR_TIMEOUT;
			break;
		}
	}

	return status;
}

int icm506xx_get_fifo_config(inv_imu_device_t *s, inv_imu_fifo_config_t *fifo_config)
{
	int           status = INV_IMU_OK;
	fifo_config_t cfg;

	status |= icm506xx_read_reg(s, FIFO_CONFIG0, 1, (uint8_t *)&cfg.fifo_config0);
	status |= icm506xx_read_reg(s, FIFO_CONFIG1, 1, (uint8_t *)&cfg.fifo_config1);
	status |= icm506xx_read_reg(s, FIFO_CONFIG2, 1, (uint8_t *)&cfg.fifo_config2);
	status |= icm506xx_read_reg(s, FSD_CONFIG0, 1, (uint8_t *)&cfg.fsd_config0);
	status |= icm506xx_read_reg(s, EDMP_CFG_MISC, 1, (uint8_t *)&cfg.edmp_cfg);
	status |= icm506xx_read_reg(s, ODR_DECIMATE_CONFIG, 1, (uint8_t *)&cfg.odr_dec_cfg);

	/* FIFO_CONFIG0 */
	fifo_config->fifo_mode  = (fifo_config0_fifo_mode_t)cfg.fsd_config0.fifo_mode;
	fifo_config->fifo_depth = (fifo_config0_fifo_depth_t)cfg.fifo_config0.fifo_depth;

	/* FIFO_CONFIG1 */
	fifo_config->fifo_wm_th = cfg.fifo_config1.fifo_wm_th;

	/* EDMP_CFG */
	fifo_config->gyro_en  = cfg.edmp_cfg.fifo_gyro_en;
	fifo_config->accel_en = cfg.edmp_cfg.fifo_accel_en;

	/* ODR_DECIMATE_CONFIG */
	fifo_config->accel_dec = (accel_fifo_decimate_t)cfg.odr_dec_cfg.accel_fifo_odr_dec;
	fifo_config->gyro_dec  = (gyro_fifo_decimate_t)cfg.odr_dec_cfg.gyro_fifo_odr_dec;

	return status;
}

int icm506xx_flush_fifo(inv_imu_device_t *s)
{
	int           status = INV_IMU_OK;
	fsd_config0_t fsd_cfg0;
	int           timeout_us = 1000000; /* 1 sec */
	uint8_t       fifo_mode;

	status |= icm506xx_read_reg(s, FSD_CONFIG0, 1, (uint8_t *)&fsd_cfg0);
	fsd_cfg0.fifo_flush = INV_IMU_ENABLE;
	fifo_mode           = fsd_cfg0.fifo_mode;
	fsd_cfg0.fifo_mode =
	    FIFO_CONFIG0_FIFO_MODE_BYPASS; /* need to be in bypass mode to flush the FIFO */
	status |= icm506xx_write_reg(s, FSD_CONFIG0, 1, (uint8_t *)&fsd_cfg0);
	icm506xx_sleep_us(s, 10);
	/* Wait for FIFO flush (idle bit will go high at appropriate time and unlock flush) */
	while (status == INV_IMU_OK) {
		status |= icm506xx_read_reg(s, FSD_CONFIG0, 1, (uint8_t *)&fsd_cfg0);
		if (fsd_cfg0.fifo_flush != INV_IMU_ENABLE)
			break;

		icm506xx_sleep_us(s, 100);
		timeout_us -= 100;

		if (timeout_us <= 0) {
			status = INV_IMU_ERROR_TIMEOUT;
			break;
		}
	}
	if (fifo_mode != FIFO_CONFIG0_FIFO_MODE_BYPASS) { /* Restore the FIFO mode */
		fsd_cfg0.fifo_mode = fifo_mode;
		status |= icm506xx_write_reg(s, FSD_CONFIG0, 1, (uint8_t *)&fsd_cfg0);
	}
	return status;
}

int icm506xx_get_frame_count(inv_imu_device_t *s, uint8_t *frame_count)
{
	int status = INV_IMU_OK;

	status |= icm506xx_read_reg(s, FIFO_COUNT, 1, (uint8_t *)frame_count);

	return status;
}

int icm506xx_get_fifo_frame(inv_imu_device_t *s, inv_imu_fifo_data_t *data)
{
	int     status = INV_IMU_OK;
	uint8_t frame[FIFO_FRAME_SIZE];

	status |= icm506xx_read_reg(s, FIFO_DATA, FIFO_FRAME_SIZE, frame);

	data->header.Byte = frame[0];
	data->temp_data   = frame[1]; /* Temp data is only one byte */

	FORMAT_16_BITS_DATA(s->endianness_data, &frame[2], &data->sensor_data[0]);
	FORMAT_16_BITS_DATA(s->endianness_data, &frame[4], &data->sensor_data[1]);
	FORMAT_16_BITS_DATA(s->endianness_data, &frame[6], &data->sensor_data[2]);

	return status;
}


int icm506xx_get_multi_fifo_frames(inv_imu_device_t *s,
								  inv_imu_fifo_data_t *data,
								  uint8_t *frames_read,
								  uint8_t max_frame)
{
	int     status = INV_IMU_OK;
	uint8_t *frame = (uint8_t *)data;/* Use the output buffer for temporary storage */
	uint8_t frame_count;

	status |= icm506xx_get_frame_count(s, &frame_count);

	if (frame_count == 0)
		return status;

	*frames_read = max_frame < frame_count ? max_frame : frame_count;

	status |= icm506xx_read_reg(s, FIFO_DATA,
						       FIFO_FRAME_SIZE * (*frames_read), frame);

	for (int i = 0 ; i < *frames_read; i++) {

		data[i].header.Byte = frame[0 + (i * FIFO_FRAME_SIZE)];
		data[i].temp_data   = frame[1 + (i * FIFO_FRAME_SIZE)]; /* Temp data is only one byte */

		FORMAT_16_BITS_DATA(s->endianness_data, &frame[2 + (i * FIFO_FRAME_SIZE)], &data[i].sensor_data[0]);
		FORMAT_16_BITS_DATA(s->endianness_data, &frame[4 + (i * FIFO_FRAME_SIZE)], &data[i].sensor_data[1]);
		FORMAT_16_BITS_DATA(s->endianness_data, &frame[6 + (i * FIFO_FRAME_SIZE)], &data[i].sensor_data[2]);
	}

	return status;
}

static int icm506xx_set_config_gpio_int(inv_imu_device_t *s,
		                               const inv_imu_int_num_t num,
                                       const inv_imu_int_state_t *it)
{
	int      status = INV_IMU_OK;
	uint32_t reg;
	/* Use defines from INT1 as bit locations are the same */
	int1_config1_t int_enable;

	switch (num) {
	case INV_IMU_INT1:
		reg = INT1_CONFIG1;
		break;
	case INV_IMU_INT2:
		reg = INT2_CONFIG1;
		break;
	default:
		return INV_IMU_ERROR_BAD_ARG;
	}
	int_enable.int1_en_apex_event       = it->INV_EDMP_EVENT;
	int_enable.int1_en_fifo_ths         = it->INV_FIFO_THS;
	int_enable.int1_en_drdy             = it->INV_UI_DRDY;
	int_enable.int1_en_fifo_full        = it->INV_FIFO_FULL;
	int_enable.int1_en_i3c_protocol_err = it->INV_I3C_PROT_ERR;

	status |= icm506xx_write_reg(s, reg, 1, (uint8_t *)&int_enable);

	return status;
}

static int icm506xx_set_config_ibi(inv_imu_device_t *s, const inv_imu_int_state_t *it)
{
	int      status = INV_IMU_OK;
	ibi_config0_t	ibi_config;

	status |= icm506xx_read_reg(s, IBI_CONFIG0, 1, (uint8_t *)&ibi_config);
	ibi_config.ibi_int_en_apex_event = it->INV_EDMP_EVENT;
	ibi_config.ibi_int_en_drdy = it->INV_UI_DRDY;
	ibi_config.ibi_int_en_fifo_ths = it->INV_FIFO_THS;
	ibi_config.ibi_int_en_fifo_full = it->INV_FIFO_FULL;
	status |= icm506xx_write_reg(s, IBI_CONFIG0, 1, (uint8_t *)&ibi_config);
	return status;
}

int icm506xx_set_config_int(inv_imu_device_t *s, const inv_imu_int_num_t num,
                           const inv_imu_int_state_t *it)
{
	int      status = INV_IMU_OK;


	status |= icm506xx_set_config_gpio_int(s, num, it);

	if (s->transport.serif_type == UI_I3C_IBI)	/* If IBI, set in two places */
		status |= icm506xx_set_config_ibi(s, it);

	return status;
}

int icm506xx_get_config_int(inv_imu_device_t *s, const inv_imu_int_num_t num,
                           inv_imu_int_state_t *it)
{
	int      status = INV_IMU_OK;
	uint32_t reg;
	/* Use defines from INT1 as bit locations are the same */
	int1_config1_t int_enable;

	switch (num) {
	case INV_IMU_INT1:
		reg = INT1_CONFIG1;
		break;
	case INV_IMU_INT2:
		reg = INT2_CONFIG1;
		break;
	default:
		return INV_IMU_ERROR_BAD_ARG;
	}

	status |= icm506xx_read_reg(s, reg, 1, (uint8_t *)&int_enable);

	it->INV_FIFO_THS     = int_enable.int1_en_fifo_ths;
	it->INV_UI_DRDY      = int_enable.int1_en_drdy;
	it->INV_FIFO_FULL    = int_enable.int1_en_fifo_full;
	it->INV_I3C_PROT_ERR = int_enable.int1_en_i3c_protocol_err;
	it->INV_EDMP_EVENT   = int_enable.int1_en_apex_event;

	return status;
}

int icm506xx_set_pin_config_int(inv_imu_device_t *s, const inv_imu_int_num_t num,
                               const inv_imu_int_pin_config_t *conf)
{
	int status = INV_IMU_OK;
	/* Use `int1_config0_t` for both INT1 and INT2 as bit location are the same */
	int1_config0_t   int1_config;
	int_pad_config_t pad_config;
	uint32_t         reg;

	/* If I3C IBI is used, there is no interrupt pin to configure. Just return. */
	if (s->transport.serif_type == UI_I3C_IBI)
		return status;

	status |= icm506xx_read_reg(s, INT_PAD_CONFIG, 1, (uint8_t *)&pad_config);
	switch (num) {
	case INV_IMU_INT1:
		reg                   = INT1_CONFIG0;
		pad_config.int1_drive = conf->int_drive;
		break;
	case INV_IMU_INT2:
		reg                   = INT2_CONFIG0;
		pad_config.int2_drive = conf->int_drive;
		break;
	default:
		return INV_IMU_ERROR_BAD_ARG;
	}
	status |= icm506xx_write_reg(s, INT_PAD_CONFIG, 1, (uint8_t *)&pad_config);

	status |= icm506xx_read_reg(s, reg, 1, (uint8_t *)&int1_config);

	int1_config.int1_interrupt_polarity = conf->int_polarity;
	int1_config.int1_interrupt_mode     = conf->int_mode;

	status |= icm506xx_write_reg(s, reg, 1, (uint8_t *)&int1_config);

	return status;
}

int icm506xx_get_int_status(inv_imu_device_t *s, const inv_imu_int_num_t num,
                           inv_imu_int_state_t *it)
{
	int           status = INV_IMU_OK;
	int1_status_t int_status;
	uint32_t      reg;

	switch (num) {
	case INV_IMU_INT1:
		reg = INT1_STATUS;
		break;
	case INV_IMU_INT2:
		reg = INT2_STATUS;
		break;
	default:
		return INV_IMU_ERROR_BAD_ARG;
	}

	/* Read APEX interrupt status */
	status |= icm506xx_read_reg(s, reg, 1, (uint8_t *)&int_status);

	it->INV_FIFO_THS     = int_status.int1_status_fifo_ths;
	it->INV_UI_DRDY      = int_status.int1_status_drdy;
	it->INV_FIFO_FULL    = int_status.int1_status_fifo_full;
	it->INV_I3C_PROT_ERR = int_status.int1_status_i3c_protocol_err;
	it->INV_EDMP_EVENT   = int_status.int1_status_apex_event;

	return status;
}

int icm506xx_get_endianness(inv_imu_device_t *s)
{
	int status = INV_IMU_OK;

	s->endianness_data = INV_IMU_BIG_ENDIAN_SUPPORTED;

	return status;
}

int icm506xx_select_accel_lp_clk(inv_imu_device_t *s, pwr_mgmt_0_accel_lp_clk_sel_t clk_sel)
{
	int         status = INV_IMU_OK;
	pwr_mgmt0_t pwr_mgmt0;

	status |= icm506xx_read_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);
	pwr_mgmt0.accel_lp_clk_sel = clk_sel;
	status |= icm506xx_write_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);

	return status;
}

uint32_t icm506xx_get_gyro_startup_time(inv_imu_device_t *s, const gyro_config0_gyro_odr_t frequency)
{
	uint32_t odr_us;

	(void)s;

	switch (frequency) {
	case GYRO_CONFIG0_GYRO_ODR_0_7812_HZ:
		odr_us = 1280000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_1_5625_HZ:
		odr_us = 640000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_3_125_HZ:
		odr_us = 320000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_6_25_HZ:
		odr_us = 160000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_12_5_HZ:
		odr_us = 80000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_25_HZ:
		odr_us = 40000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_50_HZ:
		odr_us = 20000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_100_HZ:
		odr_us = 10000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_200_HZ:
		odr_us = 5000;
		break;
	case GYRO_CONFIG0_GYRO_ODR_400_HZ:
		odr_us = 2500;
		break;
	case GYRO_CONFIG0_GYRO_ODR_800_HZ:
	default:
		odr_us = 1250;
		break;
	}

	return 62000 + odr_us;
}

uint32_t icm506xx_get_accel_startup_time(inv_imu_device_t *              s,
                                        const accel_config0_accel_odr_t frequency,
                                        pwr_mgmt0_accel_mode_t          accel_mode)
{
	uint32_t odr_us;

	(void)s;

	switch (frequency) {
	case ACCEL_CONFIG0_ACCEL_ODR_0_7812_HZ:
		odr_us = 1280000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_1_5625_HZ:
		odr_us = 640000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_3_125_HZ:
		odr_us = 320000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_6_25_HZ:
		odr_us = 160000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_12_5_HZ:
		odr_us = 80000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_25_HZ:
		odr_us = 40000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_50_HZ:
		odr_us = 20000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_100_HZ:
		odr_us = 10000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_200_HZ:
		odr_us = 5000;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_400_HZ:
		odr_us = 2500;
		break;
	case ACCEL_CONFIG0_ACCEL_ODR_800_HZ:
	default:
		odr_us = 1250;
		break;
	}

	if (accel_mode == PWR_MGMT0_ACCEL_MODE_LN)
		return 10000 + odr_us;
	else
		return 1000 + (2 * odr_us);
}

const char *icm506xx_get_version(void)
{
	return INV_IMU_VERSION_STRING;
}
