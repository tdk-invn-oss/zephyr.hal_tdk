/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#include "imu/icm506xx_selftest.h"
#include "icm506xx/imu/inv_imu_edmp_memmap.h"

#define ODR_INTERVAL   5000 /* us as ODR is 200Hz*/
#define ACCEL_FSR_CODE 4 /* 0 = 32g, 1 = 16g, 2 = 8g, 3 = 4g, 4 = 2g */

/* API implementation */

int icm506xx_selftest_init_params(inv_imu_device_t *s, inv_imu_selftest_parameters_t *st_params)
{
	int rc = INV_IMU_OK;

	st_params->accel_en    = INV_IMU_ENABLE;
	st_params->gyro_en     = INV_IMU_ENABLE;
	st_params->avg_time    = SELFTEST_AVG_TIME_320_MS;
	st_params->accel_limit = SELFTEST_ACCEL_THRESHOLD_50_PERCENT;
	st_params->gyro_limit  = SELFTEST_GYRO_THRESHOLD_50_PERCENT;

	return rc;
}

/*
 * int set_selftest_config: Setup the configuration required to run self-test.
 */
static int set_selftest_config(inv_imu_device_t *s, const inv_imu_selftest_parameters_t *st_params)
{
	int                 rc = INV_IMU_OK;
	ipreg_sys2_reg_21_t sys2_reg21;
	uint16_t            sigp_force_value = 24410;

	rc |= icm506xx_read_reg(s, IPREG_SYS2_REG_21, 1, (uint8_t *)&sys2_reg21);
	sys2_reg21.tempsen_gos_input_force_enable = 1;
	rc |= icm506xx_write_reg(s, IPREG_SYS2_REG_21, 1, (uint8_t *)&sys2_reg21);
	rc |= icm506xx_write_reg(s, IPREG_SYS2_REG_22, 2, (uint8_t *)&sigp_force_value);

	if (st_params->gyro_en) {
		ipreg_sys1_reg_9_t sys1_reg9;

		rc |= icm506xx_set_gyro_frequency(s, GYRO_CONFIG0_GYRO_ODR_200_HZ);
		rc |= icm506xx_set_gyro_fsr(s, GYRO_CONFIG0_AP_GYRO_FS_SEL_500_DPS);

		rc |= icm506xx_read_reg(s, IPREG_SYS1_REG_9, 1, (uint8_t *)&sys1_reg9);
		sys1_reg9.gyro_lpf_bw_sel = 2;
		rc |= icm506xx_write_reg(s, IPREG_SYS1_REG_9, 1, (uint8_t *)&sys1_reg9);

		rc |= icm506xx_set_gyro_mode(s, PWR_MGMT0_GYRO_MODE_LN);
	}
	if (st_params->accel_en) {
		ipreg_sys2_reg_6_t sys2_reg6;
		rc |= icm506xx_set_accel_frequency(s, ACCEL_CONFIG0_ACCEL_ODR_200_HZ);
		rc |= icm506xx_set_accel_fsr(s, ACCEL_CONFIG0_AP_ACCEL_FS_SEL_2_G);

		rc |= icm506xx_read_reg(s, IPREG_SYS2_REG_6, 1, (uint8_t *)&sys2_reg6);
		sys2_reg6.accel_lpf_bw_sel = 2;
		rc |= icm506xx_write_reg(s, IPREG_SYS2_REG_6, 1, (uint8_t *)&sys2_reg6);

		rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LN);
	}

	icm506xx_sleep_us(s, icm506xx_get_gyro_startup_time(s, GYRO_CONFIG0_GYRO_ODR_200_HZ));

	return rc;
}

/*
 * selftest_phase1: Run the first phase of self-test -- Normal data collection
 */
static int selftest_phase1(inv_imu_device_t *s, const inv_imu_selftest_parameters_t *st_params,
                           float phase1_out[])
{
	int                   rc              = INV_IMU_OK;
	int64_t               phase1_total[6] = { 0, 0, 0, 0, 0, 0 };
	int                   timeout;
	int                   num_samples = 0;
	inv_imu_sensor_data_t sensor_data;
	uint8_t               selftest_byte = 0;

	icm506xx_write_reg(s, SELFTEST, 1, &selftest_byte); /* Clear self-test mode */

	timeout = st_params->avg_time * 1000; /* Convert to us. */

	while (timeout > 0) {
		icm506xx_get_register_data(s, &sensor_data);
		num_samples++;
		if (st_params->accel_en) { /* If accel enabled */
			phase1_total[0] += sensor_data.accel_data[0];
			phase1_total[1] += sensor_data.accel_data[1];
			phase1_total[2] += sensor_data.accel_data[2];
		}
		if (st_params->gyro_en) { /* If gyro enabled */
			phase1_total[3] += sensor_data.gyro_data[0];
			phase1_total[4] += sensor_data.gyro_data[1];
			phase1_total[5] += sensor_data.gyro_data[2];
		}
		icm506xx_sleep_us(s, ODR_INTERVAL);
		timeout -= ODR_INTERVAL;
	}

	for (int i = 0; i < 6; i++)
		phase1_out[i] = (float)phase1_total[i] / (float)num_samples;
	return rc;
}

/*
 * selftest_phase2: Run the second phase of self-test -- Data collection in self-test mode.
 */
static int selftest_phase2(inv_imu_device_t *s, const inv_imu_selftest_parameters_t *st_params,
                           float phase2_out[])
{
	int     rc              = INV_IMU_OK;
	int32_t phase2_total[6] = { 0, 0, 0, 0, 0, 0 };
	int     timeout;
	int     num_samples_gyro     = 0;
	int     num_samples_accel[3] = { 0, 0, 0 };

	uint8_t               selftest_byte;
	selftest_t            selftest;
	inv_imu_sensor_data_t sensor_data;

	icm506xx_sleep_us(s, 1000);
	if (st_params->accel_en) { /* Run the accel axes one at a time */
		for (int i = 0; i < 3; i++) {
			timeout       = st_params->avg_time * 1000; /* Convert to us. */
			selftest_byte = (1 << i); /* Cycle through the accel axes */
			icm506xx_write_reg(s, SELFTEST, 1, &selftest_byte);
			icm506xx_sleep_us(s, 10000);
			while (timeout > 0) { /* Collect the data for the active accel axis */
				icm506xx_get_register_data(s, &sensor_data);
				num_samples_accel[i]++;
				phase2_total[i] += sensor_data.accel_data[i];
				icm506xx_sleep_us(s, ODR_INTERVAL);
				timeout -= ODR_INTERVAL;
			}
		}
	}

	if (st_params->gyro_en) { /* Run all three gyro axes at once */
		icm506xx_sleep_us(s, 2000);
		selftest.en_ax_st = selftest.en_ay_st = selftest.en_az_st = 0;
		selftest.en_gx_st = selftest.en_gy_st = selftest.en_gz_st = 1;
		icm506xx_write_reg(s, SELFTEST, 1, (uint8_t *)&selftest);
		icm506xx_sleep_us(s, icm506xx_get_gyro_startup_time(s, GYRO_CONFIG0_GYRO_ODR_200_HZ));
		timeout = st_params->avg_time * 1000; /* Convert to us. */
		while (timeout > 0) {
			icm506xx_get_register_data(s, &sensor_data);
			num_samples_gyro++;
			phase2_total[3] += sensor_data.gyro_data[0];
			phase2_total[4] += sensor_data.gyro_data[1];
			phase2_total[5] += sensor_data.gyro_data[2];
			icm506xx_sleep_us(s, ODR_INTERVAL);
			timeout -= ODR_INTERVAL;
		}
	}

	for (int i = 0; i < 3; i++) {
		phase2_out[i] =
		    (float)phase2_total[i] / (float)num_samples_accel[i]; /* Calculate accel data average */
		phase2_out[i + 3] =
		    (float)phase2_total[i + 3] / (float)num_samples_gyro; /* Calculate gyro data average */
	}
	return rc;
}

/*
 * icm506xx_selftest: Run the self-test operation on the host.
 */
int icm506xx_selftest(inv_imu_device_t *s, const inv_imu_selftest_parameters_t *st_params,
                     inv_imu_selftest_output_t *st_output)
{
	int     rc = INV_IMU_OK;
	float   phase1_out[6];
	float   phase2_out[6];
	float   st_response_float[6];
	float   str_ft_float[6];
	float   acc_threshold, gyr_threshold;
	float   acc_str_min[3], acc_str_max[3], gyr_str_min[3], gyr_str_max[3];
	int16_t str_ft[6];

	for (int i = 0; i < 3; i++) {
		icm506xx_read_sram(s, EDMP_ACCEL_X_STR_FT + (i * 2), 2, (uint8_t *)&str_ft[i]);
		icm506xx_read_sram(s, EDMP_GYRO_X_STR_FT + (i * 2), 2, (uint8_t *)&str_ft[i + 3]);
	}

	if (!(st_params->accel_en ||
	      st_params->gyro_en)) /* If neither sensor is enabled, don't run self-test */
		return INV_IMU_ERROR;

	rc |= icm506xx_adv_device_reset(s); /* Soft reset to create a clean configuration */

	icm506xx_sleep_us(s, 10000);

	/* Convert str_ft values to floating point */
	for (int i = 0; i < 3; i++) {
		str_ft_float[i] = (float)str_ft[i];

		str_ft_float[i + 3] = (float)str_ft[i + 3];
	}

	rc |= set_selftest_config(s, st_params); /* Configure the part for running self-test */

	acc_threshold = (float)st_params->accel_limit / 100.0f;
	gyr_threshold = (float)st_params->gyro_limit / 100.0f;

	rc |= selftest_phase1(s, st_params, phase1_out); /* Run phase1, collect data in normal mode */

	rc |= selftest_phase2(s, st_params, phase2_out); /* Run phase2, collect data in selftest mode */

	/* Take the delta of phase 1 and phase 2 and convert to SI units */
	/* The accel fsr is 2g and the fsr of the gyro is 500dps */
	for (int i = 0; i < 3; i++) {
		/* Convert delta of the accel data from the two phases into SI units */
		st_response_float[i] = ((phase2_out[i] - phase1_out[i]) * (1 << (4 - ACCEL_FSR_CODE)));
		if (st_response_float[i] < 0)
			st_response_float[i] *= -1;

		/* Convert delta of the gyro data from the two phases into SI units */
		st_response_float[i + 3] = (phase2_out[i + 3] - phase1_out[i + 3]);
		if (st_response_float[i + 3] < 0)
			st_response_float[i + 3] *= -1;
	}

	/* Calculate the min and max threshold values for accel and gyro */
	for (int i = 0; i < 3; i++) {
		acc_str_min[i] = (1.0f - acc_threshold) * str_ft_float[i];
		acc_str_max[i] = (1.0f + acc_threshold) * str_ft_float[i];
		gyr_str_min[i] = (1.0f - gyr_threshold) * str_ft_float[i + 3];
		gyr_str_max[i] = (1.0f + gyr_threshold) * str_ft_float[i + 3];
	}

	memset(st_output, 0, sizeof(inv_imu_selftest_output_t));

	if (st_params->accel_en) {
		int status;

		/* X-axis */
		status = (st_response_float[0] < acc_str_min[0]) || (st_response_float[0] > acc_str_max[0]);
		st_output->ax_status = status ? -1 : 1;

		/* Y-axis */
		status = (st_response_float[1] < acc_str_min[1]) || (st_response_float[1] > acc_str_max[1]);
		st_output->ay_status = status ? -1 : 1;

		/* Z-axis */
		status = (st_response_float[2] < acc_str_min[2]) || (st_response_float[2] > acc_str_max[2]);
		st_output->az_status = status ? -1 : 1;

		/* Global */
		status = (st_output->ax_status == 1) && (st_output->ay_status == 1) &&
		         (st_output->az_status == 1);
		st_output->accel_status = status ? 1 : -1;
	}
	if (st_params->gyro_en) {
		int status;

		/* X-axis */
		status = (st_response_float[3] < gyr_str_min[0]) || (st_response_float[3] > gyr_str_max[0]);
		st_output->gx_status = status ? -1 : 1;

		/* Y-axis */
		status = (st_response_float[4] < gyr_str_min[1]) || (st_response_float[4] > gyr_str_max[1]);
		st_output->gy_status = status ? -1 : 1;
		/* Z-axis */
		status = (st_response_float[5] < gyr_str_min[2]) || (st_response_float[5] > gyr_str_max[2]);
		st_output->gz_status = status ? -1 : 1;

		/* Global */
		status = (st_output->gx_status == 1) && (st_output->gy_status == 1) &&
		         (st_output->gz_status == 1);
		st_output->gyro_status = status ? 1 : -1;
	}
	rc |= icm506xx_adv_device_reset(s);

	return rc;
}
