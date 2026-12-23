/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#include "icm506xx/imu/inv_imu_driver_advanced.h"

/* Static functions */
static int configure_serial_interface(inv_imu_device_t *s);

/* Fail build if `condition` is true */
#define BUILD_BUG_ON(condition) ((void)sizeof(char[1 - 2 * !!(condition)]))

int icm506xx_adv_init(inv_imu_device_t *s)
{
	int     status = INV_IMU_OK;
	uint8_t whoami;

	/* Ensure `inv_imu_adv_var_t` fits within `adv_var` */
	BUILD_BUG_ON(sizeof(s->adv_var) < sizeof(inv_imu_adv_var_t));

	/* Verify required callback are assigned */
	if (s->transport.read_reg == NULL || s->transport.write_reg == NULL ||
	    s->transport.sleep_us == NULL)
		return INV_IMU_ERROR;

	/* Wait 3 ms to ensure device is properly supplied  */
	icm506xx_sleep_us(s, 3000);

	/* Configure IMU depending on the serial interface */
	status |= configure_serial_interface(s);
	if (status)
		return status;

	/* Reset device */
	status |= icm506xx_adv_device_reset(s);

	/* Read and check whoami */
	status |= icm506xx_get_who_am_i(s, &whoami);
	if (whoami != INV_IMU_WHOAMI)
		return INV_IMU_ERROR;

	return status;
}

int icm506xx_adv_device_reset(inv_imu_device_t *s)
{
	int                status = INV_IMU_OK;
	inv_imu_adv_var_t *e      = (inv_imu_adv_var_t *)s->adv_var;

	status |= icm506xx_soft_reset(s);

	/* Read endianness for further processing */
	status |= icm506xx_get_endianness(s); /* Set `endianness_data` variable */

	/* Set default FIFO configuration */
	e->fifo_is_used = INV_IMU_DISABLE; /* FIFO disabled by default */

	/* From driver layer */
	s->fifo_frame_size = 0; /* Init at 0 by default */

	return status;
}

int icm506xx_adv_enable_accel_lp(inv_imu_device_t *s)
{
	return icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LP);
}

int icm506xx_adv_enable_accel_ln(inv_imu_device_t *s)
{
	return icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LN);
}

int icm506xx_adv_disable_accel(inv_imu_device_t *s)
{
	int                      status = INV_IMU_OK;
	const inv_imu_adv_var_t *e      = (const inv_imu_adv_var_t *)s->adv_var;
	pwr_mgmt0_t              pwr_mgmt0;
	int                      clear_fifo = 0;

	status |= icm506xx_read_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);

	/*
	 * Check if accel is the last one enabled.
	 * If it is, set `clear_fifo` flag to reset fifo after accel is actually turned off.
	 */
	if ((pwr_mgmt0.gyro_mode == PWR_MGMT0_GYRO_MODE_OFF) && e->fifo_is_used) {
		clear_fifo = 1;
	}

	/* Turn off accel */
	status |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_OFF);

	if (clear_fifo) {
		/* Reset FIFO to guarantee no data is left after turning off all sensors. */
		status |= icm506xx_adv_reset_fifo(s);
	}

	return status;
}

int icm506xx_adv_enable_gyro_ln(inv_imu_device_t *s)
{
	return icm506xx_set_gyro_mode(s, PWR_MGMT0_GYRO_MODE_LN);
}

int icm506xx_adv_disable_gyro(inv_imu_device_t *s)
{
	int                      status = INV_IMU_OK;
	const inv_imu_adv_var_t *e      = (const inv_imu_adv_var_t *)s->adv_var;
	pwr_mgmt0_t              pwr_mgmt0;
	int                      clear_fifo = 0;

	status |= icm506xx_read_reg(s, PWR_MGMT0, 1, (uint8_t *)&pwr_mgmt0);

	/*
	 * Check if gyro is the last one enabled.
	 * If it is, set `clear_fifo` flag to reset fifo after gyro is actually turned off.
	 */
	if ((pwr_mgmt0.accel_mode == PWR_MGMT0_ACCEL_MODE_OFF) && e->fifo_is_used) {
		clear_fifo = 1;
	}

	/* Turn off gyro */
	status |= icm506xx_set_gyro_mode(s, PWR_MGMT0_GYRO_MODE_OFF);

	if (clear_fifo) {
		/* Reset FIFO to guarantee no data is left after turning off all sensors. */
		status |= icm506xx_adv_reset_fifo(s);
	}

	return status;
}

int icm506xx_adv_get_data_from_registers(inv_imu_device_t *s)
{
	int                      status = INV_IMU_OK;
	const inv_imu_adv_var_t *e      = (const inv_imu_adv_var_t *)s->adv_var;
	inv_imu_sensor_event_t   event  = { 0 };
	inv_imu_sensor_data_t    data;

	/* Read sensor data from registers. */
	status |= icm506xx_get_register_data(s, &data);

	/* Accel */
	event.accel[0] = data.accel_data[0];
	event.accel[1] = data.accel_data[1];
	event.accel[2] = data.accel_data[2];
	if ((event.accel[0] != INVALID_VALUE_SREG) && (event.accel[1] != INVALID_VALUE_SREG) &&
	    (event.accel[2] != INVALID_VALUE_SREG)) {
		event.sensor_mask |= (1 << INV_SENSOR_ACCEL);
	}

	/* Gyro */
	event.gyro[0] = data.gyro_data[0];
	event.gyro[1] = data.gyro_data[1];
	event.gyro[2] = data.gyro_data[2];
	if ((event.gyro[0] != INVALID_VALUE_SREG) && (event.gyro[1] != INVALID_VALUE_SREG) &&
	    (event.gyro[2] != INVALID_VALUE_SREG)) {
		event.sensor_mask |= (1 << INV_SENSOR_GYRO);
	}

	/* Temperature */
	event.temperature = data.temp_data;
	if (event.temperature != INVALID_VALUE_SREG)
		event.sensor_mask |= (1 << INV_SENSOR_TEMPERATURE);

	/* call sensor event callback */
	if (e->sensor_event_cb)
		e->sensor_event_cb(&event);

	return status;
}

/** @brief Parse a FIFO frame and generate a sensor event.
 *         Applies when compression is disabled.
 *  @param[in] s      Pointer to device.
 *  @param[in] frame  Data to parse.
 */
static int parse_fifo_frame(inv_imu_device_t *s, uint8_t *frame)
{
	int                      status    = INV_IMU_OK;
	const inv_imu_adv_var_t *e         = (const inv_imu_adv_var_t *)s->adv_var;
	uint16_t                 frame_idx = 0;
	const fifo_header_t *    header;
	inv_imu_sensor_event_t   event;

	event.sensor_mask = 0;
	header            = (const fifo_header_t *)&(frame[frame_idx]);
	frame_idx += FIFO_HEADER_SIZE;

	event.temperature = (int8_t)(frame[frame_idx]);
	frame_idx += FIFO_TEMP_DATA_SIZE;

	if (event.temperature != INVALID_VALUE_FIFO_1B)
		event.sensor_mask |= (1 << INV_SENSOR_TEMPERATURE);

	/* Read accel data */
	if (header->bits.accel) {
		FORMAT_16_BITS_DATA(s->endianness_data, &(frame[0 + frame_idx]),
		                    (uint16_t *)&event.accel[0]);
		FORMAT_16_BITS_DATA(s->endianness_data, &(frame[2 + frame_idx]),
		                    (uint16_t *)&event.accel[1]);
		FORMAT_16_BITS_DATA(s->endianness_data, &(frame[4 + frame_idx]),
		                    (uint16_t *)&event.accel[2]);
		frame_idx += ACCEL_DATA_SIZE;
		if (!header->bits.invalid)
			event.sensor_mask |= (1 << INV_SENSOR_ACCEL);
	}

	/* Read gyro data */
	if (header->bits.gyro) {
		FORMAT_16_BITS_DATA(s->endianness_data, &(frame[0 + frame_idx]),
		                    (uint16_t *)&event.gyro[0]);
		FORMAT_16_BITS_DATA(s->endianness_data, &(frame[2 + frame_idx]),
		                    (uint16_t *)&event.gyro[1]);
		FORMAT_16_BITS_DATA(s->endianness_data, &(frame[4 + frame_idx]),
		                    (uint16_t *)&event.gyro[2]);
		frame_idx += GYRO_DATA_SIZE;
		if (!header->bits.invalid)
			event.sensor_mask |= (1 << INV_SENSOR_GYRO);
	}
	/* call sensor event callback */
	if (e->sensor_event_cb)
		e->sensor_event_cb(&event);

	return status;
}

int icm506xx_adv_get_data_from_fifo(inv_imu_device_t *s, uint8_t *fifo_data, uint16_t fifo_data_size,
                                   uint8_t *fifo_count)
{
	int status = INV_IMU_OK;

	/* Read FIFO count */
	status |= icm506xx_get_frame_count(s, fifo_count);

	/* If not enough room in the buffer */
	if (*fifo_count * s->fifo_frame_size > fifo_data_size)
		*fifo_count = fifo_data_size / s->fifo_frame_size; /* Don't read all of the FIFO */

	status |= icm506xx_read_reg(s, FIFO_DATA, *fifo_count * s->fifo_frame_size, fifo_data);
	return status;
}

int icm506xx_adv_parse_fifo_data(inv_imu_device_t *s, const uint8_t *fifo_data,
                                const uint8_t fifo_count)
{
	int      status   = INV_IMU_OK;
	uint16_t fifo_idx = 0;

	/* Foreach packet in the FIFO */
	for (uint16_t i = 0; i < fifo_count; i++) {
		uint8_t frame[8] = { 0 };

		/* Create frame */
		for (int j = 0; j < s->fifo_frame_size; j++)
			frame[j] = fifo_data[fifo_idx + j];
		fifo_idx += s->fifo_frame_size;

		status |= parse_fifo_frame(s, frame);
	}
	return status;
}

uint32_t icm506xx_adv_convert_odr_bitfield_to_us(uint32_t odr_bitfield)
{
	switch (odr_bitfield) {
	case ACCEL_CONFIG0_ACCEL_ODR_800_HZ:
		return 1250;
	case ACCEL_CONFIG0_ACCEL_ODR_400_HZ:
		return 2500;
	case ACCEL_CONFIG0_ACCEL_ODR_200_HZ:
		return 5000;
	case ACCEL_CONFIG0_ACCEL_ODR_100_HZ:
		return 10000;
	case ACCEL_CONFIG0_ACCEL_ODR_50_HZ:
		return 20000;
	case ACCEL_CONFIG0_ACCEL_ODR_25_HZ:
		return 40000;
	case ACCEL_CONFIG0_ACCEL_ODR_12_5_HZ:
		return 80000;
	case ACCEL_CONFIG0_ACCEL_ODR_6_25_HZ:
		return 160000;
	case ACCEL_CONFIG0_ACCEL_ODR_3_125_HZ:
		return 320000;
	case ACCEL_CONFIG0_ACCEL_ODR_1_5625_HZ:
	default:
		return 640000;
	}
}

int icm506xx_adv_get_accel_fsr(inv_imu_device_t *s, accel_config0_ap_accel_fs_sel_t *accel_fsr)
{
	int             status = INV_IMU_OK;
	accel_config0_t acc_config;

	status |= icm506xx_read_reg(s, ACCEL_CONFIG0, 1, (uint8_t *)&acc_config);
	*accel_fsr = (accel_config0_ap_accel_fs_sel_t)acc_config.sreg_ui_accel_fs_sel;

	return status;
}

int icm506xx_adv_get_gyro_fsr(inv_imu_device_t *s, gyro_config0_ap_gyro_fs_sel_t *gyro_fsr)
{
	int            status = INV_IMU_OK;
	gyro_config0_t gyr_config;

	status |= icm506xx_read_reg(s, GYRO_CONFIG0, 1, (uint8_t *)&gyr_config);
	*gyro_fsr = (gyro_config0_ap_gyro_fs_sel_t)gyr_config.sreg_ui_gyro_fs_sel;

	return status;
}

int icm506xx_adv_reset_fifo(inv_imu_device_t *s)
{
	int status = INV_IMU_OK;

	status |= icm506xx_flush_fifo(s);

	return status;
}

/*
 * Static functions definition
 */
static int configure_serial_interface(inv_imu_device_t *s)
{
	int            status = INV_IMU_OK;
	intf_config0_t intf_config0;

	switch (s->transport.serif_type) {
	case UI_I2C:
	case UI_I3C_IRQ:
	case UI_I3C_IBI:
		break; /* Nothing to do */

	case UI_SPI4:
		/* Enable SPI 4-wire mode */
		intf_config0.ap_spi_mode    = INTF_CONFIG1_OVRD_AP_SPI_MODE_OVRD_VAL_0_OR_3;
		intf_config0.ap_spi_34_mode = INTF_CONFIG0_AP_SPI_34_MODE_VAL_4_WIRE;
		status |= icm506xx_write_reg(s, INTF_CONFIG0, 1, (uint8_t *)&intf_config0);
		break;

	case UI_SPI3:
		/* Enable SPI 3-wire mode */
		intf_config0.ap_spi_mode    = INTF_CONFIG1_OVRD_AP_SPI_MODE_OVRD_VAL_0_OR_3;
		intf_config0.ap_spi_34_mode = INTF_CONFIG0_AP_SPI_34_MODE_VAL_3_WIRE;
		status |= icm506xx_write_reg(s, INTF_CONFIG0, 1, (uint8_t *)&intf_config0);
		break;

	default:
		return INV_IMU_ERROR_BAD_ARG;
	}

	return status;
}
