/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

/** @defgroup Transport Transport
 *  @brief    Abstraction layer to communicate with device.
 *  @{
 */

/** @file inv_imu_transport.h */

#ifndef _INV_IMU_TRANSPORT_H_
#define _INV_IMU_TRANSPORT_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** @brief Function pointer to read register(s).
 *  @param[in] reg   Register address to be read.
 *  @param[out] buf  Output data from the register.
 *  @param[in] len   Number of byte to be read.
 *  @return          0 on success, negative value on error.
 */
typedef int (*inv_imu_read_reg_t)(uint8_t reg, uint8_t *buf, uint32_t len);

/** @brief Function pointer to write register(s).
 *  @param[in] reg  Register address to be written.
 *  @param[in] buf  Input data to write.
 *  @param[in] len  Number of byte to be written.
 *  @return         0 on success, negative value on error.
 */
typedef int (*inv_imu_write_reg_t)(uint8_t reg, const uint8_t *buf, uint32_t len);

/* Available serial interface type. */
#define UI_I2C  0 /**< identifies I2C interface. */
#define UI_SPI4 1 /**< identifies 4-wire SPI interface. */
#define UI_SPI3 2 /**< identifies 3-wire SPI interface. */
#define UI_I3C  3 /**< identifies I3C interface. */
#define UI_I3C_IRQ UI_I3C
#define UI_I3C_IBI 4      /**< I3C interface with IBI interrupts. */

/** @brief Serif type definition.
 */
typedef uint32_t inv_imu_serif_type_t;

/** @brief Structure dedicated to transport layer transport interface. */
typedef struct {
	/* Serial interface variables (should be initialized by application) */
	inv_imu_read_reg_t  read_reg; /**< Function pointer to read register(s). */
	inv_imu_write_reg_t write_reg; /**< Function pointer to write register(s). */
	uint32_t            serif_type; /**< Serial interface type. */

	/** @brief Callback to sleep function.
	 *  @param[in] us  Time to sleep in microseconds.
	 */
	void (*sleep_us)(uint32_t us);

	/** @brief Driver calls this function before doing the first serial transaction to IMU during IMU
	 *         init and after SW reset. That's the correct place to finalize serial interface
	 *         configuration if needed.
	 *  @param[in] us  Time to sleep in microseconds.
	 *  @return 0 on success, negative value on error.
	 */
	int (*configure_host_interface)(uint32_t serif_type);
} inv_imu_transport_t;

/** @brief Reads data from a register on IMU.
 *  @param[in] t     Pointer to transport (as void * so it can be called from any module).
 *  @param[in] reg   Register address to be read.
 *  @param[in] len   Number of byte to be read.
 *  @param[out] buf  Output data from the register.
 *  @return          0 on success, negative value on error.
 */
int icm506xx_read_reg(void *t, uint32_t reg, uint32_t len, uint8_t *buf);

/** @brief Writes data to a register on IMU.
 *  @param[in] t    Pointer to transport (as void * so it can be called from any module).
 *  @param[in] reg  Register address to be written.
 *  @param[in] len  Number of byte to be written.
 *  @param[in] buf  Input data to write.
 *  @return         0 on success, negative value on error.
 */
int icm506xx_write_reg(void *t, uint32_t reg, uint32_t len, const uint8_t *buf);

/** @brief Reads data from SRAM on IMU.
 *  @param[in] t     Pointer to transport (as void * so it can be called from any module). *  @param[in] addr  Address to be read.
 *  @param[in] len   Number of byte to be read.
 *  @param[out] buf  Output data from the register.
 *  @return          0 on success, negative value on error.
 */
int icm506xx_read_sram(void *t, uint32_t addr, uint32_t len, uint8_t *buf);

/** @brief Writes data to SRAM on IMU.
 *  @param[in] t     Pointer to transport (as void * so it can be called from any module).
 *  @param[in] addr  Address to be written.
 *  @param[in] len   Number of byte to be written.
 *  @param[in] buf   Input data to write.
 *  @return          0 on success, negative value on error.
 */
int icm506xx_write_sram(void *t, uint32_t addr, uint32_t len, const uint8_t *buf);

#ifdef __cplusplus
}
#endif

#endif /* _INV_IMU_TRANSPORT_H_ */

/** @} */
