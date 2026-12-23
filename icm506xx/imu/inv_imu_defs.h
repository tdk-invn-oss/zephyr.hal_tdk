/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#ifndef _INV_IMU_DEFS_H_
#define _INV_IMU_DEFS_H_

#ifdef __cplusplus
extern "C" {
#endif

/** @defgroup Defs Defs
 *  @brief Registers and driver-related definitions and descriptions
 *  @{
 */

/** @file inv_imu_defs.h */

#include <stdint.h>

/* Include device definition */
#include "imu/inv_imu.h"

/* Include regmap (le = little endian, be = big endian) */
#include "icm506xx/imu/inv_imu_regmap_le.h"
/* #include "icm506xx/imu/inv_imu_regmap_be.h" */

/* Error/Success codes */
#define INV_IMU_OK              0 /**< Success */
#define INV_IMU_ERROR           -1 /**< Unspecified error */
#define INV_IMU_ERROR_TRANSPORT -3 /**< Error occured at transport level */
#define INV_IMU_ERROR_TIMEOUT   -4 /**< Action did not complete in the expected time window */
#define INV_IMU_ERROR_BAD_ARG   -11 /**< Invalid argument provided */
#define INV_IMU_ERROR_EDMP_RAM_KO                                                                  \
	-125 /**< EDMP RAM error (typically a RAM value read twice but unconsistent) */
#define INV_IMU_ERROR_EDMP_BUF_EMPTY -127 /**< EDMP buffer is empty */

/* Enable and Disable state */
#define INV_IMU_DISABLE (0U)
#define INV_IMU_ENABLE  (1U)

/* FIFO: Data size */
#define FIFO_FRAME_SIZE     8
#define ACCEL_DATA_SIZE     6
#define GYRO_DATA_SIZE      6
#define TEMP_DATA_SIZE      2
#define FIFO_HEADER_SIZE    1
#define FIFO_TEMP_DATA_SIZE 1

/* FIFO/SREG: Special values */
#define INVALID_VALUE_FIFO ((int16_t)0x8000)
#define INVALID_VALUE_SREG ((int16_t)0x8000)

#define INVALID_VALUE_FIFO_1B ((int8_t)0x80)
#define FIFO_MAX_THRESHOLD    (1024 / FIFO_FRAME_SIZE)

/** Sensor data from registers */
typedef struct {
	int16_t accel_data[3];
	int16_t gyro_data[3];
	int16_t temp_data;
} inv_imu_sensor_data_t;

/** Interrupt number */
typedef enum { INV_IMU_INT1, INV_IMU_INT2 } inv_imu_int_num_t;

/** Describe the content of the FIFO header */
typedef union {
	uint8_t Byte;
	struct {
		uint8_t accel : 1;
		uint8_t gyro : 1;
		uint8_t invalid : 1;
		uint8_t unused : 5;
	} bits;
} fifo_header_t;

/** Required registers to configure FIFO */
typedef struct {
	fifo_config0_t        fifo_config0;
	fifo_config1_t        fifo_config1;
	fifo_config2_t        fifo_config2;
	fsd_config0_t         fsd_config0;
	edmp_cfg_misc_t       edmp_cfg;
	odr_decimate_config_t odr_dec_cfg;
} fifo_config_t;

/*
 * Registers description
 */

/*
 * ---------------------------------------------------------------------------
 * Bank DREG_BANK1
 * ---------------------------------------------------------------------------
 */
/*
 * SREG_CONFIG0
 */

/* sreg_rd_cfg */
typedef enum {
	SREG_CONFIG0_SREG_RD_CFG_AX_EN   = 0x01,
	SREG_CONFIG0_SREG_RD_CFG_AY_EN   = 0x02,
	SREG_CONFIG0_SREG_RD_CFG_AZ_EN   = 0x04,
	SREG_CONFIG0_SREG_RD_CFG_GX_EN   = 0x08,
	SREG_CONFIG0_SREG_RD_CFG_GY_EN   = 0x10,
	SREG_CONFIG0_SREG_RD_CFG_GZ_EN   = 0x20,
	SREG_CONFIG0_SREG_RD_CFG_TEMP_EN = 0x40,
	SREG_CONFIG0_SREG_RD_CFG_ALL     = 0x7F
} sreg_config0_sreg_rd_cfg_t;

/*
 * PWR_MGMT0
 */

/* gyro_mode */
typedef enum {
	PWR_MGMT0_GYRO_MODE_LN      = 0x03,
	PWR_MGMT0_GYRO_MODE_STANDBY = 0x01,
	PWR_MGMT0_GYRO_MODE_OFF     = 0x00,
} pwr_mgmt0_gyro_mode_t;

/* accel_mode */
typedef enum {
	PWR_MGMT0_ACCEL_MODE_LN  = 0x03,
	PWR_MGMT0_ACCEL_MODE_LP  = 0x02,
	PWR_MGMT0_ACCEL_MODE_OFF = 0x00,
} pwr_mgmt0_accel_mode_t;

/*
 * INTX_CONFIG2
 * Applies to both INT0_CONFIG and INT1_CONFIG (bits are located at the * same position on the two different registers)
 */

/* intX_drive */
typedef enum {
	INTX_CONFIG_DRIVE_PP = 0x00,
	INTX_CONFIG_DRIVE_OD = 0x01,
} intx_config_drive_t;

/* intX_mode */
typedef enum {
	INTX_CONFIG_MODE_LATCH = 0x00,
	INTX_CONFIG_MODE_PULSE = 0x01,
} intx_config_mode_t;

/* intX_polarity */
typedef enum {
	INTX_CONFIG_POLARITY_LOW  = 0x00,
	INTX_CONFIG_POLARITY_HIGH = 0x01,
} intx_config_polarity_t;

/** @brief Interrupts pin configuration */
typedef struct {
	intx_config_polarity_t int_polarity;
	intx_config_mode_t     int_mode;
	intx_config_drive_t    int_drive;
} inv_imu_int_pin_config_t;

/*
 * ACCEL_CONFIG0
 */

/* sreg_ui_accel_fs_sel */
typedef enum {
	ACCEL_CONFIG0_AP_ACCEL_FS_SEL_2_G  = 0x4,
	ACCEL_CONFIG0_AP_ACCEL_FS_SEL_4_G  = 0x3,
	ACCEL_CONFIG0_AP_ACCEL_FS_SEL_8_G  = 0x2,
	ACCEL_CONFIG0_AP_ACCEL_FS_SEL_16_G = 0x1,
#if INV_IMU_HIGH_FSR_SUPPORTED
	ACCEL_CONFIG0_AP_ACCEL_FS_SEL_32_G = 0x0,
#endif
} accel_config0_ap_accel_fs_sel_t;

/* accel_odr */
typedef enum {
	SENSOR_ODR_0_7812_HZ = 0xF,
	SENSOR_MIN_LP_ODR    = SENSOR_ODR_0_7812_HZ,
	SENSOR_ODR_1_5625_HZ = 0xE,
	SENSOR_ODR_3_125_HZ  = 0xD,
	SENSOR_ODR_6_25_HZ   = 0xC,
	SENSOR_ODR_12_5_HZ   = 0xB,
	SENSOR_MIN_LN_ODR    = SENSOR_ODR_12_5_HZ,
	SENSOR_ODR_25_HZ     = 0xA,
	SENSOR_ODR_50_HZ     = 0x9,
	SENSOR_ODR_100_HZ    = 0x8,
	SENSOR_ODR_200_HZ    = 0x7,
	SENSOR_ODR_400_HZ    = 0x6,
	SENSOR_MAX_LP_ODR    = SENSOR_ODR_400_HZ,
	SENSOR_ODR_800_HZ    = 0x5,
	SENSOR_MAX_LN_ODR    = SENSOR_ODR_800_HZ,
} sensor_odr_t;

/* accel_odr */
typedef enum {
	ACCEL_CONFIG0_ACCEL_ODR_0_7812_HZ = 0xF,
	ACCEL_CONFIG0_ACCEL_ODR_1_5625_HZ = 0xE,
	ACCEL_CONFIG0_ACCEL_ODR_3_125_HZ  = 0xD,
	ACCEL_CONFIG0_ACCEL_ODR_6_25_HZ   = 0xC,
	ACCEL_CONFIG0_ACCEL_ODR_12_5_HZ   = 0xB,
	ACCEL_CONFIG0_ACCEL_ODR_25_HZ     = 0xA,
	ACCEL_CONFIG0_ACCEL_ODR_50_HZ     = 0x9,
	ACCEL_CONFIG0_ACCEL_ODR_100_HZ    = 0x8,
	ACCEL_CONFIG0_ACCEL_ODR_200_HZ    = 0x7,
	ACCEL_CONFIG0_ACCEL_ODR_400_HZ    = 0x6,
	ACCEL_CONFIG0_ACCEL_ODR_800_HZ    = 0x5,
} accel_config0_accel_odr_t;

/*
 * GYRO_CONFIG0
 */

/* sreg_ui_gyro_fs_sel */
typedef enum {
#if INV_IMU_WEARABLE_SUPPORTED
	GYRO_CONFIG0_AP_GYRO_FS_SEL_15_625_DPS = 8,
	GYRO_CONFIG0_AP_GYRO_FS_SEL_31_25_DPS  = 7,
	GYRO_CONFIG0_AP_GYRO_FS_SEL_62_5_DPS   = 6,
	GYRO_CONFIG0_AP_GYRO_FS_SEL_125_DPS    = 5,
#endif
	GYRO_CONFIG0_AP_GYRO_FS_SEL_250_DPS  = 4,
	GYRO_CONFIG0_AP_GYRO_FS_SEL_500_DPS  = 3,
	GYRO_CONFIG0_AP_GYRO_FS_SEL_1000_DPS = 2,
	GYRO_CONFIG0_AP_GYRO_FS_SEL_2000_DPS = 1,
#if INV_IMU_HIGH_FSR_SUPPORTED
	GYRO_CONFIG0_AP_GYRO_FS_SEL_4000_DPS = 0,
#endif
} gyro_config0_ap_gyro_fs_sel_t;

/* gyro_odr */
typedef enum {
	GYRO_CONFIG0_GYRO_ODR_0_7812_HZ = 0xF,
	GYRO_CONFIG0_GYRO_ODR_1_5625_HZ = 0xE,
	GYRO_CONFIG0_GYRO_ODR_3_125_HZ  = 0xD,
	GYRO_CONFIG0_GYRO_ODR_6_25_HZ   = 0xC,
	GYRO_CONFIG0_GYRO_ODR_12_5_HZ   = 0xB,
	GYRO_CONFIG0_GYRO_ODR_25_HZ     = 0xA,
	GYRO_CONFIG0_GYRO_ODR_50_HZ     = 0x9,
	GYRO_CONFIG0_GYRO_ODR_100_HZ    = 0x8,
	GYRO_CONFIG0_GYRO_ODR_200_HZ    = 0x7,
	GYRO_CONFIG0_GYRO_ODR_400_HZ    = 0x6,
	GYRO_CONFIG0_GYRO_ODR_800_HZ    = 0x5,
} gyro_config0_gyro_odr_t;

/*
 * FSD_CONFIG0
 */

/* fifo_mode */
typedef enum {
	FIFO_CONFIG0_FIFO_MODE_SNAPSHOT = 0x02,
	FIFO_CONFIG0_FIFO_MODE_STREAM   = 0x01,
	FIFO_CONFIG0_FIFO_MODE_BYPASS   = 0x00,
} fifo_config0_fifo_mode_t;

/*
 * FIFO_CONFIG0
 */

/* fifo_depth */
typedef enum {
	FIFO_DEPTH_256,
	FIFO_DEPTH_512,
	FIFO_DEPTH_768,
	FIFO_DEPTH_1024,
	FIFO_CONFIG0_FIFO_DEPTH_MAX  = FIFO_DEPTH_1024,
	FIFO_CONFIG0_FIFO_DEPTH_APEX = FIFO_DEPTH_1024
} fifo_config0_fifo_depth_t;

/*
 * FIFO_CONFIG2
 */

/* fifo_wr_wm_gt_th */
typedef enum {
	FIFO_CONFIG2_FIFO_WR_WM_EQ_OR_GT_TH = 0x1,
	FIFO_CONFIG2_FIFO_WR_WM_EQ_TH       = 0x0,
} fifo_config2_fifo_wr_wm_gt_th_t;

/*
 * ODR_DECIMATE_CONFIG
 */

/* gyro_fifo_odr_dec */
typedef enum {
	GYRO_FIFO_ODR_DEC_1   = 0x0,
	GYRO_FIFO_ODR_DEC_2   = 0x1,
	GYRO_FIFO_ODR_DEC_4   = 0x2,
	GYRO_FIFO_ODR_DEC_8   = 0x3,
	GYRO_FIFO_ODR_DEC_16  = 0x4,
	GYRO_FIFO_ODR_DEC_32  = 0x5,
	GYRO_FIFO_ODR_DEC_64  = 0x6,
	GYRO_FIFO_ODR_DEC_128 = 0x7,
	GYRO_FIFO_ODR_DEC_256 = 0x8,
} gyro_fifo_decimate_t;

/* accel_fifo_odr_dec */
typedef enum {
	ACCEL_FIFO_ODR_DEC_1   = 0x0,
	ACCEL_FIFO_ODR_DEC_2   = 0x1,
	ACCEL_FIFO_ODR_DEC_4   = 0x2,
	ACCEL_FIFO_ODR_DEC_8   = 0x3,
	ACCEL_FIFO_ODR_DEC_16  = 0x4,
	ACCEL_FIFO_ODR_DEC_32  = 0x5,
	ACCEL_FIFO_ODR_DEC_64  = 0x6,
	ACCEL_FIFO_ODR_DEC_128 = 0x7,
	ACCEL_FIFO_ODR_DEC_256 = 0x8,
} accel_fifo_decimate_t;

/*
 * INTF_CONFIG1_OVRD
 */

/* ap_spi_34_mode_ovrd_val */
typedef enum {
	INTF_CONFIG0_AP_SPI_34_MODE_VAL_3_WIRE = 0x0,
	INTF_CONFIG0_AP_SPI_34_MODE_VAL_4_WIRE = 0x1,
} intf_config0_ap_spi_34_mode_val_t;

/* ap_spi_mode_ovrd_val */
typedef enum {
	INTF_CONFIG1_OVRD_AP_SPI_MODE_OVRD_VAL_0_OR_3 = 0x0,
	INTF_CONFIG1_OVRD_AP_SPI_MODE_OVRD_VAL_1_OR_2 = 0x1,
} intf_config1_ovrd_ap_spi_mode_ovrd_val_t;

/*
 * ---------------------------------------------------------------------------
 * Bank IPREG_TOP1
 * ---------------------------------------------------------------------------
 */

/*
 * SMC_CONTROL_0
 */

/* accel_lp_clk_sel */
typedef enum {
	PWR_MGMT_0_ACCEL_LP_CLK_RCOSC = 0x01,
	PWR_MGMT_0_ACCEL_LP_CLK_WUOSC = 0x00,
} pwr_mgmt_0_accel_lp_clk_sel_t;

/*
 * ---------------------------------------------------------------------------
 * Bank IPREG_SYS1
 * ---------------------------------------------------------------------------
 */

/*
 * IPREG_SYS1_REG_15
 */

/* gyro_lpfbw_sel */
typedef enum {
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_128 = 0x06,
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_64  = 0x05,
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_32  = 0x04,
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_16  = 0x03,
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_8   = 0x02,
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_4   = 0x01,
	IPREG_SYS1_REG_9_GYRO_LPFBW_DIV_2   = 0x00,
} ipreg_sys1_reg_9_gyro_lpfbw_sel_t;

/*
 * ---------------------------------------------------------------------------
 * Bank IPREG_SYS2
 * ---------------------------------------------------------------------------
 */

/*
 * IPREG_SYS2_REG_8
 */

/* accel_lp_avg_sel */
typedef enum {
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_64 = 0xC,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_32 = 0xB,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_20 = 0xA,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_18 = 0x9,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_16 = 0x8,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_11 = 0x7,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_10 = 0x6,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_8  = 0x5,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_7  = 0x4,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_5  = 0x3,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_4  = 0x2,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_2  = 0x1,
	IPREG_SYS2_REG_8_ACCEL_LP_AVG_1  = 0x0,
} ipreg_sys2_reg_8_accel_lp_avg_sel_t;

/*
 * IPREG_SYS2_REG_6
 */

/* accel_lpfbw_sel */
typedef enum {
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_128 = 0x06,
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_64  = 0x05,
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_32  = 0x04,
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_16  = 0x03,
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_8   = 0x02,
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_4   = 0x01,
	IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_2   = 0x00,
} ipreg_sys2_reg_6_accel_ui_lpfbw_t;

/*
 * ---------------------------------------------------------------------------
 * Bank IMEM_SRAM
 * ---------------------------------------------------------------------------
 */

#ifdef __cplusplus
}
#endif

#endif /* #ifndef _INV_IMU_DEFS_H_ */

/** @} */
