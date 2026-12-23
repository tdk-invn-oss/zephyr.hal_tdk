/*
 * Copyright (c) 2020 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#ifndef _INV_IMU_REGMAP_LE_H_
#define _INV_IMU_REGMAP_LE_H_

#ifdef __cplusplus
extern "C" {
#endif

/** @file inv_imu_regmap_le.h
 * File exposing the device register map
 */

/* DREG_BANK1 */
#define FIFO_COUNT                                                              0x00
typedef struct {
	uint8_t fifo_cnt                                                               : 8;
} fifo_count_t;

#define FIFO_DATA                                                               0x01
typedef struct {
	uint8_t fifo_data                                                              : 8;
} fifo_data_t;

#define SREG_CONFIG0                                                            0x02
typedef struct {
	uint8_t resv_1                                                                 : 1;
	uint8_t sreg_rd_cfg                                                            : 7;
} sreg_config0_t;

#define SREG_DATA                                                               0x03
typedef struct {
	uint8_t sreg_data                                                              : 8;
} sreg_data_t;

#define FIFO_CONFIG1                                                            0x06
typedef struct {
	uint8_t fifo_wm_th                                                             : 8;
} fifo_config1_t;

#define FIFO_CONFIG2                                                            0x07
typedef struct {
	uint8_t min_free_space                                                         : 2;
	uint8_t fifo_wr_wm_gt_th                                                       : 1;
	uint8_t resv_1                                                                 : 5;
} fifo_config2_t;

#define FSD_CONFIG0                                                             0x08
typedef struct {
	uint8_t resv_1                                                                 : 2;
	uint8_t fifo_mode                                                              : 2;
	uint8_t fifo_flush                                                             : 1;
	uint8_t resv_2                                                                 : 3;
} fsd_config0_t;

#define SMC_TICK_PER_FRC_0                                                      0x09
#define SMC_TICK_PER_FRC_1                                                      0x0a
#define SMC_TICK_PER_FRC_SUB                                                    0x0b
typedef struct {
	uint8_t tick_per_frc_sub                                                       : 5;
	uint8_t resv_1                                                                 : 3;
} smc_tick_per_frc_sub_t;

#define ACCEL_CONFIG0                                                           0x0c
typedef struct {
	uint8_t accel_odr                                                              : 4;
	uint8_t sreg_ui_accel_fs_sel                                                   : 3;
	uint8_t resv_1                                                                 : 1;
} accel_config0_t;

#define GYRO_CONFIG0                                                            0x0d
typedef struct {
	uint8_t gyro_odr                                                               : 4;
	uint8_t sreg_ui_gyro_fs_sel                                                    : 4;
} gyro_config0_t;

#define ODR_DECIMATE_CONFIG                                                     0x0e
typedef struct {
	uint8_t accel_fifo_odr_dec                                                     : 4;
	uint8_t gyro_fifo_odr_dec                                                      : 4;
} odr_decimate_config_t;

#define PWR_MGMT0                                                               0x0f
typedef struct {
	uint8_t accel_mode                                                             : 2;
	uint8_t gyro_mode                                                              : 2;
	uint8_t accel_lp_clk_sel                                                       : 1;
	uint8_t resv_1                                                                 : 3;
} pwr_mgmt0_t;

#define PWR_MGMT1                                                               0x10
typedef struct {
	uint8_t accel_ui_status_conf_invalid                                           : 1;
	uint8_t gyro_ui_status_conf_invalid                                            : 1;
	uint8_t accel_ui_status_pm                                                     : 2;
	uint8_t gyro_ui_status_pm                                                      : 2;
	uint8_t resv_1                                                                 : 2;
} pwr_mgmt1_t;

#define SMC_ODR_STAT                                                            0x11
typedef struct {
	uint8_t accel_ap_status_odr                                                    : 4;
	uint8_t gyro_ap_status_odr                                                     : 4;
} smc_odr_stat_t;

#define INT1_CONFIG0                                                            0x12
typedef struct {
	uint8_t int1_interrupt_mode                                                    : 1;
	uint8_t int1_interrupt_polarity                                                : 1;
	uint8_t int1_duration                                                          : 1;
	uint8_t resv_1                                                                 : 5;
} int1_config0_t;

#define INT1_CONFIG1                                                            0x13
typedef struct {
	uint8_t int1_en_drdy                                                           : 1;
	uint8_t int1_en_fifo_ths                                                       : 1;
	uint8_t int1_en_fifo_full                                                      : 1;
	uint8_t int1_en_i3c_protocol_err                                               : 1;
	uint8_t int1_en_apex_event                                                     : 1;
	uint8_t int1_en_gyro_stall                                                     : 1;
	uint8_t resv_1                                                                 : 2;
} int1_config1_t;

#define INT2_CONFIG0                                                            0x14
typedef struct {
	uint8_t int2_interrupt_mode                                                    : 1;
	uint8_t int2_interrupt_polarity                                                : 1;
	uint8_t int2_duration                                                          : 1;
	uint8_t resv_1                                                                 : 5;
} int2_config0_t;

#define INT2_CONFIG1                                                            0x15
typedef struct {
	uint8_t int2_en_drdy                                                           : 1;
	uint8_t int2_en_fifo_ths                                                       : 1;
	uint8_t int2_en_fifo_full                                                      : 1;
	uint8_t int2_en_i3c_protocol_err                                               : 1;
	uint8_t int2_en_apex_event                                                     : 1;
	uint8_t int2_en_gyro_stall                                                     : 1;
	uint8_t resv_1                                                                 : 2;
} int2_config1_t;

#define IBI_CONFIG0                                                             0x16
typedef struct {
	uint8_t ibi_int_en_drdy                                                        : 1;
	uint8_t ibi_int_en_fifo_ths                                                    : 1;
	uint8_t ibi_int_en_fifo_full                                                   : 1;
	uint8_t ibi_int_en_i3c_protocol_err                                            : 1;
	uint8_t ibi_int_en_apex_event                                                  : 1;
	uint8_t ibi_int_en_gyro_stall                                                  : 1;
	uint8_t resv_1                                                                 : 2;
} ibi_config0_t;

#define INT1_STATUS                                                             0x19
typedef struct {
	uint8_t int1_status_drdy                                                       : 1;
	uint8_t int1_status_fifo_ths                                                   : 1;
	uint8_t int1_status_fifo_full                                                  : 1;
	uint8_t int1_status_i3c_protocol_err                                           : 1;
	uint8_t int1_status_apex_event                                                 : 1;
	uint8_t int1_status_gyro_stall                                                 : 1;
	uint8_t resv_1                                                                 : 2;
} int1_status_t;

#define INT2_STATUS                                                             0x1c
typedef struct {
	uint8_t int2_status_drdy                                                       : 1;
	uint8_t int2_status_fifo_ths                                                   : 1;
	uint8_t int2_status_fifo_full                                                  : 1;
	uint8_t int2_status_i3c_protocol_err                                           : 1;
	uint8_t int2_status_apex_event                                                 : 1;
	uint8_t int2_status_gyro_stall                                                 : 1;
	uint8_t resv_1                                                                 : 2;
} int2_status_t;

#define IBI_STATUS                                                              0x1f
typedef struct {
	uint8_t ibi_int_status_drdy                                                    : 1;
	uint8_t ibi_int_status_fifo_ths                                                : 1;
	uint8_t ibi_int_status_fifo_full                                               : 1;
	uint8_t ibi_int_status_i3c_protocol_err                                        : 1;
	uint8_t ibi_int_status_apex_event                                              : 1;
	uint8_t ibi_int_status_gyro_status                                             : 1;
	uint8_t resv_1                                                                 : 2;
} ibi_status_t;

#define INT_PAD_CONFIG                                                          0x25
typedef struct {
	uint8_t int1_drive                                                             : 1;
	uint8_t int2_drive                                                             : 1;
	uint8_t resv_1                                                                 : 6;
} int_pad_config_t;

#define PAD_SLEW0                                                               0x26
typedef struct {
	uint8_t pads_slew                                                              : 3;
	uint8_t pads_spi_slew                                                          : 3;
	uint8_t resv_1                                                                 : 2;
} pad_slew0_t;

#define PAD_SLEW1                                                               0x27
typedef struct {
	uint8_t pads_i2c_slew                                                          : 3;
	uint8_t pads_sdr_slew                                                          : 3;
	uint8_t resv_1                                                                 : 2;
} pad_slew1_t;

#define PAD_DELAY                                                               0x28
typedef struct {
	uint8_t i2c_sda_out_dly                                                        : 4;
	uint8_t i3c_sda_out_dly                                                        : 3;
	uint8_t glitch_filter_dis                                                      : 1;
} pad_delay_t;

#define EDMP_APEX_CONFIG                                                        0x2a
typedef struct {
	uint8_t tilt_det_en                                                            : 1;
	uint8_t wom_det_en                                                             : 1;
	uint8_t ff_det_en                                                              : 1;
	uint8_t b2s_det_en                                                             : 1;
	uint8_t rsvd_det_en                                                            : 1;
	uint8_t ehighg_det_en                                                          : 1;
	uint8_t highg_det_en                                                           : 1;
	uint8_t lowg_det_en                                                            : 1;
} edmp_apex_config_t;

#define EDMP_CFG_MISC                                                           0x2b
typedef struct {
	uint8_t fifo_accel_en                                                          : 1;
	uint8_t fifo_gyro_en                                                           : 1;
	uint8_t apex_pwr_save_en                                                       : 1;
	uint8_t resv_1                                                                 : 5;
} edmp_cfg_misc_t;

#define EDMP_APEX_STATUS0                                                       0x2e
typedef struct {
	uint8_t active_apex_status                                                     : 1;
	uint8_t inactive_apex_status                                                   : 1;
	uint8_t ff_apex_status                                                         : 1;
	uint8_t ehighg_apex_status                                                     : 1;
	uint8_t highg_apex_status                                                      : 1;
	uint8_t lowg_apex_status                                                       : 1;
	uint8_t b2s_apex_status                                                        : 1;
	uint8_t rev_b2s_apex_status                                                    : 1;
} edmp_apex_status0_t;

#define EDMP_APEX_STATUS1                                                       0x2f
typedef struct {
	uint8_t wom_apex_status                                                        : 1;
	uint8_t tilt_apex_status                                                       : 1;
	uint8_t rsvd_apex_status                                                       : 1;
	uint8_t resv_1                                                                 : 5;
} edmp_apex_status1_t;

#define EDMP_MODE_STATUS                                                        0x31
typedef struct {
	uint8_t resv_1                                                                 : 2;
	uint8_t edmp_fifo_mode                                                         : 2;
	uint8_t resv_2                                                                 : 3;
	uint8_t edmp_busy                                                              : 1;
} edmp_mode_status_t;

#define WHOAMI                                                                  0x72
typedef struct {
	uint8_t whoami                                                                 : 8;
} whoami_t;

#define INTF_CONFIG0                                                            0x77
typedef struct {
	uint8_t ap_spi_mode                                                            : 1;
	uint8_t ap_spi_34_mode                                                         : 1;
	uint8_t resv_1                                                                 : 6;
} intf_config0_t;

#define IREG_ADDR_15_8                                                          0x7c
typedef struct {
	uint8_t ireg_addr_15_8                                                         : 8;
} ireg_addr_15_8_t;

#define IREG_ADDR_7_0                                                           0x7d
typedef struct {
	uint8_t ireg_addr_7_0                                                          : 8;
} ireg_addr_7_0_t;

#define IREG_DATA                                                               0x7e
typedef struct {
	uint8_t ireg_data                                                              : 8;
} ireg_data_t;

#define REG_MISC2                                                               0x7f
typedef struct {
	uint8_t ireg_done                                                              : 1;
	uint8_t ireg_autoinc                                                           : 1;
	uint8_t soft_rst                                                               : 1;
	uint8_t otp_done                                                               : 1;
	uint8_t otp_pgm_busy                                                           : 1;
	uint8_t resv_1                                                                 : 3;
} reg_misc2_t;


/* IPREG_TOP1 */
#define I3C_ID_0                                                                0xa200
#define I3C_ID_1                                                                0xa201
#define I3C_BCR                                                                 0xa202
typedef struct {
	uint8_t i3c_bcr                                                                : 8;
} i3c_bcr_t;

#define I3C_DCR                                                                 0xa203
typedef struct {
	uint8_t i3c_dcr                                                                : 8;
} i3c_dcr_t;

#define I3C_MXDS_MAXWR                                                          0xa204
typedef struct {
	uint8_t mxds_maxwr                                                             : 8;
} i3c_mxds_maxwr_t;

#define I3C_MXDS_MAXRD                                                          0xa205
typedef struct {
	uint8_t mxds_maxrd                                                             : 8;
} i3c_mxds_maxrd_t;

#define I3C_CONFIG                                                              0xa206
typedef struct {
	uint8_t sdr_en                                                                 : 1;
	uint8_t ibi_en                                                                 : 1;
	uint8_t resv_1                                                                 : 6;
} i3c_config_t;

#define SMC_CONTROL_0                                                           0xa207
typedef struct {
	uint8_t ulp_ed_rcosc_wu_trim                                                   : 3;
	uint8_t resv_1                                                                 : 5;
} smc_control_0_t;

#define SMC_CONTROL_1                                                           0xa208
typedef struct {
	uint8_t temp_dis                                                               : 1;
	uint8_t en_offgrid_mode                                                        : 1;
	uint8_t accel_ap_en                                                            : 1;
	uint8_t gyro_ap_en                                                             : 1;
	uint8_t gyro_fault_mark_invalid                                                : 1;
	uint8_t resv_1                                                                 : 3;
} smc_control_1_t;

#define ACCEL_SNS_PU_LAT_CONTROL                                                0xa209
typedef struct {
	uint8_t accel_ana_pu_lat_trim                                                  : 4;
	uint8_t accel_ana_pu_lat_trim_stc_mode                                         : 4;
} accel_sns_pu_lat_control_t;

#define ACCEL_SNS_PD_LAT_CONTROL                                                0xa20a
typedef struct {
	uint8_t accel_ana_pd_lat_trim                                                  : 4;
	uint8_t accel_ana_pd_lat_trim_stc_mode                                         : 4;
} accel_sns_pd_lat_control_t;

#define ACCEL_SIGP_LAT_CONTROL                                                  0xa20b
typedef struct {
	uint8_t accel_sigp_lat_trim                                                    : 4;
	uint8_t accel_sigp_lat_trim_stc_mode                                           : 4;
} accel_sigp_lat_control_t;

#define ACCEL_GRID_START_CONTROL                                                0xa20c
typedef struct {
	uint8_t accel_grid_start_vals_trim                                             : 4;
	uint8_t accel_grid_start_vals_trim_stc_mode                                    : 4;
} accel_grid_start_control_t;

#define GYRO_SNS_PU_LAT_CONTROL                                                 0xa20d
typedef struct {
	uint8_t gyro_ana_pu_lat_trim                                                   : 4;
	uint8_t gyro_ana_pu_lat_trim_stc_mode                                          : 4;
} gyro_sns_pu_lat_control_t;

#define GYRO_SNS_PD_LAT_CONTROL                                                 0xa20e
typedef struct {
	uint8_t gyro_ana_pd_lat_trim                                                   : 4;
	uint8_t gyro_ana_pd_lat_trim_stc_mode                                          : 4;
} gyro_sns_pd_lat_control_t;

#define GYRO_SIGP_LAT_CONTROL                                                   0xa20f
typedef struct {
	uint8_t gyro_sigp_lat_trim                                                     : 4;
	uint8_t gyro_sigp_lat_trim_stc_mode                                            : 4;
} gyro_sigp_lat_control_t;

#define GYRO_GRID_START_CONTROL                                                 0xa210
typedef struct {
	uint8_t gyro_grid_start_vals_trim                                              : 4;
	uint8_t gyro_grid_start_vals_trim_stc_mode                                     : 4;
} gyro_grid_start_control_t;

#define TEMP_SNS_PU_LAT_CONTROL                                                 0xa211
typedef struct {
	uint8_t temp_ana_pu_lat_trim                                                   : 4;
	uint8_t temp_ana_pu_lat_trim_stc_mode                                          : 4;
} temp_sns_pu_lat_control_t;

#define TEMP_SNS_PD_LAT_CONTROL                                                 0xa212
typedef struct {
	uint8_t temp_ana_pd_lat_trim                                                   : 4;
	uint8_t temp_ana_pd_lat_trim_stc_mode                                          : 4;
} temp_sns_pd_lat_control_t;

#define FIFO_WR_PTR                                                             0xa215
typedef struct {
	uint8_t fifo_wrptr                                                             : 8;
} fifo_wr_ptr_t;

#define FIFO_RD_PTR                                                             0xa216
typedef struct {
	uint8_t fifo_rdptr                                                             : 8;
} fifo_rd_ptr_t;

#define FIFO_CONFIG0                                                            0xa217
typedef struct {
	uint8_t fifo_depth                                                             : 2;
	uint8_t resv_1                                                                 : 6;
} fifo_config0_t;

#define SREG_CONFIG1                                                            0xa218
typedef struct {
	uint8_t nxt_new_bnk                                                            : 2;
	uint8_t nxt_wr_bnk                                                             : 2;
	uint8_t resv_1                                                                 : 4;
} sreg_config1_t;

#define EDMP_INT_ENABLE                                                         0xa219
typedef struct {
	uint8_t edmp_int_en_odr_event                                                  : 1;
	uint8_t edmp_int_en_on_demand_req                                              : 1;
	uint8_t resv_1                                                                 : 6;
} edmp_int_enable_t;

#define EDMP_INT_STATUS                                                         0xa21b
typedef struct {
	uint8_t edmp_int_status_odr_event                                              : 1;
	uint8_t edmp_int_status_on_demand_req                                          : 1;
	uint8_t resv_1                                                                 : 6;
} edmp_int_status_t;

#define CKGA_OSC_READY                                                          0xa21e
typedef struct {
	uint8_t edosc_clk_ready                                                        : 1;
	uint8_t rcosc_clk_ready                                                        : 1;
	uint8_t gyro_pll_clk_ready                                                     : 1;
	uint8_t ext_clk_ready                                                          : 1;
	uint8_t ckg_osc_id                                                             : 4;
} ckga_osc_ready_t;

#define PSEQ_TIMER_CFG                                                          0xa21f
typedef struct {
	uint8_t sense_en_del_trim                                                      : 3;
	uint8_t mdt_trim                                                               : 2;
	uint8_t gyro_wdog_dis                                                          : 1;
	uint8_t resv_1                                                                 : 2;
} pseq_timer_cfg_t;

#define PSEQ_GYRO_STATUS                                                        0xa227
typedef struct {
	uint8_t gyro_status                                                            : 8;
} pseq_gyro_status_t;

#define PSEQ_SENSOR_STATUS                                                      0xa228
typedef struct {
	uint8_t pseq_accel_on                                                          : 1;
	uint8_t pseq_gyro_sns_on                                                       : 1;
	uint8_t pseq_gyro_drv_on                                                       : 1;
	uint8_t pseq_gyro_drv_off                                                      : 1;
	uint8_t vref_otp_on                                                            : 1;
	uint8_t resv_1                                                                 : 3;
} pseq_sensor_status_t;

#define FSD_SRAM_ROM_CFG                                                        0xa231
typedef struct {
	uint8_t fsd_sram_gsleep_mode                                                   : 1;
	uint8_t resv_1                                                                 : 7;
} fsd_sram_rom_cfg_t;

#define REGFILE_CFG                                                             0xa232
typedef struct {
	uint8_t regfile_sign_extend                                                    : 1;
	uint8_t resv_1                                                                 : 7;
} regfile_cfg_t;

#define SELFTEST                                                                0xa233
typedef struct {
	uint8_t en_ax_st                                                               : 1;
	uint8_t en_ay_st                                                               : 1;
	uint8_t en_az_st                                                               : 1;
	uint8_t en_gx_st                                                               : 1;
	uint8_t en_gy_st                                                               : 1;
	uint8_t en_gz_st                                                               : 1;
	uint8_t resv_1                                                                 : 2;
} selftest_t;

#define EDMP_PRGRM_IRQ0_0                                                       0xa2e6
#define EDMP_PRGRM_IRQ0_1                                                       0xa2e7
#define EDMP_SP_START_ADDR                                                      0xa2e8
typedef struct {
	uint8_t sp_start_addr                                                          : 7;
	uint8_t resv_1                                                                 : 1;
} edmp_sp_start_addr_t;

#define EDMP_CFG                                                                0xa2e9
typedef struct {
	uint8_t forced_odr                                                             : 1;
	uint8_t edmp_init                                                              : 1;
	uint8_t edmp_auth                                                              : 1;
	uint8_t resv_1                                                                 : 5;
} edmp_cfg_t;

#define IREG_OTP_CFG                                                            0xa2fa
typedef struct {
	uint8_t otp_copy_mode                                                          : 2;
	uint8_t resv_1                                                                 : 6;
} ireg_otp_cfg_t;


/* IPREG_SYS1 */
#define IPREG_SYS1_REG_9                                                        0xa409
typedef struct {
	uint8_t gyro_lpf_bw_sel                                                        : 3;
	uint8_t resv_1                                                                 : 5;
} ipreg_sys1_reg_9_t;

#define IPREG_SYS1_REG_10                                                       0xa40a
typedef struct {
	uint8_t gyro_lpf_bypass                                                        : 1;
	uint8_t resv_1                                                                 : 7;
} ipreg_sys1_reg_10_t;

#define IPREG_SYS1_REG_11                                                       0xa40b
typedef struct {
	uint8_t gyro_lp_avg_sel                                                        : 4;
	uint8_t resv_1                                                                 : 4;
} ipreg_sys1_reg_11_t;


/* IPREG_SYS2 */
#define IPREG_SYS2_REG_6                                                        0xa506
typedef struct {
	uint8_t accel_lpf_bw_sel                                                       : 3;
	uint8_t resv_1                                                                 : 5;
} ipreg_sys2_reg_6_t;

#define IPREG_SYS2_REG_7                                                        0xa507
typedef struct {
	uint8_t accel_lpf_bypass                                                       : 1;
	uint8_t resv_1                                                                 : 7;
} ipreg_sys2_reg_7_t;

#define IPREG_SYS2_REG_8                                                        0xa508
typedef struct {
	uint8_t accel_lp_avg_sel                                                       : 4;
	uint8_t resv_1                                                                 : 4;
} ipreg_sys2_reg_8_t;

#define IPREG_SYS2_REG_10                                                       0xa50a
typedef struct {
	uint8_t tempsen_avg_sel                                                        : 2;
	uint8_t resv_1                                                                 : 6;
} ipreg_sys2_reg_10_t;

#define IPREG_SYS2_REG_21                                                       0xa515
typedef struct {
	uint8_t tempsen_gos_input_force_enable                                         : 1;
	uint8_t resv_1                                                                 : 7;
} ipreg_sys2_reg_21_t;

#define IPREG_SYS2_REG_22                                                       0xa516
#define IPREG_SYS2_REG_23                                                       0xa517


#ifdef __cplusplus
}
#endif

#endif  /*#ifndef _INV_IMU_REGMAP_LE_H_*/
