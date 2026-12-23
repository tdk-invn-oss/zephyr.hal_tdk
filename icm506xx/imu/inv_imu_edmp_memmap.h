/*
 * Copyright (c) 2024 TDK Invensense
 *
 * SPDX-License-Identifier: BSD 3-Clause
 */

#ifndef __INV_IMU_EDMP_MEMMAP_H__
#define __INV_IMU_EDMP_MEMMAP_H__

#ifdef __cplusplus
extern "C" {
#endif

/*
 * WOM_andOrLogic
 * *       WOM interrupt mode, select if the threshold needs to be met on all axis or any one axis to allow triggering an interrupt
 *       Unit: in Enum
 *       Default value: 1 corresponding to (OR)
 *       Acceptable value: 0 (AND) or 1 (OR)
 *       Format: uint8_t
 *
 */
#define EDMP_WOM_ANDORLOGIC                                     0x10c
#define EDMP_WOM_ANDORLOGIC_SIZE                                1

/*
 * WOM_wait_time
 * *       WOM wait time, internal WOM event count required before interrupt
 *       Unit: in sample number - ODR dependent
 *       Default value: 1
 *       Recommended range value: [1 - 4000]
 *       Format: uint16_t
 *
 */
#define EDMP_WOM_WAIT_TIME                                      0x10a
#define EDMP_WOM_WAIT_TIME_SIZE                                 2

/*
 * WOM_threshold_x
 * *       WOM threshold setting per axis X
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 819 corresponding to 200mg
 *       Recommended range value: [0 - 4096]
 *       Format: uint16_t
 *
 */
#define EDMP_WOM_THRESHOLD_X                                    0x104
#define EDMP_WOM_THRESHOLD_X_SIZE                               2

/*
 * WOM_threshold_y
 * *       WOM threshold setting per axis Y
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 819 corresponding to 200mg
 *       Recommended range value: [0 - 4096]
 *       Format: uint16_t
 *
 */
#define EDMP_WOM_THRESHOLD_Y                                    0x106
#define EDMP_WOM_THRESHOLD_Y_SIZE                               2

/*
 * WOM_threshold_z
 * *       WOM threshold setting per axis Z
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 819 corresponding to 200mg
 *       Recommended range value: [0 - 4096]
 *       Format: uint16_t
 *
 */
#define EDMP_WOM_THRESHOLD_Z                                    0x108
#define EDMP_WOM_THRESHOLD_Z_SIZE                               2

/*
 * WOM_state
 * *       WOM_state, to indicate which axises triggered the WOM event.
 *       Valid only with WOM_andOrLogic set to OR logic.
 *       bit0: axis X,
 *       bit1: axis Y,
 *       bit2: axis Z,
 *       bit3~7: unused,
 *       Format: uint8_t
 *
 */
#define EDMP_WOM_STATE                                          0xd8
#define EDMP_WOM_STATE_SIZE                                     1

/*
 * odr_aid
 * *       Specify ODR of feature AID
 *       Unit: Hertz
 *       Default value: 50
 *       Format: int16_t
 *
 */
#define EDMP_ODR_AID                                            0xd6
#define EDMP_ODR_AID_SIZE                                       2

/*
 * AID_enable_output
 * *       Bitwise enable output, Bit 0 for enable activity detection, bit 1 for inactivity, bit 2 for alert
 *       Unit: N/A
 *       Default value: 7, corresponding all output enable
 *       Acceptable value: 0 (AND) or 1 (OR)
 *       Format: uint8_t
 *
 */
#define EDMP_AID_ENABLE_OUTPUT                                  0x11c
#define EDMP_AID_ENABLE_OUTPUT_SIZE                             1

/*
 * AID_disable_multiple_output
 * *       Option to disable output after each internal decision of algorithm,
 *       means that output will trigger after each window time corresponding to updateWin
 *       Unit: N/A
 *       Default value: 0, corresponding to all decision are triggered
 *       Acceptable value: 0 or 1
 *       Format: uint8_t
 *
 */
#define EDMP_AID_DISABLE_MULTIPLE_OUTPUT                        0x11d
#define EDMP_AID_DISABLE_MULTIPLE_OUTPUT_SIZE                   1

/*
 * AID_updateWin
 * *       Window time use to take a decision,
 *       Activity or inactivity will trigger after this updateWin window
 *       Unit: number of samples
 *       Default value: 150, corresponding 3s at 50Hz
 *       Format: uint32_t
 *
 */
#define EDMP_AID_UPDATEWIN                                      0x118
#define EDMP_AID_UPDATEWIN_SIZE                                 4

/*
 * lowg_peak_th
 * *       Sum of absolute accelerometer axis falls lowg_peak_th will potentially trigger the start of LowG state
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 2048 (corresponding to 0.5g)
 *       Recommended range value: [128 - 4096]
 *       Format: int16_t
 *
 */
#define EDMP_LOWG_PEAK_TH                                       0x14e
#define EDMP_LOWG_PEAK_TH_SIZE                                  2

/*
 * lowg_peak_th_hyst
 * *       Hysteresis added to the threshold to confirm the triggering of the LowG state
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 128 (corresponding to 31.2mg)
 *       Recommended range value: [128 - 1024]
 *       Format: int16_t
 *
 */
#define EDMP_LOWG_PEAK_TH_HYST                                  0x150
#define EDMP_LOWG_PEAK_TH_HYST_SIZE                             2

/*
 * lowg_time_th
 * *       The number of samples device should stay below (lowg_peak_th + lowg_peak_th_hyst) before LowG state is triggered
 *       Unit: in sample number - ODR dependent
 *       Default value: 13 (corresponding to 32ms at 400Hz)
 *       Recommended range value: [1 - 300]
 *       Format: int16_t
 *
 */
#define EDMP_LOWG_TIME_TH                                       0x152
#define EDMP_LOWG_TIME_TH_SIZE                                  2

/*
 * highg_peak_th
 * *       Any of the absolute accelerometer axis surpasses high_peak_thres will potentially trigger the start of HighG state
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 29696 (corresponding to 7.25g)
 *       Recommended range value: [1024-32768]
 *
 */
#define EDMP_HIGHG_PEAK_TH                                      0x15a
#define EDMP_HIGHG_PEAK_TH_SIZE                                 2

/*
 * highg_peak_th_hyst
 * *       A hysteresis high_peak_thres_hyst is substracted from the threshold (high_peak_thres) after the initial threshold is met
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 640  (corresponding to 0.1563g)
 *       Recommended range value: [128 - 1024]
 *       Format: int16_t
 *
 */
#define EDMP_HIGHG_PEAK_TH_HYST                                 0x15c
#define EDMP_HIGHG_PEAK_TH_HYST_SIZE                            2

/*
 * highg_time_th
 * *       The number of samples the device should stay above (highg_peak_th - highg_peak_th_hyst) before HighG state is triggered
 *       Unit: in sample number - ODR dependent
 *       Default value: 1 (corresponding to 2.5ms at 400Hz)
 *       Recommended range value: [1 - 300]
 *       Format: int16_t
 *
 */
#define EDMP_HIGHG_TIME_TH                                      0x15e
#define EDMP_HIGHG_TIME_TH_SIZE                                 2

/*
 * ff_min_duration
 * *       Minimum duration between a lowG and HighG event to trigger freefall
 *       Unit: in sample number, ODR dependent
 *       Default value: 57, corresponding to 142ms at 400Hz
 *       Recommended range value: [4 - 420]
 *       For information, it is corresponding to approximately a fall of 10cm
 *       Format: uint32_t
 *
 */
#define EDMP_FF_MIN_DURATION                                    0x13c
#define EDMP_FF_MIN_DURATION_SIZE                               4

/*
 * ff_max_duration
 * *       Maximum duration after a lowG event to wait HighG event before reset freefall algorithm
 *       Unit: in sample number, ODR dependent
 *       Default value: 295, corresponding to 712ms at 400Hz
 *       Recommended range value [12 - 1040]
 *       For information, it is corresponding to approximately a fall of 2.5 meter
 *       Format: uint32_t
 *
 */
#define EDMP_FF_MAX_DURATION                                    0x140
#define EDMP_FF_MAX_DURATION_SIZE                               4

/*
 * ff_debounce_duration
 * *       Wait duration after freefall event detected (to avoid false freefall event)
 *       Algorithm is in "pause" during this time
 *       Unit: in sample number, ODR dependent
 *       Default value: 800, corresponding to 2s at 400Hz
 *       Recommended range value: [75 - 3000]
 *       Format: uint32_t
 *
 */
#define EDMP_FF_DEBOUNCE_DURATION                               0x144
#define EDMP_FF_DEBOUNCE_DURATION_SIZE                          4

/*
 * ff_duration
 * *       Duration of the freefall.
 *       Unit: time in sample number
 *       Format: int16_t
 *
 */
#define EDMP_FF_DURATION                                        0xd2
#define EDMP_FF_DURATION_SIZE                                   2

/*
 * ehighg_peak_th
 * *       Any of the absolute accelerometer axis surpasses ehigh_peak_thres will potentially trigger the start of eHighG state
 *       Unit: in LSB, with 1 LBS = 1g / 2^10
 *       Default value: 20480 (corresponding to 20g)
 *       Recommended range value: [20480]
 *
 */
#define EDMP_EHIGHG_PEAK_TH                                     0x166
#define EDMP_EHIGHG_PEAK_TH_SIZE                                2

/*
 * ehighg_peak_th_hyst
 * *       A hysteresis ehigh_peak_thres_hyst is substracted from the threshold (ehigh_peak_thres) after the initial threshold is met
 *       Unit: in LSB, with 1 LBS = 1g / 2^10
 *       Default value: 1024  (corresponding to 1g)
 *       Recommended range value: [1024]
 *       Format: int16_t
 *
 */
#define EDMP_EHIGHG_PEAK_TH_HYST                                0x168
#define EDMP_EHIGHG_PEAK_TH_HYST_SIZE                           2

/*
 * ehighg_time_th
 * *       The number of samples the device should stay above (highg_peak_th - highg_peak_th_hyst) before HighG state is triggered
 *       Unit: in sample number - ODR dependent
 *       Default value: 1 (corresponding to 2.5ms at 400Hz)
 *       Recommended range value: [1 - 300]
 *       Format: int16_t
 *
 */
#define EDMP_EHIGHG_TIME_TH                                     0x16a
#define EDMP_EHIGHG_TIME_TH_SIZE                                2

/*
 * odr_b2s
 * *       Specify ODR of feature Bring-to-See
 *       Unit: Hertz
 *       Default value: 50
 *       Format: int16_t
 *
 */
#define EDMP_ODR_B2S                                            0xd4
#define EDMP_ODR_B2S_SIZE                                       2

/*
 * b2s_mounting_matrix
 * *       Used for b2smounting matrix. 3bit are use [b2 b1 b0]:
 *       when b2 = 1 swap X and Y,
 *       when b1 = 1 flip X sign,
 *       when b0 = 1 flip Y sign,
 *       Format: uint8_t
 *
 */
#define EDMP_B2S_MOUNTING_MATRIX                                0x16c
#define EDMP_B2S_MOUNTING_MATRIX_SIZE                           1

/*
 * b2s_dev_norm_max
 * *       Hysteresis added or removed to norm estimate and Y axis constrains value for RevB2S
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 700 (corresponding to 0.1709g)
 *       Recommended range value: [1 - 2048]
 *       Format: int32_t
 *
 */
#define EDMP_B2S_DEV_NORM_MAX                                   0x170
#define EDMP_B2S_DEV_NORM_MAX_SIZE                              4

/*
 * b2s_sin_limit
 * *       Maximum threshold on absolute value of X axis in b2s position
 *       link to the sinus value of inclination angle on X axis
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 2048 (corresponding to 30Â°)
 *       Recommended range value: [300 - 3000]
 *       Format: int32_t
 *
 */
#define EDMP_B2S_SIN_LIMIT                                      0x174
#define EDMP_B2S_SIN_LIMIT_SIZE                                 4

/*
 * b2s_fast_motion_age_limit
 * *       Time limit between last "Fast motion" and b2s position
 *       Unit: in sample number - ODR dependent
 *       Default value: 20 (corresponding to 400ms at 50Hz)
 *       Format: int32_t
 *
 */
#define EDMP_B2S_FAST_MOTION_AGE_LIMIT                          0x178
#define EDMP_B2S_FAST_MOTION_AGE_LIMIT_SIZE                     4

/*
 * b2s_fast_limit
 * *       Threshold of minimal motion to be detected as "Fast motion"
 *       Unit: no unit, filtered data
 *       Default value: 200
 *       Format: int32_t
 *
 */
#define EDMP_B2S_FAST_LIMIT                                     0x17c
#define EDMP_B2S_FAST_LIMIT_SIZE                                4

/*
 * b2s_fast_motion_time_limit
 * *       Minimum time where the criterion is above the threshold  to be classified as "Fast motion"
 *       Unit: in sample number - ODR dependent
 *       Default value: 4 (corresponding to 80ms at 50Hz)
 *       Format: int32_t
 *
 */
#define EDMP_B2S_FAST_MOTION_TIME_LIMIT                         0x180
#define EDMP_B2S_FAST_MOTION_TIME_LIMIT_SIZE                    4

/*
 * b2s_age_limit
 * *       Minimum time between 2 event b2s
 *       Unit: in sample number - ODR dependent
 *       Default value: 50 (corresponding to 1s at 50Hz)
 *       Format: int32_t
 *
 */
#define EDMP_B2S_AGE_LIMIT                                      0x184
#define EDMP_B2S_AGE_LIMIT_SIZE                                 4

/*
 * b2s_static_limit
 * *       Threshold to determine static phase required after the gesture B2S to validate it
 *       Unit: no unit, filtered data
 *       Default value: 1400
 *       Format: int32_t
 *
 */
#define EDMP_B2S_STATIC_LIMIT                                   0x188
#define EDMP_B2S_STATIC_LIMIT_SIZE                              4

/*
 * b2s_Sin_flat_angle
 * *       Condition to detect the flat position and reject B2S interrupt at return to rest position
 *       Unit in LSB, with 1 LBS = 1g / 2^12
 *       Default value 2048 (corresponding to 30 )
 *       Recommended range value [xxx - xxx]
 *       Format: int32_t
 *
 */
#define EDMP_B2S_SIN_FLAT_ANGLE                                 0x198
#define EDMP_B2S_SIN_FLAT_ANGLE_SIZE                            4

/*
 * b2s_Timer_flat_reject
 * *       A timer to disable flat rejection when age of the last no-flat B2S detection is over the timer
 *       Unit in sample number - ODR dependent
 *       Default value 350 (corresponding to 7s at 50Hz)
 *       Format: int32_t
 *
 */
#define EDMP_B2S_TIMER_FLAT_REJECT                              0x19c
#define EDMP_B2S_TIMER_FLAT_REJECT_SIZE                         4

/*
 * b2s_thr_cos_angle
 * *       RevB2S threshold, condition satisfied when moving away from bring2see orientation position
 *       by more than threshold angle corresponding to the cosinus angle
 *       Unit: cosinus value of angle in q30
 *       Default value: 1057429273 corresponding to 10Â°
 *       Format: int32_t
 *
 */
#define EDMP_B2S_THR_COS_ANGLE                                  0x18c
#define EDMP_B2S_THR_COS_ANGLE_SIZE                             4

/*
 * b2s_revb2s_latency_thr
 * *       Condition of RevB2S should be maintained at least during RevB2sLatencyTh
 *       Unit: in sample number - ODR dependent
 *       Default value: 25 (corresponding to 0.5s at 50Hz)
 *       Format: int32_t
 *
 */
#define EDMP_B2S_REVB2S_LATENCY_THR                             0x190
#define EDMP_B2S_REVB2S_LATENCY_THR_SIZE                        4

/*
 * b2s_revb2s_X_limit
 * *       Condition of RevB2S on X axis value to ensure Rev-B2S when arm point down
 *       Unit: in LSB, with 1 LBS = 1g / 2^12
 *       Default value: 3680 (corresponding to 0.8984g)
 *       Format: int32_t
 *
 */
#define EDMP_B2S_REVB2S_X_LIMIT                                 0x194
#define EDMP_B2S_REVB2S_X_LIMIT_SIZE                            4

/*
 * b2s_l_oneg_value
 * *       Not exposed parameter - recomputed from previous parameter values
 *       Format: uint16_t
 *
 */
#define EDMP_B2S_L_ONEG_VALUE                                   0x16e
#define EDMP_B2S_L_ONEG_VALUE_SIZE                              2

/*
 * b2s_ReductedNormThreshold
 * *       Not exposed parameter - recomputed from previous parameter values
 *       Format: int32_t
 *
 */
#define EDMP_B2S_REDUCTEDNORMTHRESHOLD                          0x1a0
#define EDMP_B2S_REDUCTEDNORMTHRESHOLD_SIZE                     4

/*
 * b2s_LimitInf
 * *       Not exposed parameter - recomputed from previous parameter values
 *       Format: int32_t
 *
 */
#define EDMP_B2S_LIMITINF                                       0x1a4
#define EDMP_B2S_LIMITINF_SIZE                                  4

/*
 * b2s_LimitSup
 * *       Not exposed parameter - recomputed from previous parameter values
 *       Format: int32_t
 *
 */
#define EDMP_B2S_LIMITSUP                                       0x1a8
#define EDMP_B2S_LIMITSUP_SIZE                                  4

/*
 * odr_tilt
 * *       Specify ODR of feature Tilt
 *       Unit: Hertz
 *       Default value: 50
 *       Format: int16_t
 *
 */
#define EDMP_ODR_TILT                                           0xda
#define EDMP_ODR_TILT_SIZE                                      2

/*
 * tilt_wait_time
 * *       Wait time in sample number before triggering the tilt event when the tilt threshold is reached or over pass
 *       Unit: in sample number - ODR dependent
 *       Default value: 200 (corresponding to 4s at 50Hz)
 *       Recommended range value: [25 - 1000]
 *       Format: int16_t
 *
 */
#define EDMP_TILT_WAIT_TIME                                     0x282
#define EDMP_TILT_WAIT_TIME_SIZE                                2

/*
 * tilt_angle_th
 * *       The tilt angle threshold to trig tilt event
 *       Unit: cosinus value of angle in q30
 *       Default value: 879557810 corresponding to 35Â°
 *       Format: int32_t
 *
 */
#define EDMP_TILT_ANGLE_TH                                      0x284
#define EDMP_TILT_ANGLE_TH_SIZE                                 4

/*
 * tilt_reset_en
 * *       Set 1 to reset tilt prior to any further tilt processing on next sensor data
 *       Format: uint8_t
 *
 */
#define EDMP_TILT_RESET_EN                                      0xd9
#define EDMP_TILT_RESET_EN_SIZE                                 1

/*
 * force_apex_odr_update
 * *       Write -1 to force any APEX algorithm ODR update, do not control otherwise.
 *       Format: int32_t
 *
 */
#define EDMP_FORCE_APEX_ODR_UPDATE                              0x80
#define EDMP_FORCE_APEX_ODR_UPDATE_SIZE                         4

/*
 * force_algo_odr_update
 * *       Write -1 to force any APEX algorithm ODR update, do not control otherwise.
 *       Format: int16_t
 *
 */
#define EDMP_FORCE_ALGO_ODR_UPDATE                              0xca
#define EDMP_FORCE_ALGO_ODR_UPDATE_SIZE                         2

/*
 * tap_min_jerk
 * *       The minimal value of jerk to be considered as a tap candidate
 *       * Unit in LSB with 1 LSB = 1g / 2^12 (of the jerk value)
 *       * Default for Tap config: 4608 corresponding to 1.125 g
 *       * Default for Tap on face config: 1400 corresponding to 0.342 g
 *
 */
#define EDMP_TAP_MIN_JERK                                       0x288
#define EDMP_TAP_MIN_JERK_SIZE                                  2

/*
 * tap_tmax
 * *       Time window since the jerk maximum value, used to observe a single-tap, double-tap,
 *       triple-tap or rejection of the tap event.
 *       Unit in sample number, ODR dependent
 *       Default for Tap config: 198 at 400Hz, corresponding to 0.495s
 *       Default for Tap on face config: 800 at 800Hz corresponding to 1s
 *
 */
#define EDMP_TAP_TMAX                                           0x28a
#define EDMP_TAP_TMAX_SIZE                                      2

/*
 * tap_tmin
 * *       Single tap window, sub-window within the TAP_TMAX to detect tap event.
 *       Unit in sample number, ODR dependent
 *       Default for Tap config: 66 at 400Hz, representing 0.1650s
 *       Default for Tap on face config: 110 at 800Hz, representing 0.138s
 *
 */
#define EDMP_TAP_TMIN                                           0x28c
#define EDMP_TAP_TMIN_SIZE                                      1

/*
 * tap_smudge_reject_thr
 * *       Corresponding to the maximum time spent over a threshold before rejecting the tap
 *       candidate, at the end of tap_tmin window, if internal counter of number of samples over
 *       the smudge threshold is below the tap_smudge_reject_th, single-tap is detected.
 *       Unit in sample number, ODR dependent
 *       Default for Tap config: 34 at 400Hz, representing 0.085 s
 *       Default for Tap on face config: 40 at 800Hz, representing 0.05s
 *
 */
#define EDMP_TAP_SMUDGE_REJECT_THR                              0x28d
#define EDMP_TAP_SMUDGE_REJECT_THR_SIZE                         1

/*
 * tap_max_peak_tol
 * *       Maximum peak tolerance is the percentage of pulse amplitude to get the
 *       smudge threshold of rejection
 *       Unit is enum - use range [1 - 4]
 *       Default for Tap config: 2 (corresponding to 25%)
 *       Default for Tap on face config: 2 (corresponding to 25%)
 *
 */
#define EDMP_TAP_MAX_PEAK_TOL                                   0x28e
#define EDMP_TAP_MAX_PEAK_TOL_SIZE                              1

/*
 * tap_tavg
 * *       Energy measurement window size to determine the tap axis associated with the 1st tap
 *       Unit in sample number, ODR dependent
 *       Use value limited to [1 - 2 â€“ 4 - 8]
 *       Default value:
 *       Default for Tap config: 8
 *       Default for Tap on face config: 8 (axis discrimination is not used in this config)
 *
 */
#define EDMP_TAP_TAVG                                           0x28f
#define EDMP_TAP_TAVG_SIZE                                      1

/*
 * tap_odr
 * *       Enum for accelerometer ODR,
 *       Acceptable value 0: 200Hz, 1: 400Hz, 2: 800Hz,
 *       Default for Tap config: 1: 400Hz
 *       Default for Tap on face config: 2: 800Hz
 *
 */
#define EDMP_TAP_ODR                                            0x292
#define EDMP_TAP_ODR_SIZE                                       1

/*
 * tap_max
 * *       Maximal number of tap quantity detected to be valid
 *       Unit is enum
 *       Range is [1 - 2 - 3] correponding to [single, double, triple]
 *       Default for Tap config: 2 (double tap)
 *       Default for Tap on face config: 3 (triple tap)
 *
 */
#define EDMP_TAP_MAX                                            0x290
#define EDMP_TAP_MAX_SIZE                                       1

/*
 * tap_min
 * *       Minimal number of tap quantity detected to be valid
 *       Unit is enum
 *       Range is [1 - 2 - 3] correponding to [single, double, triple]
 *       Default for Tap config: 2 (double tap)
 *       Default for Tap on face config: 2 (double tap)
 *
 */
#define EDMP_TAP_MIN                                            0x291
#define EDMP_TAP_MIN_SIZE                                       1

/*
 * odr_tap_hz
 * *       Specify ODR of feature TAP
 *       Unit: Hertz
 *       Default value: 400
 *       Format: int16_t
 *
 */
#define EDMP_ODR_TAP_HZ                                         0xe8
#define EDMP_ODR_TAP_HZ_SIZE                                    2

/*
 * tap_num
 * *       type of the last reported TAP event:
 *       no tap, 1: single tap, 2: double tap, 3: triple tap
 *
 */
#define EDMP_TAP_NUM                                            0xea
#define EDMP_TAP_NUM_SIZE                                       1

/*
 * tap_axis
 * *       Indicate the axis of the tap in the device frame
 *       0: ax, 1: ay, 2: az
 *
 */
#define EDMP_TAP_AXIS                                           0xeb
#define EDMP_TAP_AXIS_SIZE                                      1

/*
 * tap_dir
 * *       Indicate the direction of the tap in the device frame
 *       0: positive, 1: negative
 *
 */
#define EDMP_TAP_DIR                                            0xec
#define EDMP_TAP_DIR_SIZE                                       1

/*
 * double_tap_timing
 * *       the sample count of second pulse in detection window
 *
 */
#define EDMP_DOUBLE_TAP_TIMING                                  0xed
#define EDMP_DOUBLE_TAP_TIMING_SIZE                             1

/*
 * triple_tap_timing
 * *       the sample count of third pulse in detection window
 *
 */
#define EDMP_TRIPLE_TAP_TIMING                                  0xee
#define EDMP_TRIPLE_TAP_TIMING_SIZE                             1

/*
 * gyro_x_str_ft
 * *       Trimmed response for gyro X axis
 *
 */
#define EDMP_GYRO_X_STR_FT                                      0x700
#define EDMP_GYRO_X_STR_FT_SIZE                                 2

/*
 * gyro_y_str_ft
 * *       Trimmed response for gyro Y axis
 *
 */
#define EDMP_GYRO_Y_STR_FT                                      0x702
#define EDMP_GYRO_Y_STR_FT_SIZE                                 2

/*
 * gyro_z_str_ft
 * *       Trimmed response for gyro Z axis
 *
 */
#define EDMP_GYRO_Z_STR_FT                                      0x704
#define EDMP_GYRO_Z_STR_FT_SIZE                                 2

/*
 * accel_x_str_ft
 * *       Trimmed response for accel X axis
 *
 */
#define EDMP_ACCEL_X_STR_FT                                     0x706
#define EDMP_ACCEL_X_STR_FT_SIZE                                2

/*
 * accel_y_str_ft
 * *       Trimmed response for accel Y axis
 *
 */
#define EDMP_ACCEL_Y_STR_FT                                     0x708
#define EDMP_ACCEL_Y_STR_FT_SIZE                                2

/*
 * accel_z_str_ft
 * *       Trimmed response for accel Y axis
 *
 */
#define EDMP_ACCEL_Z_STR_FT                                     0x70a
#define EDMP_ACCEL_Z_STR_FT_SIZE                                2

#ifdef __cplusplus
}
#endif

#endif /* __INV_IMU_EDMP_MEMMAP_H__ */
