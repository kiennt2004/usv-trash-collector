#ifndef INC_USV_CORE_H_
#define INC_USV_CORE_H_

#include "main.h"
#include "usv_motor_math.h"

/* Dat = 1U khi can xuat SCALED_IMU (10 Hz) de calib la ban; dat = 0U khi chay thuc te */
#define ENABLE_MAG_CALIB_TX      0U

/* Dong co RS-390 + BTS7960 (TIM1 16 kHz PSC=0 ARR=10499, pin 2S 7.4V) */
#define MOTOR_MAX_DUTY_SCALE     USV_MOTOR_MAX_DUTY_SCALE
#define MOTOR_DEADBAND           USV_MOTOR_DEADBAND
#define MOTOR_MIN_DUTY           USV_MOTOR_MIN_DUTY
#define MOTOR_SLEW_PER_20MS      USV_MOTOR_SLEW_PER_20MS

/*
 * CANH BAO PHAN CUNG (Arducam B0283 - Servo GH-S37D):
 *   Dien ap hoat dong cua GH-S37D la 3.6 - 4.8 V DC.
 *   Bat buoc do Buck U7 (XL4015 #2) dat 4.70 - 4.80 V truoc khi cam servo!
 */

/* Co xoay camera Arducam B0283 180 deg (1500 us = 0 deg, 500..2500 us = +/-90 deg) */
#define SERVO_CENTER_US          USV_SERVO_CENTER_US
#define SERVO_MIN_US             USV_SERVO_MIN_US
#define SERVO_MAX_US             USV_SERVO_MAX_US
#define SERVO_SLEW_US_PER_20MS   USV_SERVO_SLEW_US_PER_20MS

/* Watchdog mat tin hieu MAVLink tu Raspberry Pi 5 */
#define WATCHDOG_TIMEOUT_MS      300U

void USV_CoreTask_Run(void);

#endif /* INC_USV_CORE_H_ */
