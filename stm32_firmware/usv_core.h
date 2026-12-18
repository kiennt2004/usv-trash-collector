#ifndef INC_USV_CORE_H_
#define INC_USV_CORE_H_

#include "main.h"

/* Dat = 1U khi can xuat SCALED_IMU (10 Hz) de calib la ban; dat = 0U khi chay thuc te */
#define ENABLE_MAG_CALIB_TX      0U

/* Dong co RS-390 + BTS7960 (pin 2S 7.4V; giam MAX ve 0.65f neu dung pin 3S 12V) */
#define MOTOR_MAX_DUTY_SCALE     0.98f
#define MOTOR_DEADBAND           0.04f
#define MOTOR_MIN_DUTY           0.14f  /* San PWM thang ma sat tinh chan vit duoi nuoc (0.12..0.18) */
#define MOTOR_SLEW_PER_20MS      0.08f

/*
 * CANH BAO PHAN CUNG (Arducam B0283 - Servo GH-S37D):
 *   Dien ap hoat dong cua GH-S37D la 3.6 - 4.8 V DC.
 *   Bat buoc do Buck U7 (XL4015 #2) dat 4.70 - 4.80 V truoc khi cam servo!
 */

/* Co xoay camera Arducam B0283 180 deg (1500 us = 0 deg, 500..2500 us = +/-90 deg) */
#define SERVO_CENTER_US          1500U
#define SERVO_MIN_US             556U   /* Gioi han an toan -85 deg bao ve cap FFC 500mm */
#define SERVO_MAX_US             2444U  /* Gioi han an toan +85 deg */
#define SERVO_SLEW_US_PER_20MS   20U    /* 90.0 deg/s tai 50 Hz (1000 us / 90 deg) */

/* Watchdog mat tin hieu MAVLink tu Raspberry Pi 5 */
#define WATCHDOG_TIMEOUT_MS      300U

void USV_CoreTask_Run(void);

#endif /* INC_USV_CORE_H_ */
