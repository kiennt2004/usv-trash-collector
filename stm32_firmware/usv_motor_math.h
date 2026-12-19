#ifndef INC_USV_MOTOR_MATH_H_
#define INC_USV_MOTOR_MATH_H_

#include <stdint.h>

/* Gioi han dong co RS-390 + BTS7960 (16 kHz TIM1, pin 2S 7.4V) */
#define USV_MOTOR_MAX_DUTY_SCALE   0.98f
#define USV_MOTOR_DEADBAND         0.04f
#define USV_MOTOR_MIN_DUTY         0.14f
#define USV_MOTOR_SLEW_PER_20MS    0.05f

/* Co xoay camera Arducam B0283 180 deg (1500 us = 0 deg, 500..2500 us = +/-90 deg) */
#define USV_SERVO_CENTER_US        1500U
#define USV_SERVO_MIN_US           556U   /* -85 deg an toan cho cap FFC 500mm */
#define USV_SERVO_MAX_US           2444U  /* +85 deg */
#define USV_SERVO_SLEW_US_PER_20MS 20U    /* 90.0 deg/s tai 50 Hz */

typedef struct {
    float    out_left;
    float    out_right;
    uint16_t cur_servo_us;
} USV_ActuatorState_t;

typedef struct {
    uint8_t  pe7_enable;
    uint32_t pwm_l_fwd;
    uint32_t pwm_l_rev;
    uint32_t pwm_r_fwd;
    uint32_t pwm_r_rev;
    uint16_t servo_us;
} USV_ActuatorOut_t;

float USV_SanitizeFinite(float val);
uint16_t USV_ClampServoUs(int32_t us);
uint16_t USV_SlewServoUs(uint16_t current, uint16_t target);
void USV_MixDiff(float fwd, float turn, float *out_l, float *out_r);
float USV_StepRamp(float current, float target, float max_step);
void USV_NormToPwmPair(float norm, uint32_t arr, uint32_t *duty_fwd, uint32_t *duty_rev);

void USV_Actuator_Step50Hz(
    uint8_t armed,
    float fwd,
    float turn,
    uint16_t target_servo_us,
    uint32_t tim1_arr,
    USV_ActuatorState_t *state,
    USV_ActuatorOut_t *out
);

#endif /* INC_USV_MOTOR_MATH_H_ */
