#include "usv_motor_math.h"
#include <math.h>

float USV_SanitizeFinite(float val) {
    return isfinite(val) ? val : 0.0f;
}

uint16_t USV_ClampServoUs(int32_t us) {
    if (us < (int32_t)USV_SERVO_MIN_US) return USV_SERVO_MIN_US;
    if (us > (int32_t)USV_SERVO_MAX_US) return USV_SERVO_MAX_US;
    return (uint16_t)us;
}

uint16_t USV_SlewServoUs(uint16_t current, uint16_t target) {
    int32_t diff = (int32_t)target - (int32_t)current;
    if (diff >  (int32_t)USV_SERVO_SLEW_US_PER_20MS) {
        return (uint16_t)(current + USV_SERVO_SLEW_US_PER_20MS);
    }
    if (diff < -(int32_t)USV_SERVO_SLEW_US_PER_20MS) {
        return (uint16_t)(current - USV_SERVO_SLEW_US_PER_20MS);
    }
    return target;
}

void USV_MixDiff(float fwd, float turn, float *out_l, float *out_r) {
    float f = USV_SanitizeFinite(fwd);
    float t = USV_SanitizeFinite(turn);

    if (f >  1.0f) f =  1.0f;
    if (f < -1.0f) f = -1.0f;
    if (t >  1.0f) t =  1.0f;
    if (t < -1.0f) t = -1.0f;

    float tl = f + t;
    float tr = f - t;
    float norm = fmaxf(1.0f, fmaxf(fabsf(tl), fabsf(tr)));
    *out_l = tl / norm;
    *out_r = tr / norm;
}

float USV_StepRamp(float current, float target, float max_step) {
    float diff = USV_SanitizeFinite(target) - USV_SanitizeFinite(current);
    if (diff >  max_step) return current + max_step;
    if (diff < -max_step) return current - max_step;
    return target;
}

void USV_NormToPwmPair(float norm, uint32_t arr, uint32_t *duty_fwd, uint32_t *duty_rev) {
    float n = USV_SanitizeFinite(norm);
    if (n >  1.0f) n =  1.0f;
    if (n < -1.0f) n = -1.0f;

    float mag = fabsf(n);
    if (mag <= USV_MOTOR_DEADBAND || arr == 0U) {
        *duty_fwd = 0U;
        *duty_rev = 0U;
        return;
    }

    float scaled = (mag - USV_MOTOR_DEADBAND) / (1.0f - USV_MOTOR_DEADBAND);
    float duty_f = USV_MOTOR_MIN_DUTY + scaled * (USV_MOTOR_MAX_DUTY_SCALE - USV_MOTOR_MIN_DUTY);

    uint32_t duty = (uint32_t)(duty_f * (float)arr);
    if (duty > arr) duty = arr;

    if (n > 0.0f) {
        *duty_rev = 0U;
        *duty_fwd = duty;
    } else {
        *duty_fwd = 0U;
        *duty_rev = duty;
    }
}

void USV_Actuator_Step50Hz(
    uint8_t armed,
    float fwd,
    float turn,
    uint16_t target_servo_us,
    uint32_t tim1_arr,
    USV_ActuatorState_t *state,
    USV_ActuatorOut_t *out
) {
    uint16_t clamped_servo = USV_ClampServoUs((int32_t)target_servo_us);

    if (!armed) {
        state->out_left  = 0.0f;
        state->out_right = 0.0f;
        state->cur_servo_us = USV_SlewServoUs(state->cur_servo_us, USV_SERVO_CENTER_US);
        out->pe7_enable  = 0U;
        out->pwm_l_fwd   = 0U;
        out->pwm_l_rev   = 0U;
        out->pwm_r_fwd   = 0U;
        out->pwm_r_rev   = 0U;
        out->servo_us    = state->cur_servo_us;
        return;
    }

    float target_l = 0.0f;
    float target_r = 0.0f;
    USV_MixDiff(fwd, turn, &target_l, &target_r);

    state->out_left  = USV_StepRamp(state->out_left,  target_l, USV_MOTOR_SLEW_PER_20MS);
    state->out_right = USV_StepRamp(state->out_right, target_r, USV_MOTOR_SLEW_PER_20MS);
    state->cur_servo_us = USV_SlewServoUs(state->cur_servo_us, clamped_servo);

    out->pe7_enable = 1U;
    USV_NormToPwmPair(state->out_left,  tim1_arr, &out->pwm_l_fwd, &out->pwm_l_rev);
    USV_NormToPwmPair(state->out_right, tim1_arr, &out->pwm_r_fwd, &out->pwm_r_rev);
    out->servo_us = state->cur_servo_us;
}
