#include "usv_motor_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TEST_TIM1_ARR 10499U /* 16 kHz tai 168 MHz (PSC=0, ARR=10499) */

static void assert_no_shoot_through(const USV_ActuatorOut_t *out) {
    assert(!(out->pwm_l_fwd > 0U && out->pwm_l_rev > 0U));
    assert(!(out->pwm_r_fwd > 0U && out->pwm_r_rev > 0U));
}

int main(void) {
    USV_ActuatorState_t st = {0.0f, 0.0f, USV_SERVO_CENTER_US};
    USV_ActuatorOut_t out = {0};

    /* 1. DISARMED -> PE7 = 0, 4 PWM = 0 */
    USV_Actuator_Step50Hz(0U, 1.0f, 0.5f, 2000U, TEST_TIM1_ARR, &st, &out);
    assert(out.pe7_enable == 0U);
    assert(out.pwm_l_fwd == 0U && out.pwm_l_rev == 0U);
    assert(out.pwm_r_fwd == 0U && out.pwm_r_rev == 0U);
    assert(st.out_left == 0.0f && st.out_right == 0.0f);
    printf("[PASS 1] DISARMED cat cung PE7=0 va 4 PWM=0.\n");

    /* 2. Ramp 0.0 -> +1.0 mat dung 20 tick (400 ms) */
    for (int t = 1; t <= 20; t++) {
        USV_Actuator_Step50Hz(1U, 1.0f, 0.0f, USV_SERVO_CENTER_US, TEST_TIM1_ARR, &st, &out);
        assert_no_shoot_through(&out);
        assert(out.pe7_enable == 1U);
        if (t == 1 || t == 10 || t == 20) {
            printf("  [RAMP 0->+1] tick=%2d (%3dms): out_L=%.2f pwm_fwd=%u pwm_rev=%u\n",
                   t, t * 20, st.out_left, out.pwm_l_fwd, out.pwm_l_rev);
        }
    }
    assert(fabsf(st.out_left - 1.0f) < 1e-5f);
    assert(out.pwm_l_fwd == (uint32_t)(0.98f * (float)TEST_TIM1_ARR));
    printf("[PASS 2] Ramp 0.0 -> +1.0 dat tran 0.98f sau dung 20 tick (400 ms).\n");

    /* 3. Dao chieu dot ngot +1.0 -> -1.0 mat dung 40 tick (800 ms) qua 0.0 */
    printf("  [LOG DAO CHIEU +1.0 -> -1.0]:\n");
    for (int t = 1; t <= 40; t++) {
        USV_Actuator_Step50Hz(1U, -1.0f, 0.0f, USV_SERVO_CENTER_US, TEST_TIM1_ARR, &st, &out);
        assert_no_shoot_through(&out);
        if (t == 1 || (t >= 18 && t <= 22) || t == 40) {
            printf("    tick=%2d (%3dms): out_L=%+6.2f | pwm_fwd=%5u | pwm_rev=%5u\n",
                   t, t * 20, st.out_left, out.pwm_l_fwd, out.pwm_l_rev);
        }
        if (t == 20) {
            assert(fabsf(st.out_left) < 1e-5f);
            assert(out.pwm_l_fwd == 0U && out.pwm_l_rev == 0U);
        }
    }
    assert(fabsf(st.out_left + 1.0f) < 1e-5f);
    printf("[PASS 3] Dao chieu +1.0 -> -1.0 qua 0.0 dung 40 tick (800 ms), 0 xung chong cheo.\n");

    /* 4. Tron vi sai chong bao hoa (fwd=0.8, turn=0.6 -> L=1.0, R=0.142857) + NaN/Inf + Re-arm */
    float mix_l = 0.0f, mix_r = 0.0f;
    USV_MixDiff(0.8f, 0.6f, &mix_l, &mix_r);
    assert(fabsf(mix_l - 1.0f) < 1e-5f);
    assert(fabsf(mix_r - (0.2f / 1.4f)) < 1e-5f);

    USV_MixDiff(NAN, INFINITY, &mix_l, &mix_r);
    assert(mix_l == 0.0f && mix_r == 0.0f);

    /* Re-arm (0 -> 1 khi fwd=1.0) phai ramp tu 0.05 */
    USV_Actuator_Step50Hz(0U, 1.0f, 0.0f, USV_SERVO_CENTER_US, TEST_TIM1_ARR, &st, &out);
    assert(st.out_left == 0.0f && out.pe7_enable == 0U);
    USV_Actuator_Step50Hz(1U, 1.0f, 0.0f, USV_SERVO_CENTER_US, TEST_TIM1_ARR, &st, &out);
    assert(fabsf(st.out_left - 0.05f) < 1e-5f);
    printf("[PASS 4] MixDiff (1.0, %.3f), chan NaN/Inf=0.0, re-arm ramp tu %.2f.\n",
           0.2f / 1.4f, st.out_left);

    /* 5. Servo B0283 +/-120 deg -> [556, 2444] us & slew 20 us/20ms */
    assert(USV_ClampServoUs(1500 + 1333) == 2444U);
    assert(USV_ClampServoUs(1500 - 1333) == 556U);
    st.cur_servo_us = 1500U;
    USV_Actuator_Step50Hz(1U, 0.0f, 0.0f, 2444U, TEST_TIM1_ARR, &st, &out);
    assert(out.servo_us == 1520U);
    printf("[PASS 5] Servo B0283 kep [556, 2444] us, slew 20 us/tick (90 deg/s).\n");

    printf("\nTONG KET HOST TEST C (GCC): 5/5 PASS\n");
    return 0;
}
