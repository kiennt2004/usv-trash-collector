#include "usv_core.h"
#include "gy85.h"
#include "cmsis_os.h"
#include "mavlink/common/mavlink.h"
#include <math.h>
#include <string.h>

extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim3;
extern I2C_HandleTypeDef  hi2c1;
extern IWDG_HandleTypeDef hiwdg;

#define RX_DMA_BUF_SIZE   256U
#define RX_RING_SIZE      512U
#define RX_RING_MASK      (RX_RING_SIZE - 1U)

static uint8_t           rx_dma_buf[RX_DMA_BUF_SIZE];
static volatile uint16_t rx_old_pos = 0U;
static uint8_t           rx_ring_buf[RX_RING_SIZE];
static volatile uint16_t rx_ring_head = 0U;
static volatile uint16_t rx_ring_tail = 0U;
static uint8_t           tx_dma_buf[MAVLINK_MAX_PACKET_LEN];

typedef struct {
    float    fwd;
    float    turn;
    uint16_t servo_target_us;
    uint8_t  arm_req;
    uint8_t  has_rx;
    uint32_t last_rx_ms;
} USV_Cmd_t;

static USV_Cmd_t         g_cmd = {0.0f, 0.0f, SERVO_CENTER_US, 0U, 0U, 0U};
static volatile uint32_t g_uart_err_cnt = 0U;
static GY85_Handle_t     g_imu;

static inline void ring_push_isr(uint8_t byte) {
    uint16_t next = (uint16_t)((rx_ring_head + 1U) & RX_RING_MASK);
    if (next != rx_ring_tail) {
        rx_ring_buf[rx_ring_head] = byte;
        __DMB();
        rx_ring_head = next;
    }
}

static inline uint8_t ring_pop_task(uint8_t *byte) {
    if (rx_ring_tail == rx_ring_head) return 0U;
    *byte = rx_ring_buf[rx_ring_tail];
    __DMB();
    rx_ring_tail = (uint16_t)((rx_ring_tail + 1U) & RX_RING_MASK);
    return 1U;
}

static void uart2_start_rx_dma(void) {
    rx_old_pos = 0U;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buf, RX_DMA_BUF_SIZE);
    if (huart2.hdmarx != NULL) {
        __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        g_uart_err_cnt++;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        HAL_UART_AbortReceive(huart);
        uart2_start_rx_dma();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART2 && Size != rx_old_pos) {
        if (Size > rx_old_pos) {
            for (uint16_t i = rx_old_pos; i < Size; i++) ring_push_isr(rx_dma_buf[i]);
        } else {
            for (uint16_t i = rx_old_pos; i < RX_DMA_BUF_SIZE; i++) ring_push_isr(rx_dma_buf[i]);
            for (uint16_t i = 0U; i < Size; i++) ring_push_isr(rx_dma_buf[i]);
        }
        rx_old_pos = (Size >= RX_DMA_BUF_SIZE) ? 0U : Size;
    }
}

static uint16_t clamp_servo_us(int32_t us) {
    if (us < (int32_t)SERVO_MIN_US) return SERVO_MIN_US;
    if (us > (int32_t)SERVO_MAX_US) return SERVO_MAX_US;
    return (uint16_t)us;
}

static uint16_t slew_servo_us(uint16_t current, uint16_t target) {
    int32_t diff = (int32_t)target - (int32_t)current;
    if (diff >  (int32_t)SERVO_SLEW_US_PER_20MS) return (uint16_t)(current + SERVO_SLEW_US_PER_20MS);
    if (diff < -(int32_t)SERVO_SLEW_US_PER_20MS) return (uint16_t)(current - SERVO_SLEW_US_PER_20MS);
    return target;
}

static float apply_slew(float current, float target, float max_step) {
    float diff = target - current;
    if (diff >  max_step) return current + max_step;
    if (diff < -max_step) return current - max_step;
    return target;
}

static void bts7960_set(uint32_t ch_fwd, uint32_t ch_rev, float norm) {
    if (norm >  1.0f) norm =  1.0f;
    if (norm < -1.0f) norm = -1.0f;

    float mag = fabsf(norm);
    if (mag <= MOTOR_DEADBAND) {
        __HAL_TIM_SET_COMPARE(&htim1, ch_fwd, 0U);
        __HAL_TIM_SET_COMPARE(&htim1, ch_rev, 0U);
        return;
    }

    float scaled = (mag - MOTOR_DEADBAND) / (1.0f - MOTOR_DEADBAND);
    float duty_f = MOTOR_MIN_DUTY + scaled * (MOTOR_MAX_DUTY_SCALE - MOTOR_MIN_DUTY);

    uint32_t max_arr = htim1.Instance->ARR;
    uint32_t duty = (uint32_t)(duty_f * (float)max_arr);
    if (duty > max_arr) duty = max_arr;

    if (norm > 0.0f) {
        __HAL_TIM_SET_COMPARE(&htim1, ch_rev, 0U);
        __HAL_TIM_SET_COMPARE(&htim1, ch_fwd, duty);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, ch_fwd, 0U);
        __HAL_TIM_SET_COMPARE(&htim1, ch_rev, duty);
    }
}

static void mavlink_drain_rx(void) {
    static mavlink_message_t rx_msg;
    static mavlink_status_t  rx_status;
    uint8_t byte = 0U;

    while (ring_pop_task(&byte)) {
        if (mavlink_parse_char(MAVLINK_COMM_0, byte, &rx_msg, &rx_status)) {
            if (rx_msg.msgid == MAVLINK_MSG_ID_MANUAL_CONTROL) {
                mavlink_manual_control_t mc;
                mavlink_msg_manual_control_decode(&rx_msg, &mc);

                int16_t x = mc.x;
                int16_t r = mc.r;
                int16_t y = mc.y;
                if (x >  1000) x =  1000;
                if (x < -1000) x = -1000;
                if (r >  1000) r =  1000;
                if (r < -1000) r = -1000;
                if (y >  1000) y =  1000;
                if (y < -1000) y = -1000;

                g_cmd.fwd             = (float)x / 1000.0f;
                g_cmd.turn            = (float)r / 1000.0f;
                g_cmd.servo_target_us = clamp_servo_us(1500 + (int32_t)y);
                g_cmd.arm_req         = (uint8_t)(mc.buttons & 0x0001U);
                g_cmd.has_rx          = 1U;
                g_cmd.last_rx_ms      = HAL_GetTick();
            }
        }
    }
}

static void mavlink_send_dma(const mavlink_message_t *msg) {
    uint8_t retry = 6U;
    while (huart2.gState != HAL_UART_STATE_READY && retry--) {
        osDelay(1);
    }
    if (huart2.gState == HAL_UART_STATE_READY) {
        uint16_t len = mavlink_msg_to_send_buffer(tx_dma_buf, msg);
        HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, len);
    }
}

void USV_CoreTask_Run(void) {
    HAL_GPIO_WritePin(BTS_EN_GPIO_Port, BTS_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AUDIO_RST_GPIO_Port, AUDIO_RST_Pin, GPIO_PIN_RESET);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);

    bts7960_set(TIM_CHANNEL_1, TIM_CHANNEL_2, 0.0f);
    bts7960_set(TIM_CHANNEL_3, TIM_CHANNEL_4, 0.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, SERVO_CENTER_US);

    uart2_start_rx_dma();
    osDelay(250);
    HAL_IWDG_Refresh(&hiwdg);

    if (GY85_Init(&hi2c1, &g_imu) == HAL_OK) {
        GY85_CalibrateGyro(&hi2c1, &g_imu, 150U, &hiwdg);
    }

    float out_left     = 0.0f;
    float out_right    = 0.0f;
    uint16_t cur_servo = SERVO_CENTER_US;
    uint8_t i2c_err_streak = 0U;
    uint8_t cycle_idx  = 0U;
    mavlink_message_t tx_msg;

    uint32_t tick = osKernelGetTickCount();
    for (;;) {
        uint32_t now = HAL_GetTick();

        mavlink_drain_rx();

        uint8_t link_ok = (g_cmd.has_rx && ((now - g_cmd.last_rx_ms) <= WATCHDOG_TIMEOUT_MS)) ? 1U : 0U;
        uint8_t armed   = (link_ok && g_cmd.arm_req) ? 1U : 0U;

        if (armed) {
            HAL_GPIO_WritePin(BTS_EN_GPIO_Port, BTS_EN_Pin, GPIO_PIN_SET);

            float target_l = g_cmd.fwd + g_cmd.turn;
            float target_r = g_cmd.fwd - g_cmd.turn;
            float norm = fmaxf(1.0f, fmaxf(fabsf(target_l), fabsf(target_r)));
            target_l /= norm;
            target_r /= norm;

            out_left  = apply_slew(out_left,  target_l, MOTOR_SLEW_PER_20MS);
            out_right = apply_slew(out_right, target_r, MOTOR_SLEW_PER_20MS);

            bts7960_set(TIM_CHANNEL_1, TIM_CHANNEL_2, out_left);
            bts7960_set(TIM_CHANNEL_3, TIM_CHANNEL_4, out_right);
            cur_servo = slew_servo_us(cur_servo, g_cmd.servo_target_us);
        } else {
            out_left  = 0.0f;
            out_right = 0.0f;
            bts7960_set(TIM_CHANNEL_1, TIM_CHANNEL_2, 0.0f);
            bts7960_set(TIM_CHANNEL_3, TIM_CHANNEL_4, 0.0f);
            HAL_GPIO_WritePin(BTS_EN_GPIO_Port, BTS_EN_Pin, GPIO_PIN_RESET);
            cur_servo = slew_servo_us(cur_servo, SERVO_CENTER_US);
        }
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, cur_servo);

        if (g_imu.status_mask == GY85_OK_ALL) {
            if (GY85_Update(&hi2c1, &g_imu) == HAL_OK) {
                i2c_err_streak = 0U;

                mavlink_attitude_t att = {0};
                att.time_boot_ms = now;
                att.roll         = g_imu.roll;
                att.pitch        = g_imu.pitch;
                att.yaw          = g_imu.yaw;
                att.rollspeed    = g_imu.gx;
                att.pitchspeed   = g_imu.gy;
                att.yawspeed     = g_imu.gz;
                mavlink_msg_attitude_encode(1U, MAV_COMP_ID_AUTOPILOT1, &tx_msg, &att);
                mavlink_send_dma(&tx_msg);

#if ENABLE_MAG_CALIB_TX
                if ((cycle_idx % 5U) == 2U) {
                    mavlink_scaled_imu_t simu = {0};
                    simu.time_boot_ms = now;
                    simu.xacc  = (int16_t)(g_imu.ax * 101.97f);
                    simu.yacc  = (int16_t)(g_imu.ay * 101.97f);
                    simu.zacc  = (int16_t)(g_imu.az * 101.97f);
                    simu.xgyro = (int16_t)(g_imu.gx * 1000.0f);
                    simu.ygyro = (int16_t)(g_imu.gy * 1000.0f);
                    simu.zgyro = (int16_t)(g_imu.gz * 1000.0f);
                    simu.xmag  = g_imu.raw_mx;
                    simu.ymag  = g_imu.raw_my;
                    simu.zmag  = g_imu.raw_mz;
                    mavlink_msg_scaled_imu_encode(1U, MAV_COMP_ID_AUTOPILOT1, &tx_msg, &simu);
                    mavlink_send_dma(&tx_msg);
                }
#endif
            } else if ((++i2c_err_streak) >= 5U) {
                i2c_err_streak = 0U;
                GY85_I2C_BusRecover(&hi2c1);
                GY85_Init(&hi2c1, &g_imu);
            }
        } else if (cycle_idx == 25U) {
            GY85_I2C_BusRecover(&hi2c1);
            if (GY85_Init(&hi2c1, &g_imu) == HAL_OK) {
                if (!g_imu.gyro_calibrated && !armed) {
                    bts7960_set(TIM_CHANNEL_1, TIM_CHANNEL_2, 0.0f);
                    bts7960_set(TIM_CHANNEL_3, TIM_CHANNEL_4, 0.0f);
                    HAL_GPIO_WritePin(BTS_EN_GPIO_Port, BTS_EN_Pin, GPIO_PIN_RESET);
                    GY85_CalibrateGyro(&hi2c1, &g_imu, 150U, &hiwdg);
                    tick = osKernelGetTickCount();
                }
            }
        }

        if (cycle_idx == 0U) {
            HAL_GPIO_TogglePin(LED_STAT_GPIO_Port, LED_STAT_Pin);

            uint32_t diag = ((uint32_t)g_imu.status_mask & 0x07U)
                          | ((uint32_t)armed << 4)
                          | (((uint32_t)g_uart_err_cnt & 0xFFU) << 8)
                          | (((uint32_t)g_imu.mag_type & 0x03U) << 16);

            mavlink_heartbeat_t hb = {0};
            hb.type          = MAV_TYPE_SURFACE_BOAT;
            hb.autopilot     = MAV_AUTOPILOT_GENERIC;
            hb.base_mode     = armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0U;
            hb.custom_mode   = diag;
            hb.system_status = (g_imu.status_mask == GY85_OK_ALL) ? MAV_STATE_ACTIVE : MAV_STATE_CRITICAL;
            mavlink_msg_heartbeat_encode(1U, MAV_COMP_ID_AUTOPILOT1, &tx_msg, &hb);
            mavlink_send_dma(&tx_msg);
        }

        HAL_IWDG_Refresh(&hiwdg);

        cycle_idx = (uint8_t)((cycle_idx + 1U) % 50U);
        tick += 20U;
        osDelayUntil(tick);
    }
}
