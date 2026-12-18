/**
 * @file    usv_stm32_mavlink.c
 * @brief   Firmware tầng thấp FreeRTOS + MAVLink 2 cho STM32F407VET6 (USV 0.55 x 0.32 m).
 *
 * Phần cứng tương ứng:
 *   - USART2 (PA2 TX / PA3 RX, 460800 bps, DMA Circular RX + Normal TX): MAVLink 2 <-> Pi 5
 *   - TIM1 (10 kHz, ARR = 16799 @ 168 MHz): CH1/CH2 (PA8/PA9) Motor Trái, CH3/CH4 (PA10/PA11) Motor Phải
 *     (VCC logic 2 mạch BTS7960 cấp 3.3V để khớp mức logic STM32)
 *   - PE0: Enable R_EN + L_EN cho cả 2 cầu H BTS7960 (trở kéo xuống 10 kOhm ra GND)
 *   - PE2: Relay 4 kênh chuyển giữa tay cầm RC gốc (LOW) và Tự hành (HIGH)
 *   - TIM3_CH3 (PB0, 50 Hz, 1 tick = 1 us, ARR = 19999): Servo DS3218 270°
 *   - I2C1 (PB6 SCL / PB7 SDA, nguồn 3.3V): MPU6050 (0x68) + QMC5883L (0x0D)
 *
 * Quy ước trục tọa độ: REP-103 FLU (+X mũi tàu, +Y mạn trái, +Z lên, +Yaw rẽ TRÁI CCW).
 */

#include "usv_stm32_mavlink.h"
#include "cmsis_os.h"
#include "mavlink/common/mavlink.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim3;
extern I2C_HandleTypeDef  hi2c1;

#define RX_DMA_BUF_SIZE     512U
#define TX_DMA_BUF_SIZE     280U
#define WATCHDOG_MS         350U
#define SLEW_STEP_PER_20MS  0.08f /* 0 -> 100% trong 0.25 s, tránh sụt áp pin 2S */
#define RAD_PER_DEG         0.017453292519943295f

#define MPU6050_ADDR        (0x68U << 1)
#define QMC5883L_ADDR       (0x0DU << 1)

static uint8_t  dma_rx_buf[RX_DMA_BUF_SIZE];
static uint8_t  dma_tx_buf[TX_DMA_BUF_SIZE];
static uint16_t dma_old_pos = 0U;

static mavlink_message_t rx_msg;
static mavlink_status_t  rx_status;

static float    cmd_fwd    = 0.0f;
static float    cmd_turn   = 0.0f;
static float    cmd_pan    = 0.0f;
static bool     cmd_auto   = false;
static bool     has_rx     = false;
static uint32_t last_rx_ms = 0U;

static float cur_left  = 0.0f;
static float cur_right = 0.0f;

static UsvCompassCalib g_calib = {0.0f, 0.0f, 0.0f, -0.028f};

void Usv_SetCompassCalib(const UsvCompassCalib *calib) {
    if (calib != NULL) {
        g_calib = *calib;
    }
}

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float slew_step(float cur, float tgt, float max_step) {
    float d = tgt - cur;
    if (d >  max_step) return cur + max_step;
    if (d < -max_step) return cur - max_step;
    return tgt;
}

/* ==================== 1. ĐIỀU KHIỂN CẦU H BTS7960 & SERVO ==================== */

static void set_bts7960_pair(TIM_HandleTypeDef *htim, uint32_t ch_fwd, uint32_t ch_rev, float val) {
    val = clampf(val, -1.0f, 1.0f);
    uint32_t duty = (uint32_t)(fabsf(val) * (float)(htim->Instance->ARR));

    if (val > 0.02f) {
        __HAL_TIM_SET_COMPARE(htim, ch_rev, 0U);
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, duty);
    } else if (val < -0.02f) {
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, 0U);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, duty);
    } else {
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, 0U);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, 0U);
    }
}

static void set_pan_servo_norm(float norm_pan) {
    norm_pan = clampf(norm_pan, -1.0f, 1.0f);
    uint32_t pulse_us = (uint32_t)(1500.0f + norm_pan * 1000.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pulse_us);
}

static void process_mavlink_byte(uint8_t byte) {
    if (mavlink_parse_char(MAVLINK_COMM_0, byte, &rx_msg, &rx_status)) {
        if (rx_msg.msgid == MAVLINK_MSG_ID_MANUAL_CONTROL) {
            mavlink_manual_control_t mc;
            mavlink_msg_manual_control_decode(&rx_msg, &mc);
            cmd_fwd    = clampf((float)mc.x / 1000.0f, -1.0f, 1.0f);
            cmd_turn   = clampf((float)mc.r / 1000.0f, -1.0f, 1.0f);
            cmd_pan    = clampf((float)mc.y / 1000.0f, -1.0f, 1.0f);
            cmd_auto   = (mc.buttons & 0x0001U) != 0U;
            has_rx     = true;
            last_rx_ms = HAL_GetTick();
        }
    }
}

static void drain_uart2_dma(void) {
    uint16_t pos = (uint16_t)(RX_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx));
    if (pos == RX_DMA_BUF_SIZE) pos = 0U;
    while (dma_old_pos != pos) {
        process_mavlink_byte(dma_rx_buf[dma_old_pos]);
        dma_old_pos++;
        if (dma_old_pos >= RX_DMA_BUF_SIZE) dma_old_pos = 0U;
    }
}

/* Tự khôi phục DMA RX khi nhiễu cổ góp motor chổi than RS-390 gây Overrun/Framing Error */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        dma_old_pos = 0U;
        HAL_UART_Receive_DMA(&huart2, dma_rx_buf, RX_DMA_BUF_SIZE);
    }
}

void MotorControlTask(void *argument) {
    (void)argument;

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET); // Khởi động: KHÓA cầu H
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_RESET); // Khởi động: Relay về RC gốc
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    set_pan_servo_norm(0.0f);

    dma_old_pos = 0U;
    HAL_UART_Receive_DMA(&huart2, dma_rx_buf, RX_DMA_BUF_SIZE);

    for (;;) {
        drain_uart2_dma();
        uint32_t now = HAL_GetTick();
        bool link_ok = has_rx && ((now - last_rx_ms) <= WATCHDOG_MS);

        if (!link_ok) {
            cur_left  = 0.0f;
            cur_right = 0.0f;
            set_bts7960_pair(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, 0.0f);
            set_bts7960_pair(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, 0.0f);
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_RESET);
        } else {
            /* Chuẩn REP-103 FLU: +cmd_turn (rẽ TRÁI) -> Motor Phải mạnh hơn Motor Trái */
            float tgt_left  = cmd_fwd - cmd_turn;
            float tgt_right = cmd_fwd + cmd_turn;
            float max_mag   = fmaxf(1.0f, fmaxf(fabsf(tgt_left), fabsf(tgt_right)));
            tgt_left  /= max_mag;
            tgt_right /= max_mag;

            cur_left  = slew_step(cur_left,  tgt_left,  SLEW_STEP_PER_20MS);
            cur_right = slew_step(cur_right, tgt_right, SLEW_STEP_PER_20MS);

            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, cmd_auto ? GPIO_PIN_SET : GPIO_PIN_RESET);
            set_bts7960_pair(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, cur_left);
            set_bts7960_pair(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, cur_right);
            set_pan_servo_norm(cmd_pan);
        }

        osDelay(20); // 50 Hz
    }
}

/* ==================== 2. ĐỌC MPU6050 + QMC5883L (BÙ NGHIÊNG) & GỬI ATTITUDE ==================== */

static void sensors_init(void) {
    uint8_t val = 0x00U;
    /* Đánh thức MPU6050 (PWR_MGMT_1 = 0x6B) */
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x6BU, I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
    /* Bật bộ lọc thông thấp DLPF ~44 Hz (CONFIG = 0x1A -> 0x03) */
    val = 0x03U;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1AU, I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
    /* QMC5883L: SET/RESET period = 0x01 (reg 0x0B), Continuous 50 Hz, 2G, OSR 512 (reg 0x09 = 0x05) */
    val = 0x01U;
    HAL_I2C_Mem_Write(&hi2c1, QMC5883L_ADDR, 0x0BU, I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
    val = 0x05U;
    HAL_I2C_Mem_Write(&hi2c1, QMC5883L_ADDR, 0x09U, I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
}

static bool read_mpu6050_flu(float *ax, float *ay, float *az, float *gx, float *gy, float *gz) {
    uint8_t buf[14];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3BU, I2C_MEMADD_SIZE_8BIT, buf, 14, 10) != HAL_OK) {
        return false;
    }
    int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t raw_az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t raw_gx = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t raw_gy = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t raw_gz = (int16_t)((buf[12] << 8) | buf[13]);

    /* Mặc định ±2g (16384 LSB/g) và ±250 deg/s (131 LSB/(deg/s)) — gắn chip chuẩn FLU */
    *ax = (float)raw_ax / 16384.0f;
    *ay = (float)raw_ay / 16384.0f;
    *az = (float)raw_az / 16384.0f;
    *gx = ((float)raw_gx / 131.0f) * RAD_PER_DEG;
    *gy = ((float)raw_gy / 131.0f) * RAD_PER_DEG;
    *gz = ((float)raw_gz / 131.0f) * RAD_PER_DEG;
    return true;
}

static bool read_qmc5883l_flu(float *mx, float *my, float *mz) {
    uint8_t buf[6];
    if (HAL_I2C_Mem_Read(&hi2c1, QMC5883L_ADDR, 0x00U, I2C_MEMADD_SIZE_8BIT, buf, 6, 10) != HAL_OK) {
        return false;
    }
    int16_t rx = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t ry = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t rz = (int16_t)((buf[5] << 8) | buf[4]);
    *mx = (float)rx - g_calib.mag_bias_x;
    *my = (float)ry - g_calib.mag_bias_y;
    *mz = (float)rz - g_calib.mag_bias_z;
    return true;
}

static void send_mavlink_msg_dma(const mavlink_message_t *msg) {
    if (huart2.gState != HAL_UART_STATE_READY) {
        return; // Tránh đè buffer khi DMA TX gói trước chưa xong
    }
    uint16_t len = mavlink_msg_to_send_buffer(dma_tx_buf, msg);
    if (len > 0U && len <= TX_DMA_BUF_SIZE) {
        HAL_UART_Transmit_DMA(&huart2, dma_tx_buf, len);
    }
}

void ImuCompassTask(void *argument) {
    (void)argument;
    sensors_init();

    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    uint32_t last_hb_ms = HAL_GetTick();
    const float dt = 0.02f; // 50 Hz
    const float alpha_rp = 0.96f;
    const float alpha_yaw = 0.92f;

    for (;;) {
        float ax = 0.0f, ay = 0.0f, az = 1.0f;
        float gx = 0.0f, gy = 0.0f, gz = 0.0f;
        float mx = 0.0f, my = 0.0f, mz = 0.0f;

        if (read_mpu6050_flu(&ax, &ay, &az, &gx, &gy, &gz)) {
            float acc_roll  = atan2f(ay, az);
            float acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
            roll  = alpha_rp * (roll  + gx * dt) + (1.0f - alpha_rp) * acc_roll;
            pitch = alpha_rp * (pitch + gy * dt) + (1.0f - alpha_rp) * acc_pitch;

            yaw += gz * dt;
            if (read_qmc5883l_flu(&mx, &my, &mz)) {
                /* Bù nghiêng (Tilt Compensation) cho QMC5883L theo roll/pitch */
                float cr = cosf(roll),  sr = sinf(roll);
                float cp = cosf(pitch), sp = sinf(pitch);
                float xh = mx * cp + my * sr * sp + mz * cr * sp;
                float yh = my * cr - mz * sr;
                float mag_yaw = atan2f(-yh, xh) + g_calib.yaw_declination_rad;

                float err = atan2f(sinf(mag_yaw - yaw), cosf(mag_yaw - yaw));
                yaw = atan2f(sinf(yaw + (1.0f - alpha_yaw) * err),
                             cosf(yaw + (1.0f - alpha_yaw) * err));
            }

            mavlink_message_t tx_msg;
            mavlink_msg_attitude_pack(
                1, 1, &tx_msg, HAL_GetTick(),
                roll, pitch, yaw, gx, gy, gz
            );
            send_mavlink_msg_dma(&tx_msg);
        }

        uint32_t now = HAL_GetTick();
        if ((now - last_hb_ms) >= 1000U) {
            last_hb_ms = now;
            mavlink_message_t hb_msg;
            mavlink_msg_heartbeat_pack(
                1, 1, &hb_msg,
                MAV_TYPE_SURFACE_BOAT,
                MAV_AUTOPILOT_GENERIC,
                MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                0U,
                MAV_STATE_ACTIVE
            );
            send_mavlink_msg_dma(&hb_msg);
        }

        osDelay(20); // 50 Hz
    }
}
