#include "gy85.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

#define DEG2RAD         0.01745329252f
#define ADXL345_SCALE   (0.0039f * 9.80665f)
#define ITG3205_SCALE   (1.0f / 14.375f)
#define I2C_TIMEOUT_MS  5U

static float wrap_pi(float a) {
    while (a > 3.14159265f)  a -= 6.28318530f;
    while (a < -3.14159265f) a += 6.28318530f;
    return a;
}

static HAL_StatusTypeDef i2c_write_reg(I2C_HandleTypeDef *hi2c, uint16_t dev, uint8_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(hi2c, dev, reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef i2c_read_regs(I2C_HandleTypeDef *hi2c, uint16_t dev, uint8_t reg, uint8_t *buf, uint16_t len) {
    return HAL_I2C_Mem_Read(hi2c, dev, reg, I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS);
}

/* Giai cuu bus I2C1 tren PB6 (SCL) va PB9 (SDA) cua kit Discovery */
void GY85_I2C_BusRecover(I2C_HandleTypeDef *hi2c) {
    HAL_I2C_DeInit(hi2c);

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (uint8_t i = 0U; i < 9U; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        for (volatile uint32_t d = 0U; d < 400U; d++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        for (volatile uint32_t d = 0U; d < 400U; d++) { __NOP(); }
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile uint32_t d = 0U; d < 400U; d++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    for (volatile uint32_t d = 0U; d < 400U; d++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);

    HAL_I2C_Init(hi2c);
}

static uint16_t probe_adxl345(I2C_HandleTypeDef *hi2c) {
    const uint16_t addrs[2] = { ADXL345_ADDR_PRIMARY, ADXL345_ADDR_ALT };
    uint8_t id = 0U;
    for (uint8_t i = 0U; i < 2U; i++) {
        if (i2c_read_regs(hi2c, addrs[i], 0x00U, &id, 1U) == HAL_OK && id == 0xE5U) {
            return addrs[i];
        }
    }
    return 0U;
}

static uint16_t probe_itg3205(I2C_HandleTypeDef *hi2c) {
    const uint16_t addrs[2] = { ITG3205_ADDR_PRIMARY, ITG3205_ADDR_ALT };
    uint8_t id = 0U;
    for (uint8_t i = 0U; i < 2U; i++) {
        if (i2c_read_regs(hi2c, addrs[i], 0x00U, &id, 1U) == HAL_OK && ((id & 0x7EU) == 0x68U)) {
            return addrs[i];
        }
    }
    return 0U;
}

HAL_StatusTypeDef GY85_Init(I2C_HandleTypeDef *hi2c, GY85_Handle_t *imu) {
    float saved_bias[3] = { imu->gyro_bias[0], imu->gyro_bias[1], imu->gyro_bias[2] };
    uint8_t saved_cal   = imu->gyro_calibrated;

    memset(imu, 0, sizeof(GY85_Handle_t));
    if (saved_cal) {
        imu->gyro_bias[0]    = saved_bias[0];
        imu->gyro_bias[1]    = saved_bias[1];
        imu->gyro_bias[2]    = saved_bias[2];
        imu->gyro_calibrated = 1U;
    }

    imu->mag_offset[0]   = 0.0f;
    imu->mag_offset[1]   = 0.0f;
    imu->mag_offset[2]   = 0.0f;
    imu->mag_scale[0]    = 1.0f;
    imu->mag_scale[1]    = 1.0f;
    imu->mag_scale[2]    = 1.0f;
    /* Xuat thuan Magnetic Heading (rad); do lech tu truong chi bu 1 lan trong ekf_usv_stm32.yaml */
    imu->mag_declination = 0.0f;

    imu->adxl_addr = probe_adxl345(hi2c);
    if (imu->adxl_addr != 0U) {
        if (i2c_write_reg(hi2c, imu->adxl_addr, 0x2DU, 0x08U) == HAL_OK &&
            i2c_write_reg(hi2c, imu->adxl_addr, 0x31U, 0x09U) == HAL_OK &&
            i2c_write_reg(hi2c, imu->adxl_addr, 0x2CU, 0x0AU) == HAL_OK) {
            imu->status_mask |= GY85_OK_ADXL;
        }
    }

    imu->itg_addr = probe_itg3205(hi2c);
    if (imu->itg_addr != 0U) {
        if (i2c_write_reg(hi2c, imu->itg_addr, 0x3EU, 0x01U) == HAL_OK &&
            i2c_write_reg(hi2c, imu->itg_addr, 0x15U, 0x09U) == HAL_OK &&
            i2c_write_reg(hi2c, imu->itg_addr, 0x16U, 0x1BU) == HAL_OK) {
            imu->status_mask |= GY85_OK_ITG;
        }
    }

    uint8_t hmc_id[3] = {0};
    if (i2c_read_regs(hi2c, HMC5883L_ADDR, 0x0AU, hmc_id, 3U) == HAL_OK &&
        hmc_id[0] == 'H' && hmc_id[1] == '4' && hmc_id[2] == '3') {
        if (i2c_write_reg(hi2c, HMC5883L_ADDR, 0x00U, 0x78U) == HAL_OK &&
            i2c_write_reg(hi2c, HMC5883L_ADDR, 0x01U, 0x20U) == HAL_OK &&
            i2c_write_reg(hi2c, HMC5883L_ADDR, 0x02U, 0x00U) == HAL_OK) {
            imu->mag_type = MAG_CHIP_HMC5883L;
            imu->status_mask |= GY85_OK_MAG;
        }
    } else if (HAL_I2C_IsDeviceReady(hi2c, QMC5883L_ADDR, 2U, I2C_TIMEOUT_MS) == HAL_OK) {
        if (i2c_write_reg(hi2c, QMC5883L_ADDR, 0x0BU, 0x01U) == HAL_OK &&
            i2c_write_reg(hi2c, QMC5883L_ADDR, 0x09U, 0x1DU) == HAL_OK) {
            imu->mag_type = MAG_CHIP_QMC5883L;
            imu->status_mask |= GY85_OK_MAG;
        }
    }

    imu->last_tick_ms = HAL_GetTick();
    return (imu->status_mask == GY85_OK_ALL) ? HAL_OK : HAL_ERROR;
}

void GY85_CalibrateGyro(I2C_HandleTypeDef *hi2c, GY85_Handle_t *imu,
                        uint16_t samples, IWDG_HandleTypeDef *hiwdg) {
    if ((imu->status_mask & GY85_OK_ITG) == 0U) return;

    uint8_t buf[6];
    float sum[3] = {0.0f, 0.0f, 0.0f};
    uint16_t valid = 0U;

    for (uint16_t i = 0U; i < samples; i++) {
        if (hiwdg != NULL) {
            HAL_IWDG_Refresh(hiwdg);
        }
        if (i2c_read_regs(hi2c, imu->itg_addr, 0x1DU, buf, 6U) == HAL_OK) {
            sum[0] += (float)(int16_t)((buf[0] << 8) | buf[1]);
            sum[1] += (float)(int16_t)((buf[2] << 8) | buf[3]);
            sum[2] += (float)(int16_t)((buf[4] << 8) | buf[5]);
            valid++;
        }
        osDelay(5);
    }
    if (valid > 0U) {
        imu->gyro_bias[0]    = sum[0] / (float)valid;
        imu->gyro_bias[1]    = sum[1] / (float)valid;
        imu->gyro_bias[2]    = sum[2] / (float)valid;
        imu->gyro_calibrated = 1U;
    }
    imu->last_tick_ms = HAL_GetTick();
}

HAL_StatusTypeDef GY85_Update(I2C_HandleTypeDef *hi2c, GY85_Handle_t *imu) {
    uint8_t buf[6];

    uint32_t now = HAL_GetTick();
    float dt = (float)(now - imu->last_tick_ms) * 0.001f;
    imu->last_tick_ms = now;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.100f) dt = 0.020f;

    if (i2c_read_regs(hi2c, imu->adxl_addr, 0x32U, buf, 6U) != HAL_OK) return HAL_ERROR;
    int16_t ax_r = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t ay_r = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t az_r = (int16_t)((buf[5] << 8) | buf[4]);
    imu->ax = (float)ax_r * ADXL345_SCALE * GY85_ACC_SIGN_X;
    imu->ay = (float)ay_r * ADXL345_SCALE * GY85_ACC_SIGN_Y;
    imu->az = (float)az_r * ADXL345_SCALE * GY85_ACC_SIGN_Z;

    if (i2c_read_regs(hi2c, imu->itg_addr, 0x1DU, buf, 6U) != HAL_OK) return HAL_ERROR;
    int16_t gx_r = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t gy_r = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t gz_r = (int16_t)((buf[4] << 8) | buf[5]);
    imu->gx = ((float)gx_r - imu->gyro_bias[0]) * ITG3205_SCALE * DEG2RAD * GY85_GYRO_SIGN_X;
    imu->gy = ((float)gy_r - imu->gyro_bias[1]) * ITG3205_SCALE * DEG2RAD * GY85_GYRO_SIGN_Y;
    imu->gz = ((float)gz_r - imu->gyro_bias[2]) * ITG3205_SCALE * DEG2RAD * GY85_GYRO_SIGN_Z;

    int16_t mx_r = 0, my_r = 0, mz_r = 0;
    uint8_t mag_valid = 0U;

    if (imu->mag_type == MAG_CHIP_HMC5883L) {
        if (i2c_read_regs(hi2c, HMC5883L_ADDR, 0x03U, buf, 6U) != HAL_OK) return HAL_ERROR;
        mx_r = (int16_t)((buf[0] << 8) | buf[1]);
        mz_r = (int16_t)((buf[2] << 8) | buf[3]);
        my_r = (int16_t)((buf[4] << 8) | buf[5]);
        mag_valid = (mx_r != -4096 && my_r != -4096 && mz_r != -4096) ? 1U : 0U;
    } else if (imu->mag_type == MAG_CHIP_QMC5883L) {
        if (i2c_read_regs(hi2c, QMC5883L_ADDR, 0x00U, buf, 6U) != HAL_OK) return HAL_ERROR;
        mx_r = (int16_t)((buf[1] << 8) | buf[0]);
        my_r = (int16_t)((buf[3] << 8) | buf[2]);
        mz_r = (int16_t)((buf[5] << 8) | buf[4]);
        mag_valid = (mx_r != -32768 && my_r != -32768 && mz_r != -32768) ? 1U : 0U;
    }

    imu->raw_mx = mx_r;
    imu->raw_my = my_r;
    imu->raw_mz = mz_r;

    imu->mx = ((float)mx_r - imu->mag_offset[0]) * imu->mag_scale[0] * GY85_MAG_SIGN_X;
    imu->my = ((float)my_r - imu->mag_offset[1]) * imu->mag_scale[1] * GY85_MAG_SIGN_Y;
    imu->mz = ((float)mz_r - imu->mag_offset[2]) * imu->mag_scale[2] * GY85_MAG_SIGN_Z;

    float acc_roll  = atan2f(-imu->ay, -imu->az);
    float acc_pitch = atan2f(imu->ax, sqrtf(imu->ay * imu->ay + imu->az * imu->az));

    float mag_yaw = imu->yaw;
    if (mag_valid) {
        float use_roll  = imu->att_inited ? imu->roll  : acc_roll;
        float use_pitch = imu->att_inited ? imu->pitch : acc_pitch;
        float cp = cosf(use_pitch), sp = sinf(use_pitch);
        float cr = cosf(use_roll),  sr = sinf(use_roll);

        float mx_h = imu->mx * cp + imu->my * sr * sp + imu->mz * cr * sp;
        float my_h = imu->my * cr - imu->mz * sr;
        mag_yaw = wrap_pi(atan2f(-my_h, mx_h) + imu->mag_declination);
    }

    if (!imu->att_inited) {
        imu->roll  = acc_roll;
        imu->pitch = acc_pitch;
        imu->yaw   = mag_yaw;
        imu->att_inited = 1U;
    } else {
        float acc_norm = sqrtf(imu->ax * imu->ax + imu->ay * imu->ay + imu->az * imu->az);
        float alpha_rp = (fabsf(acc_norm - 9.81f) < 2.0f) ? 0.04f : 0.005f;

        float roll_pred  = wrap_pi(imu->roll  + imu->gx * dt);
        float pitch_pred = wrap_pi(imu->pitch + imu->gy * dt);
        imu->roll  = wrap_pi(roll_pred  + alpha_rp * wrap_pi(acc_roll  - roll_pred));
        imu->pitch = wrap_pi(pitch_pred + alpha_rp * wrap_pi(acc_pitch - pitch_pred));

        float yaw_pred = wrap_pi(imu->yaw + imu->gz * dt);
        if (mag_valid) {
            imu->yaw = wrap_pi(yaw_pred + 0.05f * wrap_pi(mag_yaw - yaw_pred));
        } else {
            imu->yaw = yaw_pred;
        }
    }

    return HAL_OK;
}
