#ifndef INC_GY85_H_
#define INC_GY85_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* Dia chi I2C 7-bit dich trai 1 bit (co dia chi du phong cho cac lo bo GY-85) */
#define ADXL345_ADDR_PRIMARY    (0x53U << 1)
#define ADXL345_ADDR_ALT        (0x1DU << 1)
#define ITG3205_ADDR_PRIMARY    (0x68U << 1)
#define ITG3205_ADDR_ALT        (0x69U << 1)
#define HMC5883L_ADDR           (0x1EU << 1)
#define QMC5883L_ADDR           (0x0DU << 1)

/* Bitmask trang thai 3 chip tren GY-85 (gui trong HEARTBEAT.custom_mode) */
#define GY85_OK_ADXL            (1U << 0)
#define GY85_OK_ITG             (1U << 1)
#define GY85_OK_MAG             (1U << 2)
#define GY85_OK_ALL             (GY85_OK_ADXL | GY85_OK_ITG | GY85_OK_MAG)

typedef enum {
    MAG_CHIP_NONE = 0U,
    MAG_CHIP_HMC5883L,
    MAG_CHIP_QMC5883L
} MagChipType_t;

/*
 * HE TOA DO FRD / NED (chuan MAVLink):
 *   Gan bo GY-85 nam ngang, mat chip ngua len troi, truc +X_b chi thang ve mui thuyen.
 *   Phep doi FLU -> FRD dong nhat (+1, -1, -1) cho ca 3 chip (he tay phai, det = +1).
 */
#define GY85_ACC_SIGN_X         ( 1.0f)
#define GY85_ACC_SIGN_Y         (-1.0f)
#define GY85_ACC_SIGN_Z         (-1.0f)

#define GY85_GYRO_SIGN_X        ( 1.0f)
#define GY85_GYRO_SIGN_Y        (-1.0f)
#define GY85_GYRO_SIGN_Z        (-1.0f)

#define GY85_MAG_SIGN_X         ( 1.0f)
#define GY85_MAG_SIGN_Y         (-1.0f)
#define GY85_MAG_SIGN_Z         (-1.0f)

typedef struct {
    float ax, ay, az;           /* Luc rieng (m/s^2) theo FRD */
    float gx, gy, gz;           /* Van toc goc (rad/s) theo FRD */
    float mx, my, mz;           /* Tu truong da hieu chuan */

    int16_t raw_mx, raw_my, raw_mz;
    float roll, pitch, yaw;     /* Goc Euler NED (rad) */

    float gyro_bias[3];
    float mag_offset[3];
    float mag_scale[3];
    float mag_declination;      /* ~ -0.025 rad tai Ha Noi / Ha Nam */

    uint16_t      adxl_addr;
    uint16_t      itg_addr;
    MagChipType_t mag_type;
    uint8_t       status_mask;
    uint8_t       att_inited;
    uint8_t       gyro_calibrated;
    uint32_t      last_tick_ms;
} GY85_Handle_t;

void GY85_I2C_BusRecover(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef GY85_Init(I2C_HandleTypeDef *hi2c, GY85_Handle_t *imu);
void GY85_CalibrateGyro(I2C_HandleTypeDef *hi2c, GY85_Handle_t *imu,
                        uint16_t samples, IWDG_HandleTypeDef *hiwdg);
HAL_StatusTypeDef GY85_Update(I2C_HandleTypeDef *hi2c, GY85_Handle_t *imu);

#endif /* INC_GY85_H_ */
