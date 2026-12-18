#ifndef USV_STM32_MAVLINK_H
#define USV_STM32_MAVLINK_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Gọi trong FreeRTOS: tạo 2 task này sau khi CubeMX khởi tạo USART2, TIM1, TIM3, I2C1, GPIOE */
void MotorControlTask(void *argument);
void ImuCompassTask(void *argument);

/* Tham số hiệu chuẩn la bàn QMC5883L (Hard-Iron offset, xoay số 8 ngoài trời để điền) */
typedef struct {
    float mag_bias_x;
    float mag_bias_y;
    float mag_bias_z;
    float yaw_declination_rad; /* Hà Nội ≈ -0.028 rad */
} UsvCompassCalib;

void Usv_SetCompassCalib(const UsvCompassCalib *calib);

#ifdef __cplusplus
}
#endif

#endif /* USV_STM32_MAVLINK_H */
