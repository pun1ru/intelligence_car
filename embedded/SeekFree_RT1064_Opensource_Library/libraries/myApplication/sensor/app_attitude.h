#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include <stddef.h>
#include "app_sensor.h"
#include "app_calibration.h"

typedef struct
{
    float quaternion[4];
    float roll;
    float pitch;
    float yaw;
    float pitch_rate_dps;
    float yaw_rate_dps;   /* 车体竖直轴角速度，正方向与 yaw 相同 */
} app_attitude_t;

void app_attitude_init(void *(*allocate)(size_t));
uint8_t app_attitude_step(const app_imu_sample_t *sample, float dt_s,
                          app_attitude_t *attitude);
void app_attitude_reset(void);
void app_attitude_apply_calibration(const app_gyro_calibration_result_t *gyro,
                                    const app_accel_calibration_result_t *accel);
void app_attitude_apply_gyro_calibration(
    const app_gyro_calibration_result_t *gyro);
/* 诊断用：1 = 后续 madgwick_update 不喂加速度计，只积分陀螺（姿态保持上一拍）。
 * 2026-12-17 加速不足测试开关，正常使用时必须保持 0。 */
void app_attitude_set_gyro_only(uint8_t gyro_only);

#endif
