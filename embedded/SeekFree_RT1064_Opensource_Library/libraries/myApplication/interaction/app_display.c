#include "app_display.h"

#include <stddef.h>
#include "app_calibration.h"
#include "app_encoder.h"
#include "drv_io.h"

static app_encoder_tracker_t wheel_tracker;

/* 顶行只放得下 16 个字符，用最短的状态词。NAV PAUSE 由 C13 短按切换。 */
static const char *display_status_text(const app_state_t *state)
{
    app_gyro_calibration_result_t calibration;

    if (state == NULL)
    {
        return "---";
    }
    if (state->control_mode == APP_STATE_CALIBRATION)
    {
        /* 校准模式没有蜂鸣器提示，顶行至少要让操作者看出 C12 有没有被接受：
         * CALIB = 还没开始，CAL RUN = 正在采样，CAL DONE = 20 s 已完成。 */
        app_calibration_gyro_result(&calibration);
        if (calibration.active != 0U)
        {
            return "CAL RUN";
        }
        if (calibration.complete != 0U)
        {
            return "CAL DONE";
        }
        return "CALIB";
    }
    switch (state->vehicle_mode)
    {
        case APP_VEHICLE_BALANCE:
            return "BALANCE";
        case APP_VEHICLE_NAVIGATION:
            return (state->nav_tracking_paused != 0U) ? "NAV PAUSE" : "NAV RUN";
        case APP_VEHICLE_SUPPORT:
            return "SUPPORT";
        case APP_VEHICLE_PROTECT:
        default:
            return "PROTECT";
    }
}

void app_display_init(void)
{
    drv_io_display_init();
    app_encoder_tracker_reset(&wheel_tracker);
}

void app_display_update(const app_attitude_t *attitude,
                        const app_encoder_sample_t *encoder, float dt_s,
                        const app_pose_t *pose, const app_state_t *state)
{
    app_encoder_motion_t motion;

    if ((attitude == NULL) || (encoder == NULL))
    {
        return;
    }

    drv_io_display_status(display_status_text(state));
    drv_io_display_angles(attitude->roll, attitude->pitch, attitude->yaw,
                          attitude->pitch_rate_dps);
    if (app_encoder_tracker_step(&wheel_tracker, encoder, dt_s, &motion) != 0U)
    {
        drv_io_display_wheels(motion.left.angular_speed_rad_s,
                              motion.left.speed_m_s,
                              motion.right.angular_speed_rad_s,
                              motion.right.speed_m_s);
    }
    /* 位姿一行独立于轮速：没定原点时显示 "--"，避免把 0.00 当成真实读数 */
    if ((pose != NULL) && (pose->valid != 0U))
    {
        drv_io_display_pose(pose->x_m, pose->y_m);
    }
    else
    {
        drv_io_display_pose_invalid();
    }
}
