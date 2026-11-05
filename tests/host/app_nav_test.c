/*
 * app_nav 主机测试：验证进入导航后的目标速度从 0 按加速度限幅爬升。
 *
 *   gcc -std=c99 -Wall -Wextra -o app_nav_test app_nav_test.c \
 *       ../../embedded/SeekFree_RT1064_Opensource_Library/libraries/\
 *       myApplication/navigation/app_nav.c \
 *       ../../embedded/SeekFree_RT1064_Opensource_Library/libraries/\
 *       myAlgorithm/path_tracking/pure_pursuit.c \
 *       -I../../embedded/SeekFree_RT1064_Opensource_Library/libraries/\
 *       myApplication/navigation \
 *       -I../../embedded/SeekFree_RT1064_Opensource_Library/libraries/\
 *       myApplication/sensor \
 *       -I../../embedded/SeekFree_RT1064_Opensource_Library/libraries/\
 *       myAlgorithm/odometry \
 *       -I../../embedded/SeekFree_RT1064_Opensource_Library/libraries/\
 *       myAlgorithm/path_tracking \
 *       -I../../embedded/SeekFree_RT1064_Opensource_Library/project/user/inc \
 *       -lm
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "general_define.h"
#include "app_nav.h"

static const pure_pursuit_point_t path[] =
{
    {0.0f, 0.0f},
    {0.1f, 0.0f},
    {0.2f, 0.0f},
    {0.3f, 0.0f},
    {0.4f, 0.0f},
    {0.5f, 0.0f},
    {0.6f, 0.0f},
    {0.7f, 0.0f},
    {0.8f, 0.0f},
    {0.9f, 0.0f},
    {1.0f, 0.0f}
};

uint16_t app_nav_path_count(void)
{
    return (uint16_t)(sizeof(path) / sizeof(path[0]));
}

const pure_pursuit_point_t *app_nav_path_points(void)
{
    return path;
}

static int failures;

static void check_close(const char *name, float actual, float expected)
{
    if (fabsf(actual - expected) > 1.0e-4f)
    {
        printf("FAIL %s: expected %.5f, got %.5f\n", name, expected, actual);
        failures++;
    }
}

int main(void)
{
    app_nav_state_t state;
    app_pose_t pose;
    float step_limit;

    memset(&pose, 0, sizeof(pose));
    pose.valid = 1U;
    pose.heading_deg = 0.0f;
    pose.yaw_offset_deg = 0.0f;

    app_nav_init(&state);
    check_close("init/last_speed_zero", state.last_speed_m_s, 0.0f);

    step_limit = NAV_TRACKING_ACCEL_M_S2 * (float)DECISION_TASK_PERIOD_MS /
                 1000.0f;
    app_nav_step(&state, &pose, (float)DECISION_TASK_PERIOD_MS / 1000.0f);
    if ((state.command.active == 0U) ||
        (state.command.target_speed_m_s <= 0.0f) ||
        (state.command.target_speed_m_s > step_limit + 1.0e-4f))
    {
        printf("FAIL first_step: expected speed in (0, %.4f], got %.4f\n",
               step_limit, state.command.target_speed_m_s);
        failures++;
    }
    check_close("first_step/last_speed", state.last_speed_m_s,
                state.command.target_speed_m_s);

    app_nav_reset(&state);
    check_close("reset/last_speed_zero", state.last_speed_m_s, 0.0f);

    printf("app_nav_test: %s\n", (failures == 0) ? "passed" : "failed");
    return (failures == 0) ? 0 : 1;
}
