#ifndef APP_NAV_H
#define APP_NAV_H

#include <stdint.h>
#include "app_nav_path.h"
#include "app_pose.h"
#include "pure_pursuit.h"

/*
 * app_nav：把"位姿 + 路径表"变成"目标速度 + 目标航向"。
 *
 * 它就是导航层缺的那一小段胶水：调用 myAlgorithm/path_tracking 的 Pure Pursuit
 * 算出路径坐标系下的期望航向，再加上定原点时的 IMU yaw 偏移，得到转向环能直接
 * 使用的 IMU 绝对航向。由 decision_task 每 10 ms 调用一次。
 *
 * 任何一步不满足（未使能、位姿不可信、路径表为空、输入非法）都会把 active 置 0，
 * 调用方据此回退到"不跟踪"的行为——宁可不动，也不要拿错误的指令去开车。
 */

typedef struct
{
    uint8_t active;          /* 1 = 本拍指令有效可用 */
    uint8_t finished;        /* 1 = 已进入终点判定范围 */
    float target_speed_m_s;  /* 目标线速度，给速度环 */
    float target_accel_m_s2; /* 速度差生成的纵向加速度命令 */
    float target_yaw_deg;    /* 目标航向，IMU 坐标系，可直接给转向环 */
    float target_heading_deg;/* 路径坐标系下的期望航向，仅用于调试观察 */
    float cross_track_m;     /* 到路径的横向偏差，正=在路径左侧 */
    float path_curvature_per_m;
    uint16_t target_index;   /* 当前前视点在路径表中的序号 */
} app_nav_command_t;

typedef struct
{
    pure_pursuit_state_t pursuer;
    pure_pursuit_config_t config;
    app_nav_command_t command;
    uint8_t enabled;
    /* 暂停：指令置 0（控制环回退到原地平衡），但保留跟车进度。
     * 由 decision_task 按状态机里的 nav_tracking_paused 设置。 */
    uint8_t paused;
    /* 终点锁存：一旦判定跑完就一直保持"跑完"，直到 app_nav_reset。
     * 否则车冲过终点后离最后一点变远，判定又变回"没到"，车会掉头回去追，
     * 表现为冲过终点后原地打转。 */
    uint8_t finished_latched;
    /* 上一拍给出的目标速度，用来算"随速度变化的前视距离"和加速度限幅。 */
    float last_speed_m_s;
    /* 当前目标速度的加速度；由 jerk 限幅逐拍改变，避免加速度突变。 */
    float speed_accel_m_s2;
    /* 速度误差积分，用于消除稳态速度误差。 */
    float speed_error_integral_mps_s;
    float filtered_ay_measured_m_s2;
    /* 上一拍路径曲率，用于按半径调整允许横向加速度。 */
    float last_path_curvature_per_m;
} app_nav_state_t;

/* 用 general_define.h 里的参数配置跟踪器；默认使能状态取
 * NAV_TRACKING_ENABLE_DEFAULT（比赛禁用无线，所以默认关闭）。 */
void app_nav_init(app_nav_state_t *state);

/* 运行期开关，供上位机调试用。关闭时立刻把 active 清 0。 */
void app_nav_set_enabled(app_nav_state_t *state, uint8_t enabled);
uint8_t app_nav_enabled(const app_nav_state_t *state);

/* 暂停/恢复跟踪。暂停时指令清 0、速度限幅状态归零，但保留
 * pure_pursuit 的跟车进度；恢复后从当前位姿继续，不会跳回起点。 */
void app_nav_set_paused(app_nav_state_t *state, uint8_t paused);
uint8_t app_nav_paused(const app_nav_state_t *state);

/* 换路径、重新发车时调用，让前视点从头开始。 */
void app_nav_reset(app_nav_state_t *state);

/* 算一拍。pose 不可信、路径为空或参数非法时只把 active 清 0。
 * current_speed_m_s 是当前左右轮中心速度；速度目标的加速度按
 * (规划目标速度 - 当前速度) 生成，再由 jerk 限幅。 */
void app_nav_step(app_nav_state_t *state, const app_pose_t *pose,
                  float current_speed_m_s, float yaw_rate_rad_s,
                  float dt_s);

/* 取最近一次指令快照（拷贝）。 */
void app_nav_snapshot(const app_nav_state_t *state, app_nav_command_t *command);

#endif
