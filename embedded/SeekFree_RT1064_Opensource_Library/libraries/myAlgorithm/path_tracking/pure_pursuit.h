#ifndef PURE_PURSUIT_H
#define PURE_PURSUIT_H

#include <stdint.h>

/*
 * pure_pursuit：轨迹跟踪算法（Pure Pursuit）。
 *
 * 输入是"当前位姿 + 一条折线路径"，输出是"这一拍该朝哪、该走多快"。
 * 它只做几何计算，不读硬件、不碰 RTOS、不包含逐飞头文件，所以能在电脑上
 * 单测（见 tests/host/pure_pursuit_test.c）。由 myApplication/navigation 调用。
 *
 * 坐标系：路径点和位姿必须用同一套坐标——本工程约定发车点为原点、车头方向
 * 为 0 度、+X 向前、+Y 向左、航向逆时针为正（见 docs/VEHICLE_CONVENTIONS.md）。
 *
 * 工作原理：先在路径上找到离车最近的点，再从那里沿路径往前量 lookahead_m
 * 得到"前视点"，让车头朝着它走。前视距离越大走线越平缓、越小贴线越紧；
 * 曲率越大越减速。除了按当前航向误差估曲率，还会看前方 preview_m 范围内
 * 的路径并提前限速：对每个前方点算该点曲率允许的弯速
 * v_curve = sqrt(ay_max / kappa)，再按匀减速反推当前允许速度
 * v_allowed = sqrt(v_curve^2 + 2 * preview_decel * s)，取最小值。
 * 这样直道会提前、平缓地减速；弯里当前点的曲率本身就把速度压低，不会像
 * "看到弯就取最大曲率"那样过度减速。另可配 curve_speed_max_m_s：preview
 * 内检测到 κ≥1.0 的弯时，把目标压到该上限（当前 1.0 m/s，2026-11-14
 * 复测中），直道仍用 speed_max（当前 1.4 m/s）。κ=1.0 的阈值避免把
 * 回程的缓弯误判成弯。
 * 剩余路径不足一个前视距离时，前视点沿最后一段方向延伸到终点之外，这样车
 * 是"顺着末段方向"进终点，而不是斜插到终点再回正。
 *
 * 每个路径点还带一个 surface 字段：0 = 地板，1 = 草地。当前 pure_pursuit
 * 只保存该字段、不读取它，控制行为与纯 x/y 路径完全相同；草地策略后续再接入。
 */

/* 路径点地面类型。 */
#define PURE_PURSUIT_SURFACE_FLOOR 0U
#define PURE_PURSUIT_SURFACE_GRASS 1U

typedef struct
{
    float x_m;
    float y_m;
    uint8_t surface;  /* PURE_PURSUIT_SURFACE_*；当前尚未参与控制 */
} pure_pursuit_point_t;

typedef struct
{
    float lookahead_m;     /* 前视距离（沿路径量），典型 0.25~0.60 m */
    float lookahead_curve_max_m; /* 当前路径曲率大时前视的额外上限；0 = 不限制。
                                  * 用于高速直道放宽前视（0.50 m）但弯道仍保持短前视
                                  * （0.30 m），避免 U 型弯出口切内线。 */
    float speed_max_m_s;   /* 直线段速度上限 */
    float speed_min_m_s;   /* 大曲率时的速度下限。平衡车靠速度维持直立，不能给 0 */
    float slow_radius_m;   /* 曲率半径小于此值开始减速，典型 0.3~0.8 m */
    float preview_m;       /* 前方制动距离预览距离；0 = 关闭预览限速 */
    float ay_max_m_s2;     /* 预览限速允许的横向加速度；0 = 关闭 */
    float ay_radius_gain_m_s2_per_m; /* AY(R)=AY_max+gain*R；0=常数AY */
    /* Optional measured small-radius speed envelope.  A zero
     * small_radius_max_m disables it and keeps the AY formula unchanged. */
    float small_radius_min_m;
    float small_radius_knee_m;
    float small_radius_max_m;
    float small_radius_min_speed_m_s;
    float small_radius_knee_speed_m_s;
    float small_radius_max_speed_m_s;
    float large_radius_speed_offset_m_s;
    float large_radius_speed_offset_full_m;
    float preview_decel_m_s2; /* 预览制动距离用的减速度；0 = 只按弯速（旧行为） */
    float curve_speed_max_m_s; /* 弯道目标上限；0 = 不限。仅在 preview 内检测到
                                * 弯（κ≥阈值）时生效，直道仍用 speed_max */
    float goal_radius_m;   /* 距最后一个点小于此值即认为跑完 */
} pure_pursuit_config_t;

typedef struct
{
    float target_speed_m_s;    /* 输出：目标线速度，供速度环 */
    float target_heading_deg;  /* 输出：路径坐标系下的期望航向，供转向环（调用方加原点航向偏移） */
    float yaw_error_deg;       /* 输出：期望航向减当前航向，已回绕到 ±180，左转为正 */
    float cross_track_m;       /* 输出：到路径的横向偏差，正值表示车在路径左侧 */
    uint16_t target_index;     /* 输出：当前前视点在路径表中的序号，便于遥测观察 */
    uint8_t finished;          /* 输出：1 表示已进入终点判定范围 */
    float path_curvature_per_m;
} pure_pursuit_output_t;

typedef struct
{
    uint16_t index;  /* 已经跟到第几个路径点。只前进不后退，避免在交叉处来回跳 */
    uint8_t started;
} pure_pursuit_state_t;

/* 清空跟车状态。换路径、重新发车时调用。 */
void pure_pursuit_init(pure_pursuit_state_t *state);

/* 算一拍。path/count 是路径表，x_m/y_m/heading_deg 是当前位姿（同一坐标系），
 * output 返回目标速度和目标航向。返回 1 表示输出有效；路径为空、指针为空、
 * 参数非有限值或 lookahead_m <= 0 时返回 0，此时不修改 output。 */
uint8_t pure_pursuit_step(const pure_pursuit_config_t *config,
                          pure_pursuit_state_t *state,
                          const pure_pursuit_point_t *path, uint16_t count,
                          float x_m, float y_m, float heading_deg,
                          pure_pursuit_output_t *output);

#endif
