#include "app_nav.h"

#include <stddef.h>
#include <math.h>
#include "general_define.h"

/* 把角度收进 [-180, 180]，跨界走短边（与转向环的约定一致） */
static float app_nav_wrap_deg(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float app_nav_distance(float ax, float ay, float bx, float by)
{
    float dx = bx - ax;
    float dy = by - ay;

    return sqrtf(dx * dx + dy * dy);
}

/* 半径越大，转向和侧倾通常更从容；按路径半径在 R0.30~R0.80
 * 之间连续提高允许横向加速度，避免急弯和缓弯共用同一激进程度。 */
/* 沿路径量"从车当前位置到终点还剩多远"。
 * 用"车 → 下一个路径点 + 从下一个点到终点"而不是"车 → 最近点 + 最近点之后"，
 * 因为前者在最近点附近是连续变化的；后者会在每次最近点切换时跳一个段长，
 * 让终点减速曲线一顿一顿的（车身会前后晃）。 */
static float app_nav_remaining_m(const pure_pursuit_point_t *points,
                                 uint16_t count, uint16_t closest,
                                 float x_m, float y_m)
{
    uint16_t next = ((uint16_t)(closest + 1U) < count) ?
        (uint16_t)(closest + 1U) : closest;
    float total = app_nav_distance(x_m, y_m, points[next].x_m, points[next].y_m);
    uint16_t index;

    for (index = next; (uint16_t)(index + 1U) < count; index++)
    {
        total += app_nav_distance(points[index].x_m, points[index].y_m,
                                  points[index + 1U].x_m,
                                  points[index + 1U].y_m);
    }
    return total;
}

/* 沿最后一段的方向，车是否已越过终点 NAV_TRACKING_PAST_END_M 以上。
 * 冲过去就锁存"跑完"，不再掉头回来。 */
static uint8_t app_nav_past_end(const pure_pursuit_point_t *points,
                                uint16_t count, float x_m, float y_m)
{
    float sx;
    float sy;
    float length;
    float along;

    if (count < 2U)
    {
        return 0U;
    }
    sx = points[count - 1U].x_m - points[count - 2U].x_m;
    sy = points[count - 1U].y_m - points[count - 2U].y_m;
    length = sqrtf(sx * sx + sy * sy);
    if (length <= 0.0f)
    {
        return 0U;
    }
    /* (车 - 终点) 在最后一段方向上的投影：> 0 表示车已经走过终点 */
    along = ((x_m - points[count - 1U].x_m) * sx +
             (y_m - points[count - 1U].y_m) * sy) / length;
    return (along > NAV_TRACKING_PAST_END_M) ? 1U : 0U;
}

void app_nav_init(app_nav_state_t *state)
{
    if (state == NULL)
    {
        return;
    }

    state->config.lookahead_m = (NAV_TRACKING_LOOKAHEAD_FIXED_M > 0.0f) ?
        NAV_TRACKING_LOOKAHEAD_FIXED_M : NAV_TRACKING_LOOKAHEAD_M;
    state->config.lookahead_curve_max_m = NAV_TRACKING_LOOKAHEAD_MAX_M;
    state->config.speed_max_m_s = NAV_TRACKING_SPEED_MAX_M_S;
    state->config.speed_min_m_s = NAV_TRACKING_SPEED_MIN_M_S;
#if (NAV_TEST_PATH_MODE != 0U)
    state->config.slow_radius_m = NAV_TEST_CURVE_SLOW_RADIUS_M;
#else
    state->config.slow_radius_m = NAV_TRACKING_SLOW_RADIUS_M;
#endif
    state->config.preview_m = NAV_TRACKING_PREVIEW_M;
#if (NAV_TEST_PATH_MODE != 0U)
    state->config.ay_max_m_s2 = NAV_LATERAL_LIMIT_TEST_AY_MPS2;
    state->config.ay_radius_gain_m_s2_per_m = 0.0f;
    state->config.small_radius_max_m = 0.0f;
    state->config.large_radius_speed_offset_m_s = 0.0f;
#else
    state->config.ay_max_m_s2 = NAV_LATERAL_AY_BASE_MPS2;
    state->config.ay_radius_gain_m_s2_per_m = NAV_LATERAL_AY_PER_RADIUS;
    state->config.small_radius_min_m = NAV_LATERAL_SMALL_RADIUS_MIN_M;
    state->config.small_radius_knee_m = NAV_LATERAL_SMALL_RADIUS_KNEE_M;
    state->config.small_radius_max_m = NAV_LATERAL_SMALL_RADIUS_MAX_M;
    state->config.small_radius_min_speed_m_s =
        NAV_LATERAL_SMALL_MIN_SPEED_MPS;
    state->config.small_radius_knee_speed_m_s =
        NAV_LATERAL_SMALL_KNEE_SPEED_MPS;
    state->config.small_radius_max_speed_m_s =
        NAV_LATERAL_SMALL_MAX_SPEED_MPS;
    state->config.large_radius_speed_offset_m_s =
        NAV_LATERAL_LARGE_SPEED_OFFSET_MPS;
    state->config.large_radius_speed_offset_full_m =
        NAV_LATERAL_LARGE_SPEED_OFFSET_FULL_RADIUS_M;
#endif
    state->config.preview_decel_m_s2 = NAV_TRACKING_PREVIEW_DECEL_M_S2;
#if (NAV_TEST_PATH_MODE != 0U)
    state->config.curve_speed_max_m_s = 0.0f;
#else
    state->config.curve_speed_max_m_s = NAV_TRACKING_CURVE_SPEED_MAX_M_S;
#endif
    state->config.goal_radius_m = NAV_TRACKING_GOAL_RADIUS_M;
    pure_pursuit_init(&state->pursuer);
    state->command = (app_nav_command_t){0};
    state->enabled = (NAV_TRACKING_ENABLE_DEFAULT != 0U) ? 1U : 0U;
    state->paused = 0U;
    state->finished_latched = 0U;
    /* 起步从 0 按 NAV_TRACKING_ACCEL_M_S2 加速；前视距离另有
     * NAV_TRACKING_LOOKAHEAD_MIN_M=0.15 m 兜底，不会只看眼前一点点。
     * 若按最高速初始化，第一拍目标就是 speed_max，preview 的弯速目标会被
     * 加速度限幅从最高速慢慢往下拉，实车先冲到约 1.0 m/s 再急刹。 */
    state->last_speed_m_s = 0.0f;
    state->speed_accel_m_s2 = 0.0f;
    state->speed_error_integral_mps_s = 0.0f;
    state->filtered_ay_measured_m_s2 = 0.0f;
    state->last_path_curvature_per_m = 0.0f;
}

void app_nav_set_enabled(app_nav_state_t *state, uint8_t enabled)
{
    if (state == NULL)
    {
        return;
    }

    state->enabled = (enabled != 0U) ? 1U : 0U;
    if (state->enabled == 0U)
    {
        /* 关闭时立刻失效并清掉跟车进度，下次使能从头开始 */
        state->command = (app_nav_command_t){0};
        pure_pursuit_init(&state->pursuer);
        state->paused = 0U;
        state->finished_latched = 0U;
        state->last_speed_m_s = 0.0f;
        state->speed_accel_m_s2 = 0.0f;
        state->speed_error_integral_mps_s = 0.0f;
        state->filtered_ay_measured_m_s2 = 0.0f;
        state->last_path_curvature_per_m = 0.0f;
    }
}

uint8_t app_nav_enabled(const app_nav_state_t *state)
{
    return ((state != NULL) && (state->enabled != 0U)) ? 1U : 0U;
}

void app_nav_set_paused(app_nav_state_t *state, uint8_t paused)
{
    if (state == NULL)
    {
        return;
    }

    paused = (paused != 0U) ? 1U : 0U;
    if (paused == state->paused)
    {
        return;
    }
    state->paused = paused;
    /* 暂停与恢复都先把指令清掉：恢复后的第一拍从 0 开始加速，
     * 不会把暂停前的速度目标直接甩给速度环。 */
    state->command = (app_nav_command_t){0};
    state->last_speed_m_s = 0.0f;
    state->speed_accel_m_s2 = 0.0f;
    state->speed_error_integral_mps_s = 0.0f;
    state->filtered_ay_measured_m_s2 = 0.0f;
    state->last_path_curvature_per_m = 0.0f;
}

uint8_t app_nav_paused(const app_nav_state_t *state)
{
    return ((state != NULL) && (state->paused != 0U)) ? 1U : 0U;
}

void app_nav_reset(app_nav_state_t *state)
{
    if (state != NULL)
    {
        pure_pursuit_init(&state->pursuer);
        state->command = (app_nav_command_t){0};
        state->paused = 0U;
        state->finished_latched = 0U;
        state->last_speed_m_s = 0.0f;
        state->speed_accel_m_s2 = 0.0f;
        state->speed_error_integral_mps_s = 0.0f;
        state->filtered_ay_measured_m_s2 = 0.0f;
        state->last_path_curvature_per_m = 0.0f;
    }
}

static void app_nav_update_accel_command(app_nav_state_t *state,
                                         float current_speed_m_s,
                                         float yaw_rate_rad_s,
                                         float dt_s)
{
    float accel_limit;
    float accel_change_max;
    float ay_error;
    float ay_measured_m_s2;
    float ay_reference_m_s2;
    float accel_error_gain;
    float candidate_integral;
    float curvature_abs;
    float desired_accel;
    float integral_limit;
    float speed_error;

    if ((state == NULL) || !isfinite(current_speed_m_s) ||
        !isfinite(yaw_rate_rad_s) || (dt_s <= 0.0f))
    {
        return;
    }

    speed_error = state->command.target_speed_m_s - current_speed_m_s;
    accel_limit = (speed_error >= 0.0f) ?
        app_nav_path_accel_limit(state->pursuer.index) :
        app_nav_path_decel_limit(state->pursuer.index);
    integral_limit = (NAV_TRACKING_ACCEL_INTEGRAL_GAIN_M_S3 > 0.0f) ?
        (accel_limit / NAV_TRACKING_ACCEL_INTEGRAL_GAIN_M_S3) : 0.0f;
    candidate_integral =
        state->speed_error_integral_mps_s + speed_error * dt_s;
    if (candidate_integral > integral_limit)
    {
        candidate_integral = integral_limit;
    }
    else if (candidate_integral < -integral_limit)
    {
        candidate_integral = -integral_limit;
    }

    curvature_abs = fabsf(state->command.path_curvature_per_m);
#if (NAV_TEST_PATH_MODE == 6U)
    accel_error_gain = NAV_TEST_ACCEL_ERROR_GAIN;
#else
    if ((state->pursuer.index >=
         NAV_COMPETITION_FINAL_STRAIGHT_START_INDEX) &&
        (state->pursuer.index <= NAV_COMPETITION_FINISH_INDEX))
    {
        accel_error_gain =
            NAV_COMPETITION_FINAL_STRAIGHT_ACCEL_ERROR_GAIN;
    }
    else
    {
        accel_error_gain = NAV_TRACKING_ACCEL_ERROR_GAIN;
    }
#endif
    if (curvature_abs >=
        NAV_TRACKING_CURVE_ACCEL_GAIN_FULL_CURVATURE_PER_M)
    {
        accel_error_gain *= NAV_TRACKING_CURVE_ACCEL_GAIN_SCALE;
    }
    else if (curvature_abs >
             NAV_TRACKING_CURVE_ACCEL_GAIN_START_CURVATURE_PER_M)
    {
        float phase =
            (curvature_abs -
             NAV_TRACKING_CURVE_ACCEL_GAIN_START_CURVATURE_PER_M) /
            (NAV_TRACKING_CURVE_ACCEL_GAIN_FULL_CURVATURE_PER_M -
             NAV_TRACKING_CURVE_ACCEL_GAIN_START_CURVATURE_PER_M);
        accel_error_gain *=
            1.0f + (NAV_TRACKING_CURVE_ACCEL_GAIN_SCALE - 1.0f) * phase;
    }
    desired_accel = speed_error *
        ((speed_error >= 0.0f) ? accel_error_gain :
                                 NAV_TRACKING_DECEL_ERROR_GAIN);
    desired_accel += NAV_TRACKING_ACCEL_INTEGRAL_GAIN_M_S3 *
                     candidate_integral;
    ay_measured_m_s2 = fabsf(current_speed_m_s * yaw_rate_rad_s);
    state->filtered_ay_measured_m_s2 +=
        NAV_TRACKING_AY_FEEDBACK_FILTER_ALPHA *
        (ay_measured_m_s2 - state->filtered_ay_measured_m_s2);
    if (curvature_abs >= NAV_TRACKING_AY_MIN_CURVATURE_PER_M)
    {
        ay_reference_m_s2 = state->command.target_speed_m_s *
                            state->command.target_speed_m_s *
                            curvature_abs;
        ay_error = ay_reference_m_s2 -
                   state->filtered_ay_measured_m_s2;
        if (ay_error > NAV_TRACKING_AY_ERROR_LIMIT_MPS2)
        {
            ay_error = NAV_TRACKING_AY_ERROR_LIMIT_MPS2;
        }
        else if (ay_error < -NAV_TRACKING_AY_ERROR_LIMIT_MPS2)
        {
            ay_error = -NAV_TRACKING_AY_ERROR_LIMIT_MPS2;
        }
        desired_accel += NAV_TRACKING_AY_FEEDBACK_GAIN * ay_error;
    }
    if (desired_accel > accel_limit)
    {
        desired_accel = accel_limit;
    }
    else if (desired_accel < -accel_limit)
    {
        desired_accel = -accel_limit;
    }
    else
    {
        state->speed_error_integral_mps_s = candidate_integral;
    }

#if (NAV_TEST_PATH_MODE == 6U)
    if (desired_accel < state->speed_accel_m_s2)
    {
        accel_change_max =
            ((desired_accel < 0.0f) ?
             NAV_TEST_ACCEL_FALL_JERK_M_S3 :
             NAV_TEST_ACCEL_TRIM_JERK_M_S3) * dt_s;
    }
    else
    {
        accel_change_max = NAV_TEST_ACCEL_JERK_M_S3 * dt_s;
    }
#else
    accel_change_max = NAV_TRACKING_JERK_M_S3 * dt_s;
#endif
    if (desired_accel > state->speed_accel_m_s2 + accel_change_max)
    {
        state->speed_accel_m_s2 += accel_change_max;
    }
    else if (desired_accel <
             state->speed_accel_m_s2 - accel_change_max)
    {
        state->speed_accel_m_s2 -= accel_change_max;
    }
    else
    {
        state->speed_accel_m_s2 = desired_accel;
    }

    state->command.target_accel_m_s2 = state->speed_accel_m_s2;
    state->last_speed_m_s = state->command.target_speed_m_s;
}

void app_nav_step(app_nav_state_t *state, const app_pose_t *pose,
                  float current_speed_m_s, float yaw_rate_rad_s,
                  float dt_s)
{
    pure_pursuit_output_t output;
    uint16_t count;
    const pure_pursuit_point_t *points;
    float lookahead;
    float lookahead_max;
    float speed_limit;

    if (state == NULL)
    {
        return;
    }
    /* 每个分支都先把指令清 0：只要有一项不满足，就不输出任何"看起来有效"的指令 */
    state->command = (app_nav_command_t){0};

    if (state->enabled == 0U)
    {
        return;
    }
    if (state->paused != 0U)
    {
        /* 暂停：不产生任何指令，但保留 pursuer 的进度。速度状态归零，
         * 恢复后按加速度限幅重新加速。 */
        state->last_speed_m_s = 0.0f;
        state->speed_accel_m_s2 = 0.0f;
        state->speed_error_integral_mps_s = 0.0f;
        state->filtered_ay_measured_m_s2 = 0.0f;
        state->last_path_curvature_per_m = 0.0f;
        return;
    }
    if ((pose == NULL) || (pose->valid == 0U))
    {
        /* 位姿不可信：宁可不跟踪，也不要用错的原点去算航向 */
        return;
    }
    if (!isfinite(current_speed_m_s))
    {
        return;
    }
    count = app_nav_path_count();
    points = app_nav_path_points();
    if ((count == 0U) || (points == NULL))
    {
        /* 路径表为空：这是默认状态，表示"还没有可跑的路径" */
        return;
    }
    if (!isfinite(dt_s) || (dt_s <= 0.0f))
    {
        dt_s = (float)DECISION_TASK_PERIOD_MS / 1000.0f;
    }

    lookahead = NAV_TRACKING_LOOKAHEAD_FIXED_M;
    if (lookahead <= 0.0f)
    {
        /* 前视距离随速度：慢速时保持已验证的 0.18 m，快起来才看远一点。
         * 用上一拍的速度而不是本拍的：本拍的速度又要靠前视距离算，先有鸡还是先有蛋，
         * 差一拍（10 ms）对跟踪没有影响。 */
        lookahead = NAV_TRACKING_LOOKAHEAD_TIME_S *
                    fabsf(current_speed_m_s);
        if (lookahead < NAV_TRACKING_LOOKAHEAD_MIN_M)
        {
            lookahead = NAV_TRACKING_LOOKAHEAD_MIN_M;
        }
        /* 弯区同时受 CURVE_SPEED_MAX 和 AY/κ 包络限制，前视仍用 0.30 m；
         * 只有目标进入高速直道（≥0.90 m/s）才放宽到 0.50 m。回程 1.0 m/s
         * 时 0.30 m 前视的纯跟踪增益太高，实测 heading 有 ±15°、yaw rate
         * ±3 rad/s 的左右摆。阈值要跟着 SPEED_MAX 走，直道上限降到 0.90 以下时
         * 必须同步下调，否则这条分支永远进不去。 */
        lookahead_max = NAV_TRACKING_LOOKAHEAD_MAX_M;
        if (fabsf(current_speed_m_s) >=
            NAV_TRACKING_LOOKAHEAD_HIGH_SPEED_THRESHOLD_M_S)
        {
            lookahead_max = NAV_TRACKING_LOOKAHEAD_HIGH_SPEED_M;
        }
        if (lookahead > lookahead_max)
        {
            lookahead = lookahead_max;
        }
    }
    state->config.lookahead_m = lookahead;
    state->config.preview_m = app_nav_path_preview_m(
        state->pursuer.index, fabsf(current_speed_m_s));
#if (NAV_TEST_PATH_MODE == 0U)
    if ((state->pursuer.index >=
         NAV_COMPETITION_U_TURN_PREVIEW_START_INDEX) &&
        (state->pursuer.index <
         NAV_COMPETITION_U_TURN_PREVIEW_END_INDEX))
    {
        state->config.preview_decel_m_s2 =
            NAV_COMPETITION_U_TURN_PREVIEW_DECEL_M_S2;
    }
    else
    {
        state->config.preview_decel_m_s2 =
            NAV_TRACKING_PREVIEW_DECEL_M_S2;
    }
#endif
#if (NAV_TEST_PATH_MODE != 0U)
    /* 定半径标定时只设定目标横向加速度，速度由当前曲率自动计算：
     * v = sqrt(AY_target / kappa)。 */
    state->config.ay_max_m_s2 = NAV_LATERAL_LIMIT_TEST_AY_MPS2;
    state->config.ay_radius_gain_m_s2_per_m = 0.0f;
    state->config.small_radius_max_m = 0.0f;
    state->config.large_radius_speed_offset_m_s = 0.0f;
#else
    state->config.ay_max_m_s2 = NAV_LATERAL_AY_BASE_MPS2;
    state->config.ay_radius_gain_m_s2_per_m = NAV_LATERAL_AY_PER_RADIUS;
    state->config.small_radius_min_m = NAV_LATERAL_SMALL_RADIUS_MIN_M;
    state->config.small_radius_knee_m = NAV_LATERAL_SMALL_RADIUS_KNEE_M;
    state->config.small_radius_max_m = NAV_LATERAL_SMALL_RADIUS_MAX_M;
    state->config.small_radius_min_speed_m_s =
        NAV_LATERAL_SMALL_MIN_SPEED_MPS;
    state->config.small_radius_knee_speed_m_s =
        NAV_LATERAL_SMALL_KNEE_SPEED_MPS;
    state->config.small_radius_max_speed_m_s =
        NAV_LATERAL_SMALL_MAX_SPEED_MPS;
    state->config.large_radius_speed_offset_m_s =
        NAV_LATERAL_LARGE_SPEED_OFFSET_MPS;
    state->config.large_radius_speed_offset_full_m =
        NAV_LATERAL_LARGE_SPEED_OFFSET_FULL_RADIUS_M;
#endif

    if (pure_pursuit_step(&state->config, &state->pursuer, points, count,
                          pose->x_m, pose->y_m, pose->heading_deg,
                          &output) == 0U)
    {
        return;
    }

    state->command.active = 1U;
    state->command.finished = output.finished;
    state->command.target_speed_m_s = output.target_speed_m_s;
    state->command.target_heading_deg = output.target_heading_deg;
    /* 路径坐标系 → IMU 坐标系：加上定原点时的 yaw 偏移，转向环才能直接用 */
    state->command.target_yaw_deg =
        app_nav_wrap_deg(pose->yaw_offset_deg + output.target_heading_deg);
    state->command.cross_track_m = output.cross_track_m;
    state->command.path_curvature_per_m = output.path_curvature_per_m;
    if (fabsf(output.path_curvature_per_m) >=
        NAV_TRACKING_CROSS_TRACK_MIN_CURVATURE_PER_M)
    {
        float cross_yaw_correction =
            NAV_TRACKING_CROSS_TRACK_YAW_GAIN_DEG_PER_M *
            output.cross_track_m;
        if (cross_yaw_correction > NAV_TRACKING_CROSS_TRACK_YAW_MAX_DEG)
        {
            cross_yaw_correction = NAV_TRACKING_CROSS_TRACK_YAW_MAX_DEG;
        }
        else if (cross_yaw_correction <
                 -NAV_TRACKING_CROSS_TRACK_YAW_MAX_DEG)
        {
            cross_yaw_correction = -NAV_TRACKING_CROSS_TRACK_YAW_MAX_DEG;
        }
        state->command.target_yaw_deg = app_nav_wrap_deg(
            state->command.target_yaw_deg - cross_yaw_correction);
    }
    state->command.target_index = output.target_index;
    state->last_path_curvature_per_m = output.path_curvature_per_m;
    speed_limit = app_nav_path_speed_limit(state->pursuer.index);
    if ((speed_limit >= 0.0f) &&
        (state->command.target_speed_m_s > speed_limit))
    {
        state->command.target_speed_m_s = speed_limit;
    }

    /* 跑完就锁存：要么进入了终点判定半径，要么已经冲过终点。
     * 锁存后一直保持到 app_nav_reset（换路径/重新发车）。 */
    if ((output.finished != 0U) ||
        ((state->pursuer.index == (uint16_t)(count - 1U)) &&
         (app_nav_past_end(points, count, pose->x_m, pose->y_m) != 0U)))
    {
        state->finished_latched = 1U;
    }

    if (state->finished_latched != 0U)
    {
        /* 到终点了：把目标速度压到 0，让车停在原地保持平衡，而不是继续往前冲。
         * 航向仍保持"路径末段的方向"，这样它是停稳的、不是歪的。
         * 末段方向由最后两个路径点算；路径只有 1 个点时保持当前朝向。 */
        state->command.finished = 1U;
        state->command.target_speed_m_s = 0.0f;
        state->command.path_curvature_per_m = 0.0f;
        if (count >= 2U)
        {
            state->command.target_heading_deg = atan2f(
                points[count - 1U].y_m - points[count - 2U].y_m,
                points[count - 1U].x_m - points[count - 2U].x_m) *
                57.29577951308232f;
            state->command.target_yaw_deg =
                app_nav_wrap_deg(pose->yaw_offset_deg +
                                 state->command.target_heading_deg);
        }
    }
    else
    {
        /* 终点减速：允许速度与剩余距离成正比（v ≤ gain × 剩余距离），到点降到 0。
         * 这一步不受 speed_min 的下限约束——那是给弯道用的，停车必须能停。
         * gain <= 0 表示关闭收油：整段保持跟踪速度，全速过线。当前比赛计时到过线
         * 为止，终点线之后还有约 1.25 m 余量（缓冲垫），提前收油只会白白损失时间；
         * 过最后一点后仍由下面的 finished 锁存把目标压到 0。 */
        if (NAV_TRACKING_END_STOP_GAIN_PER_S > 0.0f)
        {
            speed_limit = NAV_TRACKING_END_STOP_GAIN_PER_S *
                          app_nav_remaining_m(points, count,
                                              state->pursuer.index,
                                              pose->x_m, pose->y_m);
            if (speed_limit < state->command.target_speed_m_s)
            {
                state->command.target_speed_m_s = speed_limit;
            }
        }

        /* 加速度直接由“规划目标速度 - 当前轮速”生成：误差大时加速度大，
         * 接近目标时连续减小，再由 jerk 限幅消除加速度突变。 */
        /* 出弯时实际轮速可能已经高于仍被弯速限制的目标值。前方重新允许
         * 加速后，把目标先对齐到当前实际速度，而不是从旧的低目标一格一格
         * 追上来；对齐只消除虚假的制动等待，不会让目标超过当前轮速。 */
        /* 平滑后的命令只能朝请求值移动，不能越过请求值。尤其当请求速度
         * 已经下降、但上一拍仍保留正向加速度时，若按速度差乘积判断，命令
         * 会继续超过 NAV_TEST_SPEED_MAX_MPS。这里显式限制在上一拍与请求值之间。 */
    }
    if (state->command.target_speed_m_s < 0.0f)
    {
        state->command.target_speed_m_s = 0.0f;
    }
    app_nav_update_accel_command(state, current_speed_m_s,
                                 yaw_rate_rad_s, dt_s);
}

void app_nav_snapshot(const app_nav_state_t *state, app_nav_command_t *command)
{
    if ((state == NULL) || (command == NULL))
    {
        return;
    }

    *command = state->command;
}
