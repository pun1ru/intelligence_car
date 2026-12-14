#include "pure_pursuit.h"

#include <stddef.h>
#include <math.h>

/*
 * pure_pursuit 实现：见 pure_pursuit.h 开头的说明。
 * 每一步做四件事：找最近点 → 取前视点 → 算期望航向 → 按曲率定速度。
 */

#define PURE_PURSUIT_RAD_PER_DEG 0.017453292519943295f
#define PURE_PURSUIT_DEG_PER_RAD 57.29577951308232f
#define PURE_PURSUIT_MIN_CURVATURE 1.0e-6f
#define PURE_PURSUIT_MIN_SEGMENT_M 1.0e-6f
/* 判定"前方有弯"的曲率阈值：κ=1.0 对应半径 1 m。再缓的弯（例如回程线
 * y 从 0.62 缓慢并到 0.68，κ≈0.4）不触发弯道目标上限，避免把长直道
 * 误判成弯、把直道速度压在 0.8。 */
#define PURE_PURSUIT_CURVE_KAPPA_MIN 1.0f
#define PURE_PURSUIT_HEADING_SLOW_DEG 60.0f
#define PURE_PURSUIT_SPEED_CURVATURE_WINDOW_M 0.30f

/* 把角度收进 [-180, 180]，跨界时走短边 */
static float pure_pursuit_wrap_deg(float angle_deg)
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

static float pure_pursuit_distance(float ax, float ay, float bx, float by)
{
    float dx = bx - ax;
    float dy = by - ay;

    return sqrtf(dx * dx + dy * dy);
}

/* 路径在 index 处的有符号离散曲率，正值表示左转、负值表示右转。
 * 平滑限速必须先保留方向再相加，否则直线上的左右交替台阶会被当成连续弯；
 * 对外仍通过下面的绝对值接口供单点限速使用。 */
static float pure_pursuit_signed_curvature_at(
    const pure_pursuit_point_t *path, uint16_t count, uint16_t index)
{
    float dx1;
    float dy1;
    float dx2;
    float dy2;
    float length1;
    float length2;
    float cross;
    float dot;
    float angle;

    if ((path == NULL) || (index == 0U) ||
        ((uint16_t)(index + 1U) >= count))
    {
        return 0.0f;
    }

    dx1 = path[index].x_m - path[index - 1U].x_m;
    dy1 = path[index].y_m - path[index - 1U].y_m;
    dx2 = path[index + 1U].x_m - path[index].x_m;
    dy2 = path[index + 1U].y_m - path[index].y_m;
    length1 = sqrtf(dx1 * dx1 + dy1 * dy1);
    length2 = sqrtf(dx2 * dx2 + dy2 * dy2);
    if ((length1 < PURE_PURSUIT_MIN_SEGMENT_M) ||
        (length2 < PURE_PURSUIT_MIN_SEGMENT_M))
    {
        return 0.0f;
    }

    cross = dx1 * dy2 - dy1 * dx2;
    dot = dx1 * dx2 + dy1 * dy2;
    angle = atan2f(cross, dot);
    return angle / ((length1 + length2) * 0.5f);
}

static float pure_pursuit_curvature_at(const pure_pursuit_point_t *path,
                                       uint16_t count, uint16_t index)
{
    return fabsf(pure_pursuit_signed_curvature_at(path, count, index));
}

/* 速度限速用带窗口平均的路径曲率。0.05 m 密点上的单点曲率噪声很大，
 * 直接拿相邻三点会把长直线误判成弯。先累加有符号曲率，让直线上的
 * 左右交替台阶相互抵消，再取绝对值；平滑只用于限速，不改变转向指令。 */
static float pure_pursuit_smoothed_signed_curvature(
    const pure_pursuit_point_t *path, uint16_t count, uint16_t index,
    float window_m)
{
    uint16_t i;
    uint16_t samples = 0U;
    float sum = 0.0f;
    float arc_m = 0.0f;

    if ((path == NULL) || (count == 0U) || (window_m <= 0.0f))
    {
        return 0.0f;
    }
    for (i = index; (i > 0U) && (arc_m < window_m); )
    {
        sum += pure_pursuit_signed_curvature_at(path, count, i);
        samples++;
        arc_m += pure_pursuit_distance(path[i - 1U].x_m,
                                       path[i - 1U].y_m,
                                       path[i].x_m, path[i].y_m);
        i--;
    }
    arc_m = 0.0f;
    for (i = index; (uint16_t)(i + 1U) < count && (arc_m < window_m); )
    {
        sum += pure_pursuit_signed_curvature_at(path, count, i);
        samples++;
        arc_m += pure_pursuit_distance(path[i].x_m, path[i].y_m,
                                       path[i + 1U].x_m,
                                       path[i + 1U].y_m);
        i++;
    }
    return (samples > 0U) ? (sum / (float)samples) : 0.0f;
}

static float pure_pursuit_smoothed_curvature(
    const pure_pursuit_point_t *path, uint16_t count, uint16_t index,
    float window_m)
{
    return fabsf(pure_pursuit_smoothed_signed_curvature(
        path, count, index, window_m));
}

/* 某条曲率对应的弯速：v = sqrt(ay_max / kappa)，再限到 [min, max]。
 * kappa≈0（直线）取上限。 */
static float pure_pursuit_curve_speed(const pure_pursuit_config_t *config,
                                      float curvature)
{
    float ay_limit;
    float large_radius_offset;
    float radius;
    float speed;

    if (curvature > PURE_PURSUIT_MIN_CURVATURE)
    {
        radius = 1.0f / curvature;
        if ((config->small_radius_max_m > 0.0f) &&
            (radius <= config->small_radius_max_m))
        {
            if (radius <= config->small_radius_min_m)
            {
                speed = config->small_radius_min_speed_m_s;
            }
            else if (radius <= config->small_radius_knee_m)
            {
                speed = config->small_radius_min_speed_m_s +
                    (radius - config->small_radius_min_m) *
                    (config->small_radius_knee_speed_m_s -
                     config->small_radius_min_speed_m_s) /
                    (config->small_radius_knee_m -
                     config->small_radius_min_m);
            }
            else
            {
                speed = config->small_radius_knee_speed_m_s +
                    (radius - config->small_radius_knee_m) *
                    (config->small_radius_max_speed_m_s -
                     config->small_radius_knee_speed_m_s) /
                    (config->small_radius_max_m -
                     config->small_radius_knee_m);
            }
        }
        else
        {
            ay_limit = config->ay_max_m_s2;
            if (config->ay_radius_gain_m_s2_per_m > 0.0f)
            {
                ay_limit += config->ay_radius_gain_m_s2_per_m * radius;
            }
            speed = sqrtf(ay_limit / curvature);
            if (config->small_radius_max_m > 0.0f)
            {
                large_radius_offset =
                    config->large_radius_speed_offset_m_s;
                if ((config->large_radius_speed_offset_full_m >
                     config->small_radius_max_m) &&
                    (radius < config->large_radius_speed_offset_full_m))
                {
                    large_radius_offset *=
                        (radius - config->small_radius_max_m) /
                        (config->large_radius_speed_offset_full_m -
                         config->small_radius_max_m);
                }
                speed += large_radius_offset;
            }
        }
    }
    else
    {
        speed = config->speed_max_m_s;
    }
    if (speed < config->speed_min_m_s)
    {
        speed = config->speed_min_m_s;
    }
    if (speed > config->speed_max_m_s)
    {
        speed = config->speed_max_m_s;
    }
    return speed;
}

/* 从 start 点沿路径向前 preview_m 米，按"制动距离"给出当前允许速度。
 *
 * 对当前点及每个前方点 index：
 *   s       = 从最近点到该点的路径弧长（当前点 s=0）；
 *   v_curve = sqrt(ay_max / kappa)，该点曲率允许的弯速；
 *   v_allowed = sqrt(v_curve^2 + 2 * preview_decel * s)，
 *               即"现在以 preview_decel 匀减速，到该点时刚好降到 v_curve"。
 * 取所有点的最小值作为当前目标速度。
 *
 * 这和旧版"取预览范围内最大曲率、直接按弯速限速"的区别：
 *   - 直道：远处的弯只按制动距离逐步压低速度，不会一看到弯就把目标砍到弯速；
 *   - 弯里：当前点的 v_curve 自然把速度压低，远处更急的弯仍会按距离提前限速；
 *   - preview_decel = 0 时退回旧行为（预览内直接按弯速，保守）。
 *
 * 用制动距离而不是"弯道里不识别"，是因为 S 弯连续时下一个弯可能就在当前弯
 * 出口外；只看当前点会漏掉它。 */
static float pure_pursuit_preview_speed_limit(
    const pure_pursuit_point_t *path, uint16_t count, uint16_t start,
    const pure_pursuit_config_t *config)
{
    uint16_t index;
    float traveled_m = 0.0f;
    float limit;
    uint8_t curve_detected = 0U;

    if ((path == NULL) || (config == NULL) || (count < 3U) ||
        (start >= (uint16_t)(count - 1U)) ||
        !(config->preview_m > 0.0f) ||
        !(config->ay_max_m_s2 > 0.0f))
    {
        return config->speed_max_m_s;
    }

    /* 当前点的弯速也要算：只从 start+1 开始的话，车已经进弯时下一个点的
     * 曲率可能已经在变小，目标会高于当前弯的实际允许速度。这里必须和转向
     * 限速使用同一套平滑曲率：20.13 回程直线只有约 1 mm 的点间数值起伏，
     * 但原始相邻三点曲率会瞬间达到约 0.4，1/kappa 把直线误压到约 2.12 m/s。 */
    {
        float start_curvature = pure_pursuit_smoothed_curvature(
            path, count, start, PURE_PURSUIT_SPEED_CURVATURE_WINDOW_M);

        if (start_curvature >= PURE_PURSUIT_CURVE_KAPPA_MIN)
        {
            curve_detected = 1U;
        }
        limit = pure_pursuit_curve_speed(config, start_curvature);
    }

    for (index = (uint16_t)(start + 1U); index < count; index++)
    {
        float segment = pure_pursuit_distance(path[index - 1U].x_m,
                                              path[index - 1U].y_m,
                                              path[index].x_m,
                                              path[index].y_m);
        float curvature;
        float curve_speed;
        float allowed_speed;

        if (segment < PURE_PURSUIT_MIN_SEGMENT_M)
        {
            continue;
        }
        traveled_m += segment;
        if (traveled_m > config->preview_m)
        {
            break;
        }

        curvature = pure_pursuit_smoothed_curvature(
            path, count, index, PURE_PURSUIT_SPEED_CURVATURE_WINDOW_M);
        if (curvature >= PURE_PURSUIT_CURVE_KAPPA_MIN)
        {
            curve_detected = 1U;
        }
        curve_speed = pure_pursuit_curve_speed(config, curvature);

        if (config->preview_decel_m_s2 > 0.0f)
        {
            allowed_speed = sqrtf(curve_speed * curve_speed +
                                  2.0f * config->preview_decel_m_s2 *
                                      traveled_m);
        }
        else
        {
            allowed_speed = curve_speed;
        }
        if (allowed_speed > config->speed_max_m_s)
        {
            allowed_speed = config->speed_max_m_s;
        }
        if (allowed_speed < limit)
        {
            limit = allowed_speed;
        }
    }

    /* 弯道目标上限：preview 内只要有弯，就把目标压到 curve_speed_max，
     * 包括弯前的直道接近段。否则速度目标会在弯前保持 speed_max、到弯口
     * 再大刹车，后倾碰底板；当前按用户要求设为 2.00，但紧弯仍受 AY/κ
     * 和制动距离包络限制，不会强行拉到 2.00。 */
    if ((config->curve_speed_max_m_s > 0.0f) && (curve_detected != 0U) &&
        (limit > config->curve_speed_max_m_s))
    {
        limit = config->curve_speed_max_m_s;
    }
    return limit;
}

/* 配置合法性：非法时宁可不算，也不要用奇怪的参数开车。
 * preview_m / ay_max_m_s2 / preview_decel_m_s2 / curve_speed_max_m_s 允许为 0
 * （关闭或退回旧行为），但不能是 NaN；preview_decel_m_s2 不能为负；
 * curve_speed_max_m_s 非 0 时不能低于 speed_min_m_s。 */
static uint8_t pure_pursuit_config_valid(const pure_pursuit_config_t *config)
{
    return ((config != NULL) && isfinite(config->lookahead_m) &&
            (config->lookahead_m > 0.0f) &&
            isfinite(config->lookahead_curve_max_m) &&
            (config->lookahead_curve_max_m >= 0.0f) &&
            isfinite(config->speed_max_m_s) &&
            isfinite(config->speed_min_m_s) && isfinite(config->slow_radius_m) &&
            (config->slow_radius_m > 0.0f) && isfinite(config->preview_m) &&
            (config->preview_m >= 0.0f) && isfinite(config->ay_max_m_s2) &&
            (config->ay_max_m_s2 >= 0.0f) &&
            isfinite(config->ay_radius_gain_m_s2_per_m) &&
            (config->ay_radius_gain_m_s2_per_m >= 0.0f) &&
            isfinite(config->preview_decel_m_s2) &&
            (config->preview_decel_m_s2 >= 0.0f) &&
            isfinite(config->curve_speed_max_m_s) &&
            ((config->curve_speed_max_m_s == 0.0f) ||
             (config->curve_speed_max_m_s >= config->speed_min_m_s)) &&
            isfinite(config->goal_radius_m)) ? 1U : 0U;
}

void pure_pursuit_init(pure_pursuit_state_t *state)
{
    if (state == NULL)
    {
        return;
    }

    state->index = 0U;
    state->started = 0U;
}

/* 在 state->index 之后找离车最近的路径点。只往后找是为了让前视点单调前进：
 * 路径来回交叉时（比如绕锥桶回来），否则会退回到前一段上。 */
static uint16_t pure_pursuit_closest_index(const pure_pursuit_point_t *path,
                                           uint16_t count, uint16_t from,
                                           float x_m, float y_m)
{
    uint16_t index;
    uint16_t best_index = from;
    float best_distance = pure_pursuit_distance(x_m, y_m, path[from].x_m,
                                                path[from].y_m);

    for (index = (uint16_t)(from + 1U); index < count; index++)
    {
        float distance = pure_pursuit_distance(x_m, y_m, path[index].x_m,
                                               path[index].y_m);

        if (distance < best_distance)
        {
            best_distance = distance;
            best_index = index;
        }
    }
    return best_index;
}

/* 沿路径往前走，累积弧长到前视距离的那个点就是前视点。
 * 注意是"沿路径量"而不是"车到点的直线距离"：后者在车略微越过最近点时会把
 * 前视点判到车身后面，于是算出一个要求倒退的航向。
 *
 * 如果剩余路径不够一个前视距离（快到终点了），就沿最后一段的方向把前视点
 * **延伸到路径终点之外**。否则前视点会退化成"最后一个点"，车哪怕只偏了几
 * 厘米，也会斜着直插终点、到点才回正——实车表现为终点前走斜线。 */
static uint16_t pure_pursuit_lookahead_index(const pure_pursuit_point_t *path,
                                             uint16_t count, uint16_t closest,
                                             float lookahead_m, float *target_x,
                                             float *target_y)
{
    uint16_t index;
    uint16_t target = closest;
    float arc_length = 0.0f;

    for (index = (uint16_t)(closest + 1U); index < count; index++)
    {
        float seg = pure_pursuit_distance(path[index - 1U].x_m,
                                          path[index - 1U].y_m,
                                          path[index].x_m, path[index].y_m);

        if (seg <= 0.0f)
        {
            /* 重复点：没有长度，跳过，避免下面除以 0 */
            target = index;
            continue;
        }
        if (arc_length + seg >= lookahead_m)
        {
            /* 前视距离落在这一段的中间：按比例插值，取"正好走了一个前视距离"
             * 的那个点。不插值就会退到这一段末尾的路径点上——直线段点稀时
             * 前视点会一下跳到很远的点（甚至直接跳到终点），车就斜着抄近路。 */
            float ratio = (lookahead_m - arc_length) / seg;

            if (ratio < 0.0f)
            {
                ratio = 0.0f;
            }
            else if (ratio > 1.0f)
            {
                ratio = 1.0f;
            }
            *target_x = path[index - 1U].x_m +
                        (path[index].x_m - path[index - 1U].x_m) * ratio;
            *target_y = path[index - 1U].y_m +
                        (path[index].y_m - path[index - 1U].y_m) * ratio;
            return index;
        }
        arc_length += seg;
        target = index;
    }
    if ((target == (uint16_t)(count - 1U)) && (arc_length < lookahead_m) &&
        (count >= 2U))
    {
        float sx = path[count - 1U].x_m - path[count - 2U].x_m;
        float sy = path[count - 1U].y_m - path[count - 2U].y_m;
        float length = sqrtf(sx * sx + sy * sy);

        if (length > 0.0f)
        {
            float extra = (lookahead_m - arc_length) / length;

            *target_x = path[count - 1U].x_m + sx * extra;
            *target_y = path[count - 1U].y_m + sy * extra;
            return target;
        }
    }
    *target_x = path[target].x_m;
    *target_y = path[target].y_m;
    return target;
}

/* 横向偏差：车到"最近点→下一点"这条线的有符号距离，正表示车在路径左侧 */
static float pure_pursuit_cross_track(const pure_pursuit_point_t *path,
                                      uint16_t count, uint16_t closest,
                                      float x_m, float y_m)
{
    uint16_t next = ((uint16_t)(closest + 1U) < count) ?
        (uint16_t)(closest + 1U) : closest;
    float vx = path[next].x_m - path[closest].x_m;
    float vy = path[next].y_m - path[closest].y_m;
    float wx = x_m - path[closest].x_m;
    float wy = y_m - path[closest].y_m;
    float length = sqrtf(vx * vx + vy * vy);

    if (length <= 0.0f)
    {
        /* 只有一个点：方向未知，只给距离大小 */
        return sqrtf(wx * wx + wy * wy);
    }
    /* 二维叉积 v × w 的符号就是左右，除以线段长度得到垂直距离 */
    return (vx * wy - vy * wx) / length;
}

uint8_t pure_pursuit_step(const pure_pursuit_config_t *config,
                          pure_pursuit_state_t *state,
                          const pure_pursuit_point_t *path, uint16_t count,
                          float x_m, float y_m, float heading_deg,
                          pure_pursuit_output_t *output)
{
    uint16_t closest;
    uint16_t target;
    float dx;
    float dy;
    float target_heading_deg;
    float yaw_error_deg;
    float curvature;
    float radius;
    float speed;
    float target_x;
    float target_y;
    float lookahead_m;
    float path_curvature;

    if ((pure_pursuit_config_valid(config) == 0U) || (state == NULL) ||
        (path == NULL) || (output == NULL) || (count == 0U) ||
        !isfinite(x_m) || !isfinite(y_m) || !isfinite(heading_deg))
    {
        return 0U;
    }
    if (state->index >= count)
    {
        /* 路径变短或状态过期：退回到最后一个点而不是越界 */
        state->index = (uint16_t)(count - 1U);
    }

    closest = pure_pursuit_closest_index(path, count, state->index, x_m, y_m);

    /* 高速直道允许长前视（0.50 m）压 yaw 摆，但当前路径曲率大时收回到
     * lookahead_curve_max_m（0.30 m），避免在 U 型弯出口/弯里切内线。 */
    lookahead_m = config->lookahead_m;
    if ((config->lookahead_curve_max_m > 0.0f) &&
        (lookahead_m > config->lookahead_curve_max_m))
    {
        path_curvature = pure_pursuit_curvature_at(path, count, closest);
        if (path_curvature >= PURE_PURSUIT_CURVE_KAPPA_MIN)
        {
            lookahead_m = config->lookahead_curve_max_m;
        }
    }

    target = pure_pursuit_lookahead_index(path, count, closest,
                                          lookahead_m, &target_x,
                                          &target_y);

    /* 期望航向 = 车指向当前前视点的方向（前视点可能在终点外的延长线上） */
    dx = target_x - x_m;
    dy = target_y - y_m;
    if ((fabsf(dx) < 1.0e-6f) && (fabsf(dy) < 1.0e-6f))
    {
        /* 车正好压在前视点上：保持当前航向，别把 atan2(0,0) 的噪声当指令 */
        target_heading_deg = heading_deg;
    }
    else
    {
        target_heading_deg = atan2f(dy, dx) * PURE_PURSUIT_DEG_PER_RAD;
    }
    yaw_error_deg = pure_pursuit_wrap_deg(target_heading_deg - heading_deg);

    /* 速度限速使用路径本身的几何曲率，而不是横向误差换算出的曲率。
     * 后者在长直道上会把少量横向偏差误判成弯道，导致目标速度被困在
     * 较低值；只有航向误差大到无法靠正常转向修正时，才叠加航向曲率
     * 限速。转向指令仍使用前视点与 yaw_error，几何跟踪行为不变。 */
    curvature = pure_pursuit_smoothed_curvature(
        path, count, closest, PURE_PURSUIT_SPEED_CURVATURE_WINDOW_M);
    if (count >= 2U)
    {
        uint16_t tangent_from = (closest > 0U) ?
            (uint16_t)(closest - 1U) : closest;
        uint16_t tangent_to = (closest + 1U < count) ?
            (uint16_t)(closest + 1U) : closest;
        float path_dx = path[tangent_to].x_m - path[tangent_from].x_m;
        float path_dy = path[tangent_to].y_m - path[tangent_from].y_m;
        float path_heading_deg;
        float heading_delta_deg;

        if ((fabsf(path_dx) > 1.0e-6f) || (fabsf(path_dy) > 1.0e-6f))
        {
            path_heading_deg = atan2f(path_dy, path_dx) *
                               PURE_PURSUIT_DEG_PER_RAD;
            heading_delta_deg = pure_pursuit_wrap_deg(path_heading_deg -
                                                      heading_deg);
            if (fabsf(heading_delta_deg) > PURE_PURSUIT_HEADING_SLOW_DEG)
            {
                float heading_curvature =
                    2.0f * sinf(heading_delta_deg *
                                PURE_PURSUIT_RAD_PER_DEG) / lookahead_m;

                if (fabsf(heading_curvature) > fabsf(curvature))
                {
                    curvature = heading_curvature;
                }
            }
        }
    }
    radius = (fabsf(curvature) > PURE_PURSUIT_MIN_CURVATURE) ?
        (1.0f / fabsf(curvature)) : config->slow_radius_m;
    if (radius >= config->slow_radius_m)
    {
        speed = config->speed_max_m_s;
    }
    else
    {
        speed = config->speed_max_m_s * (radius / config->slow_radius_m);
        if (speed < config->speed_min_m_s)
        {
            speed = config->speed_min_m_s;
        }
    }
    if (speed > config->speed_max_m_s)
    {
        speed = config->speed_max_m_s;
    }
    /* 进弯前限速：按前方 preview_m 米内的路径曲率算"制动距离包络"。
     * 当前航向误差很小时，上面的几何曲率估计会以为"还是直线"，等到误差
     * 变大已经来不及；这一项用路径几何提前、平缓地把速度降下来，
     * 避免速度环后倾顶满后底板/侧倾触地。 */
    if ((config->preview_m > 0.0f) && (config->ay_max_m_s2 > 0.0f))
    {
        float preview_speed = pure_pursuit_preview_speed_limit(
            path, count, closest, config);

        if (preview_speed < speed)
        {
            speed = preview_speed;
        }
    }

    output->target_speed_m_s = speed;
    output->target_heading_deg = target_heading_deg;
    output->yaw_error_deg = yaw_error_deg;
    output->cross_track_m = pure_pursuit_cross_track(path, count, closest,
                                                     x_m, y_m);
    output->path_curvature_per_m =
        pure_pursuit_smoothed_signed_curvature(
            path, count, closest, PURE_PURSUIT_SPEED_CURVATURE_WINDOW_M);
    output->target_index = target;
    output->finished =
        (((closest == (uint16_t)(count - 1U)) &&
          (pure_pursuit_distance(x_m, y_m, path[closest].x_m,
                                 path[closest].y_m) <= config->goal_radius_m)) ?
         1U : 0U);

    state->index = closest;
    state->started = 1U;
    return 1U;
}
