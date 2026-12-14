#include "app_control.h"

#include <math.h>
#include "app_balance.h"
#include "app_encoder.h"
#include "drv_io.h"
#include "drv_motion.h"
#include "general_define.h"

#if (CONTROL_TASK_PERIOD_MS != BALANCE_ANGLE_PERIOD_MS) || \
    ((WHEEL_SPEED_LOOP_PERIOD_MS % CONTROL_TASK_PERIOD_MS) != 0U)
#error Control task must match the angle loop and divide the wheel speed loop period.
#endif
#if (BALANCE_SPEED_PERIOD_MS % WHEEL_SPEED_LOOP_PERIOD_MS) != 0U
#error Balance speed loop period must be a multiple of wheel sampling period.
#endif

static app_balance_t wheel_test_control;
static app_balance_t angle_control;
static uint8_t wheel_test_initialized;
static uint8_t balance_fault_latched;
static uint32_t wheel_elapsed_ms;
static uint16_t test_left_duty;
static uint16_t test_right_duty;
static float speed_left_sum_m_s;
static float speed_right_sum_m_s;
static float speed_left_m_s;
static float speed_right_m_s;
static uint32_t speed_sample_count;
static uint32_t wheel_lift_age_ms;
static uint32_t wheel_lift_clear_age_ms;
static uint8_t wheel_lift_detected;
static uint8_t wheel_test_active;
static app_control_telemetry_t control_telemetry;

uint8_t app_control_apply_pid_update(uint8_t controller, uint8_t parameter,
                                     float value)
{
    uint8_t updated;

    if (wheel_test_initialized == 0U)
    {
        app_balance_init(&wheel_test_control);
        app_balance_init(&angle_control);
        wheel_test_initialized = 1U;
    }
    updated = app_balance_update_pid(&wheel_test_control, controller,
                                     parameter, value);
    if (app_balance_update_pid(&angle_control, controller, parameter, value) == 0U)
    {
        updated = 0U;
    }
    return updated;
}

void app_control_apply_feedforward(float value)
{
    if (wheel_test_initialized == 0U)
    {
        app_balance_init(&wheel_test_control);
        app_balance_init(&angle_control);
        wheel_test_initialized = 1U;
    }
    app_balance_set_wheel_feedforward(&wheel_test_control, value);
    app_balance_set_wheel_feedforward(&angle_control, value);
}

void app_control_apply_steering_feedforward(float value)
{
    if (wheel_test_initialized == 0U)
    {
        app_balance_init(&wheel_test_control);
        app_balance_init(&angle_control);
        wheel_test_initialized = 1U;
    }
    app_balance_set_steering_feedforward(&wheel_test_control, value);
    app_balance_set_steering_feedforward(&angle_control, value);
}

void app_control_set_steering_enabled(uint8_t enabled)
{
    if (wheel_test_initialized == 0U)
    {
        app_balance_init(&wheel_test_control);
        app_balance_init(&angle_control);
        wheel_test_initialized = 1U;
    }
    app_balance_set_steering_enabled(&wheel_test_control, enabled);
    app_balance_set_steering_enabled(&angle_control, enabled);
}

void app_control_get_telemetry(app_control_telemetry_t *telemetry)
{
    if (telemetry != NULL)
    {
        *telemetry = control_telemetry;
        telemetry->left_speed_m_s = speed_left_m_s;
        telemetry->right_speed_m_s = speed_right_m_s;
        telemetry->target_pitch_deg = angle_control.target_tilt_deg;
        telemetry->lift_detected = wheel_lift_detected;
        drv_motion_get_signed(&telemetry->left_pwm, &telemetry->right_pwm);
    }
}

static uint32_t saturating_add_ms(uint32_t value, uint32_t increment)
{
    return (UINT32_MAX - value < increment) ? UINT32_MAX : value + increment;
}

static void reset_lift_detection(void)
{
    wheel_lift_age_ms = 0U;
    wheel_lift_clear_age_ms = 0U;
    wheel_lift_detected = 0U;
    control_telemetry.lift_detected = 0U;
}

static void update_lift_detection(const app_state_t *state,
                                  const app_encoder_motion_t *motion,
                                  uint8_t sample_valid)
{
    float left_speed;
    float right_speed;
    float target_speed = 0.0f;
    float max_speed;
    float speed_difference;
    float max_pwm;
    int16_t left_pwm = 0;
    int16_t right_pwm = 0;
    uint8_t abnormal = 0U;
    uint8_t steering_active = 0U;

    if ((sample_valid != 0U) && (motion != NULL))
    {
        left_speed = fabsf(motion->left.speed_m_s);
        right_speed = fabsf(motion->right.speed_m_s);
        max_speed = (left_speed > right_speed) ? left_speed : right_speed;
        speed_difference = fabsf(motion->left.speed_m_s -
                                 motion->right.speed_m_s);
        if ((state != NULL) && isfinite(state->target_speed_m_s))
        {
            target_speed = state->target_speed_m_s;
            steering_active = (state->steering_enabled != 0U) &&
                              (state->vehicle_mode != APP_VEHICLE_SUPPORT);
        }
        drv_motion_get_signed(&left_pwm, &right_pwm);
        max_pwm = (fabsf((float)left_pwm) > fabsf((float)right_pwm)) ?
                  fabsf((float)left_pwm) : fabsf((float)right_pwm);

        /* Encoder speed alone cannot prove that the chassis is airborne. A
         * motor command gate rejects hand-spun wheels while protected, and
         * the three speed tests cover runaway speed, free spin at zero target,
         * and one-wheel abnormality. */
        if ((max_pwm >= VEHICLE_LIFT_MIN_PWM_DUTY) &&
            ((max_speed >= VEHICLE_LIFT_MAX_WHEEL_SPEED_MPS) ||
             ((steering_active == 0U) &&
              (fabsf(target_speed) <= VEHICLE_LIFT_TARGET_SPEED_EPS_MPS) &&
              (max_speed >= VEHICLE_LIFT_FREE_SPIN_SPEED_MPS)) ||
             ((steering_active == 0U) &&
              (max_speed >= VEHICLE_LIFT_MIN_SPEED_MPS) &&
              (speed_difference >= VEHICLE_LIFT_SPEED_DIFF_MPS))))
        {
            abnormal = 1U;
        }
    }

    if (abnormal != 0U)
    {
        wheel_lift_age_ms = saturating_add_ms(
            wheel_lift_age_ms, WHEEL_SPEED_LOOP_PERIOD_MS);
        wheel_lift_clear_age_ms = 0U;
        if (wheel_lift_age_ms >= VEHICLE_LIFT_DETECT_MS)
        {
            wheel_lift_detected = 1U;
        }
    }
    else
    {
        wheel_lift_age_ms = 0U;
        wheel_lift_clear_age_ms = saturating_add_ms(
            wheel_lift_clear_age_ms, WHEEL_SPEED_LOOP_PERIOD_MS);
        if (wheel_lift_clear_age_ms >= VEHICLE_LIFT_CLEAR_MS)
        {
            wheel_lift_detected = 0U;
        }
    }
    control_telemetry.lift_detected = wheel_lift_detected;
}

static void reset_speed_feedback(void)
{
    speed_left_sum_m_s = 0.0f;
    speed_right_sum_m_s = 0.0f;
    speed_left_m_s = 0.0f;
    speed_right_m_s = 0.0f;
    speed_sample_count = 0U;
    control_telemetry.wheel_valid = 0U;
    reset_lift_detection();
}

static uint16_t test_duty(int32_t pwm)
{
    if (pwm <= 0)
    {
        return 0U;
    }
    if (pwm > (int32_t)MOTOR_TEST_MAX_PWM_DUTY)
    {
        return MOTOR_TEST_MAX_PWM_DUTY;
    }
    return (uint16_t)pwm;
}

uint8_t app_control_step(const app_state_t *state,
                         const app_attitude_t *attitude,
                         const app_nav_command_t *nav)
{
    app_encoder_sample_t counts;
    app_encoder_motion_t motion = {0};
    app_balance_output_t output;
    uint8_t sample_ready = 0U;
    uint8_t sample_valid = 0U;
    uint8_t test_enabled;
    uint8_t left_pressed;
    uint8_t right_pressed;
    /* 只有"正处于导航状态 + 收到有效跟踪指令"才让领航员接管，其余情况一律回到
     * 状态机的目标值（导航状态下默认是 0，也就是原地平衡，不会乱跑）。 */
    uint8_t navigating = 0U;
    uint8_t nav_used = 0U;
    float effective_speed_m_s;
    float effective_accel_m_s2;
    float effective_yaw_deg;
    uint8_t accel_command_valid;

    if (wheel_test_initialized == 0U)
    {
        app_balance_init(&wheel_test_control);
        app_balance_init(&angle_control);
        wheel_test_initialized = 1U;
    }

    /* 先按"没有跟踪"填一遍实际目标值，下面真正跟路线时再覆盖；
     * 这样保护、校准、台架测试这些提前返回的分支也不会把旧值留在遥测里。 */
    control_telemetry.nav_active = 0U;
    control_telemetry.effective_speed_m_s =
        ((state != NULL) && isfinite(state->target_speed_m_s)) ?
        state->target_speed_m_s : 0.0f;
    control_telemetry.effective_yaw_deg =
        ((state != NULL) && isfinite(state->target_yaw_deg)) ?
        state->target_yaw_deg : 0.0f;

    wheel_elapsed_ms += CONTROL_TASK_PERIOD_MS;
    if (wheel_elapsed_ms >= WHEEL_SPEED_LOOP_PERIOD_MS)
    {
        drv_motion_read_encoder_delta(&counts.left_count, &counts.right_count);
        control_telemetry.left_delta_count = counts.left_count;
        control_telemetry.right_delta_count = counts.right_count;
        wheel_elapsed_ms = 0U;
        sample_ready = 1U;
        sample_valid = app_encoder_convert(&counts,
            (float)WHEEL_SPEED_LOOP_PERIOD_MS / 1000.0f, &motion);
        if (sample_valid != 0U)
        {
            control_telemetry.wheel_valid = 1U;
            speed_left_sum_m_s += motion.left.speed_m_s;
            speed_right_sum_m_s += motion.right.speed_m_s;
            speed_sample_count++;
            if (speed_sample_count >=
                (BALANCE_SPEED_PERIOD_MS / WHEEL_SPEED_LOOP_PERIOD_MS))
            {
                speed_left_m_s = speed_left_sum_m_s /
                    (float)speed_sample_count;
                speed_right_m_s = speed_right_sum_m_s /
                    (float)speed_sample_count;
                speed_left_sum_m_s = 0.0f;
                speed_right_sum_m_s = 0.0f;
                speed_sample_count = 0U;
            }
        }
        update_lift_detection(state, &motion, sample_valid);
    }
    test_enabled = drv_io_calibration_switches_on();
    if (test_enabled != 0U)
    {
        if (wheel_test_active == 0U)
        {
            /* Clear stale feedback once when the bench test starts.  Clearing
             * it every cycle also erased the wheel-speed telemetry, so the
             * host monitor always read zero while the test was running. */
            reset_speed_feedback();
        }
        wheel_test_active = 1U;
        app_balance_reset(&angle_control);
        left_pressed = drv_io_button_pressed(DRV_IO_BUTTON_C15);
        right_pressed = drv_io_button_pressed(DRV_IO_BUTTON_C14);
        if (left_pressed == 0U)
        {
            control_pid_reset(&wheel_test_control.wheel_left);
            test_left_duty = 0U;
        }
        if (right_pressed == 0U)
        {
            control_pid_reset(&wheel_test_control.wheel_right);
            test_right_duty = 0U;
        }
        if ((left_pressed == 0U) && (right_pressed == 0U))
        {
            app_balance_reset(&wheel_test_control);
        }
        else if ((sample_ready != 0U) && (sample_valid != 0U))
        {
            app_balance_wheel_speed_step(&wheel_test_control,
                (left_pressed != 0U) ? MOTOR_TEST_TARGET_SPEED_MPS : 0.0f,
                (right_pressed != 0U) ? MOTOR_TEST_TARGET_SPEED_MPS : 0.0f,
                (left_pressed != 0U) ? fabsf(motion.left.speed_m_s) : 0.0f,
                (right_pressed != 0U) ? fabsf(motion.right.speed_m_s) : 0.0f,
                &output);
            test_left_duty = (left_pressed != 0U) ?
                test_duty(output.left_pwm) : 0U;
            test_right_duty = (right_pressed != 0U) ?
                test_duty(output.right_pwm) : 0U;
        }
        else if (sample_ready != 0U)
        {
            app_balance_reset(&wheel_test_control);
            test_left_duty = 0U;
            test_right_duty = 0U;
        }
        drv_motion_set_signed((int32_t)test_left_duty,
                              (int32_t)test_right_duty);
        return 0U;
    }

    app_balance_reset(&wheel_test_control);
    wheel_test_active = 0U;
    test_left_duty = 0U;
    test_right_duty = 0U;
    if ((state != NULL) && (state->vehicle_mode == APP_VEHICLE_PROTECT))
    {
        balance_fault_latched = 0U;
    }
    if ((drv_io_calibration_switches_off() == 0U) || (state == NULL) ||
        (state->control_mode == APP_STATE_CALIBRATION) ||
        (app_state_balance_enabled(state) == 0U))
    {
        app_balance_reset(&angle_control);
        reset_speed_feedback();
        drv_motion_set_signed(0, 0);
        return 0U;
    }
    if ((balance_fault_latched != 0U) || (attitude == NULL) ||
        ((sample_ready != 0U) && (sample_valid == 0U)) ||
        !isfinite(state->target_speed_m_s) ||
        !isfinite(speed_left_m_s) || !isfinite(speed_right_m_s) ||
        !isfinite(attitude->pitch) ||
        !isfinite(attitude->pitch_rate_dps) ||
        (attitude->pitch > VEHICLE_FALL_FORWARD_PITCH_DEG) ||
        (attitude->pitch < VEHICLE_FALL_BACKWARD_PITCH_DEG))
    {
        balance_fault_latched = 1U;
        app_balance_reset(&angle_control);
        reset_speed_feedback();
        drv_motion_set_signed(0, 0);
        return 1U;
    }

    app_balance_set_pitch_target(&angle_control,
        (state->vehicle_mode == APP_VEHICLE_SUPPORT) ?
        BALANCE_SUPPORT_TARGET_PITCH_DEG : BALANCE_ANGLE_TARGET_PITCH_DEG);

    app_balance_set_wheel_feedforward(&angle_control,
                                      state->wheel_feedforward_gain);
    app_balance_set_steering_feedforward(&angle_control,
                                         state->steering_feedforward_gain);
    /* NAV_TRACKING_DRIVE_ENABLE 为 0 时只算不动：指令照常发布给上位机看，
     * 但控制环不用它，车保持原地平衡（见 general_define.h 的说明）。 */
    navigating = (state->vehicle_mode == APP_VEHICLE_NAVIGATION) ? 1U : 0U;
    nav_used = ((NAV_TRACKING_DRIVE_ENABLE != 0U) && (nav != NULL) &&
                (nav->active != 0U) && (navigating != 0U)) ? 1U : 0U;
    app_balance_set_path_curvature(
        &angle_control,
        (nav_used != 0U) ? nav->path_curvature_per_m : 0.0f);
    effective_speed_m_s = (nav_used != 0U) ? nav->target_speed_m_s :
                          state->target_speed_m_s;
    effective_accel_m_s2 = (nav_used != 0U) ? nav->target_accel_m_s2 : 0.0f;
    accel_command_valid = nav_used;
    effective_yaw_deg = (nav_used != 0U) ? nav->target_yaw_deg :
                        state->target_yaw_deg;
    /* 跟路线时必须开转向环，否则目标航向根本没人执行。导航状态下没有有效
     * 指令（按键暂停、位姿失效、路径为空、只算不动）也关掉转向环，避免车
     * 朝状态机里过期的 yaw 目标缓慢转向；支撑状态永远不开。 */
    app_balance_set_steering_enabled(&angle_control,
        (nav_used != 0U) ? 1U :
        (((state->vehicle_mode == APP_VEHICLE_SUPPORT) ||
          (navigating != 0U)) ? 0U : state->steering_enabled));
    app_balance_step(&angle_control, 1U, effective_speed_m_s,
                     effective_accel_m_s2, accel_command_valid,
                     attitude->pitch, attitude->pitch_rate_dps,
                     speed_left_m_s, speed_right_m_s,
                     effective_yaw_deg, attitude->yaw,
                     attitude->yaw_rate_dps, &output);
    /* 记下"控制环实际跟着的目标"，遥测用它；否则跟路线时上位机看到的还是 0 */
    control_telemetry.nav_active = nav_used;
    control_telemetry.effective_speed_m_s = effective_speed_m_s;
    control_telemetry.effective_yaw_deg = effective_yaw_deg;
    app_balance_apply(&output);
    return 0U;
}
