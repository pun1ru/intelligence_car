#ifndef GENERAL_DEFINE_H
#define GENERAL_DEFINE_H

#define STATE_TASK_PRIORITY 2
#define DECISION_TASK_PRIORITY 1
#define ESTIMATE_TASK_PRIORITY 3
#define CONTROL_TASK_PRIORITY 4
#define RECEIVE_TASK_PRIORITY 3
#define SEND_TASK_PRIORITY 1
#define DEBUG_TASK_PRIORITY 1

#define STATE_TASK_PERIOD_MS 10U
#define DECISION_TASK_PERIOD_MS 10U
#define ESTIMATE_TASK_PERIOD_MS 1U
#define CONTROL_TASK_PERIOD_MS 5U
#define RECEIVE_TASK_PERIOD_MS 1U

/* 0 = 比赛路径，1 = 1.5 m 直行 + 1.5 m 制动，
 * 2 = 1.0 m 直行 + R0.4 m 右转 180° + 1.0 m 制动，
 * 3 = 宿舍紧凑测试：1.2 m 直行 + R0.30 m 右转 180° + 0.7 m 制动，
 *     横向占位 0.60 m，适配宽约 0.98 m 的小场地。 */
/* 2026-12-17 前倾限幅 28° 直线测试已结束（run14/run15 显示前倾过冲到 33~35°
 * 且轮速冲高、PWM 近限幅，判定 28° 不稳定），恢复比赛路径 0U 与前倾限幅 24°。 */
#define NAV_TEST_PATH_MODE 0U
#define NAV_TEST_LEAD_STRAIGHT_M 1.0f
#define NAV_TEST_TURN_RADIUS_M 0.4f
#define NAV_TEST_TURN_ANGLE_DEG 180.0f
#define NAV_TEST_BRAKE_DISTANCE_M 1.0f
#define NAV_TEST_SPEED_MAX_MPS 7.0f
#define NAV_TEST_TURN_SPEED_MPS 4.5f
#define NAV_LATERAL_LIMIT_TEST_AY_MPS2 6.8f
#define NAV_TEST_TURN_ENTRY_OVERSPEED_MPS 0.0f
#define NAV_TEST_ACCEL_M_S2 4.0f
#define NAV_TEST_DECEL_LIMIT_M_S2 2.8f
#define NAV_TEST_ACCEL_ERROR_GAIN 4.0f
/* 测试模式使用三档 jerk：建立驱动平顺，收正加速度适度变缓，建立制动快速响应。 */
#define NAV_TEST_ACCEL_JERK_M_S3 3.0f
#define NAV_TEST_ACCEL_TRIM_JERK_M_S3 6.0f
#define NAV_TEST_ACCEL_FALL_JERK_M_S3 12.0f
#define NAV_TEST_CURVE_SLOW_RADIUS_M 0.01f
#define NAV_TEST_STRAIGHT_POINT_SPACING_M 0.05f
#define NAV_TEST_STRAIGHT_RUNAWAY_M 20.0f
#define NAV_TEST_STRAIGHT_RUNAWAY_MAX_POINTS 420U
/* 7.0 m/s 速度上限测试：20 m 轨迹中在 17 m 让目标速度归零，
 * 余下 3 m 只作为车辆响应与制动距离余量。 */
#define NAV_TEST_STRAIGHT_RUNAWAY_BRAKE_START_INDEX 160U
#define NAV_TEST_STRAIGHT_RUNAWAY_LAST_INDEX 340U
#define NAV_TEST_STRAIGHT_BRAKE_START_INDEX 30U
#define NAV_TEST_STRAIGHT_PATH_LAST_INDEX 60U
#define NAV_TEST_TURN_START_INDEX 20U
#define NAV_TEST_BRAKE_START_INDEX 46U
#define NAV_TEST_PATH_LAST_INDEX 66U
#define NAV_TEST_COMPACT_LEAD_STRAIGHT_M 1.2f
#define NAV_TEST_COMPACT_TURN_RADIUS_M 0.30f
#define NAV_TEST_COMPACT_BRAKE_DISTANCE_M 0.7f
#define NAV_TEST_COMPACT_TURN_START_INDEX 24U
#define NAV_TEST_COMPACT_BRAKE_START_INDEX 43U
#define NAV_TEST_COMPACT_PATH_LAST_INDEX 57U
#define NAV_TEST_MEDIUM_LEAD_STRAIGHT_M 3.0f
/* AY 标定当天只改这一行：按 0.40→1.30 步长 0.10 逐档测试。 */
#define NAV_TEST_MEDIUM_TURN_RADIUS_M 0.80f
#define NAV_TEST_MEDIUM_BRAKE_DISTANCE_M 2.0f
#define NAV_TEST_MEDIUM_TURN_START_INDEX 60U
#define NAV_TEST_MEDIUM_BRAKE_START_INDEX 141U
#define NAV_TEST_MEDIUM_PATH_LAST_INDEX 181U
#define NAV_TEST_MEDIUM_BRAKE_DECEL_M_S2 1.0f
#define NAV_TEST_MEDIUM_POINT_SPACING_M 0.05f
#define NAV_TEST_MEDIUM_MAX_POINTS 256U
#define NAV_TEST_LARGE_LEAD_STRAIGHT_M 1.0f
#define NAV_TEST_LARGE_TURN_RADIUS_M 0.80f
#define NAV_TEST_LARGE_BRAKE_DISTANCE_M 0.3f
#define NAV_TEST_LARGE_TURN_START_INDEX 20U
#define NAV_TEST_LARGE_BRAKE_START_INDEX 46U
#define NAV_TEST_LARGE_PATH_LAST_INDEX 52U
#define NAV_TEST_LARGE_BRAKE_DECEL_M_S2 1.0f
#define NAV_TEST_BRAKE_DECEL_M_S2 \
    ((NAV_TEST_TURN_SPEED_MPS * NAV_TEST_TURN_SPEED_MPS) / \
     (2.0f * NAV_TEST_BRAKE_DISTANCE_M))
#define NAV_TEST_COMPACT_BRAKE_DECEL_M_S2 1.0f
/* 比赛模式限速方案（2026-12-06 决定：以后统一用动态限速）：
 * NAV_COMPETITION_DYNAMIC_SPEED_ONLY=1 时，弯速由 pure_pursuit 按前方
 * 曲率和 AY(R) 在线计算，路径 inc 里的 nav_path_speed_cm_s[] 不参与。
 * 改成 0 才会去读每点限速表，此时必须先按实车能力重规划导出；
 * 当前 12.6 路径的表是按 v_max=0.6 的默认规划参数导出的，不能直接使用。
 * NAV_PATH_SPEED_TABLE_ENABLE 只在 DYNAMIC_SPEED_ONLY=0 时生效：
 * 1 = 读 nav_path_speed_cm_s[]；0 = 回退到手写索引区间。
 * 测试模式不受影响。 */
#define NAV_PATH_SPEED_TABLE_ENABLE 1U
#define NAV_COMPETITION_DYNAMIC_SPEED_ONLY 1U
/* 比赛最后直道与终点后尾段（12.17 路径）：
 * - 最后直道从索引 225 起允许按 4.0 m/s² 加速到 7.0 m/s；
 * - 索引 403 为回程通过 x=0 的终点线；
 * - 过线后保持原路径位置，但按 2.8 m/s² 的停车曲线降速；
 * - 线后额外生成 20 m 尾段，先平滑右偏 3°，再沿该方向减速停车。 */
#define NAV_COMPETITION_PATH_POINT_SPACING_M 0.05f
#define NAV_COMPETITION_START_STRAIGHT_END_INDEX 36U
#define NAV_COMPETITION_START_ACCEL_M_S2 4.0f
#define NAV_COMPETITION_FINAL_STRAIGHT_START_INDEX 225U
#define NAV_COMPETITION_FINISH_INDEX 403U
#define NAV_COMPETITION_ACCEL_M_S2 3.20f
#define NAV_COMPETITION_REGULAR_DECEL_M_S2 1.60f
/* 2026-12-17 换普通胎 + jerk 20 后（run19/run20）：最后直道 4.0 指令下实际前倾到
 * 30~34°（目标 22.2°），run20 在 5.7 m/s 前栽打滑、run19 冲线后回正时也前栽。
 * 先降回普通段同档 3.2（目标 18.1°）留出前倾余量；run21~23 实测 3.2 前倾最大
 * pitch -49.8（26°）、无前栽但最后直道约 1.99~2.06 s（4.0 时 run19 为 1.88 s）。
 * 2026-12-17：3.2→3.6（目标 20.2°），介于两者之间回收一部分时间。 */
#define NAV_COMPETITION_FINAL_STRAIGHT_ACCEL_M_S2 3.6f
#define NAV_COMPETITION_FINAL_STRAIGHT_ACCEL_ERROR_GAIN 4.0f
#define NAV_COMPETITION_POST_FINISH_DECEL_M_S2 2.8f
/* 2026-12-17 run21：过线后制动入口改 4.5 m/s 试验（过线立即踩 -2.8 m/s²）失败——
 * 冲线时车还前倾约 24°（pitch -52），目标倾角从 +18° 直接甩到 -16°，角度环 9000 PWM
 * 把轮子打到 13 m/s 空转、失控。已改回原来的 7.0 入口曲线：过线后 accel_limit=0
 * 且曲线高于实际速度，目标加速度按下降 jerk 缓慢回 0，车靠阻力减速停车。 */
#define NAV_COMPETITION_POST_FINISH_STOP_SPEED_MPS 7.0f
#define NAV_COMPETITION_POST_FINISH_TAIL_LENGTH_M 20.0f
#define NAV_COMPETITION_POST_FINISH_TURN_DEG 3.0f
#define NAV_COMPETITION_POST_FINISH_TURN_LENGTH_M 2.0f
#define NAV_COMPETITION_PATH_MAX_POINTS 850U
/* 最后 U 弯（路径高曲率区间 191~224）的进弯前预览制动单独放缓，
 * 从 165 开始提前收速，224 之后恢复全局预览减速度；其他弯不受影响。 */
#define NAV_COMPETITION_U_TURN_PREVIEW_START_INDEX 165U
#define NAV_COMPETITION_U_TURN_PREVIEW_END_INDEX 225U
#define NAV_COMPETITION_U_TURN_PREVIEW_DECEL_M_S2 0.80f
/* 发送时隙：发送任务每 SEND_TASK_PERIOD_MS 醒一次，一个时隙只发一帧。
 * 三种帧各自错开到不同时隙（见 send_task.c）。这样做的原因是实测无线模块
 * 吞吐有限（约 700 B/s）：三帧连发共 94 字节会被丢弃或截断，错开发送后才有余量。
 *
 * 带宽预算（必须留在 700 B/s 以内，否则又会 timeout/丢帧）：
 *   遥测  8.33 Hz × 52 B = 433 B/s （120 ms；姿态与轮速，画曲线用）
 *   位姿  8.33 Hz × 25 B = 208 B/s （120 ms；轨迹图，0.6 m/s 时点距约 7 cm）
 *   校准   1 Hz   × 24 B =  24 B/s （只在 20 s 校准期间有用）
 *                    合计 ≈ 665 B/s
 * 说明：位姿从 5 Hz 提到 8.33 Hz、遥测从 10 Hz 降到 8.33 Hz，是为了在不突破
 * 带宽上限的前提下让**轨迹**更新更快；两路同频后正好各占一半时隙。
 * 遥测帧承载姿态与轮速，是调控制环看波形的唯一来源，不宜再降。 */
#define SEND_TASK_PERIOD_MS 20U
#define SEND_TELEMETRY_PERIOD_MS 120U
#define SEND_POSE_PERIOD_MS 120U
#define SEND_CALIBRATION_PERIOD_MS 1000U
#define DEBUG_TASK_PERIOD_MS 100U

#define IMU_GYRO_CALIBRATION_TIME_MS 20000U
//#define IMU_GYRO_CALIBRATION_ENABLE  1U
#define IMU_ACCEL_CALIBRATION_TIME_MS 20000U
#define ATTITUDE_ACCEL_LPF_ALPHA      0.95f
#define ATTITUDE_EKF_CHI_SQUARE_LIMIT 7.815f
#define ATTITUDE_EKF_CORRECTION_LIMIT 0.01f
#define ATTITUDE_MADGWICK_BETA        0.2f
/* 2026-12-17 加速不足诊断：1 = 导航状态下姿态只用陀螺积分、忽略加速度计修正。
 * 用于验证持续加速时加速度计是否把 pitch 估偏（指令 +4.0 只得到约 +1.8）。
 * 仅限直线测试（NAV_TEST_PATH_MODE=6）；正常调车/比赛必须为 0U。 */
#define ATTITUDE_TEST_GYRO_ONLY_IN_NAV 0U
#define ATTITUDE_MAX_SAMPLE_GAP_MS    20U
#define ATTITUDE_MIN_ACCEL_NORM_G     0.3f

#define STATE_TASK_STACK_SIZE 512
#define DECISION_TASK_STACK_SIZE 512  
#define ESTIMATE_TASK_STACK_SIZE 1024
#define CONTROL_TASK_STACK_SIZE 1024
#define RECEIVE_TASK_STACK_SIZE 1024
#define SEND_TASK_STACK_SIZE 1024
#define DEBUG_TASK_STACK_SIZE 1024

#define STATE_TASK_NAME "state_task"
#define DECISION_TASK_NAME "decision_task"
#define ESTIMATE_TASK_NAME "estimate_task"
#define CONTROL_TASK_NAME "control_task"
#define RECEIVE_TASK_NAME "receive_task"
#define SEND_TASK_NAME "send_task"
#define DEBUG_TASK_NAME "debug_task"

/* QTMR counts A rising edges only. Confirm 1024 is counts per encoder-shaft revolution in this mode. */
#define WHEEL_ENCODER_COUNTS_PER_ENCODER_REV 1024.0f
#define WHEEL_GEAR_TEETH                       68.0f
#define ENCODER_GEAR_TEETH                     30.0f
#define WHEEL_ENCODER_COUNTS_PER_REV           (WHEEL_ENCODER_COUNTS_PER_ENCODER_REV * \
                                               WHEEL_GEAR_TEETH / ENCODER_GEAR_TEETH)
#define WHEEL_DIAMETER_M                       0.064f
#define WHEEL_RADIUS_M                         (WHEEL_DIAMETER_M * 0.5f)
#define WHEEL_TRACK_M                          0.200f
#ifndef WHEEL_LEFT_COUNT_SIGN
#define WHEEL_LEFT_COUNT_SIGN        1
#endif
#ifndef WHEEL_RIGHT_COUNT_SIGN
#define WHEEL_RIGHT_COUNT_SIGN       -1
#endif
#define WHEEL_LEFT_PWM_FORWARD_LEVEL 0U
#define WHEEL_RIGHT_PWM_FORWARD_LEVEL 0U
#define MOTOR_PWM_FREQUENCY_HZ       17000U
#define MOTOR_TEST_TARGET_SPEED_MPS 1.0f
#define MOTOR_TEST_MAX_PWM_DUTY     6000U
#define MOTOR_LEFT_PWM_CHANNEL       PWM2_MODULE0_CHA_C6
#define MOTOR_LEFT_DIRECTION_PIN     C7
#define MOTOR_RIGHT_PWM_CHANNEL      PWM2_MODULE1_CHA_C8
#define MOTOR_RIGHT_DIRECTION_PIN    C9
#define ENCODER_LEFT_INDEX           QTIMER1_ENCODER1
#define ENCODER_LEFT_CHANNEL_1       QTIMER1_ENCODER1_CH1_C0
#define ENCODER_LEFT_CHANNEL_2       QTIMER1_ENCODER1_CH2_C1
#define ENCODER_RIGHT_INDEX          QTIMER1_ENCODER2
#define ENCODER_RIGHT_CHANNEL_1      QTIMER1_ENCODER2_CH1_C2
#define ENCODER_RIGHT_CHANNEL_2      QTIMER1_ENCODER2_CH2_C24
#define WHEEL_SPEED_PWM_POLARITY     1.0f
#define BALANCE_ANGLE_PWM_POLARITY   -1.0f
#define BALANCE_SPEED_TO_TILT_SIGN   1.0f

/* The wheel-speed test is independent of the balance cascade. */
#define WHEEL_SPEED_LOOP_PERIOD_MS   10U
#define WHEEL_SPEED_PWM_LIMIT        ((float)MOTOR_TEST_MAX_PWM_DUTY)
#define BALANCE_ANGLE_PERIOD_MS      5U
#define BALANCE_SPEED_PERIOD_MS      20U
/* 当前机械姿态的零速平衡点约为 -76.5 deg。 */
#define BALANCE_UPRIGHT_PITCH_DEG    -76.5f
#define BALANCE_ANGLE_TARGET_PITCH_DEG -76.5f
#define BALANCE_SUPPORT_TARGET_PITCH_DEG -80.5f
#define BALANCE_ANGLE_PWM_LIMIT      9000.0f
#define ATTITUDE_ROLL_SIGN           -1.0f
/* 车体直立时重力主要落在 IMU 的 Y 轴，车辆 yaw 是绕该轴的旋转。实测 Yaw
 * 增大对应 gyro_y 减小，因此映射到车辆正航向时取反；不要使用 gyro_z。
 * 正负号必须先在台架绕竖直轴慢转确认，再开导航转向环。 */
#define ATTITUDE_YAW_RATE_SIGN       -1.0f
#define BALANCE_TARGET_TILT_MAX_DEG  24.0f
#define BALANCE_TARGET_TILT_FORWARD_MAX_DEG  24.0f
#define BALANCE_TARGET_TILT_BACKWARD_MAX_DEG 20.0f
/* 速度环允许的目标速度上限（也是串口/状态机目标的上限）。
 * 2026-11-14 三桶提速调参：1.40 基线连续两趟稳定（实际约 1.51~1.54 m/s），
 * 第一次直道提速改为 1.60，之后逐步提高到 2.00；比赛路径阶段继续提高到
 * 2.70、3.00，随后按用户要求提高到 3.50；3.80 试验在大直线连续两趟后仰
 * 倾倒，现回退 3.50。这个钳位在
 * app_balance_step 里作用于速度环输入，
 * 导航上限、弯道上限和这里必须一起改。 */
#if (NAV_TEST_PATH_MODE != 0U)
#define BALANCE_SPEED_TARGET_MAX_MPS NAV_TEST_SPEED_MAX_MPS
#else
/* 比赛最高速度上限暂定 7.0 m/s；弯道仍由 AY/曲率动态限速。 */
#define BALANCE_SPEED_TARGET_MAX_MPS 7.0f
#endif
#define WHEEL_SPEED_KP               5000.0f
#define WHEEL_SPEED_KI               0.0f
#define WHEEL_SPEED_KD               100.0f
#define WHEEL_SPEED_FEEDFORWARD_PWM_PER_MPS 0.0f
#define BALANCE_ANGLE_KP             600.0f
#define BALANCE_ANGLE_KI             0.0f
#define BALANCE_ANGLE_KD             30.0f
/* 以下三组增益是上位机在线调好、再写回这里的值（2026-10-12），
 * 目的是断电重启后不用重新调参。速度环与转向环的 Kp 曾用默认值 16 / 100。 */
#define BALANCE_SPEED_KP             24.0f
/* 2026-11-07：曾把 Ki 3→4 想消直道稳态误差，实车无收益，已回到 3。
 * 2026-11-11 run23/24：直道目标 1.0、实际 1.2~1.5 是后倾限幅（-5 deg，
 * 目标 -97）顶满、实际 pitch 只到 -94.5 造成的，不是增益问题：全导航段
 * 有 29~41% 的时间 target_pitch 钉在 -97，实测减速约 0.2 m/s²，而加速
 * 可达 0.6+。不要再靠改 Kp/Ki 压回程速度，先把底板固定/抬高，再考虑
 * BALANCE_TARGET_TILT_BACKWARD_MAX_DEG 5→6。 */
#define BALANCE_SPEED_KI             3.0f
#define BALANCE_SPEED_KD             0.0f
#define BALANCE_GRAVITY_MPS2 9.81f
#define BALANCE_RAD_TO_DEG 57.29577951308232f
#define BALANCE_SPEED_CURVE_KD       1.0f
#define BALANCE_SPEED_CURVE_RATE_LIMIT_M_S2 4.0f
#define BALANCE_SPEED_CURVE_START_CURVATURE_PER_M 0.15f
#define BALANCE_SPEED_CURVE_FULL_CURVATURE_PER_M  0.60f
#define BALANCE_SPEED_CURVE_DAMPING_FILTER_ALPHA  0.15f
#define BALANCE_SPEED_CURVE_DAMPING_START_SPEED_MPS 0.8f
#define BALANCE_SPEED_CURVE_DAMPING_FULL_SPEED_MPS  1.2f
/* 转向环：PID 输出先限幅 ±BALANCE_STEERING_PWM_LIMIT(1000)，
 * 再叠加前馈后与角度环一起按 ±BALANCE_ANGLE_PWM_LIMIT(3500) 限幅，
 * 所以大角度转向主要靠 BALANCE_STEERING_FEEDFORWARD_PWM_PER_DEG。 */
#define BALANCE_STEERING_KP          25.0f
/* 2026-12-06：AY 标定发现 R0.5~0.7 弯道稳定外偏（横偏均值随半径线性增大，
 * 等效航向滞后 1.6~2.0°，去均值波动仅 0.02~0.03）。Kp=25/Ki=2 的积分时间
 * 常数约 12.5 s，而单个弯只有 1~2 s，积分来不及建立转向力矩。单变量
 * 实测：Ki=6 时 R0.7 横偏 RMS 0.071，Ki=8 继续验证（目标 <0.06）。
 * 前馈项乘的是同一个 yaw 误差（等效 P），不改变稳态误差。 */
#define BALANCE_STEERING_KI          8.0f
/* 2026-11-11 run07：弯道 0.8 m/s 下 yaw rate ±4.8 rad/s、cross-track 0.105 m，
 * 转向环 Kd=0 欠阻尼。加 2.0 后 run14 弯道 yaw 降到 3.8 rad/s；再加到 3.0
 * （run15/16）后回程反而更抖（return yaw 3.9/6.3 rad/s），所以退回 2.0。
 * 回程抖的主因还要看速度环（run15/16 target 0.8、实际 1.2~1.4）。 */
#define BALANCE_STEERING_KD          3.0f
#define BALANCE_STEERING_PWM_LIMIT   1000.0f
#define BALANCE_STEERING_PWM_POLARITY 1.0f
#define BALANCE_STEERING_FEEDFORWARD_PWM_PER_DEG 10.0f
#define BALANCE_STEERING_FF_STRAIGHT_PWM_PER_DEG 7.0f
#define BALANCE_STEERING_FF_FULL_CURVATURE_PER_M 0.60f
#define BALANCE_STEERING_FF_EXIT_CURVATURE_PER_M 0.20f
#define BALANCE_STEERING_STOP_FADE_START_MPS 0.05f
#define BALANCE_STEERING_STOP_FADE_END_MPS   0.25f
/* 路径曲率前馈：按当前速度计算期望 yaw rate
 * (速度 × 曲率)，再对实际 yaw rate 做小增益闭环。 */
#define BALANCE_STEERING_PATH_RATE_GAIN 4.0f
/* 导航目标航向的一阶平滑系数（每 5 ms 更新）。0.25 对应约 17 ms 时间常数。
 * 2026-12-06：0.10 对应约 47 ms，在弯道目标航向 ~85 deg/s 旋转时稳定滞后
 * 约 5.6°（用 run23/24 日志复现），是横偏外偏的主要来源；积分无法消除
 * 滤波目标本身的滞后，故恢复到 0.25。 */
#define BALANCE_STEERING_TARGET_FILTER_ALPHA 0.45f
#define BALANCE_STEERING_ENABLE_DEFAULT 0U
#define CONTROL_PID_D_FILTER_ALPHA   0.6f
#define BALANCE_SPEED_FEEDBACK_FILTER_ALPHA 0.2f
#define BALANCE_SPEED_TILT_FILTER_ALPHA 0.3f

#define VEHICLE_BUTTON_DEBOUNCE_MS   30U
/* 长按判定时间。C13 长按用于终止路径跟踪（回到平衡）；短按动作在
 * 松开时判定，所以按住超过这个时间不会先触发一次短按动作。 */
#define VEHICLE_BUTTON_LONG_PRESS_MS 1000U
#define VEHICLE_BUTTON_CALIBRATE_PIN C12
#define VEHICLE_BUTTON_NAV_PIN       C13
#define VEHICLE_BUTTON_ARM_PIN       C14
#define VEHICLE_BUTTON_PROTECT_PIN   C15
#define VEHICLE_MODE_SWITCH_1_PIN    C26
#define VEHICLE_MODE_SWITCH_2_PIN    C27
#define VEHICLE_SWITCH_ON_LEVEL      0U
#define IMU_CALIBRATION_GYRO_MAX_DPS 3.0f
#define IMU_CALIBRATION_ACC_MIN_G    0.9f
#define IMU_CALIBRATION_ACC_MAX_G    1.1f
#define IMU_CALIBRATION_MIN_SAMPLES  100U
#define IMU_CALIBRATION_GYRO_NOISE_FLOOR_DPS2 0.000001f
#define IMU_CALIBRATION_ACC_NOISE_FLOOR_NORM2 0.000001f
#define VEHICLE_ATTITUDE_TIMEOUT_MS  30U
#define VEHICLE_STATE_TIMEOUT_MS     30U
#define VEHICLE_CONTROL_TIMEOUT_MS   30U
#define VEHICLE_POSE_TIMEOUT_MS      50U

/* 导航路径跟踪（Pure Pursuit）。速度与半径都是保守初值，上车后按表现调整。
 * NAV_TRACKING_ENABLE_DEFAULT 是跟踪总开关：正式比赛禁用无线，开关必须在这里
 * 定好（设 1），否则上位机没法把它打开。 */
#define NAV_TRACKING_ENABLE_DEFAULT  1U
/* 是否真的用跟踪指令驱动电机。
 *   1 = 正常（车会自己跟路线走，比赛用这个）
 *   0 = 只算不动：照常计算并上报导航指令，但控制环忽略它（车只原地平衡）。
 *       台架验证"路径 → 目标速度/航向"是否正确时用它，可以手推着车看数字，
 *       既不用怕车自己跑，也不用让电机和你抢方向盘。 */
#define NAV_TRACKING_DRIVE_ENABLE    1U
/* 前视距离（"车看多远"）：决定目标航向算在哪，是"抄不抄内圈"的主因。
 * 演进：0.40 时车明显提前打方向抄内圈；0.28 变化不大（那次的偏差主要被终点
 * 判定半径盖住了）。现在与"弧上路径点加密"配套调到 0.18——前视距离必须
 * ≥ 2 倍点间距，否则前视点在点与点之间跳变，车会发抖画龙；点加密后间距
 * 0.078 m，0.18 ≈ 2.3 倍，是安全余量。 */
#define NAV_TRACKING_LOOKAHEAD_M     0.18f
/* 前视距离随速度变化：L = LOOKAHEAD_TIME × 当前目标速度，再限幅。
 * 演进：0.9 s 在 0.40 m/s 时给出 0.36 m，直线没问题，但 0.36 m 已经接近
 * 转弯半径 0.4 m——实车整段弯都压在参考线内侧（越走越偏）。
 * 原因：纯跟踪的期望航向指向"前方 L 处的路径点"，在这个点上路径切线比弦线
 * 多转了约 L/(2R)，车于是始终比路径多转一点，走的圆更小、贴在内侧。
 * L=0.36、R=0.4 时理论上内切约 10 cm，与实车观察一致；L=0.22 时约 3~4 cm。
 * 折线问题已由"前视点在段内插值"解决，不再依赖长前视来平滑，所以这里可以缩短。
 * 0.55 s：0.40 m/s → 0.22 m，弯里（0.32 m/s）→ 0.18 m，接近早期验证过的 0.18。 */
#define NAV_TRACKING_LOOKAHEAD_TIME_S 0.12f
#define NAV_TRACKING_LOOKAHEAD_MIN_M 0.18f
#define NAV_TRACKING_LOOKAHEAD_MAX_M 0.30f
/* 固定前视距离：>0 时覆盖随速度变化的前视，0 时恢复自适应逻辑。
 * 比赛路径提速阶段由 0.30 提高到 0.35；纯跟踪在弯内仍按曲线前视上限收回。 */
#define NAV_TRACKING_LOOKAHEAD_FIXED_M 0.0f
/* 高速直道单独放宽前视：1.0 m/s 的直道用 0.50 m，否则纯跟踪增益太高，
 * 回程会左右摆。弯道里由 pure_pursuit 的 lookahead_curve_max_m 再收回
 * 0.30 m（当前路径 κ≥1.0 时），避免 U 型弯出口切内线。
 * 阈值随 SPEED_MAX 一起活动：当前直道上限为 2.20，0.90 可以进入长前视；
 * 若以后把直道上限降到 0.85 以下，阈值要同步降到低于该值，否则直道
 * 永远拿不到长前视。 */
#define NAV_TRACKING_LOOKAHEAD_HIGH_SPEED_M 0.80f
#define NAV_TRACKING_LOOKAHEAD_HIGH_SPEED_THRESHOLD_M_S 0.90f
/* 目标速度的变化率上限（m/s²）。路径曲率是分段算出来的，速度目标会一跳一跳；
 * 直接给速度环会让车反复加速/刹车，表现就是车身前后晃。1.2 相当于 0.2 s 内
 * 变化 0.12 m/s，够跟上曲率变化，又不会激起俯仰振荡。
 * 注意：这是"目标速度"的限幅，不是车的实际减速度；提前、平缓减速由
 * NAV_TRACKING_PREVIEW_DECEL_M_S2 的制动包络负责，不要靠把这个值调小来
 * 压后倾，否则目标降得更慢、车反而更晚刹。 */
#define NAV_TRACKING_ACCEL_M_S2      1.20f
/* 目标加速度 = 误差系数 × (规划目标速度 - 当前轮速中心速度)。
 * 加速保持温和，超过目标时使用更积极的减速系数；两者都受 jerk 限幅。 */
#define NAV_TRACKING_ACCEL_ERROR_GAIN 3.0f
#define NAV_TRACKING_DECEL_ERROR_GAIN 3.0f
#define NAV_TRACKING_ACCEL_INTEGRAL_GAIN_M_S3 0.25f
#define NAV_TRACKING_CURVE_ACCEL_GAIN_SCALE 1.5f
#define NAV_TRACKING_CURVE_ACCEL_GAIN_START_CURVATURE_PER_M 0.10f
#define NAV_TRACKING_CURVE_ACCEL_GAIN_FULL_CURVATURE_PER_M 0.30f
#define NAV_TRACKING_AY_FEEDBACK_GAIN 0.0f
#define NAV_TRACKING_AY_FEEDBACK_FILTER_ALPHA 0.25f
#define NAV_TRACKING_AY_ERROR_LIMIT_MPS2 2.0f
#define NAV_TRACKING_AY_MIN_CURVATURE_PER_M 0.20f
#define NAV_TRACKING_CROSS_TRACK_YAW_GAIN_DEG_PER_M 15.0f
#define NAV_TRACKING_CROSS_TRACK_YAW_MAX_DEG 3.0f
#define NAV_TRACKING_CROSS_TRACK_MIN_CURVATURE_PER_M 0.20f
#define NAV_TRACKING_TARGET_CATCHUP_MIN_MPS 0.05f
/* 目标速度使用 jerk 受限的 S 曲线：加速度不会从 0 直接跳到上限，
 * 而是每拍按此斜率逐渐建立或撤销，减少起步超调和进弯前的阶跃。
 * 2026-12-17 调车：12→20。run02/03 基线里起步前约 0.4 s 几乎不动
 * （建立 4.0 m/s² 斜坡 0.33 s + 滤波），出弯加速和进弯收油也被斜坡拖慢；
 * jerk 20 时建立 4.0 约 0.20 s、3.2 约 0.16 s。其余参数不变。 */
#define NAV_TRACKING_JERK_M_S3       20.0f
/* 终点前的减速曲线：目标速度 ≤ 增益 × 剩余距离（单位 1/s）。
 * 这条曲线的含义：减速度 = 增益 × 当前速度，所以增益就是"打算用多大减速度停车"。
 *
 * 演进：sqrt 曲线（v≤sqrt(2×0.6×d)）在最后 10 cm 仍允许 0.35 m/s，0.60 m/s 实车
 * 冲了出去；改成线性 1.0/s 后仍然冲——查下来是**硬件**限制：平衡车靠后仰产生
 * 减速度，底部有块板子挡住了倾角，实际可用减速度远小于 0.6 m/s²。
 * 所以这里按"能刹多慢"重新取值：0.6/s 对应最大 0.36 m/s²（0.6 m/s 时）。
 *
 * 2026-11-11：**改成 0 = 关闭收油**。比赛计时到过线为止，而路径终点在起跑线
 * 之后还有约 1.25 m；按 0.6/s，车在离终点 1.67 m 处（还没到线）就开始降速，
 * 白白损失过线速度，而且实测最深的后倾（pitch -96.2°）就出在这段。关掉后
 * 整段保持跟踪速度、全速过线，过最后一点再由 finished 锁存把目标压到 0。
 * 想恢复收油就把它设回 0.60（或 0.45~0.8 之间）。 */
#define NAV_TRACKING_END_STOP_GAIN_PER_S 0.0f
/* 判断"已冲过终点"的余量：沿最后一段方向越过终点超过这个距离，就直接
 * 锁存为"已跑完"并停车，避免又掉头回去追终点（实车打转就是这么来的）。 */
#define NAV_TRACKING_PAST_END_M      0.03f
/* 速度上限演进：0.20 → 0.40 → 0.60 → 0.80（2026-11-11 上午）→ 1.00
 * （2026-11-11 下午，直道）→ 0.85（晚，run25 证明无效后回退 1.00）→
 * 1.20（晚，run29）→ 1.40（晚，run31：过线 8.08 s、1.39 m/s）→
 * 1.50 → 2.00（2026-11-14 试验）→ 1.40 基线 → 1.60 → 1.70 → 1.80 →
 * 1.90 → 2.00 → 2.20 → 2.40 → 2.70 → 3.00 → 3.50 → 3.80（实车后仰倾倒，
 * 已回退）→ 3.50 → 3.60 → 3.65 → **4.30**（仅用于最后5 m升速段）。
 * run29（1.20）：过线 8.39 s / 1.20、`target_pitch=-97°` 占比 41%→23%；
 * run31（1.40）：过线 8.08 s / 1.39、桶2 0.259、max|yaw| 2.77、roll 7.71、
 * pitch 最低 -95.20——比 1.20 快 0.31 s，安全指标全部持平或更好。
 * 直道与弯区限速解耦：preview 检出 κ≥1.0 后，由 CURVE_SPEED_MAX 和
 * AY_MAX/κ 制动包络共同限速。2026-11-13 把弯道硬上限从 0.70 试到 1.00，
 * 实车虽快约 0.40 s，但三个桶距均低于 0.25 m，弯区横摆和 cross-track
 * 明显恶化；2026-11-14 修正 yaw rate 反馈和固定前视后，1.00 单趟三桶
 * 0.308/0.307/0.273 m、横摆明显下降；随后按用户要求把弯速和直道上限一起
 * 从 1.50 再提到 2.00 m/s 试验；2.0 首跑没有改善过线时间，现恢复 1.40。
 * 上限受 BALANCE_SPEED_TARGET_MAX_MPS（**4.0**）约束——改直道上限时两者必须同步，
 * 否则速度环输入会被截住。 */
#if (NAV_TEST_PATH_MODE != 0U)
#define NAV_TRACKING_SPEED_MAX_M_S   NAV_TEST_SPEED_MAX_MPS
#else
#define NAV_TRACKING_SPEED_MAX_M_S   7.00f
#endif
#define NAV_TRACKING_SPEED_MIN_M_S   0.15f
/* 弯道目标上限：preview 前方 1.5 m 内检测到 κ≥1.0 的弯时，目标速度压到
 * 该值，包括弯前接近段；直道仍用 SPEED_MAX。1.10 实测未提速且俯仰饱和更多，
 * 现退回 1.00。
 * 该值只是硬上限，紧弯仍由 AY_MAX/κ 和制动距离包络限制，所以不会把每个
 * 弯都强行拉到 2.00。历史 1.00 单趟（修正 yaw 后）桶距 0.308/0.307/0.273 m、
 * U 弯 roll 7.27°；后续 1.50/2.00 首跑没有改善过线时间。今日直道调完进入
 * 前视提高到 0.35 后，按用户要求继续提高到 1.30；随后在 1.50 下多趟
 * 出现第 2～3 桶横摆、转向饱和和后段倾倒，曾回退到 1.20 验证稳定；
 * 21.38 新轨迹与目标航向平滑连续两趟通过后，按用户要求恢复到 1.50。 */
#define NAV_TRACKING_CURVE_SPEED_MAX_M_S 0.0f
/* 几何曲率限速的慢速半径：R<此值时 v=speed_max*(R/SLOW_RADIUS)。
 * 2026-11-11 从 0.50 降到 0.45，让最紧弯的几何限速不低于 preview 的 0.8；
 * 否则 speed_max=1.0 时 R≈0.376 的桶1会被几何项压到 0.75。 */
#define NAV_TRACKING_SLOW_RADIUS_M   0.45f
/* 进弯前按路径曲率限速：2026-11-11 改为按"制动距离"预览。
 * 在车前方 PREVIEW_M=1.50 m 内对每个路径点算：
 *   v_curve   = sqrt(AY_MAX / kappa)          该点曲率允许的弯速；
 *   v_allowed = sqrt(v_curve^2 + 2*DECEL*s)   从该点反推的当前允许速度；
 * 取所有点的最小值。DECEL=0.30 m/s² 是给速度环的平缓减速度，避免后倾顶到
 * -5° 限位、底板触地；PREVIEW_M=1.50 m 覆盖 1.0 m/s 降到 0.7 m/s
 * 所需的约 0.85 m 制动距离。PREVIEW_M 或 AY_MAX 为 0 时关闭；DECEL 为 0 时
 * 退回旧行为（预览范围内直接按最大曲率弯速，偏保守）。
 * AY_MAX=1.80：最紧弯 κ≈2.45~2.66 时计算的弯速约 0.82~0.86 m/s。
 * 当前 CURVE_SPEED_MAX=1.00；最紧弯仍由 AY/κ 包络限制。
 * 2026-11-13 的历史 1.00 单趟虽快约 0.40 s，但桶距和横摆未通过；
 * 2026-11-14 修正 yaw rate 与固定前视后，1.00 单趟复测通过；随后按用户
 * 要求把弯速与直道上限一起提到 1.50，再提高到 2.00 试验；2.0 首跑未提升
 * 过线成绩，现恢复 1.00/1.40 已知稳定基线，今天按单变量逐步提速。
 * PREVIEW_M=1.50、DECEL=0.30 只覆盖约 0.95 m/s 的目标降幅；若直道跑满
 * 2.00，弯前规划距离不足，可能晚刹，需实车重点检查。 */
#define NAV_TRACKING_PREVIEW_M            1.50f
#define NAV_TRACKING_PREVIEW_MAX_M        10.00f
#define NAV_TRACKING_PREVIEW_MARGIN_M     0.80f
#define NAV_TRACKING_PREVIEW_AY_MAX_M_S2  3.80f
/* 大半径弯经实车验证更稳定：允许横向加速度从 R0.30 的 3.8
 * 连续增加到 R0.80 的 6.0，避免小弯和大弯共用一个激进程度。 */
#define NAV_TRACKING_PREVIEW_AY_LARGE_M_S2 6.00f
#define NAV_TRACKING_PREVIEW_AY_RADIUS_MIN_M 0.30f
#define NAV_TRACKING_PREVIEW_AY_RADIUS_MAX_M 0.80f
/* 比赛模式统一使用固定横向加速度：v = sqrt(8.0 * R)。
 * 2026-12-17：7.5→8.0。run22 弯区实际跑到目标之上 0.2~0.5 m/s 仍稳
 * （cross-track≤0.075 m、roll≤14.3°），把弯速目标提 3.3%（弯区理想时间 3.68→3.56 s）。
 * 小半径查表和 AY(R) 增量暂时关闭，保留宏供后续回退。 */
#define NAV_LATERAL_AY_BASE_MPS2 8.00f
#define NAV_LATERAL_AY_PER_RADIUS 0.0f
#define NAV_LATERAL_SMALL_RADIUS_MIN_M 0.40f
#define NAV_LATERAL_SMALL_RADIUS_KNEE_M 0.60f
#define NAV_LATERAL_SMALL_RADIUS_MAX_M 0.0f
#define NAV_LATERAL_SMALL_MIN_SPEED_MPS 1.60f
#define NAV_LATERAL_SMALL_KNEE_SPEED_MPS 1.90f
#define NAV_LATERAL_SMALL_MAX_SPEED_MPS 2.10f
#define NAV_LATERAL_LARGE_SPEED_OFFSET_MPS 0.0f
#define NAV_LATERAL_LARGE_SPEED_OFFSET_FULL_RADIUS_M 0.90f
#define NAV_TRACKING_PREVIEW_DECEL_M_S2   1.20f
#define NAV_TRACKING_GOAL_RADIUS_M   0.10f
/* 调车时允许从地板姿态 C14 起立；比赛发车前必须改回 0U。 */
#define VEHICLE_TUNING_WIDE_ARM_ENABLE 1U
#if (VEHICLE_TUNING_WIDE_ARM_ENABLE != 0U)
#define VEHICLE_ARM_PITCH_MAX_DEG    30.0f
#else
#define VEHICLE_ARM_PITCH_MAX_DEG    10.0f
#endif
#define VEHICLE_NAV_ARM_PITCH_MAX_DEG 10.0f
#define VEHICLE_SUPPORT_ARM_PITCH_MAX_DEG 4.0f
#define VEHICLE_SUPPORT_AUTO_ENABLE 0U
#define VEHICLE_SUPPORT_AUTO_MIN_PITCH_DEG -83.5f
#define VEHICLE_SUPPORT_AUTO_MAX_PITCH_DEG -79.5f
#define VEHICLE_SUPPORT_AUTO_ENTER_MS 500U
#define VEHICLE_SUPPORT_EXIT_PITCH_DEG -79.5f
#define VEHICLE_SUPPORT_EXIT_MS 100U
#define VEHICLE_BALANCE_ENTRY_KICK_SPEED_MPS 0.15f
#define VEHICLE_BALANCE_ENTRY_KICK_MS         100U
/* 当前姿态范围的后侧边界为 -105 deg，前倾保护提前在 -25 deg 触发。 */
#define VEHICLE_FALL_FORWARD_PITCH_DEG  -25.0f
#define VEHICLE_FALL_BACKWARD_PITCH_DEG -105.0f
#define VEHICLE_SERIAL_TIMEOUT_MS    500U

/* Encoder-only lift diagnostic.  This is deliberately a telemetry flag and
 * does not arm a protection transition: wheel speed alone cannot prove that
 * the chassis is airborne while the vehicle is commanded to move. */
#define VEHICLE_LIFT_MAX_WHEEL_SPEED_MPS       2.0f
#define VEHICLE_LIFT_FREE_SPIN_SPEED_MPS       0.75f
#define VEHICLE_LIFT_SPEED_DIFF_MPS            1.0f
#define VEHICLE_LIFT_MIN_SPEED_MPS             0.25f
#define VEHICLE_LIFT_TARGET_SPEED_EPS_MPS      0.05f
#define VEHICLE_LIFT_MIN_PWM_DUTY              1000.0f
#define VEHICLE_LIFT_DETECT_MS                 100U
#define VEHICLE_LIFT_CLEAR_MS                  200U

/* Downlink command: A5 5A command data[4] xor(command,data). */
#define SERIAL_FRAME_SYNC_0          0xA5U
#define SERIAL_FRAME_SYNC_1          0x5AU
#define SERIAL_FRAME_LENGTH          8U
#define SERIAL_COMMAND_HEARTBEAT     0x00U
#define SERIAL_COMMAND_STATE         0x01U
#define SERIAL_COMMAND_SPEED         0x02U
#define SERIAL_COMMAND_YAW           0x03U
#define SERIAL_COMMAND_MOTION        0x04U
#define SERIAL_COMMAND_FEEDFORWARD   0x05U
#define SERIAL_COMMAND_CALIBRATE     0x06U
#define SERIAL_COMMAND_STEERING      0x07U
#define SERIAL_COMMAND_STEERING_FEEDFORWARD 0x08U
/* 把当前位置重置为原点、当前车头方向记为 0°；上位机 Trajectory 页的
 * "Reset pose" 按钮发它。方便原地重测，不必断电重做陀螺零偏校准。 */
#define SERIAL_COMMAND_POSE_RESET    0x09U
#define SERIAL_COMMAND_PID_BASE      0x50U
#define SERIAL_COMMAND_PID_LAST      0x5BU
#define SERIAL_PID_CONTROLLER_WHEEL  0U
#define SERIAL_PID_CONTROLLER_ANGLE  1U
#define SERIAL_PID_CONTROLLER_SPEED  2U
#define SERIAL_PID_CONTROLLER_STEERING 3U
#define SERIAL_PID_GAIN_KP            0U
#define SERIAL_PID_GAIN_KI            1U
#define SERIAL_PID_GAIN_KD            2U
#define SERIAL_PID_MAX_VALUE          10000.0f
#define SERIAL_STATE_PROTECT         0x00U
#define SERIAL_STATE_BALANCE         0x01U
#define SERIAL_STATE_NAVIGATION      0x02U
#define SERIAL_STATE_SUPPORT         0x03U
#define SERIAL_SPEED_SCALE_MPS       0.001f
#define SERIAL_YAW_SCALE_DEG         0.01f
#define SERIAL_FEEDFORWARD_SCALE     1.0f
#define SERIAL_FEEDFORWARD_MAX_PWM_PER_MPS 10000.0f
#define SERIAL_STEERING_FEEDFORWARD_SCALE 1.0f
#define SERIAL_STEERING_FEEDFORWARD_MAX_PWM_PER_DEG 1000.0f
#define SERIAL_TELEMETRY_SYNC_0      0x5AU
#define SERIAL_TELEMETRY_SYNC_1      0xA5U
#define SERIAL_TELEMETRY_VERSION     0x02U
#define SERIAL_TELEMETRY_TYPE        0x80U
#define SERIAL_TELEMETRY_LENGTH      52U
#define SERIAL_CALIBRATION_TYPE      0x81U
#define SERIAL_CALIBRATION_LENGTH    24U
/* 导航位姿单独用一种上行帧，这样 52 字节定长遥测帧一个字节都不用动，
 * 旧固件/旧上位机仍能按原帧长解析。帧格式见 docs/SERIAL_PROTOCOL.md。 */
#define SERIAL_NAV_POSE_TYPE         0x82U
#define SERIAL_NAV_POSE_LENGTH       25U
/* 位姿帧 valid 字节的位定义 */
#define SERIAL_POSE_VALID_DATA       0x01U  /* 位姿已定原点并成功积分，数值可信 */
#define SERIAL_POSE_VALID_NAVIGATION 0x02U  /* 发送时刻车辆处于导航状态 */
#define SERIAL_POSE_VALID_TRACKING   0x04U  /* 路径跟踪正在输出有效指令 */
#define SERIAL_POSE_VALID_PAUSED     0x08U  /* 导航中但跟踪已暂停（C13 短按） */
/* 位姿帧里导航指令字段的缩放：速度 0.001 m/s、横向偏差 0.001 m，
 * 目标航向复用 SERIAL_ANGLE_UNITS_PER_DEG（0.01 deg）。 */
#define SERIAL_POSE_NAV_SPEED_UNITS_PER_MPS 1000.0f
#define SERIAL_POSE_NAV_OFFSET_UNITS_PER_M  1000.0f
/* 位姿帧各字段的定点缩放：位置用 0.001 m，角速度用 0.001 rad/s；
 * 航向复用 SERIAL_ANGLE_UNITS_PER_DEG（0.01 deg）。 */
#define SERIAL_POSE_POSITION_UNITS_PER_M  1000.0f
#define SERIAL_POSE_RATE_UNITS_PER_RAD_S  1000.0f
#define SERIAL_TELEMETRY_CRC_POLY    0x1021U
#define SERIAL_TELEMETRY_CRC_INIT    0xFFFFU
#define SERIAL_VALID_STATE           0x01U
#define SERIAL_VALID_ATTITUDE        0x02U
#define SERIAL_VALID_IMU             0x04U
#define SERIAL_VALID_MOTION          0x08U
#define SERIAL_VALID_CONTROL         0x10U
#define SERIAL_VALID_LIFT            0x20U
#define SERIAL_ANGLE_UNITS_PER_DEG   100.0f
#define SERIAL_RATE_UNITS_PER_DPS    100.0f
/* 遥测帧的 Pitch 角速度和 Gyro X/Y/Z 单独用 0.1 deg/s/LSB：
 * int16 量程 ±3276.7 deg/s，急弯 yaw 峰值不再被 ±327.67 deg/s 截顶；
 * 校准帧的陀螺零偏仍用 0.01 deg/s（SERIAL_RATE_UNITS_PER_DPS）。 */
#define SERIAL_TELEMETRY_RATE_UNITS_PER_DPS 10.0f
#define SERIAL_ACCEL_UNITS_PER_G     1000.0f
#define SERIAL_SPEED_UNITS_PER_MPS   1000.0f
#define SERIAL_PWM_LIMIT             10000
#define WHEEL_TWO_PI_RAD             6.283185307179586f
#define VEHICLE_UART_INDEX           UART_8
#define VEHICLE_UART_BAUD            115200U
#define VEHICLE_UART_RX_BUFFER_SIZE  128U
#define VEHICLE_UART_TX_PIN          UART8_TX_D16
#define VEHICLE_UART_RX_PIN          UART8_RX_D17

#endif 
