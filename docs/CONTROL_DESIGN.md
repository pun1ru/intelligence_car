# 双轮平衡控制设计与当前接入状态

支撑平衡是独立的机体状态，不属于 PID 调参流程。该状态可由上位机发送 `STATE=3` 请求，也可由状态机自动进入：当车辆处于普通平衡状态，Pitch 连续 500 ms 位于 `-83.5~-79.5 deg` 且没有按住 C15 时，自动切换到支撑平衡；保护状态不会自动进入。进入条件为姿态有效且 Pitch 位于 `-80.5 ±4 deg`；进入后默认速度目标为 0、姿态目标为 `-80.5 deg`，用于车体由挡板支撑时保持稳定。支撑状态仍接受速度目标，正速度用于让车体向前运动；Pitch 连续超过 `-79.5 deg` 100 ms 后自动切换回普通平衡并清零速度目标，由普通平衡的 `-73.5 deg` 目标接管。普通平衡和导航仍使用各自的 `-73.5 deg` 姿态目标。在线修改 PID 时车端单独进入保护，修改完成后再选择所需机体状态。

物理坐标、轮径、编码器正方向和引脚见 [车体约定](VEHICLE_CONVENTIONS.md)，串口帧见 [串口协议](SERIAL_PROTOCOL.md)。本页说明已有控制算法与尚待标定的执行方向。

## 轮速反馈

`app_encoder_convert` 接受每一批左右增量计数和实际间隔 `dt_s`，返回角位移 rad、角速度 rad/s、轮沿线速度 m/s 及累计里程 m。左轮正计数表示从 `+Y` 看向原点时逆时针运动；右轮原始计数反号后与左轮使用相同运动符号。轮径 64 mm、轮半径 `0.032 m`、轮距 `0.200 m`。QTMR 当前只计 A 相上升沿；暂按该模式下编码器轴每圈 1024 计数，轮轴一圈计数为 `1024*(68/30)=2321.0667`。若 1024 是四倍频总计数，当前驱动对应值应为 256，须修改 `WHEEL_ENCODER_COUNTS_PER_ENCODER_REV`。

屏幕现在每 100 ms 对接收队列中的**绝对计数快照**做 16 位回绕差分，并用实际显示间隔计算左/右轮角速度和线速度。首次快照只建立基线。相邻显示间隔内的真实计数变化需小于 32768，避免回绕方向歧义。控制链独立读取每 10 ms 的增量计数，取相邻两次有符号轮速的平均值，供 20 ms 速度外环使用。

## 控制算法

| 接口 | 设计周期 | 输入 | 输出 |
| --- | --- | --- | --- |
| `app_balance_wheel_speed_step` | 10 ms | 左右目标/实测轮速 m/s | 左右有符号 PWM，供独立轮速测试 |
| `app_balance_angle_step` | 5 ms | 目标 pitch、实测 pitch、pitch 角速度 | 左右有符号 PWM |
| `app_balance_step` 速度外环 | 20 ms | 目标/平均线速度 m/s | 目标倾角 |
| `app_balance_step` 角度内环 | 5 ms | 目标倾角、姿态、角速度 | 左右有符号 PWM |

直立 pitch 安全基准为 `-73.5 deg`，当前角度目标为 `-73.5 deg`。C14 起立和串口进入平衡允许相对安全基准误差不超过 `30 deg`（调车宽窗口）；C13 或串口进入导航要求不超过 `10 deg`；运行中 Pitch 超过 `-25 deg` 或低于 `-105 deg`，或姿态无效/过期，立即清零电机 PWM 并锁存保护，只能再次请求起立。`control_task` 每 5 ms 调用 `app_balance_step`；速度 PI 每 20 ms 根据左右轮平均线速度修正目标倾角，角度 PD 每 5 ms 以校准后的 X 轴陀螺仪角速度作为阻尼反馈。正轮速偏大时，`BALANCE_SPEED_TO_TILT_SIGN=+1` 使目标 pitch 减小，让车体先向后倾，再通过姿态环减速；形成后倾时轮子可能短暂向前推。两电机收到相同的有符号 PWM，角度环输出限幅 `±3500/10000`，转向环 PID 输出另限幅 `±1000` 后叠加前馈，再按 `±3500` 限幅。按钮和导航模式目标速度为零；串口平衡模式采用收到的目标线速度。角度环极性与轮速测试的 `WHEEL_SPEED_PWM_POLARITY` 独立，实车增益仍需调试。

转向环的 D 项使用 `app_attitude_t.yaw_rate_dps`。车体直立时偏航轴对应 IMU 的 `Y` 轴，应用层按 `ATTITUDE_YAW_RATE_SIGN * (gyro_y - gyro_bias_y)` 映射，正方向与 `yaw` 相同；`gyro_z` 不是该车的偏航轴。符号和幅值先在保护状态下绕竖直轴慢转做台架核对，再开导航转向环。

当前使用 Madgwick 四元数姿态估计，应用层 `pitch` 对应算法输出的 X 轴欧拉角，范围 `[-180 deg, 180 deg]`。`-73.5 deg` 并非该角度的回绕边界；若静止时仍跳到 `±180 deg`，需同时检查原始陀螺仪、加速度、四元数和其他欧拉角。屏幕显示 `Gx dps`，便于观察角度跳变时 X 轴陀螺仪是否也出现大角速度。角度环遇到这种输出会触发上述跌倒保护，不会继续驱动电机。

## 临时电机测试与状态

C26/C27 双开时进入校准模式；C12 采样校准，C13 重置当前姿态滤波器。轮速测试由控制任务每 10 ms 调用 `app_control_step`：按住 C15 测左轮、按住 C14 测右轮，有符号正 PWM 经 `WHEEL_*_PWM_FORWARD_LEVEL=0` 将对应 DIR 设为低电平。控制器根据独立读取的增量编码器计数和轮系尺寸，按轮速绝对值闭环跟踪 `MOTOR_TEST_TARGET_SPEED_MPS=1.0 m/s`；PWM 上限为 `MOTOR_TEST_MAX_PWM_DUTY=5000/10000`，轮速环增益为 `WHEEL_SPEED_KP=5000`、`KD=100`。松开对应按键或退出双开模式，该轮立即归零并重置 PID。C26/C27 只开一个时同样输出零 PWM。

正常模式中 C14 申请平衡、C13 申请导航、C15 保护；串口可请求相同状态并保存速度、yaw 目标，500 ms 无合法帧后锁存保护。导航目前只维护位姿估计，不执行路径动作：`decision_task` 每 10 ms 按 `myAlgorithm/odometry` 积分编码器里程与 yaw，进入导航时以当前位置和航向为原点，详见 [车体约定](VEHICLE_CONVENTIONS.md)。姿态算法依据实际 IMU 样本间隔积分；显示 roll 的符号已按 `+X` 观察方向修正。
The steering defaults are `Kp=30`, `Ki=2`, `Kd=2`, with a separate angle
feedforward default of `10 PWM/deg`. The steering feedforward is the shortest
Yaw error multiplied by this gain. The control loop wraps
the target minus measured Yaw into `[-180, 180]`, so crossing the angle
boundary always follows the shorter turn. Encoder speed anomalies are exposed
as a telemetry diagnostic (`valid bit5`) after 100 ms and clear after 200 ms;
the flag does not independently enter protection.

The steering PID output is limited to `BALANCE_STEERING_PWM_LIMIT = 1000`
before the feedforward term is added; the sum is then clamped together with the
angle loop output to `BALANCE_ANGLE_PWM_LIMIT = 3800`. A large Yaw error is
therefore dominated by the feedforward term rather than by the proportional
gain.

## 路径跟踪如何接管控制（导航状态）

跟踪指令由 `decision_task` 每 10 ms 更新（`app_nav`：位姿 + 路径表 → 目标速度与
目标航向），`control_task` 每 5 ms 取快照传给 `app_control_step`。接管规则如下：

路径点定义为 `pure_pursuit_point_t { float x_m; float y_m; uint8_t surface; }`，
`surface=0` 表示地板、`1` 表示草地；2026-11-14 当前为 20.13 比赛五桶路径
（`pathplanning/20.13/trajectory.json` 导出），共 551 点，全部为地板。直道
测速表和 test3 导出仍保留，但不再是当前固件路径。
`uint8_t` 后面有 ABI 对齐填充，按当前 ARM 编译链每个点占 12 B。当前
`pure_pursuit` 仍只用 x/y 计算最近点、前视、曲率和速度，`surface` 只随路径保存，
不改变跟踪或转向；后续草地策略可从路径表或前视点读取该字段。

当前 `NAV_TRACKING_LOOKAHEAD_FIXED_M=0.30` 会临时覆盖速度自适应前视；把该宏设为
`0` 后恢复 `L=0.55s×上一拍目标速度` 的限幅逻辑。目标速度由 `pure_pursuit` 取两项较小值：① 当前前视几何估出的曲率对应的速度
（原有逻辑）；② 车前方 `NAV_TRACKING_PREVIEW_M`（当前 1.50 m）内的**制动距离
包络**。包络对当前点及前方每个路径点算该点曲率允许的弯速
`v_curve = sqrt(NAV_TRACKING_PREVIEW_AY_MAX_M_S2 / kappa)`，再按匀减速反推
当前允许速度 `v_allowed = sqrt(v_curve^2 + 2 × NAV_TRACKING_PREVIEW_DECEL_M_S2 × s)`
（`s` 为到该点的路径弧长），取所有点的最小值。当前值
`AY_MAX=1.70 m/s²`、`DECEL=0.30 m/s²`；离散路径模拟的紧弯目标约
0.76~0.84 m/s。当前逐步提速基线为直道/目标上限 **1.40 m/s**、弯道硬上限
**1.00 m/s**，紧弯仍由 AY/κ 包络决定。`PREVIEW_M=1.50`、`DECEL=0.30`
在当前基线下用于提前、平缓减速；提高速度上限后仍需重新检查弯前是否晚刹。

另外，`NAV_TRACKING_CURVE_SPEED_MAX_M_S` 在 preview 内检测到 κ≥1.0 的
弯时再做一次硬封顶（包括弯前接近段）；κ=1.0 的阈值避免把回程缓弯误判成弯。
2026-11-13 单变量试验把该上限从 0.70 改为 **1.00**：最紧弯仍由
AY/κ 包络决定，但弯前接近段和较缓弯段会明显快于 0.70。历史 0.80（run21/22）
的弯道 max |yaw rate| 为 5.33/4.63、cross-track 0.080~0.089、桶2 0.242~0.250；
0.70（run23/24/29）为 3.25/2.99/2.81、cross-track 0.065~0.076、桶2 0.257~0.260；
0.75（run30）桶2 0.247，未达 ≥0.25 的验收线。2026-11-13 的 1.00 实车试验
过线快约 0.40 s，但桶距降到 0.246/0.225/0.228 m、弯区横摆和 cross-track
明显恶化（max 0.106 m），未通过。2026-11-14 修正 yaw rate 反馈并固定 0.30 m
前视后，单趟三桶距离 **0.308/0.307/0.273 m**；中段 S/U 弯 yaw rate max
由 5.24/6.97 降到 **2.73/3.73 rad/s**，cross-track max 由 0.100/0.106 降到
**0.039/0.056 m**，且该趟实测弯速并未降低。由于两处改动同时进行且只有一趟，
不能拆分归因；U 弯 roll 7.27°、航向误差 max 34.1° 仍接近余量。随后按用户要求
把弯道/直道上限和速度环输入上限一起改为 1.50，再统一改为 2.00；AY/κ 与制动包络
未改。2.0 首跑没有改善过线时间，现已恢复 **1.00/1.40/1.40** 基线进行逐步提速。

直道上限 2026-11-11 晚曾由 **1.00 → 0.85** 试过一轮，**已回退**：`run24`
回程 target 1.00 实际 1.2~1.5，`target_pitch` 41% 时间钉在 -97° 后倾限幅，
实测减速只有约 0.25 m/s²（加速 0.6+）。降到 0.85 的 `run25` 回程实际
**1.37/1.57**，与 1.00 时的 1.33/1.49 无差别，`target_pitch` 仍 100% 钉在
-97°，跟踪误差反而 +0.32→+0.52，pitch 最低 -96.18、roll 7.64。结论：
**回程实际速度由 U 型弯出口动能 + 刹车能力决定，不是直道 target**，
降 target 没有收益。之后把直道上限依次提到 **1.20**（run29：过线 8.39 s、1.20 m/s，
`target_pitch=-97°` 占比 41%→23%）和 **1.40**（run31：过线 **8.08 s、1.39 m/s**，
桶2 0.259、max|yaw| 2.77、roll 7.71、pitch 最低 -95.20，全部持平或更好）。
`BALANCE_SPEED_TARGET_MAX_MPS` 必须同步（现为 3.5），否则速度环输入会被它截住。
速度提上去后目标是接近实际速度、减少长期顶在 -97° 的时间；弯道仍由
`CURVE_SPEED_MAX` 与 AY/κ 制动包络共同限制。

这样直道会提前、平缓地降速，不会像旧版“看到弯就按最大曲率限速”那样一进入
预览范围就把目标砍到弯速；弯里当前点的曲率自然压低速度，远处更急的弯仍会
按制动距离提前限速。`NAV_TRACKING_PREVIEW_DECEL_M_S2=0` 时退回旧行为。
2026-11-07 的 `run09` 显示 U 型弯速度环后倾目标已顶到 `-5 deg`、实际仍
0.92~1.07 m/s；2026-11-11 的实车确认碰地发生在**减速后倾**，不是转弯侧倾，
所以先把弯速从 0.54 提高到 0.8，减少进弯前大刹车，而不是继续压低弯速；
2026-11-11 的 `run23/24` 又把弯速从 0.80 回落到 0.70，因为 0.80 时弯道
yaw/cross-track 明显更大（见上）。同时
`app_nav` 的起步速度状态从 0 开始斜坡，否则第一拍目标仍是 `speed_max`，
包络的低目标会被加速度限幅从高速慢慢往下拉。

| 条件 | 控制环跟随的目标 | 转向环 |
| --- | --- | --- |
| 导航状态且指令有效（`active`） | 路径跟踪的目标速度/航向 | 强制打开 |
| 导航状态且指令有效，但 `NAV_TRACKING_DRIVE_ENABLE = 0`（台架"只算不动"） | 状态机里的目标值（导航下默认 0） | 按状态机设置 |
| 其他任何情况（未进导航、位姿不可信、路径表为空、支撑状态…） | 状态机里的目标值；导航状态下默认是 0 | 按状态机设置 |

`NAV_TRACKING_DRIVE_ENABLE = 0` 时指令仍然照常计算并上报（0x82 帧的 `nav_*`），
只是不驱动电机。这样可以在台架上手推着车走完整条路径，逐段核对 `nav_target_*`
是否合理，而不用担心车自己跑起来或电机与手抢方向。

跟踪指令**在每个周期都计算**，不要求处于导航状态；只有"是否用它驱动电机"才要求
导航状态。因此台架验证可以直接在**保护状态**（电机不工作）下推着车做：位姿照常
积分、`nav_*` 照常上报，电机完全不参与，既不需要改开关也不需要担心车自己跑。

## 按键控制导航流程

`state_task` 每 10 ms 读一次按键，`app_state` 负责去抖与短按/长按判定。短按动作在
**松开时**生效，长按在按住满 `VEHICLE_BUTTON_LONG_PRESS_MS`（1 s）时立即触发，
因此长按 C13 不会先触发一次暂停。

| 操作 | 当前状态 | 结果 |
| --- | --- | --- |
| C13 短按 | 平衡/保护（姿态可起立） | 进入导航，以当前位置和车头为新原点，跟踪从路径起点开始 |
| C13 短按 | 导航、跟踪中 | **暂停**：跟踪指令清 0，车原地平衡，跟车进度保留 |
| C13 短按 | 导航、已暂停 | **恢复**：从当前位姿继续，目标速度从 0 按加速度限幅重新加速 |
| C13 长按 1 s | 导航 | **终止**跟踪，回到平衡（不断电，平衡车不会摔倒） |
| C14 短按 | 任意 | 回到平衡 |
| C15 短按/按住 | 任意 | 保护（急停） |

暂停由 `decision_task` 每周期通过 `app_nav_set_paused()` 写入 `app_nav`：指令清 0，
但 `pure_pursuit` 的最近点/前视点进度保留。`app_control` 因此回退到状态机目标
（导航下速度目标为 0），并**关闭转向环**（导航状态下只要没有有效跟踪指令就关转向，
避免朝状态机里过期的 yaw 目标缓慢转向），车只保持平衡、不再跟线。屏幕顶行显示
`NAV RUN` / `NAV PAUSE`，0x82 帧的 valid bit3 同步给上位机。C13 的导航流程在
**按钮模式和串口调试模式下都生效**（上位机心跳只刷新串口存活时间、不改变车辆状态），
同一拍收到的串口 `STATE` 命令仍可覆盖它；C14 只在按钮模式生效，避免与上位机的
运动命令互相打架。重新进入导航会把跟踪进度清零（见 `decision_task` 的进入导航
处理），所以终止后再短按 C13 是全新的一趟。

安全行为刻意选择"松手保持"而不是"进保护"：**定位失效时车继续原地平衡，只是不再
跟着路线走**（保护会直接断电，平衡车会摔倒）。姿态失效、跌倒、串口失联仍由原有
保护逻辑接管。**终点前不再收油**（`NAV_TRACKING_END_STOP_GAIN_PER_S=0`，2026-11-11）：
整段保持跟踪速度、全速过线，因为计时到过线为止，而当前三桶路径的终点在线后还有约 0.75 m
余量。走到路径最后一点后 `app_nav` 仍由 `finished` 锁存把目标速度压到 0、航向保持
路径末段方向，车会在终点后停住，而不是继续往前冲。

Support mode forces the steering loop off and clears its integral. When Support
returns to Balance, the state task seeds the target Yaw from the current measured
Yaw. The speed loop default Kp is `24`; its pitch target limit is asymmetric:
`+10 deg` forward and `-5 deg` backward (forward was `+15` before 2026-11-07;
the lower cap reduces the standstill acceleration overshoot), while the angle
PWM limit is `3800`; the motor driver itself still caps at `5000`.

## 直线制动验证模式（2026-12-01）

`NAV_TEST_PATH_MODE=1` 时使用 3 m 直线测试路径；`NAV_TEST_PATH_MODE=2` 时使用 1.0 m 直行、R0.4 m 右转 180°、1.0 m 制动，共 67 点，全程速度上限 1.2 m/s。`NAV_TEST_PATH_MODE=0` 恢复比赛路径。
## 转向制动测试路径（2026-12-01）

`NAV_TEST_PATH_MODE=1` 为直线制动测试，`NAV_TEST_PATH_MODE=2` 为转向制动测试；测试模式关闭曲率自动降速，由路径函数直接给出目标速度。

## 扩大加减速倾角权限（2026-12-02）

当前机械可活动范围约 `-95~-40 deg`。速度环目标倾角权限扩大为前倾 `20°`、后倾 `20°`，总倾角限幅 `20°`。`VEHICLE_SUPPORT_AUTO_ENABLE=0`，避免正常刹车进入旧支撑自动范围 `-83.5~-79.5 deg`。
