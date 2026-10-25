# 无线串口上位机

电脑和车辆各接一端透明传输无线串口。车辆端 UART8，TX=D16、RX=D17；波特率 115200、8N1，确保两端交叉连接并共地。无线模块应为透明传输模式，不应自行插入数据。

在工程根目录执行 `python -m pip install -r upper/requirements.txt`，然后执行 `python upper/main.py`（或双击根目录的 `run_upper.bat`）。选择电脑上的串口并连接。Windows 无需另装 Tkinter。车辆每 120 ms（8.33 Hz）发一帧遥测、每 120 ms 发一帧位姿、每 1 s 发一帧校准；界面每 100 ms 发心跳。关闭或断开时发送保护请求；无线链路中断 500 ms 后，车端自行进入保护。

进入平衡/导航仍需车体处于直立范围、C15 未按下、C26/C27 均关闭。支撑平衡是独立状态，要求 Pitch 约为 -97 度，进入后默认目标 Pitch 为 -97 度且速度目标为 0；普通平衡状态在 -100~-96 度保持 500 ms 会自动进入，保护状态不会自动进入。支撑平衡仍可接收速度目标，正速度会让车体向前；Pitch 连续超过 -96 度 100 ms 后自动切回普通平衡并清零速度目标。导航当前只保留平衡。速度输入范围 ±1 m/s；启用转向环后，Yaw 目标通过左右轮差速控制，速度目标为 0 时左右轮反向、车体绕中心旋转。Online PID tuning 可分别修改轮速、姿态角度、速度和转向环的 Kp/Ki/Kd；每次应用参数都会让车端进入保护并清零输出，修改后需要重新发送平衡、导航或支撑平衡命令。操作后以回传的车体状态和目标值为准，不能将发送成功当作执行成功。完整帧格式见 `docs/SERIAL_PROTOCOL.md`。
The current console includes a selectable realtime chart for vehicle speed,
pitch target/actual, wheel speed/derived target, or IMU Euler angles. The
trajectory tab fuses signed wheel speed with measured yaw and draws metres
with a scale bar. Vehicle state shows the encoder based lift diagnostic.
Keyboard mode sends configurable W/S speed and continuously changes the A/D
yaw target while the key is held; the yaw rate is configured in degrees per
second and the vehicle controller follows the shortest angular error.
The steering loop uses the lower default gains (`Kp=30`, `Ki=2`) plus an
angle based feedforward gain in `PWM/deg`, configurable from the PID panel.
The wheel speed loop has a speed error feedforward gain in `PWM/(m/s)` in the
same panel. While the vehicle side reports the lift diagnostic bit, the trajectory
integrator freezes and resets its time origin so airborne wheel motion cannot
create drift.

Support mode disables steering control and clears its steering integral. On the
return to Balance, the current measured Yaw becomes the new target to avoid a
differential output step. The speed loop uses `Kp=24` with a `+15/-5 degree`
forward/backward pitch limit.

The realtime chart tab places the current values for the selected curves beside
the plot. The trajectory tab uses a body frame captured when the trajectory is
reset: `+X` is the vehicle forward direction and `+Y` is the vehicle left
direction, both shown with arrows and metre units.

The trajectory tab draws the host-side fusion (blue) together with the pose the
vehicle reports in frame type `0x82` (orange). The two overlap while the
vehicle-side estimator is healthy, and diverging curves point at wheel slip, a
scale error or yaw drift. The `Vehicle pose (x, y)` and `Vehicle path length`
readouts show the vehicle's own numbers and sit in the `Vehicle state` box at
the top of the window. The pose frame arrives at 8.33 Hz (120 ms), so those
readouts update about eight times per second; the fixed telemetry frame also
arrives at 8.33 Hz. See `docs/SERIAL_PROTOCOL.md` for the frame layout.

The gyro bias calibration is started from `Calibrate gyro bias (20 s still)` in
the `Motion control` box: place the vehicle flat, press it, then keep the vehicle
still for 20 seconds without touching C14/C15. The measured bias appears in the
`Bias X/Y/Z` readouts; the result is discarded if the vehicle moves during the
sample window. The whole sequence also works without the wireless link, using the
two mode switches plus C12 (see `docs/VEHICLE_CONVENTIONS.md`).

## Navigation log (CSV)

Every time the vehicle enters `NAVIGATION`, the console creates a new file
`upper/logs/nav_YYYYmmdd_HHMMSS_runNN.csv` and writes one row for every received
frame:

- `0x80` telemetry: attitude, IMU, wheel speeds, encoder deltas, PWM, target
  speed/yaw/pitch;
- `0x82` pose: x/y/heading/path length/yaw rate, nav target speed/yaw,
  cross-track, look-ahead index;
- validity bits (`state/attitude/imu/motion/control/pose`), `lift`, `lost` and
  `bad_frames`, so a sensor/link dropout can be separated from a control problem.

Recording continues for 3 seconds after leaving navigation, which captures the
`PROTECT` transition and the frames around a fall. Every row is flushed, so a
link drop or closing the console keeps what was already received. The `Vehicle
state` box shows `Nav log: recording ... (N rows)`; the nearby `Open nav log
folder` button opens the directory. Logging starts on the first telemetry frame
that reports navigation; if the console is connected after the run has already
started, timing starts at that first received frame.

The log rate is limited by the existing frames: 8.33 Hz telemetry + 8.33 Hz pose
≈ 16.7 rows/s. Higher-rate diagnosis would need a dedicated frame and more link
bandwidth.
