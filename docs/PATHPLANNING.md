# 路径规划工具使用方法（摘要）

详细说明见 [pathplanning/USER_GUIDE.md](../pathplanning/USER_GUIDE.md)，设计取舍见
[pathplanning/DESIGN.md](../pathplanning/DESIGN.md)，规划算法在 `pathplanning/`。

## 1. 启动

- 双击仓库根目录 `run_pathplanning.bat`；
- 或 `cd pathplanning` → `pip install -r requirements.txt` → `python gui.py`；
- 命令行：`run_pathplanning.bat demo --out 目录`，或 `run_pathplanning.bat run 工程.json --out 目录`。

依赖：Python 3、numpy、scipy、matplotlib、PySide6。

## 2. 输入赛道

- 原点是**发车点**，+X 车头方向，+Y 向左，yaw 单位为度、逆时针为正。
- 锥桶坐标从发车点量；选每个桶的通过侧（桶在车的左侧 L / 右侧 R）；表格顺序就是通过顺序。
- 起跑线距离、草地分区按场地设置。规则要求起步时车体投影在线前，起跑线距离要按车长确认。

## 3. 车辆能力参数（影响路径优化，不决定比赛速度）

> 2026-12-06 起比赛模式统一走**动态限速**：弯速由固件按路径曲率和
> `AY(R)` 在线计算，不读规划器的速度剖面。这里的参数仍要按实车标定，
> 因为它们约束规划器优化出的路径形状和可行性报告。

左侧“车辆”面板当前按实车标定值：

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `v_max_m_s` | 3.65 | 最大车速；最后 5 m 冲 4.3 需要另行提高 |
| `ay_max_m_s2` | 4.7 | 横向加速度上限 |
| `a_acc_m_s2` | 1.7 | 纵向加速度 |
| `a_dec_m_s2` | 1.6 | 可用减速度 |
| `jerk_max_m_s3` | 10.0 | 低于约 10 时速度规划可能 `slp-not-converged` |
| `wheel_speed_max_m_s` | 4.3 | 单轮线速度上限 |
| `wheel_acc_max_m_s2` | 5.0 | 单轮加速度上限 |
| `omega_max_rad_s` | 6.0 | 车体角速度上限 |
| `alpha_max_rad_s2` | 40.0 | 车体角加速度上限 |
| `kappa_max_1_m` | 2.5 | 路径曲率上限 |

- 修改后立即生效；**Ctrl+S 保存到工程 JSON**（已打开工程会覆盖该文件，没有“另存为”）。
- 换新路线或改机械结构后，按实车重新标定这组参数。

## 4. 规划与验证

- F5 规划；看“规划报告”：碰桶、拓扑、动力学、曲率、起终点、停滞**全部通过才允许导出**。
- 未通过时默认拒绝导出；`--force` 只在明确风险时使用。

## 5. 导出

- Ctrl+E 或“导出…”，得到 `trajectory.h/.c`、`nav_path_points.inc`、`trajectory.csv/.json`、`analysis.png`。
- `nav_path_points.inc` 现在包含两个数组：
  - `nav_path_points[]`：`{x, y, surface}` 路径点（**当前固件只用这个**）；
  - `nav_path_speed_cm_s[]`：每点速度上限（0.01 m/s，来自规划器速度剖面）。
    当前比赛模式 `NAV_COMPETITION_DYNAMIC_SPEED_ONLY=1`，**不读这张表**；
    导出它只是为了留档和可选方案。
- 导出接口 `nav_path_snippet(plan, speed_scale, speed_min_mps, speed_max_mps)` 可缩放/限幅；
  GUI 和命令行使用默认值（不缩放）。

## 6. 接进固件

1. 用导出的 inc **整体替换**目标路径 inc（比赛路径是
   `libraries/myApplication/navigation/nav_path_points_12_6_9_14.inc`）。
2. `general_define.h`：`NAV_TEST_PATH_MODE=0`。保持默认
   `NAV_COMPETITION_DYNAMIC_SPEED_ONLY=1`（动态限速），此时只用到点表，
   纯跟踪按曲率和 `AY(R)` 在线算弯速，`nav_path_speed_cm_s[]` 不生效。
3. 如果确实想改用规划器速度剖面，才把 `NAV_COMPETITION_DYNAMIC_SPEED_ONLY=0`、
   `NAV_PATH_SPEED_TABLE_ENABLE=1`，并确认规划器 vehicle 参数已按实车标定——
   否则会像 12.6 的默认工程一样整段限到 0.6 m/s。
4. Keil 保存后编译、烧录。

## 7. 界面防误触

参数面板和锥桶表里的数值框/下拉框**不响应滚轮**：滚轮经过它们时只滚动所在面板/表格，不会改参数；
画布上的滚轮仍然是缩放。
