# 离线轨迹规划工具：使用说明

> 适用目录：`pathplanning/`。快速参考见 [README.md](README.md)，设计取舍见 [DESIGN.md](DESIGN.md)。
> 本文说三件事：**怎么用**、**原理是什么（简要）**、**怎么接进嵌入式工程**。

## 1. 一分钟上手

1. 双击仓库根目录的 `run_pathplanning.bat`，打开界面。
2. 在场地上量好每个锥桶相对**发车点**的坐标，填进左侧锥桶表（或直接在图上拖）。
3. 给每个锥桶选**通过侧**（桶在车的左边还是右边）。
4. 按 `F5` 规划，看右侧结果和下方"规划报告"，确认"验证：通过"。
5. 点"导出…"选一个文件夹，得到 `trajectory.h/.c`、`nav_path_points.inc` 等文件。
6. 把导出文件接进固件（第 6 节），重新编译烧录。

## 2. 安装与启动

| 方式 | 操作 |
| --- | --- |
| 一键 | 双击 `run_pathplanning.bat`。缺依赖时会自动 `pip install -r pathplanning\requirements.txt` |
| 手动 | `cd pathplanning` → `pip install -r requirements.txt` → `python gui.py` |
| 命令行 | `run_pathplanning.bat demo --out 目录`（带参数时转给 `cli.py`，见 3.6） |

依赖：Python 3、numpy、scipy、matplotlib、PySide6。

## 3. 怎么用

### 3.1 先搞懂坐标（最容易出错的地方）

- **原点是发车点**（车开始走时车身所在位置），不是起跑线。
- 车头固定朝 `+X`，`+Y` 向左，yaw 单位是**度**、逆时针为正，发车时车头方向为 0°。
- 起跑线画成 `x = 起跑线距发车点` 的竖线，所以**车头与起跑线垂直**。起跑线距离默认 0.30 m，是占位值，规则要求起步时车体投影在线前，请按车长确认。
- 锥桶坐标要**从发车点量**：沿车头方向量得 `x`，向左量得 `y`。不要从起跑线量。
- 终点航向固定为 `-X`：路线最后要反向穿过起跑线回来。

车必须真的放在这个起点姿态（车头垂直于线、离线的距离与填写的一致），否则整条路径相对锥桶会整体偏移。固件进入导航时会把"当时的位置和车头"重设为原点，所以放车要放准。

### 3.2 界面操作

| 想做的事 | 怎么操作 |
| --- | --- |
| 拖动锥桶 | 左键拖，旁边实时显示坐标；左侧表格同步，也可直接改 x、y、半径 |
| 选通过侧 | 右键菜单、`S` 键、表格下拉框；蓝色 = 桶在车左侧（L），红色 = 右侧（R）；"侧别交替"一键 L/R/L/R |
| 加/删/排序锥桶 | 工具栏"加锥桶"点击放置；`Delete` 删除；表格里"上移/下移/按 x 排序"。**表格顺序就是通过顺序** |
| 画大致路线 | "画折线路线"：依次点击，右键/双击/`Enter` 结束；"徒手画路线"：按住左键拖动，松开结束（自动抽稀） |
| 改路线 | 拖绿色圆点；双击线段插入点；右键或 `Delete` 删点；"自动路线→可编辑"把自动路线转成可拖动路线；"清除路线"回到自动路线 |
| 标草地 | "画草地"：按住左键拖出矩形；右键矩形可改成平整地面或删除。**目前只是标识**，不影响规划 |
| 推断侧别 | "按路线推断侧别"：按已画路线重设每个锥桶的侧别 |
| 其他 | 方向键微调 0.01 m（Shift 0.05 m）、`F` 适应窗口、`Ctrl+Z/Y` 撤销重做、`Ctrl+S/O` 存取工程、`Ctrl+E` 导出、滚轮缩放、中键平移、可勾选吸附 0.05 m 网格 |

参数面板和锥桶表里的数值框/下拉框不响应滚轮：滚轮经过它们时只滚动所在面板/表格，不会改数值或选项；画布上的滚轮仍然是缩放。

**路线只是优化器的初始值和绕桶意图**，最终路径由优化器决定。不画路线时工具自动生成一条。绿色实线是你画的路线，虚线是它对应的初始样条；路线与锥桶侧别矛盾时变红并提示，规划前会弹窗让你选"按路线推断侧别并规划"、忽略或取消。

### 3.3 参数

左侧"车辆"和"规划"参数每项下面都有一行灰色说明，鼠标悬停也有提示，这里不重复。几点提醒：

- 车辆能力参数已按实车标定并保存（`project.json` 和 `11.01.json`）：`v_max` 3.65、`ay_max` 4.7、`a_acc` 1.7、`a_dec` 1.6、`wheel_speed_max` 4.3、`wheel_acc_max` 5.0、`omega_max` 6.0、`alpha_max` 40、`jerk_max` 10。`jerk_max` 低于约 10 时规划器会 `slp-not-converged`（jerk 3 实测违反约 81）；`kappa_max` 2.5、锥桶半径、安全余量仍按赛道/实车调整。
- 碰撞半径默认 = 轮距/2（"车体按轮距算"）。实际车身更宽时请取消"自动"并填大。
- "额外安全余量"用来吸收跟踪误差。固件现有跟踪器实测内切约 5 cm、出弯外摆约 12 cm，余量太小会贴桶。
- 整场默认地面（floor/grass）和草地分区目前只做标识。

### 3.4 怎么看结果

规划后，编辑图上叠加路径（按速度着色，红色段是过线后的制动尾段，红点是过线点），紫色虚线是"按你的路线不做优化"的基线。"分析图"页签有曲率、曲率变化率、速度、加速度、jerk、左右轮速，"通行时间对比"页签比较基线和各轮交替的用时。改动任何锥桶、路线或参数后，结果变灰，表示需要重新规划。

"规划报告"里的验证项，**全部通过才允许导出**（否则要手动确认强制导出，导出的轨迹不应直接上车）：

| 验证项 | 含义 |
| --- | --- |
| 碰桶 | 路径到每个锥桶的最小距离不小于"桶半径 + 车体半径" |
| 拓扑 | 每个桶在指定侧；依次穿过相邻异侧桶之间的间隙 |
| 动力学 | 速度、横/纵向加速度、jerk、轮速、轮加速度、角速度、角加速度都不超限 |
| 曲率 | 最大曲率不超过上限 |
| 起终点 | 起点在原点且航向 0°；终点航向约 180° |
| 不停滞 | 起点和终点之外没有速度为 0 的点（停住超过 10 秒会判失败） |
| 优化状态 | 路径优化未收敛时会标 `failed-fallback`，此时验证必定不通过 |

"通行时间"是规划器的**估计值**，统计到过线点，不是实车成绩。

验证未通过的常见原因：锥桶太近、车过不去（车体半径 + 桶半径 + 余量超过桶距的一半）；路线与侧别矛盾；曲率上限设得太小。

### 3.5 工程文件

"保存/打开"读写 JSON，包含车辆、规划、锥桶、路线、草地分区全部设置，可以放进 git。字段含义与 `planner/config.py` 里的注释一致。写错字段名会报错而不是被忽略。

### 3.6 命令行

```bash
run_pathplanning.bat demo --out D:\out          # 内置三桶 S 形示例，规划并导出
run_pathplanning.bat new my.json                # 写出可编辑的示例工程
run_pathplanning.bat run my.json --out D:\out   # 规划并导出（验证未通过则不导出，--force 强制）
```

注意：bat 会先切到 `pathplanning\` 目录，相对路径的 `--out` 是相对该目录的，想写到别处请用绝对路径。

## 4. 基本原理（简要）

车体模型：`v=(vR+vL)/2`，`ω=(vR−vL)/b`，曲率 `κ=ω/v`，左右轮速 `vL,R=v(1∓bκ/2)`，只前进，不倒车、不原地转。

规划分两层，再交替迭代：

1. **路径**：用三次 B 样条表示，优化控制点。起点位置与航向、终点位置与航向固定；约束为锥桶安全距离、通过侧、`|κ|≤κmax`；目标是"时间代理 + 曲率平滑 + 曲率变化率平滑"，其中时间代理 `∫ds/v_lim(κ)` 让优化器知道"弯越急越慢"，所以最优路径不是最短路径。求解器是 SciPy 的 SLSQP。
2. **重采样**：按固定弧长（默认 0.05 m）取点，`yaw`、`κ` 由样条解析导数算出，过线点之后接直线制动尾段。
3. **速度**：令 `z=v²`，则横向加速度 `ay=zκ`、纵向加速度 `ax=½dz/ds` 都对 `z` 线性。先做曲率限速 + 前向加速扫描 + 反向减速扫描（逐点精确）；再用线性规划迭代加入 jerk、单轮加速度、角加速度约束。
4. **交替**：用上一轮速度剖面更新路径的时间代理，重新优化路径和速度，**用真实通行时间比较**，不比旧解快就回退。
5. **验证**：碰桶、拓扑、动力学、曲率、起终点、停滞，全部通过才可导出。

注意：规划假设车能精确跟踪轨迹，没有做闭环跟踪仿真，所以安全余量靠"额外安全余量"人工留。

## 5. 导出什么，在哪里

点"导出…"后选择一个文件夹，文件就写在**你选的文件夹**里（命令行写在 `--out` 指定的目录）。

| 文件 | 内容 | 谁用 |
| --- | --- | --- |
| `trajectory.h` / `trajectory.c` | `TrajectoryPoint{float x,y,yaw,curvature,velocity;}` 的 `const` 数组 `trajectory_points[]`，点数/过线点序号/点距/指纹宏，以及单独的 `trajectory_surface[]`（0=平整、1=草地） | 固件（方式 B） |
| `nav_path_points.inc` | 与固件现有路径表同格式的 `{x,y,surface}` 表（surface 0=地板、1=草地），外加每点速度上限 `nav_path_speed_cm_s[]`（0.01 m/s，来自规划器速度剖面；当前比赛模式动态限速，不读这张表） | 固件（方式 A）、上位机显示 |
| `trajectory.csv` / `.json` | 全部点、验证报告、工程参数、指纹 | 复盘、留档 |
| `analysis.png` | 轨迹与锥桶安全区、曲率、速度、加速度、jerk、轮速（命令行还会有 `time.png`） | 看图 |

单位：x/y = m，yaw = 度，curvature = 1/m，velocity = m/s。`TRAJECTORY_FINISH_INDEX` 是过线点序号，之后是制动尾段。

每点限速表默认取规划器速度剖面，导出时可用 `speed_scale / speed_min_mps / speed_max_mps` 缩放和限幅。

**当前策略（2026-12-06 起）：比赛模式统一用动态限速。** `NAV_COMPETITION_DYNAMIC_SPEED_ONLY=1` 时，`app_nav_path_speed_limit()` 只返回全局上限，弯速由 `pure_pursuit` 按曲率和 `AY(R)` 在线计算，`nav_path_speed_cm_s[]` 不参与。只有把该宏改成 0 才会走 `NAV_PATH_SPEED_TABLE_ENABLE` 分支读表；读表前必须按实车能力重新规划导出（12.6 工程自带表是 `v_max=0.6` 的默认参数，全段 0.60 m/s，直接用会让车爬行）。`TRAJECTORY_FINGERPRINT` 是路径指纹，用来核对"烧进去的是不是这一份"。占用只读段（flash）：以本文示例的 163 点为例，实测 `trajectory_points` 3260 字节、`trajectory_surface` 163 字节（armclang 编译后 `fromelf` 查看）。点距 0.05 m，路径越长占用越大。

## 6. 接入嵌入式工程

### 6.1 现状：固件路径点含 `{x, y, surface}`

当前路径表在 `libraries/myApplication/navigation/app_nav_path.c`：

```c
static const pure_pursuit_point_t nav_path_points[] =
/* pure_pursuit_point_t = { float x_m; float y_m; uint8_t surface; } */
{
    {0.000f, 0.000f, PURE_PURSUIT_SURFACE_FLOOR},
    ...
};
```

`app_nav_path_count()` / `app_nav_path_points()` 把它交给 `app_nav`，再传给 `pure_pursuit_step`。**固件当前只用 x、y 做几何跟踪**：目标速度由跟踪器的曲率/制动包络动态给出（`NAV_COMPETITION_DYNAMIC_SPEED_ONLY=1`，不读每点限速表）；目标航向由"车指向前视点"算出，转向没有曲率前馈。`surface` 已随点保存（0=地板、1=草地），但草地控制逻辑尚未实现；`yaw / curvature` 仍不参与控制，`velocity` 只用于导出 `nav_path_speed_cm_s[]`（当前不生效）。

旧的两字段 `{x,y}` 路径表仍能编译，C 会把缺省字段初始化为 0；新导出统一写
`{x, y, 0U}` 或 `{x, y, 1U}`，建议直接替换成新格式，避免"默认值"被误认为已标草地。

### 6.2 方式 A：直接替换路径表（不改任何 C 代码）

这是现在就能用的方式，格式与固件完全一致。

1. 打开选中的路径 inc（比赛路径是 `libraries/myApplication/navigation/nav_path_points_12_6_9_14.inc`，测试模式对应各自文件）。导出的 inc 包含 `nav_path_points[]` 和 `nav_path_speed_cm_s[]` 两个数组。
2. 用新导出的内容整体替换该 inc（点表 + 限速表）；`uint16_t` 由 `app_nav_path.c` 已有的头文件链提供。
3. 把 `NAV_TEST_PATH_MODE` 设为 **0**（比赛路径）。当前默认 `NAV_COMPETITION_DYNAMIC_SPEED_ONLY=1`（动态限速），只需要点表，限速表不生效；若要用规划器速度剖面，才改成 0 并保持 `NAV_PATH_SPEED_TABLE_ENABLE=1`，且必须先按实车参数重规划。
4. 更新 `app_nav_path.c` 顶部关于路径来源的注释（工程文件、指纹、点数）。
5. Keil 里**保存**后重新编译、烧录（改完不保存再下载会烧旧文件）。

需要知道：

- 终点就是表里最后一个点。当前 `NAV_TRACKING_END_STOP_GAIN_PER_S=0`（关闭提前收油），车保持目标速度过线，到最后一个点后由 `finished` 锁存把目标速度压到 0；计时到过线为止，线后的制动尾段不影响成绩。
- 点距 0.05 m，固件前视 0.15~0.30 m，满足"前视不小于 2 倍点距"。

### 6.3 方式 B：把路径点扩展成五维数组 `TrajectoryPoint`

对应关系：

| 现在（固件） | 导出 | 说明 |
| --- | --- | --- |
| `pure_pursuit_point_t.x_m` | `TrajectoryPoint.x` | m |
| `pure_pursuit_point_t.y_m` | `TrajectoryPoint.y` | m |
| （没有） | `TrajectoryPoint.yaw` | 度，路径切线方向，坐标系与固件路径坐标一致 |
| （没有） | `TrajectoryPoint.curvature` | 1/m，左转为正 |
| （没有） | `TrajectoryPoint.velocity` | m/s，规划的目标速度 |
| `pure_pursuit_point_t.surface` | `trajectory_surface[i]` | 0 = 地板，1 = 草地，与点下标一一对应 |

当前只完成了 `pure_pursuit_point_t.surface` 的字段和路径表/导出/解析链路；
`yaw / curvature / velocity` 前馈与 `trajectory.c` 接入仍需下面的方式 B。示意代码
已用 Keil 的 armclang（`-mcpu=cortex-m7 -std=c99 -Wall -Wextra`，和固件同工具链）
编译通过、0 告警；**但没有链接进整个固件，也没有上板**。改之前请读
`docs/ARCHITECTURE.md`、`docs/C_CODE_STYLE.md`。

**第 1 步：把文件加进工程。** 把 `trajectory.h/.c` 放到 `libraries/myApplication/navigation/`，在 `project/mdk/rt1064.uvprojx` 对应分组加入 `trajectory.c`，并保证 include path 能找到 `trajectory.h`（新文件不会自动进 Keil 构建）。

**第 2 步：用适配层喂给现有算法。** `pure_pursuit` 要的是 `pure_pursuit_point_t` 数组，所以最小改动是把 `x、y、surface` 拷到一个 RAM 数组（163 点约 2.0 KB），算法一行不用动。下面的代码替换 `app_nav_path.c` 里原来的表和两个函数（`APP_NAV_PATH_DEFINED` 一并删掉，`app_nav_path_count()` 不再用 `sizeof`）：

```c
#include "app_nav_path.h"
#include "trajectory.h"

static pure_pursuit_point_t nav_path_xy[TRAJECTORY_POINT_COUNT];
static uint8_t nav_path_ready = 0U;

/* 第一次取路径时把 x、y 拷进 RAM；不依赖调用顺序，也不需要改 decision_task 的初始化。
 * 路径表只在 decision_task 里被读，这里没有并发写，所以不加锁。 */
static void app_nav_path_prepare(void)
{
    uint16_t index;

    if (nav_path_ready != 0U)
    {
        return;
    }
    for (index = 0U; index < TRAJECTORY_POINT_COUNT; index++)
    {
        nav_path_xy[index].x_m = trajectory_points[index].x;
        nav_path_xy[index].y_m = trajectory_points[index].y;
        nav_path_xy[index].surface = trajectory_surface[index];
    }
    nav_path_ready = 1U;
}

uint16_t app_nav_path_count(void)
{
    return (uint16_t)TRAJECTORY_POINT_COUNT;
}

const pure_pursuit_point_t *app_nav_path_points(void)
{
    app_nav_path_prepare();
    return nav_path_xy;
}

/* 额外字段按序号取，供后面的步骤使用（需要在 app_nav_path.h 里再声明）。 */
const TrajectoryPoint *app_nav_path_trajectory(void)
{
    return trajectory_points;
}
```

做到这里行为与方式 A 完全相同，只是数据来源变成了 `trajectory.c`。

**第 3 步：逐个启用额外字段（均为设计建议，尚未实现）。** 它们都以"最近点序号"`closest` 为下标（`pure_pursuit` 的 `state->index` 就是它）：

| 字段 | 可以怎么用 | 接入位置 |
| --- | --- | --- |
| `velocity` | 目标速度取 `min(velocity[closest], 现有限速)`，再走现有加速度限幅，替代跟踪器自己估的曲率限速（**2026-12-06 决定：暂不采用，比赛统一走动态限速**） | `app_nav_step` 里算 `target_speed_m_s` 处 |
| `yaw` | 作为目标航向的前馈/参考，单位已是度；注意固件最终给转向环的是 `wrap(yaw_offset_deg + 路径坐标系航向)` | `app_nav_step` 里算 `target_yaw_deg` 处 |
| `curvature` | 转向环的曲率前馈（现在没有），能减小内切和出弯外摆 | `app_control` 转向部分 |
| `trajectory_surface` | 按地面类型选速度上限/前视等参数（草地逻辑尚未设计） | `app_nav_step` |
| `TRAJECTORY_FINISH_INDEX` | 过线点序号；实现"过线不停车"时，过了这个点之后才开始收油 | 终点判断与收油 |

每启用一个字段，先在台架上验证（`NAV_TRACKING_DRIVE_ENABLE = 0` 只算不动，手推车核对 `nav_*`），再低速上车，一次只改一个量。启用后要同步更新 `docs/CONTROL_DESIGN.md`、`docs/TODO_LIST.md` 和 `docs/LOG.md`。

### 6.4 上车前检查清单

1. 工具里"验证：通过"，且已重新规划（没有"结果已过期"）。
2. 记下指纹，导出文件和烧进固件的是同一份（`trajectory.h` 里的 `TRAJECTORY_FINGERPRINT`，或 `.json` 里的 `fingerprint`）。
3. 现场摆好锥桶后，**用卷尺核对**每个桶相对发车点的 x、y 和填进工具的一致。
4. 车按 3.1 放准：车头垂直于起跑线，离线的距离与"起跑线距发车点"一致。
5. 上位机轨迹页的灰色参考线应与规划图一致。
6. 先 `NAV_TRACKING_DRIVE_ENABLE = 0` 台架手推，再低速跑，再逐级提速。固件注意事项见 `docs/HANDOVER.md`（烧录后拔 DAP、上电后热机并校准陀螺、上位机心跳停顿会让车摔倒等）。

## 7. 限制与常见问题

- 规划假设车能精确跟踪轨迹；没有闭环跟踪仿真和里程计漂移模型，安全余量靠人工留。
- 起点曲率不强制为 0（航向固定，但起点处路径可能已在转弯）。
- 草地目前只是标识；草地上的摩擦、加速度、打滑、里程计误差没有数据，也没有对应逻辑。
- 导出的 `trajectory.c` 已用 armclang（Cortex-M7）单文件编译通过，但**没有加入 Keil 工程完整构建**，也没有上板；放进工程后请完整编译一次。
- 规划在独立进程里跑；此前观察到事件循环加子线程调用 scipy 会崩溃，所以保持独立进程。
- 界面只做过自动化测试和截图检查，没有经过完整的人工逐项验收。

| 现象 | 处理 |
| --- | --- |
| 路线变红 / 弹窗"路线与锥桶侧别不一致" | 点"按路线推断侧别"，或改侧别 / 拖路线 |
| 验证未通过：碰桶 | 锥桶太近；减小车体半径或安全余量，或调整锥桶位置 |
| `failed-fallback` | 路径优化没找到可行解；放宽曲率上限、减小安全余量，或把路线画得更宽松 |
| 动力学违反 | 放宽对应上限，或降低 `v_max` |
| 规划失败弹窗 | 看弹窗里的错误信息；多数是参数不合法（如曲率上限不小于 2/轮距） |
| 上位机看不到新路径 | 确认替换的是 `nav_path_points[]`，且 `app_nav_path.c` 里该标识只出现在真实数组处 |
