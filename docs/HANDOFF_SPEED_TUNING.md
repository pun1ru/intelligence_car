# 资格赛提速调车交接

> 日期：2026-11-05
> 分支：`speed-tuning`
> 基线：`zhangxing` / `b4cd167`（导航中串口超时不再自动 Protect）

## 1. 当前代码状态

- 测试路径：0.5 m 直行 → R=0.45 m 右转 180° → 回程 2 m。
- 导航起步：已修复从 0 直接跳到最高目标速度的问题；现在按
  `NAV_TRACKING_ACCEL_M_S2=0.60` 从 0 爬升。
- 速度策略：直道目标 0.70 m/s；弯道按“路径曲率”和“Yaw 误差”的较小半径降速。
- 当前参数 `NAV_TRACKING_SLOW_RADIUS_M=0.48`，因此 R=0.45 弯道目标约 0.656 m/s。
- **该 0.656 m/s 配置已由 run15 证明偏快，尚未回退。**

## 2. 最新实车结论

| 日志 | 弯道目标 | 弯道实际平均 | 弯道最大偏差 | 结论 |
| --- | ---: | ---: | ---: | --- |
| run14 | 约 0.45 | 约 0.596 | 6.1 cm | 稳定，但终点有低速爬行 |
| run15 | 约 0.656 | 约 0.875 | 6.7 cm | 弯中尚可，终点前刹不住 |

run15 在终点前仍约 1.1 m/s，目标速度归零后继续冲出约 0.17 m，软墙附近轮速一度达到
3.06/2.12 m/s，Pitch 到过 -67.42°。不要继续在该配置上提速。

## 3. 接手后的优先步骤

1. 将 `NAV_TRACKING_SLOW_RADIUS_M` 从 0.48 恢复到 0.70，使 R=0.45 弯道目标约 0.45 m/s。
2. 修复终点锁存：当前 `pure_pursuit` 要求最近点就是最后一点才判完成；车距最后点
   6 cm、已进入 0.10 m 终点半径时，最近点仍可能是倒数第二点，导致持续低速爬行。
   建议在“靠近路径末端”且“车到最后点距离 <= goal_radius”时判完成。
3. 用恢复后的 0.45 m/s 弯道参数连续跑 3 次，确认终点正常锁存、目标速度归零。
4. 通过后再单独提高直道速度；弯道如需超过 0.50 m/s，应先实现按可用减速度计算的
   弯前制动预览。

## 4. 已验证

- `pure_pursuit_test`：33 checks，0 failure。
- `app_nav_test`：起步首拍目标速度不超过 0.006 m/s，复位后上一拍速度归零。
- Keil V6.21 全量编译：0 Error(s), 0 Warning(s)。

## 5. 关键文件

- 路径：`libraries/myApplication/navigation/app_nav_path.c`
- 速度与起步限幅：`libraries/myApplication/navigation/app_nav.c`
- 弯道曲率与 Pure Pursuit：`libraries/myAlgorithm/path_tracking/pure_pursuit.c`
- 可调参数：`project/user/inc/general_define.h`
- 测试：`tests/host/pure_pursuit_test.c`、`tests/host/app_nav_test.c`

## 6. 注意事项

- 软墙仍需放在路径终点之外；run15 的终点冲击不能靠软墙作为常规停车方案。
- 新驱动板、转向 PID 暂未发现必须修改的证据，先不要同时动。
- 每次改完必须重新编译烧录；调试时保存导航 CSV，按目标速度、实际轮速、Pitch、
  PWM、Yaw 误差和横向偏差一起判断。
