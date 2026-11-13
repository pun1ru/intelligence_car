#ifndef TRAJECTORY_H
#define TRAJECTORY_H

/* 由 pathplanning 离线工具生成，请勿手改。重新生成后覆盖本文件即可。
 * 单位：x/y=m，yaw=度（逆时针为正，0=发车时车头方向），curvature=1/m，velocity=m/s。
 * 坐标系：发车点为原点，+X 向前，+Y 向左（docs/VEHICLE_CONVENTIONS.md）。 */

typedef struct
{
    float x;
    float y;
    float yaw;
    float curvature;
    float velocity;
} TrajectoryPoint;

#define TRAJECTORY_POINT_COUNT 459U
#define TRAJECTORY_FINISH_INDEX 443U  /* 过线点序号，之后是制动尾段 */
#define TRAJECTORY_SPACING_M 0.0500f
#define TRAJECTORY_FINGERPRINT 0xebf01a35UL
#define TRAJECTORY_SURFACE "floor"

extern const TrajectoryPoint trajectory_points[TRAJECTORY_POINT_COUNT];

/* 每个点的地面类型，与 trajectory_points 下标一一对应：0 = 平整地面，1 = 草地。
 * 单独放一个数组是为了不改变 TrajectoryPoint 的结构（现有固件按它的布局读取）。 */
#define TRAJECTORY_SURFACE_FLOOR 0U
#define TRAJECTORY_SURFACE_GRASS 1U
extern const unsigned char trajectory_surface[TRAJECTORY_POINT_COUNT];

#endif
