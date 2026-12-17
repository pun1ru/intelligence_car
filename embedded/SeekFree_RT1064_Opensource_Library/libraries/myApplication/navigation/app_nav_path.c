#include "app_nav_path.h"

#include <math.h>
#include <stddef.h>
#include "general_define.h"

/*
 * 导航路径表（改这里，只改这里）
 *
 * 当前为 pathplanning/11.01/trajectory.json 导出的比赛五桶路径。
 *   5 个锥桶：
 *     (2.00,-0.35)R
 *     (4.00,-0.35)L
 *     (5.50,-0.35)R
 *     (7.00,-0.35)L
 *     (9.00,-1.60)R
 *   新增 0.93 m 直线起步区；原起跑线平移到 x=1.23，末点 (0.580,-2.372)。
 *   原 11.01 轨迹整体向前平移 0.93 m，起步区在进入原起点前加速到 1.40 m/s。
 *   435 点，起步区点距约 0.049 m，其余点距 0.05 m，全部为地板。
 *   到原起跑线约 0.93 m，到原终点约 20.937 m，线后尾段 0.75 m；
 *   最大曲率约 2.081 1/m，拓扑、间隙和动力学检查均通过。
 *   安全余量为 0.10 m，锥桶最小余量约 0.10～0.15 m。
 * 坐标相对进入导航时的发车位置：+X 向前，+Y 向左，单位 m。
 */
#define APP_NAV_PATH_DEFINED 1

#if 0
/* 20.13 旧路径保留作对照，不参与编译。 */
static const pure_pursuit_point_t nav_path_points[] =
{
    {0.000f, 0.000f, 0U},
    {0.050f, 0.002f, 0U},
    {0.100f, 0.007f, 0U},
    {0.149f, 0.014f, 0U},
    {0.199f, 0.022f, 0U},
    {0.248f, 0.030f, 0U},
    {0.297f, 0.039f, 0U},
    {0.346f, 0.049f, 0U},
    {0.395f, 0.060f, 0U},
    {0.444f, 0.071f, 0U},
    {0.493f, 0.082f, 0U},
    {0.541f, 0.094f, 0U},
    {0.590f, 0.106f, 0U},
    {0.638f, 0.119f, 0U},
    {0.687f, 0.131f, 0U},
    {0.735f, 0.143f, 0U},
    {0.784f, 0.155f, 0U},
    {0.832f, 0.167f, 0U},
    {0.881f, 0.180f, 0U},
    {0.929f, 0.192f, 0U},
    {0.978f, 0.204f, 0U},
    {1.026f, 0.216f, 0U},
    {1.075f, 0.229f, 0U},
    {1.123f, 0.241f, 0U},
    {1.172f, 0.253f, 0U},
    {1.220f, 0.265f, 0U},
    {1.269f, 0.277f, 0U},
    {1.317f, 0.290f, 0U},
    {1.366f, 0.302f, 0U},
    {1.414f, 0.314f, 0U},
    {1.463f, 0.326f, 0U},
    {1.512f, 0.338f, 0U},
    {1.560f, 0.350f, 0U},
    {1.609f, 0.361f, 0U},
    {1.658f, 0.372f, 0U},
    {1.707f, 0.382f, 0U},
    {1.756f, 0.391f, 0U},
    {1.805f, 0.398f, 0U},
    {1.855f, 0.403f, 0U},
    {1.905f, 0.405f, 0U},
    {1.955f, 0.405f, 0U},
    {2.005f, 0.402f, 0U},
    {2.055f, 0.396f, 0U},
    {2.104f, 0.388f, 0U},
    {2.153f, 0.377f, 0U},
    {2.201f, 0.363f, 0U},
    {2.248f, 0.346f, 0U},
    {2.295f, 0.328f, 0U},
    {2.341f, 0.309f, 0U},
    {2.387f, 0.289f, 0U},
    {2.432f, 0.268f, 0U},
    {2.478f, 0.248f, 0U},
    {2.523f, 0.227f, 0U},
    {2.569f, 0.205f, 0U},
    {2.614f, 0.184f, 0U},
    {2.659f, 0.163f, 0U},
    {2.704f, 0.141f, 0U},
    {2.749f, 0.120f, 0U},
    {2.795f, 0.098f, 0U},
    {2.840f, 0.077f, 0U},
    {2.885f, 0.055f, 0U},
    {2.930f, 0.034f, 0U},
    {2.975f, 0.012f, 0U},
    {3.020f, -0.010f, 0U},
    {3.065f, -0.031f, 0U},
    {3.110f, -0.053f, 0U},
    {3.155f, -0.075f, 0U},
    {3.201f, -0.096f, 0U},
    {3.246f, -0.118f, 0U},
    {3.291f, -0.140f, 0U},
    {3.336f, -0.161f, 0U},
    {3.381f, -0.183f, 0U},
    {3.426f, -0.204f, 0U},
    {3.471f, -0.226f, 0U},
    {3.516f, -0.248f, 0U},
    {3.561f, -0.269f, 0U},
    {3.607f, -0.291f, 0U},
    {3.652f, -0.312f, 0U},
    {3.698f, -0.332f, 0U},
    {3.743f, -0.352f, 0U},
    {3.790f, -0.371f, 0U},
    {3.837f, -0.388f, 0U},
    {3.885f, -0.402f, 0U},
    {3.934f, -0.412f, 0U},
    {3.984f, -0.415f, 0U},
    {4.034f, -0.411f, 0U},
    {4.083f, -0.401f, 0U},
    {4.130f, -0.385f, 0U},
    {4.176f, -0.365f, 0U},
    {4.220f, -0.341f, 0U},
    {4.263f, -0.315f, 0U},
    {4.305f, -0.289f, 0U},
    {4.347f, -0.262f, 0U},
    {4.390f, -0.235f, 0U},
    {4.432f, -0.208f, 0U},
    {4.474f, -0.181f, 0U},
    {4.516f, -0.154f, 0U},
    {4.558f, -0.127f, 0U},
    {4.600f, -0.099f, 0U},
    {4.641f, -0.072f, 0U},
    {4.683f, -0.045f, 0U},
    {4.725f, -0.017f, 0U},
    {4.767f, 0.010f, 0U},
    {4.809f, 0.037f, 0U},
    {4.851f, 0.065f, 0U},
    {4.893f, 0.092f, 0U},
    {4.935f, 0.120f, 0U},
    {4.977f, 0.147f, 0U},
    {5.018f, 0.174f, 0U},
    {5.060f, 0.201f, 0U},
    {5.103f, 0.228f, 0U},
    {5.145f, 0.255f, 0U},
    {5.187f, 0.282f, 0U},
    {5.230f, 0.308f, 0U},
    {5.273f, 0.333f, 0U},
    {5.317f, 0.356f, 0U},
    {5.363f, 0.376f, 0U},
    {5.411f, 0.390f, 0U},
    {5.460f, 0.399f, 0U},
    {5.510f, 0.402f, 0U},
    {5.560f, 0.399f, 0U},
    {5.610f, 0.391f, 0U},
    {5.658f, 0.378f, 0U},
    {5.705f, 0.361f, 0U},
    {5.751f, 0.341f, 0U},
    {5.795f, 0.318f, 0U},
    {5.839f, 0.293f, 0U},
    {5.881f, 0.266f, 0U},
    {5.923f, 0.239f, 0U},
    {5.964f, 0.210f, 0U},
    {6.005f, 0.181f, 0U},
    {6.045f, 0.152f, 0U},
    {6.085f, 0.123f, 0U},
    {6.126f, 0.093f, 0U},
    {6.166f, 0.063f, 0U},
    {6.206f, 0.033f, 0U},
    {6.246f, 0.003f, 0U},
    {6.286f, -0.027f, 0U},
    {6.326f, -0.057f, 0U},
    {6.366f, -0.087f, 0U},
    {6.406f, -0.117f, 0U},
    {6.446f, -0.147f, 0U},
    {6.486f, -0.177f, 0U},
    {6.526f, -0.207f, 0U},
    {6.566f, -0.237f, 0U},
    {6.606f, -0.267f, 0U},
    {6.646f, -0.297f, 0U},
    {6.686f, -0.327f, 0U},
    {6.726f, -0.357f, 0U},
    {6.767f, -0.386f, 0U},
    {6.809f, -0.413f, 0U},
    {6.853f, -0.438f, 0U},
    {6.898f, -0.459f, 0U},
    {6.944f, -0.478f, 0U},
    {6.991f, -0.494f, 0U},
    {7.040f, -0.507f, 0U},
    {7.089f, -0.517f, 0U},
    {7.138f, -0.526f, 0U},
    {7.187f, -0.534f, 0U},
    {7.237f, -0.541f, 0U},
    {7.286f, -0.548f, 0U},
    {7.336f, -0.554f, 0U},
    {7.386f, -0.560f, 0U},
    {7.435f, -0.566f, 0U},
    {7.485f, -0.571f, 0U},
    {7.535f, -0.577f, 0U},
    {7.585f, -0.582f, 0U},
    {7.634f, -0.587f, 0U},
    {7.684f, -0.593f, 0U},
    {7.734f, -0.598f, 0U},
    {7.784f, -0.603f, 0U},
    {7.833f, -0.608f, 0U},
    {7.883f, -0.613f, 0U},
    {7.933f, -0.618f, 0U},
    {7.983f, -0.623f, 0U},
    {8.032f, -0.628f, 0U},
    {8.082f, -0.633f, 0U},
    {8.132f, -0.638f, 0U},
    {8.182f, -0.643f, 0U},
    {8.231f, -0.648f, 0U},
    {8.281f, -0.654f, 0U},
    {8.331f, -0.659f, 0U},
    {8.381f, -0.664f, 0U},
    {8.431f, -0.669f, 0U},
    {8.480f, -0.674f, 0U},
    {8.530f, -0.679f, 0U},
    {8.580f, -0.684f, 0U},
    {8.630f, -0.689f, 0U},
    {8.679f, -0.694f, 0U},
    {8.729f, -0.699f, 0U},
    {8.779f, -0.704f, 0U},
    {8.829f, -0.710f, 0U},
    {8.878f, -0.715f, 0U},
    {8.928f, -0.721f, 0U},
    {8.978f, -0.728f, 0U},
    {9.027f, -0.736f, 0U},
    {9.076f, -0.745f, 0U},
    {9.125f, -0.757f, 0U},
    {9.173f, -0.771f, 0U},
    {9.219f, -0.789f, 0U},
    {9.265f, -0.810f, 0U},
    {9.309f, -0.833f, 0U},
    {9.351f, -0.860f, 0U},
    {9.392f, -0.890f, 0U},
    {9.430f, -0.922f, 0U},
    {9.466f, -0.956f, 0U},
    {9.499f, -0.994f, 0U},
    {9.529f, -1.034f, 0U},
    {9.556f, -1.076f, 0U},
    {9.580f, -1.120f, 0U},
    {9.600f, -1.166f, 0U},
    {9.617f, -1.213f, 0U},
    {9.629f, -1.261f, 0U},
    {9.637f, -1.311f, 0U},
    {9.641f, -1.361f, 0U},
    {9.642f, -1.411f, 0U},
    {9.639f, -1.460f, 0U},
    {9.633f, -1.510f, 0U},
    {9.624f, -1.559f, 0U},
    {9.611f, -1.608f, 0U},
    {9.595f, -1.655f, 0U},
    {9.575f, -1.701f, 0U},
    {9.551f, -1.745f, 0U},
    {9.523f, -1.786f, 0U},
    {9.491f, -1.825f, 0U},
    {9.456f, -1.861f, 0U},
    {9.419f, -1.893f, 0U},
    {9.378f, -1.923f, 0U},
    {9.335f, -1.948f, 0U},
    {9.290f, -1.970f, 0U},
    {9.244f, -1.989f, 0U},
    {9.196f, -2.004f, 0U},
    {9.148f, -2.017f, 0U},
    {9.099f, -2.027f, 0U},
    {9.050f, -2.036f, 0U},
    {9.000f, -2.044f, 0U},
    {8.951f, -2.051f, 0U},
    {8.901f, -2.058f, 0U},
    {8.851f, -2.063f, 0U},
    {8.802f, -2.068f, 0U},
    {8.752f, -2.073f, 0U},
    {8.702f, -2.078f, 0U},
    {8.652f, -2.082f, 0U},
    {8.602f, -2.086f, 0U},
    {8.553f, -2.091f, 0U},
    {8.503f, -2.095f, 0U},
    {8.453f, -2.099f, 0U},
    {8.403f, -2.103f, 0U},
    {8.353f, -2.106f, 0U},
    {8.303f, -2.110f, 0U},
    {8.253f, -2.113f, 0U},
    {8.203f, -2.115f, 0U},
    {8.153f, -2.118f, 0U},
    {8.103f, -2.120f, 0U},
    {8.053f, -2.123f, 0U},
    {8.003f, -2.125f, 0U},
    {7.953f, -2.127f, 0U},
    {7.903f, -2.129f, 0U},
    {7.853f, -2.131f, 0U},
    {7.803f, -2.132f, 0U},
    {7.753f, -2.134f, 0U},
    {7.703f, -2.135f, 0U},
    {7.653f, -2.136f, 0U},
    {7.603f, -2.137f, 0U},
    {7.553f, -2.137f, 0U},
    {7.503f, -2.138f, 0U},
    {7.453f, -2.138f, 0U},
    {7.403f, -2.138f, 0U},
    {7.353f, -2.139f, 0U},
    {7.303f, -2.139f, 0U},
    {7.253f, -2.139f, 0U},
    {7.203f, -2.139f, 0U},
    {7.153f, -2.139f, 0U},
    {7.103f, -2.139f, 0U},
    {7.053f, -2.139f, 0U},
    {7.003f, -2.139f, 0U},
    {6.953f, -2.139f, 0U},
    {6.903f, -2.139f, 0U},
    {6.853f, -2.139f, 0U},
    {6.803f, -2.139f, 0U},
    {6.753f, -2.139f, 0U},
    {6.703f, -2.139f, 0U},
    {6.653f, -2.139f, 0U},
    {6.603f, -2.138f, 0U},
    {6.553f, -2.138f, 0U},
    {6.503f, -2.138f, 0U},
    {6.453f, -2.138f, 0U},
    {6.403f, -2.138f, 0U},
    {6.353f, -2.138f, 0U},
    {6.303f, -2.137f, 0U},
    {6.253f, -2.137f, 0U},
    {6.203f, -2.137f, 0U},
    {6.153f, -2.137f, 0U},
    {6.103f, -2.137f, 0U},
    {6.053f, -2.137f, 0U},
    {6.003f, -2.136f, 0U},
    {5.953f, -2.136f, 0U},
    {5.903f, -2.136f, 0U},
    {5.853f, -2.136f, 0U},
    {5.803f, -2.136f, 0U},
    {5.753f, -2.136f, 0U},
    {5.703f, -2.136f, 0U},
    {5.653f, -2.135f, 0U},
    {5.603f, -2.135f, 0U},
    {5.552f, -2.135f, 0U},
    {5.502f, -2.135f, 0U},
    {5.452f, -2.135f, 0U},
    {5.402f, -2.135f, 0U},
    {5.352f, -2.135f, 0U},
    {5.302f, -2.135f, 0U},
    {5.252f, -2.135f, 0U},
    {5.202f, -2.135f, 0U},
    {5.152f, -2.135f, 0U},
    {5.102f, -2.135f, 0U},
    {5.052f, -2.135f, 0U},
    {5.002f, -2.135f, 0U},
    {4.952f, -2.135f, 0U},
    {4.902f, -2.135f, 0U},
    {4.852f, -2.135f, 0U},
    {4.802f, -2.135f, 0U},
    {4.752f, -2.136f, 0U},
    {4.702f, -2.136f, 0U},
    {4.652f, -2.136f, 0U},
    {4.602f, -2.136f, 0U},
    {4.552f, -2.136f, 0U},
    {4.502f, -2.136f, 0U},
    {4.452f, -2.136f, 0U},
    {4.402f, -2.136f, 0U},
    {4.352f, -2.136f, 0U},
    {4.302f, -2.136f, 0U},
    {4.252f, -2.136f, 0U},
    {4.202f, -2.137f, 0U},
    {4.152f, -2.137f, 0U},
    {4.102f, -2.137f, 0U},
    {4.052f, -2.137f, 0U},
    {4.002f, -2.137f, 0U},
    {3.952f, -2.137f, 0U},
    {3.902f, -2.137f, 0U},
    {3.852f, -2.137f, 0U},
    {3.802f, -2.137f, 0U},
    {3.752f, -2.137f, 0U},
    {3.702f, -2.137f, 0U},
    {3.652f, -2.138f, 0U},
    {3.602f, -2.138f, 0U},
    {3.552f, -2.138f, 0U},
    {3.502f, -2.138f, 0U},
    {3.451f, -2.138f, 0U},
    {3.401f, -2.138f, 0U},
    {3.351f, -2.138f, 0U},
    {3.301f, -2.138f, 0U},
    {3.251f, -2.138f, 0U},
    {3.201f, -2.138f, 0U},
    {3.151f, -2.138f, 0U},
    {3.101f, -2.138f, 0U},
    {3.051f, -2.138f, 0U},
    {3.001f, -2.138f, 0U},
    {2.951f, -2.138f, 0U},
    {2.901f, -2.138f, 0U},
    {2.851f, -2.139f, 0U},
    {2.801f, -2.139f, 0U},
    {2.751f, -2.139f, 0U},
    {2.701f, -2.139f, 0U},
    {2.651f, -2.139f, 0U},
    {2.601f, -2.139f, 0U},
    {2.551f, -2.139f, 0U},
    {2.501f, -2.139f, 0U},
    {2.451f, -2.139f, 0U},
    {2.401f, -2.139f, 0U},
    {2.351f, -2.139f, 0U},
    {2.301f, -2.139f, 0U},
    {2.251f, -2.139f, 0U},
    {2.201f, -2.139f, 0U},
    {2.151f, -2.139f, 0U},
    {2.101f, -2.139f, 0U},
    {2.051f, -2.139f, 0U},
    {2.001f, -2.139f, 0U},
    {1.951f, -2.139f, 0U},
    {1.901f, -2.139f, 0U},
    {1.851f, -2.139f, 0U},
    {1.801f, -2.139f, 0U},
    {1.751f, -2.139f, 0U},
    {1.701f, -2.138f, 0U},
    {1.651f, -2.138f, 0U},
    {1.601f, -2.138f, 0U},
    {1.551f, -2.138f, 0U},
    {1.501f, -2.138f, 0U},
    {1.451f, -2.138f, 0U},
    {1.401f, -2.138f, 0U},
    {1.350f, -2.138f, 0U},
    {1.300f, -2.138f, 0U},
    {1.250f, -2.138f, 0U},
    {1.200f, -2.138f, 0U},
    {1.150f, -2.138f, 0U},
    {1.100f, -2.138f, 0U},
    {1.050f, -2.138f, 0U},
    {1.000f, -2.138f, 0U},
    {0.950f, -2.138f, 0U},
    {0.900f, -2.138f, 0U},
    {0.850f, -2.138f, 0U},
    {0.800f, -2.138f, 0U},
    {0.750f, -2.138f, 0U},
    {0.700f, -2.138f, 0U},
    {0.650f, -2.138f, 0U},
    {0.600f, -2.138f, 0U},
    {0.550f, -2.138f, 0U},
    {0.500f, -2.138f, 0U},
    {0.450f, -2.138f, 0U},
    {0.400f, -2.138f, 0U},
    {0.350f, -2.138f, 0U},
    {0.300f, -2.138f, 0U},
    {0.250f, -2.138f, 0U},
    {0.200f, -2.138f, 0U},
    {0.150f, -2.138f, 0U},
    {0.100f, -2.138f, 0U},
    {0.050f, -2.138f, 0U},
    {-0.000f, -2.138f, 0U},
    {-0.050f, -2.138f, 0U},
    {-0.100f, -2.138f, 0U},
    {-0.150f, -2.138f, 0U},
    {-0.200f, -2.138f, 0U},
    {-0.250f, -2.138f, 0U},
    {-0.300f, -2.138f, 0U},
    {-0.350f, -2.138f, 0U},
    {-0.400f, -2.138f, 0U},
    {-0.450f, -2.138f, 0U},
    {-0.500f, -2.138f, 0U},
    {-0.550f, -2.138f, 0U},
    {-0.600f, -2.138f, 0U},
    {-0.650f, -2.138f, 0U},
    {-0.700f, -2.138f, 0U},
    {-0.750f, -2.138f, 0U},
    {-0.800f, -2.138f, 0U},
    {-0.850f, -2.138f, 0U},
    {-0.900f, -2.138f, 0U},
    {-0.950f, -2.138f, 0U},
    {-1.000f, -2.138f, 0U},
    {-1.050f, -2.138f, 0U},
    {-1.100f, -2.138f, 0U},
    {-1.150f, -2.138f, 0U},
    {-1.200f, -2.138f, 0U},
    {-1.250f, -2.138f, 0U},
    {-1.300f, -2.138f, 0U},
    {-1.350f, -2.138f, 0U},
    {-1.400f, -2.138f, 0U},
    {-1.450f, -2.138f, 0U},
    {-1.500f, -2.138f, 0U},
    {-1.550f, -2.138f, 0U},
    {-1.600f, -2.138f, 0U},
    {-1.650f, -2.138f, 0U},
    {-1.700f, -2.138f, 0U},
    {-1.750f, -2.138f, 0U},
    {-1.800f, -2.138f, 0U},
    {-1.850f, -2.138f, 0U},
    {-1.900f, -2.138f, 0U},
    {-1.950f, -2.138f, 0U},
    {-2.000f, -2.138f, 0U},
    {-2.050f, -2.138f, 0U},
    {-2.100f, -2.138f, 0U},
    {-2.150f, -2.138f, 0U},
    {-2.200f, -2.138f, 0U},
    {-2.250f, -2.138f, 0U},
    {-2.300f, -2.138f, 0U},
    {-2.350f, -2.138f, 0U},
    {-2.400f, -2.138f, 0U},
    {-2.450f, -2.138f, 0U},
    {-2.500f, -2.138f, 0U},
    {-2.550f, -2.138f, 0U},
    {-2.600f, -2.138f, 0U},
    {-2.650f, -2.138f, 0U},
    {-2.700f, -2.138f, 0U},
    {-2.750f, -2.138f, 0U},
    {-2.800f, -2.138f, 0U},
    {-2.850f, -2.138f, 0U},
    {-2.900f, -2.138f, 0U},
    {-2.950f, -2.138f, 0U},
    {-3.000f, -2.138f, 0U},
    {-3.050f, -2.138f, 0U},
    {-3.100f, -2.138f, 0U},
    {-3.150f, -2.138f, 0U},
    {-3.200f, -2.138f, 0U},
    {-3.250f, -2.138f, 0U},
    {-3.300f, -2.138f, 0U},
    {-3.350f, -2.138f, 0U},
    {-3.400f, -2.138f, 0U},
    {-3.450f, -2.138f, 0U},
    {-3.500f, -2.138f, 0U},
    {-3.550f, -2.138f, 0U},
    {-3.600f, -2.138f, 0U},
    {-3.650f, -2.138f, 0U},
    {-3.700f, -2.138f, 0U},
    {-3.750f, -2.138f, 0U},
    {-3.800f, -2.138f, 0U},
    {-3.850f, -2.138f, 0U},
    {-3.900f, -2.138f, 0U},
    {-3.950f, -2.138f, 0U},
    {-4.000f, -2.138f, 0U},
    {-4.050f, -2.138f, 0U},
    {-4.100f, -2.138f, 0U},
    {-4.150f, -2.138f, 0U},
    {-4.200f, -2.138f, 0U},
    {-4.250f, -2.138f, 0U},
    {-4.300f, -2.138f, 0U},
    {-4.350f, -2.138f, 0U},
    {-4.400f, -2.138f, 0U},
    {-4.450f, -2.138f, 0U},
    {-4.500f, -2.138f, 0U},
    {-4.550f, -2.138f, 0U},
    {-4.600f, -2.138f, 0U},
    {-4.650f, -2.138f, 0U},
    {-4.700f, -2.138f, 0U},
    {-4.750f, -2.138f, 0U},
    {-4.800f, -2.138f, 0U},
    {-4.850f, -2.138f, 0U},
    {-4.900f, -2.138f, 0U},
    {-4.950f, -2.138f, 0U},
    {-5.000f, -2.138f, 0U},
    {-5.050f, -2.138f, 0U},
    {-5.100f, -2.138f, 0U},
    {-5.150f, -2.138f, 0U},
    {-5.200f, -2.138f, 0U},
    {-5.250f, -2.138f, 0U},
    {-5.300f, -2.138f, 0U},
    {-5.350f, -2.138f, 0U},
    {-5.400f, -2.138f, 0U},
    {-5.450f, -2.138f, 0U},
    {-5.500f, -2.138f, 0U},
    {-5.550f, -2.138f, 0U},
    {-5.600f, -2.138f, 0U},
    {-5.650f, -2.138f, 0U},
    {-5.700f, -2.138f, 0U},
    {-5.750f, -2.138f, 0U},
    {-5.800f, -2.138f, 0U},
    {-5.850f, -2.138f, 0U},
    {-5.900f, -2.138f, 0U},
    {-5.950f, -2.138f, 0U},
    {-6.000f, -2.138f, 0U},
    {-6.050f, -2.138f, 0U},
    {-6.100f, -2.138f, 0U},
    {-6.150f, -2.138f, 0U},
    {-6.200f, -2.138f, 0U},
    {-6.250f, -2.138f, 0U},
    {-6.300f, -2.138f, 0U},
    {-6.350f, -2.138f, 0U},
    {-6.400f, -2.138f, 0U},
    {-6.450f, -2.138f, 0U},
    {-6.500f, -2.138f, 0U},
    {-6.550f, -2.138f, 0U},
    {-6.600f, -2.138f, 0U},
    {-6.650f, -2.138f, 0U},
    {-6.700f, -2.138f, 0U},
    {-6.750f, -2.138f, 0U}
};
#endif

/* 测试模式 1：1.0/1.5 m 直线制动；测试模式 2：1.0 m 直行 + R0.4 m 右转 180° + 1.0 m 制动；
 * 测试模式 3：宿舍紧凑测试，1.2 m 直行 + R0.30 m 右转 180° + 0.7 m 制动。 */
#if (NAV_TEST_PATH_MODE == 1U)
#include "nav_path_points_straight_brake_3m.inc"
#elif (NAV_TEST_PATH_MODE == 2U)
#include "nav_path_points_turn_brake.inc"
#elif (NAV_TEST_PATH_MODE == 3U)
#include "nav_path_points_turn_compact.inc"
#elif (NAV_TEST_PATH_MODE == 4U)
static pure_pursuit_point_t nav_path_points[NAV_TEST_MEDIUM_MAX_POINTS];
static uint16_t nav_path_medium_count;
static uint16_t nav_path_medium_turn_start_index;
static uint16_t nav_path_medium_brake_start_index;
static uint8_t nav_path_medium_built;

static void app_nav_path_build_medium_test(void)
{
    uint16_t index = 0U;
    uint16_t i;
    uint16_t lead_steps = (uint16_t)(
        NAV_TEST_MEDIUM_LEAD_STRAIGHT_M /
        NAV_TEST_MEDIUM_POINT_SPACING_M + 0.5f);
    uint16_t arc_steps = (uint16_t)(
        3.14159265358979f * NAV_TEST_MEDIUM_TURN_RADIUS_M /
        NAV_TEST_MEDIUM_POINT_SPACING_M + 0.5f);
    uint16_t brake_steps = (uint16_t)(
        NAV_TEST_MEDIUM_BRAKE_DISTANCE_M /
        NAV_TEST_MEDIUM_POINT_SPACING_M + 0.5f);

    for (i = 0U; (i <= lead_steps) &&
                (index < NAV_TEST_MEDIUM_MAX_POINTS); i++)
    {
        nav_path_points[index].x_m =
            (float)i * NAV_TEST_MEDIUM_POINT_SPACING_M;
        nav_path_points[index].y_m = 0.0f;
        nav_path_points[index].surface = PURE_PURSUIT_SURFACE_FLOOR;
        index++;
    }
    nav_path_medium_turn_start_index = index;
    for (i = 1U; (i <= arc_steps) &&
                (index < NAV_TEST_MEDIUM_MAX_POINTS); i++)
    {
        float angle = 3.14159265358979f * (float)i / (float)arc_steps;

        nav_path_points[index].x_m = NAV_TEST_MEDIUM_LEAD_STRAIGHT_M +
            NAV_TEST_MEDIUM_TURN_RADIUS_M * sinf(angle);
        nav_path_points[index].y_m =
            -NAV_TEST_MEDIUM_TURN_RADIUS_M +
            NAV_TEST_MEDIUM_TURN_RADIUS_M * cosf(angle);
        nav_path_points[index].surface = PURE_PURSUIT_SURFACE_FLOOR;
        index++;
    }
    nav_path_medium_brake_start_index = (uint16_t)(index - 1U);
    for (i = 1U; (i <= brake_steps) &&
                (index < NAV_TEST_MEDIUM_MAX_POINTS); i++)
    {
        /* 180 度右转结束后的车头方向为 -X，制动直线继续沿 -X。 */
        nav_path_points[index].x_m = NAV_TEST_MEDIUM_LEAD_STRAIGHT_M -
            (float)i * NAV_TEST_MEDIUM_POINT_SPACING_M;
        nav_path_points[index].y_m =
            -2.0f * NAV_TEST_MEDIUM_TURN_RADIUS_M;
        nav_path_points[index].surface = PURE_PURSUIT_SURFACE_FLOOR;
        index++;
    }
    nav_path_medium_count = index;
    nav_path_medium_built = 1U;
}
#elif (NAV_TEST_PATH_MODE == 5U)
#include "nav_path_points_turn_large.inc"
#elif (NAV_TEST_PATH_MODE == 6U)
static pure_pursuit_point_t nav_path_points[
    NAV_TEST_STRAIGHT_RUNAWAY_MAX_POINTS];
static uint16_t nav_path_runaway_count;
static uint8_t nav_path_runaway_built;

static void app_nav_path_build_runaway_test(void)
{
    uint16_t index = 0U;
    uint16_t i;
    uint16_t steps = (uint16_t)(
        NAV_TEST_STRAIGHT_RUNAWAY_M /
        NAV_TEST_STRAIGHT_POINT_SPACING_M + 0.5f);

    for (i = 0U; (i <= steps) &&
                (index < NAV_TEST_STRAIGHT_RUNAWAY_MAX_POINTS); i++)
    {
        nav_path_points[index].x_m =
            (float)i * NAV_TEST_STRAIGHT_POINT_SPACING_M;
        nav_path_points[index].y_m = 0.0f;
        nav_path_points[index].surface = PURE_PURSUIT_SURFACE_FLOOR;
        index++;
    }
    nav_path_runaway_count = index;
    nav_path_runaway_built = 1U;
}
#else
#define nav_path_points nav_path_points_competition_base
#include "nav_path_points_12_17.inc"
#undef nav_path_points

static pure_pursuit_point_t nav_path_points[
    NAV_COMPETITION_PATH_MAX_POINTS];
static uint16_t nav_path_competition_count;
static uint8_t nav_path_competition_built;

static void app_nav_path_build_competition(void)
{
    const uint16_t base_count = (uint16_t)(
        sizeof(nav_path_points_competition_base) /
        sizeof(nav_path_points_competition_base[0]));
    uint16_t finish_index = NAV_COMPETITION_FINISH_INDEX;
    uint16_t tail_steps = (uint16_t)(
        NAV_COMPETITION_POST_FINISH_TAIL_LENGTH_M /
        NAV_COMPETITION_PATH_POINT_SPACING_M + 0.5f);
    uint16_t index = 0U;
    uint16_t i;
    float x_m;
    float y_m;
    float turn_rad =
        NAV_COMPETITION_POST_FINISH_TURN_DEG * 0.0174532925199433f;

    if (finish_index >= base_count)
    {
        finish_index = (uint16_t)(base_count - 1U);
    }
    for (i = 0U; (i <= finish_index) &&
                (index < NAV_COMPETITION_PATH_MAX_POINTS); i++)
    {
        nav_path_points[index] = nav_path_points_competition_base[i];
        index++;
    }

    x_m = nav_path_points_competition_base[finish_index].x_m;
    y_m = nav_path_points_competition_base[finish_index].y_m;
    for (i = 1U; (i <= tail_steps) &&
                (index < NAV_COMPETITION_PATH_MAX_POINTS); i++)
    {
        float s_mid =
            ((float)i - 0.5f) * NAV_COMPETITION_PATH_POINT_SPACING_M;
        float progress =
            s_mid / NAV_COMPETITION_POST_FINISH_TURN_LENGTH_M;
        float blend;
        float heading_rad;

        if (progress <= 0.0f)
        {
            blend = 0.0f;
        }
        else if (progress >= 1.0f)
        {
            blend = 1.0f;
        }
        else
        {
            blend = progress * progress * (3.0f - 2.0f * progress);
        }
        /* 返程基线朝 -X（180 deg）；右转在坐标中朝 +Y，航向减小。 */
        heading_rad = 3.14159265358979f - turn_rad * blend;
        x_m += NAV_COMPETITION_PATH_POINT_SPACING_M * cosf(heading_rad);
        y_m += NAV_COMPETITION_PATH_POINT_SPACING_M * sinf(heading_rad);

        nav_path_points[index].x_m = x_m;
        nav_path_points[index].y_m = y_m;
        nav_path_points[index].surface = PURE_PURSUIT_SURFACE_FLOOR;
        index++;
    }
    nav_path_competition_count = index;
    nav_path_competition_built = 1U;
}
#endif

uint16_t app_nav_path_count(void)
{
#if (NAV_TEST_PATH_MODE == 4U)
    if (nav_path_medium_built == 0U)
    {
        app_nav_path_build_medium_test();
    }
    return nav_path_medium_count;
#elif (NAV_TEST_PATH_MODE == 6U)
    if (nav_path_runaway_built == 0U)
    {
        app_nav_path_build_runaway_test();
    }
    return nav_path_runaway_count;
#elif (NAV_TEST_PATH_MODE == 0U)
    if (nav_path_competition_built == 0U)
    {
        app_nav_path_build_competition();
    }
    return nav_path_competition_count;
#else
#if (APP_NAV_PATH_DEFINED != 0)
    return (uint16_t)(sizeof(nav_path_points) / sizeof(nav_path_points[0]));
#else
    return 0U;
#endif
#endif
}

const pure_pursuit_point_t *app_nav_path_points(void)
{
#if (NAV_TEST_PATH_MODE == 4U)
    if (nav_path_medium_built == 0U)
    {
        app_nav_path_build_medium_test();
    }
#elif (NAV_TEST_PATH_MODE == 6U)
    if (nav_path_runaway_built == 0U)
    {
        app_nav_path_build_runaway_test();
    }
#elif (NAV_TEST_PATH_MODE == 0U)
    if (nav_path_competition_built == 0U)
    {
        app_nav_path_build_competition();
    }
#endif
    return nav_path_points;
}

float app_nav_path_speed_limit(uint16_t index)
{
#if (NAV_TEST_PATH_MODE == 1U)
    if (index <= NAV_TEST_STRAIGHT_BRAKE_START_INDEX)
    {
        return NAV_TEST_SPEED_MAX_MPS;
    }
    /* 直线极限测试：到制动起点后直接命令目标速度为0，
     * 由 NAV_TEST_DECEL_LIMIT_M_S2 单独限制最大减速度。 */
    return 0.0f;
#elif (NAV_TEST_PATH_MODE == 6U)
    if (index <= NAV_TEST_STRAIGHT_RUNAWAY_BRAKE_START_INDEX)
    {
        return NAV_TEST_SPEED_MAX_MPS;
    }
    if (index >= NAV_TEST_STRAIGHT_RUNAWAY_LAST_INDEX)
    {
        return 0.0f;
    }
    {
        float remaining_m =
            (float)(NAV_TEST_STRAIGHT_RUNAWAY_LAST_INDEX - index) *
            NAV_TEST_STRAIGHT_POINT_SPACING_M;
        float speed_m_s = sqrtf(
            2.0f * NAV_TEST_DECEL_LIMIT_M_S2 * remaining_m);

        if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
        {
            speed_m_s = NAV_TEST_SPEED_MAX_MPS;
        }
        return speed_m_s;
    }
#elif (NAV_TEST_PATH_MODE == 2U)
    float remaining_m;
    float speed_m_s;

    if (index <= NAV_TEST_TURN_START_INDEX)
    {
        return NAV_TEST_SPEED_MAX_MPS;
    }
    if (index <= NAV_TEST_BRAKE_START_INDEX)
    {
        return NAV_TEST_TURN_SPEED_MPS;
    }
    remaining_m = NAV_TEST_BRAKE_DISTANCE_M *
                  (float)(NAV_TEST_PATH_LAST_INDEX - index) /
                  (float)(NAV_TEST_PATH_LAST_INDEX -
                          NAV_TEST_BRAKE_START_INDEX);
    if (remaining_m <= 0.0f)
    {
        return 0.01f;
    }
    speed_m_s = sqrtf(2.0f * NAV_TEST_BRAKE_DECEL_M_S2 *
                      remaining_m);
    if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
    {
        speed_m_s = NAV_TEST_SPEED_MAX_MPS;
    }
    return (speed_m_s < 0.01f) ? 0.01f : speed_m_s;
#elif (NAV_TEST_PATH_MODE == 3U)
    float remaining_m;
    float speed_m_s;

    if (index <= NAV_TEST_COMPACT_TURN_START_INDEX)
    {
        /* 弯速由纯跟踪的曲率/制动预览动态给出，这里只保留全局上限。 */
        return NAV_TEST_SPEED_MAX_MPS;
    }
    if (index <= NAV_TEST_COMPACT_BRAKE_START_INDEX)
    {
        return NAV_TEST_SPEED_MAX_MPS;
    }
    remaining_m = NAV_TEST_COMPACT_BRAKE_DISTANCE_M *
                  (float)(NAV_TEST_COMPACT_PATH_LAST_INDEX - index) /
                  (float)(NAV_TEST_COMPACT_PATH_LAST_INDEX -
                          NAV_TEST_COMPACT_BRAKE_START_INDEX);
    if (remaining_m <= 0.0f)
    {
        return 0.01f;
    }
    speed_m_s = sqrtf(2.0f * NAV_TEST_COMPACT_BRAKE_DECEL_M_S2 *
                      remaining_m);
    if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
    {
        speed_m_s = NAV_TEST_SPEED_MAX_MPS;
    }
    return (speed_m_s < 0.01f) ? 0.01f : speed_m_s;
#elif (NAV_TEST_PATH_MODE == 4U)
    float remaining_m;
    float speed_m_s;

    /* AY 标定要求进弯前就稳定在目标弯速 sqrt(AY × R)。若直行段沿用
     * 全局上限，车会先冲到约 2 m/s 再在弯里急刹，入弯超速瞬态会污染
     * 整个圆弧的横偏、yaw 比和轮速差。这里直行段和弯道统一限到目标
     * 弯速，制动段再按剩余距离给制动曲线。只影响测试模式 4。 */
    speed_m_s = sqrtf(NAV_LATERAL_LIMIT_TEST_AY_MPS2 *
                      NAV_TEST_MEDIUM_TURN_RADIUS_M);
    if (index < nav_path_medium_turn_start_index)
    {
        speed_m_s += NAV_TEST_TURN_ENTRY_OVERSPEED_MPS;
        if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
        {
            speed_m_s = NAV_TEST_SPEED_MAX_MPS;
        }
    }
    if (index <= nav_path_medium_brake_start_index)
    {
        if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
        {
            speed_m_s = NAV_TEST_SPEED_MAX_MPS;
        }
        return (float)((speed_m_s < 0.01f) ? 0.01f : speed_m_s);
    }
    remaining_m = (float)(nav_path_medium_count - 1U - index) *
                  NAV_TEST_MEDIUM_POINT_SPACING_M;
    if (remaining_m <= 0.0f)
    {
        return 0.01f;
    }
    speed_m_s = sqrtf(2.0f * NAV_TEST_MEDIUM_BRAKE_DECEL_M_S2 *
                      remaining_m);
    if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
    {
        speed_m_s = NAV_TEST_SPEED_MAX_MPS;
    }
    return (speed_m_s < 0.01f) ? 0.01f : speed_m_s;
#elif (NAV_TEST_PATH_MODE == 5U)
    float remaining_m;
    float speed_m_s;

    if (index <= NAV_TEST_LARGE_BRAKE_START_INDEX)
    {
        return NAV_TEST_SPEED_MAX_MPS;
    }
    remaining_m = NAV_TEST_LARGE_BRAKE_DISTANCE_M *
                  (float)(NAV_TEST_LARGE_PATH_LAST_INDEX - index) /
                  (float)(NAV_TEST_LARGE_PATH_LAST_INDEX -
                          NAV_TEST_LARGE_BRAKE_START_INDEX);
    if (remaining_m <= 0.0f)
    {
        return 0.01f;
    }
    speed_m_s = sqrtf(2.0f * NAV_TEST_LARGE_BRAKE_DECEL_M_S2 *
                      remaining_m);
    if (speed_m_s > NAV_TEST_SPEED_MAX_MPS)
    {
        speed_m_s = NAV_TEST_SPEED_MAX_MPS;
    }
    return (speed_m_s < 0.01f) ? 0.01f : speed_m_s;
#else
#if (NAV_COMPETITION_DYNAMIC_SPEED_ONLY != 0U)
    if (index > NAV_COMPETITION_FINISH_INDEX)
    {
        float speed_max_m_s = NAV_COMPETITION_POST_FINISH_STOP_SPEED_MPS;
        float stop_distance_m =
            speed_max_m_s * speed_max_m_s /
            (2.0f * NAV_COMPETITION_POST_FINISH_DECEL_M_S2);
        uint16_t brake_steps = (uint16_t)(
            stop_distance_m /
            NAV_COMPETITION_PATH_POINT_SPACING_M + 0.5f);
        uint16_t brake_end_index = (uint16_t)(
            NAV_COMPETITION_FINISH_INDEX + brake_steps);
        float remaining_m;
        float speed_m_s;

        if (index >= brake_end_index)
        {
            return 0.0f;
        }
        remaining_m =
            (float)(brake_end_index - index) *
            NAV_COMPETITION_PATH_POINT_SPACING_M;
        speed_m_s = sqrtf(
            2.0f * NAV_COMPETITION_POST_FINISH_DECEL_M_S2 * remaining_m);
        return (speed_m_s > speed_max_m_s) ?
            speed_max_m_s : speed_m_s;
    }
    return NAV_TRACKING_SPEED_MAX_M_S;
#elif (NAV_PATH_SPEED_TABLE_ENABLE != 0U)
    uint16_t last_index = (uint16_t)(sizeof(nav_path_speed_cm_s) /
                                     sizeof(nav_path_speed_cm_s[0]) - 1U);

    if (index > last_index)
    {
        index = last_index;
    }
    return (float)nav_path_speed_cm_s[index] * 0.01f;
#else
    float blend;
    float phase;

    /* 0～18 为 0.93 m 直线起步区，限到 1.40 m/s；原路径索引统一加 19。
     * 原 20～80 平移到 39～99，限 1.50；原 81～114 平移到 100～133，
     * 限 1.50；原 115～155 平移到 134～174，限 1.55；原 156～184
     * 平移到 175～204，限 1.55；原185～230平移到205～249，U弯保持1.50。
     * 索引310～409为最后5m升速段，目标从3.65平滑升到4.30；
     * 410～419保持4.30到过线；其余未单独限速路段保持3.65。 */
    if (index <= 18U)
    {
        return 1.40f;
    }
    if ((index >= 39U) && (index <= 99U))
    {
        return 1.50f;
    }
    if ((index >= 100U) && (index <= 133U))
    {
        return 1.50f;
    }
    if ((index >= 134U) && (index <= 174U))
    {
        return 1.55f;
    }
    if ((index >= 175U) && (index <= 204U))
    {
        return 1.55f;
    }
    if ((index >= 205U) && (index <= 249U))
    {
        return 1.50f;
    }
    if ((index >= 310U) && (index <= 409U))
    {
        phase = (float)(index - 310U) / 99.0f;
        blend = phase * phase * (3.0f - 2.0f * phase);
        return 3.65f + 0.65f * blend;
    }
    if ((index >= 410U) && (index <= 419U))
    {
        return 4.30f;
    }
    return 3.65f;
#endif
#endif
}

float app_nav_path_accel_limit(uint16_t index)
{
#if (NAV_TEST_PATH_MODE != 0U)
    (void)index;
    return NAV_TEST_ACCEL_M_S2;
#else
    if (index > NAV_COMPETITION_FINISH_INDEX)
    {
        return 0.0f;
    }
    if (index >= NAV_COMPETITION_FINAL_STRAIGHT_START_INDEX)
    {
        return NAV_COMPETITION_FINAL_STRAIGHT_ACCEL_M_S2;
    }
    if (index <= NAV_COMPETITION_START_STRAIGHT_END_INDEX)
    {
        return NAV_COMPETITION_START_ACCEL_M_S2;
    }
    return NAV_COMPETITION_ACCEL_M_S2;
#endif
}

float app_nav_path_decel_limit(uint16_t index)
{
#if ((NAV_TEST_PATH_MODE == 1U) || (NAV_TEST_PATH_MODE == 6U))
    (void)index;
    return NAV_TEST_DECEL_LIMIT_M_S2;
#else
    if (index >= NAV_COMPETITION_FINAL_STRAIGHT_START_INDEX)
    {
        return NAV_COMPETITION_POST_FINISH_DECEL_M_S2;
    }
    return NAV_COMPETITION_REGULAR_DECEL_M_S2;
#endif
}

float app_nav_path_preview_m(uint16_t index, float current_speed_m_s)
{
#if (NAV_TEST_PATH_MODE == 4U)
    (void)index;
    (void)current_speed_m_s;
    /* 模式4的前视速度由固定测试速度上限控制，避免 preview 在直道
     * 提前把目标压回弯速。 */
    return 0.0f;
#else
    float preview_m = NAV_TRACKING_PREVIEW_M;
    float speed_m_s = fabsf(current_speed_m_s);
    float preview_decel_m_s2 = NAV_TRACKING_PREVIEW_DECEL_M_S2;

    (void)index;
#if (NAV_TEST_PATH_MODE == 0U)
    if ((index >= NAV_COMPETITION_U_TURN_PREVIEW_START_INDEX) &&
        (index < NAV_COMPETITION_U_TURN_PREVIEW_END_INDEX))
    {
        preview_decel_m_s2 =
            NAV_COMPETITION_U_TURN_PREVIEW_DECEL_M_S2;
    }
#endif
    if (isfinite(speed_m_s) &&
        (speed_m_s > 0.0f) &&
        (preview_decel_m_s2 > 0.0f))
    {
        float braking_m =
            speed_m_s * speed_m_s /
            (2.0f * preview_decel_m_s2);

        braking_m += NAV_TRACKING_PREVIEW_MARGIN_M;
        if (braking_m > preview_m)
        {
            preview_m = braking_m;
        }
    }
    if (preview_m > NAV_TRACKING_PREVIEW_MAX_M)
    {
        preview_m = NAV_TRACKING_PREVIEW_MAX_M;
    }
    return preview_m;
#endif
}
