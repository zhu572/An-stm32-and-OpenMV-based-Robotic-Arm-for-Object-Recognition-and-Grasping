/**
 * @file    arm_fk.c
 * @brief   四自由度机械臂正运动学实现（摄像头中心）
 *
 * 计算链：
 *   1. 由 j2、j3 算出第三关节（腕）相对肩关节的平面坐标；
 *   2. 沿第三连杆方向前进 ARM_CAM_MOUNT_DIST，得到摄像头支架连接点，
 *      再叠加摆臂平面内的法向偏置 ARM_CAM_NORMAL_OFFSET；
 *   3. 平面坐标绕 Z 轴旋转 j1，叠加侧向偏置 ARM_CAM_SIDE_OFFSET，
 *      最后加上底座高度 a1，得到摄像头中心的世界坐标。
 *
 * 第三连杆的姿态角为 phi = j2 + j3 + j4（相对竖直方向）。
 */
#include "arm_fk.h"
#include <math.h>

#define ARM_PI 3.14159265358979323846

/* 角度 -> 弧度 */
#define ARM_D2R(d) ((d) * (ARM_PI / 180.0))

int arm_camera_fk(float j1, float j2, float j3, float j4,
                  float *x, float *y, float *z)
{
    const double a1 = (double)ARM_BASE_HEIGHT;
    const double a2 = (double)ARM_LINK_1;
    const double a3 = (double)ARM_LINK_2;
    const double P  = (double)ARM_BASE_RADIUS;

    double r1, r2, r3, r4, phi;
    double L, H;

    if (x == 0 || y == 0 || z == 0) {
        return ARM_FK_ERR_ARG;
    }

    r1 = ARM_D2R((double)j1);
    r2 = ARM_D2R((double)j2);
    r3 = ARM_D2R((double)j3);
    r4 = ARM_D2R((double)j4);
    phi = r2 + r3 + r4;             /* 第三连杆相对竖直方向的总俯仰角 */

    /* 第三关节相对肩关节的平面坐标（径向 L、竖直 H） */
    L = a2 * sin(r2) + a3 * sin(r2 + r3);
    H = a2 * cos(r2) + a3 * cos(r2 + r3);

    /* 沿第三连杆到支架连接点，再叠加平面内法向偏置。
       法向单位向量取 (cos(phi), -sin(phi))，phi=0 时指向 +径向。 */
    L += (double)ARM_CAM_MOUNT_DIST * sin(phi)
       + (double)ARM_CAM_NORMAL_OFFSET * cos(phi);
    H += (double)ARM_CAM_MOUNT_DIST * cos(phi)
       - (double)ARM_CAM_NORMAL_OFFSET * sin(phi);

    /* 绕 Z 轴旋转 j1，叠加侧向偏置，并加上肩关节高度 */
    *x = (float)(L * cos(r1) - (double)ARM_CAM_SIDE_OFFSET * sin(r1));
    *y = (float)(-P + L * sin(r1) + (double)ARM_CAM_SIDE_OFFSET * cos(r1));
    *z = (float)(a1 + H);

    return ARM_FK_OK;
}
