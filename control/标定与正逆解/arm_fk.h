/**
 * @file    arm_fk.h
 * @brief   四自由度机械臂正运动学接口（摄像头中心）
 *
 * 与逆解接口 arm_ik.h 分离：
 *   - arm_ik.c / arm_ik.h ：逆解，输入目标坐标 -> 输出四个关节角；
 *   - arm_fk.c / arm_fk.h ：正解，输入四个关节角 -> 输出摄像头中心坐标。
 *
 * 坐标定义、角度零位、连杆尺寸沿用 arm_ik.h。
 */
#ifndef ARM_FK_H
#define ARM_FK_H

#include "arm_ik.h"     /* 复用底座、连杆尺寸和坐标约定 */

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 摄像头安装参数（单位：cm） ==================== */
/* 摄像头支架固定在第三连杆（第三关节 -> 夹爪中心）上：
 *   - 支架连接点距第三关节 ARM_CAM_MOUNT_DIST（沿连杆朝夹爪方向）；
 *   - 摄像头中心相对第三连杆中轴线的偏移分解为两个垂直分量：
 *       ARM_CAM_SIDE_OFFSET   侧向，垂直于摆臂平面；
 *       ARM_CAM_NORMAL_OFFSET 摆臂平面内，垂直于第三连杆。
 *   合成距离 = sqrt(side^2 + normal^2)。
 *
 * 默认按“摄像头从侧面伸出 9cm”计算。若摄像头实际装在连杆正上方
 * 或正下方，则把 SIDE 改为 0、NORMAL 改为 +9 或 -9 即可。
 *
 * 符号约定（沿机械臂伸出方向看）：
 *   SIDE   > 0：左侧；  SIDE   < 0：右侧；
 *   NORMAL > 0：连杆前方（机械臂竖直时指向 +径向）；NORMAL < 0：后方。
 */
#define ARM_CAM_MOUNT_DIST     7.5f
#define ARM_CAM_SIDE_OFFSET    9.0f
#define ARM_CAM_NORMAL_OFFSET  0.0f

/* ==================== 返回值 ==================== */
#define ARM_FK_OK             0     /* 求解成功 */
#define ARM_FK_ERR_ARG       -1     /* 输出指针为空 */

/**
 * @brief  摄像头中心正运动学（接口函数）
 *
 * @param  j1, j2, j3, j4  四个关节角（度），从下到上，与 arm_solve_ik 的输出一致
 * @param  x  [out] 摄像头中心在底座坐标系中的 X 坐标（cm）
 * @param  y  [out] 摄像头中心在底座坐标系中的 Y 坐标（cm）
 * @param  z  [out] 摄像头中心在底座坐标系中的 Z 坐标（cm）
 *
 * @return ARM_FK_OK 求解成功；ARM_FK_ERR_ARG 传入空指针。
 *
 * @note   输出坐标可直接交给后续视觉计算或轨迹规划函数使用。
 */
int arm_camera_fk(float j1, float j2, float j3, float j4,
                  float *x, float *y, float *z);

#ifdef __cplusplus
}
#endif

#endif /* ARM_FK_H */
