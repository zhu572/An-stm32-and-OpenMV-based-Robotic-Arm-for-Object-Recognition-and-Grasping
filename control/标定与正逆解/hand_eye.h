/**
 * @file    hand_eye.h
 * @brief   固定姿态多点手眼标定接口（相机 3D 点 -> 机械臂基座坐标）
 *
 * 标定方案：
 *   在固定关节角 (j1..j4) 下，相机测量至少 3 个不共线的标定点，
 *   同时已知这些点在机械臂基座坐标系中的坐标；
 *   求解刚体变换：
 *       base = R * camera + t
 *   其中 R 为 3x3 旋转矩阵，t 为平移向量。
 *
 *   正解 arm_camera_fk 得到的相机中心会一并保存到 fk_camera，
 *   并给出求解出的 t 与它的偏差 pos_error，便于判断安装尺寸是否准确。
 *
 * 后续使用：
 *   用 hand_eye_camera_to_base 把相机坐标系下的目标点转换成基座坐标，
 *   再把该坐标交给 arm_solve_ik 求四个关节角。
 */
#ifndef HAND_EYE_H
#define HAND_EYE_H

#include "arm_fk.h"     /* 同时包含 arm_ik.h 的坐标定义和连杆尺寸 */

#ifdef __cplusplus
extern "C" {
#endif

#define HAND_EYE_MAX_POINTS 64

/* 标定结果 */
typedef struct {
    float R[3][3];       /* base = R * camera + t */
    float t[3];
    float fk_camera[3];  /* 标定姿态下正解得到的相机中心 */
    float pos_error;     /* |t - fk_camera|，单位 cm */
    float rms_error;     /* 标定点对的残差 RMS，单位 cm */
    int   point_count;   /* 参与标定的点数 */
    int   valid;         /* 1：标定结果可用 */
} HandEyeCalib;

/* 返回值 */
#define HAND_EYE_OK                  0
#define HAND_EYE_ERR_ARG            -1   /* 空指针 */
#define HAND_EYE_ERR_POINTS         -2   /* 点数不足或超过上限 */
#define HAND_EYE_ERR_DEGENERATE     -3   /* 标定点共线/重合，无法定姿态 */
#define HAND_EYE_ERR_NOT_CALIBRATED -4   /* 结果未标定，不能转换 */

/**
 * @brief  清空标定结果
 */
void hand_eye_init(HandEyeCalib *calib);

/**
 * @brief  固定姿态多点手眼标定
 *
 * @param  cam_pts   相机坐标系下的标定点数组，每个点 3 个 float（cm）
 * @param  base_pts  对应的机械臂基座坐标数组，每个点 3 个 float（cm）
 * @param  n         点对数量，要求 >= 3 且 <= HAND_EYE_MAX_POINTS
 * @param  j1..j4    标定时机械臂的四个关节角（度），用于正解校验
 * @param  calib     [out] 标定结果
 *
 * @return HAND_EYE_OK 成功；
 *         HAND_EYE_ERR_ARG 空指针；
 *         HAND_EYE_ERR_POINTS 点数不合法；
 *         HAND_EYE_ERR_DEGENERATE 点共线或重合。
 *
 * @note   至少需要 3 个不共线的点；点越多、分布越开，结果越稳。
 *         标定点的基座坐标必须与相机点一一对应。
 */
int hand_eye_calibrate(float cam_pts[][3],
                       float base_pts[][3],
                       int n,
                       float j1, float j2, float j3, float j4,
                       HandEyeCalib *calib);

/**
 * @brief  把相机坐标系下的点转换成基座坐标
 *
 * @param  calib  已标定的结果
 * @param  cam    相机坐标系下的点 (cm)
 * @param  base   [out] 基座坐标系下的点 (cm)
 *
 * @return HAND_EYE_OK 成功；HAND_EYE_ERR_ARG 空指针；
 *         HAND_EYE_ERR_NOT_CALIBRATED 尚未标定。
 */
int hand_eye_camera_to_base(const HandEyeCalib *calib,
                            const float cam[3],
                            float base[3]);

#ifdef __cplusplus
}
#endif

#endif /* HAND_EYE_H */
