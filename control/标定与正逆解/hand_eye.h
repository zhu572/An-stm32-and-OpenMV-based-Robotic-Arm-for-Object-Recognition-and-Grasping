/**
 * @file    hand_eye.h
 * @brief   固定姿态手眼标定接口（摄像头像素 -> 机械臂基座 XY）
 *
 * 适用场景：
 *   摄像头只能输出像素坐标 (u,v)，没有深度 Z；
 *   机械臂在固定姿态下，标定点都在同一个工作平面上。
 *   用单应矩阵 H 把像素坐标映射到基座坐标：
 *
 *       [x']   [H00 H01 H02] [u]
 *       [y'] = [H10 H11 H12] [v]
 *       [w ]   [H20 H21 1  ] [1]
 *
 *       x = x' / w
 *       y = y' / w
 *
 *   Z 坐标由标定平面的高度 hand_eye_set_plane_z 指定，默认 0 cm。
 *
 * 像素约定：
 *   - 图像左上角为 (0,0)；
 *   - u 向右，范围 0..160；
 *   - v 向下，范围 0..120。
 *
 * 基座坐标约定（与 arm_ik.h 一致）：
 *   - 原点：底部舵机正对地面的点；
 *   - +X：机械臂弯曲正前方；
 *   - +Y：+X 方向的右边；
 *   - 单位：cm。
 */
#ifndef HAND_EYE_H
#define HAND_EYE_H

#include "arm_fk.h"     /* 同时包含 arm_ik.h 的坐标定义和连杆尺寸 */

#ifdef __cplusplus
extern "C" {
#endif

#define HAND_EYE_MAX_POINTS 64

/* 当前摄像头参数（仅作记录，平面单应标定本身不需要焦距） */
#define HAND_EYE_IMAGE_W 160
#define HAND_EYE_IMAGE_H 120
#define HAND_EYE_FOCAL_MM 2.8f

/* 抓取高度：底座底部，即基座坐标系 z = 0 */
#define HAND_EYE_GRASP_Z 0.0f

/* 标定结果 */
typedef struct {
    double H[3][3];       /* 像素 (u,v) -> 基座 (x,y)，H[2][2] 归一化为 1 */
    float  plane_z;       /* 标定/抓取平面高度，cm，默认 HAND_EYE_GRASP_Z */
    float  camera_center[3]; /* 标定姿态下正解得到的相机中心，cm */
    float  rms_error;     /* 标定点残差 RMS，cm */
    int    point_count;
    int    valid;
} HandEyeCalib;

/* 返回值 */
#define HAND_EYE_OK                  0
#define HAND_EYE_ERR_ARG            -1   /* 空指针 */
#define HAND_EYE_ERR_POINTS         -2   /* 点数不足或超过上限 */
#define HAND_EYE_ERR_DEGENERATE     -3   /* 点退化或方程奇异 */
#define HAND_EYE_ERR_NOT_CALIBRATED -4   /* 尚未标定 */

/**
 * @brief  清空标定结果（单位矩阵，plane_z=HAND_EYE_GRASP_Z，valid=0）
 */
void hand_eye_init(HandEyeCalib *calib);

/**
 * @brief  设置标定/抓取平面高度（即输出坐标的 Z）
 *
 * 默认值为 HAND_EYE_GRASP_Z（底座底部，z=0）。
 * 标定点在哪个高度，就设哪个高度；不能只改 Z 来换工作高度。
 *
 * @param  calib  标定结果
 * @param  z      平面高度，cm
 */
int hand_eye_set_plane_z(HandEyeCalib *calib, float z);

/**
 * @brief  像素坐标 -> 基座坐标的平面单应标定
 *
 * @param  calib     [out] 标定结果
 * @param  pix_pts   像素点数组，每个点 {u, v}
 * @param  base_xy   对应的基座坐标数组，每个点 {x, y}，单位 cm
 * @param  n         点对数量，要求 >= 4 且 <= HAND_EYE_MAX_POINTS
 * @param  j1..j4    标定时机械臂的四个关节角（度），用于正解记录相机中心
 *
 * @return HAND_EYE_OK 成功；
 *         HAND_EYE_ERR_ARG 空指针；
 *         HAND_EYE_ERR_POINTS 点数不合法；
 *         HAND_EYE_ERR_DEGENERATE 点退化或方程奇异。
 *
 * @note   至少 4 个点；点应尽量分散，不要共线。
 *         基座坐标与像素坐标必须一一对应。
 *         上机时可以先由 hand_eye_onboard.c 从摄像头实时采点，再调用本函数。
 *         为了适配 STM32 的 1KB 栈，大矩阵使用文件静态区，
 *         因此本函数不可重入（单线程调用没问题）。
 */
int hand_eye_calibrate(HandEyeCalib *calib,
                       const float pix_pts[][2],
                       const float base_xy[][2],
                       int n,
                       float j1, float j2, float j3, float j4);

/**
 * @brief  使用当前四组标定数据直接标定
 *
 * 标定姿态：j1=0, j2=+45, j3=+90, j4=-90；
 * 数据按 “18.-3” = (18,-3)、“22.6” = (22,6) 的格式解析：
 *
 *   像素(u,v)      基座(x,y) cm
 *   (76, 82)       (18, -3)
 *   (131,73)       (22,  6)
 *   (111,45)       (23,  5)
 *   (51, 77)       (22,  5)
 *
 * @return 同 hand_eye_calibrate
 */
int hand_eye_calibrate_default(HandEyeCalib *calib);

/**
 * @brief  把像素坐标转换成基座坐标
 *
 * @param  calib  已标定的结果
 * @param  u,v    像素坐标
 * @param  x,y    [out] 基座 XY 坐标，cm
 * @param  z      [out] 基座 Z 坐标，cm（等于 plane_z）
 *
 * @return HAND_EYE_OK 成功；HAND_EYE_ERR_ARG 空指针；
 *         HAND_EYE_ERR_NOT_CALIBRATED 尚未标定；
 *         HAND_EYE_ERR_DEGENERATE 投影分母接近 0。
 */
int hand_eye_pixel_to_base(const HandEyeCalib *calib,
                           float u, float v,
                           float *x, float *y, float *z);

#ifdef __cplusplus
}
#endif

#endif /* HAND_EYE_H */
