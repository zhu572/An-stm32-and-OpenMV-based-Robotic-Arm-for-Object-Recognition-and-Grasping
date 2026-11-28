/**
 * @file    hand_eye_demo.c
 * @brief   手眼标定自检示例（合成数据，不是实际标定数据）
 *
 * 用一组已知的 R、t 生成相机点和基座点，再调用 hand_eye_calibrate 反求，
 * 检查恢复出来的 R、t 是否与真值一致。
 *
 * 编译：
 *   gcc hand_eye_demo.c hand_eye.c arm_fk.c -o hand_eye_demo -lm
 */
#include <stdio.h>
#include <math.h>
#include "hand_eye.h"

#define D2R(d) ((d) * 3.14159265358979323846 / 180.0)

static void mat_mul(double A[3][3], double B[3][3], double C[3][3])
{
    int i, j, k;
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            C[i][j] = 0.0;
            for (k = 0; k < 3; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

int main(void)
{
    /* 真值：R = Rz(35) * Ry(-20) * Rx(15)，t 取 0 度姿态下的正解相机中心 */
    double ca = cos(D2R(35.0)), sa = sin(D2R(35.0));
    double cb = cos(D2R(-20.0)), sb = sin(D2R(-20.0));
    double cc = cos(D2R(15.0)), sc = sin(D2R(15.0));
    double Rz[3][3], Ry[3][3], Rx[3][3];
    double Rtmp[3][3], Rtrue[3][3];
    double ttrue[3] = {0.0, 9.0, 34.3};   /* j1..j4 = 0,0,0,0 时的相机中心 */
    double max_r_err = 0.0, t_err;
    int i, j, k;

    /* 相机坐标系下的标定点 */
    float cam_pts[5][3] = {
        { 0.0f,  0.0f,  0.0f},
        {12.0f,  0.0f,  0.0f},
        { 0.0f, 12.0f,  0.0f},
        { 0.0f,  0.0f, 12.0f},
        { 5.0f,  6.0f,  7.0f}
    };
    float base_pts[5][3];
    HandEyeCalib calib;
    float cam[3];
    float base[3];
    int ret;

    /* 逐个赋值，保持 C89 兼容 */
    Rz[0][0] = ca;  Rz[0][1] = -sa; Rz[0][2] = 0.0;
    Rz[1][0] = sa;  Rz[1][1] = ca;  Rz[1][2] = 0.0;
    Rz[2][0] = 0.0; Rz[2][1] = 0.0; Rz[2][2] = 1.0;

    Ry[0][0] = cb;  Ry[0][1] = 0.0; Ry[0][2] = sb;
    Ry[1][0] = 0.0; Ry[1][1] = 1.0; Ry[1][2] = 0.0;
    Ry[2][0] = -sb; Ry[2][1] = 0.0; Ry[2][2] = cb;

    Rx[0][0] = 1.0; Rx[0][1] = 0.0; Rx[0][2] = 0.0;
    Rx[1][0] = 0.0; Rx[1][1] = cc;  Rx[1][2] = -sc;
    Rx[2][0] = 0.0; Rx[2][1] = sc;  Rx[2][2] = cc;

    mat_mul(Rz, Ry, Rtmp);
    mat_mul(Rtmp, Rx, Rtrue);

    /* 生成对应的基座点：base = R * cam + t */
    for (i = 0; i < 5; i++) {
        for (j = 0; j < 3; j++) {
            double v = ttrue[j];
            for (k = 0; k < 3; k++) {
                v += Rtrue[j][k] * (double)cam_pts[i][k];
            }
            base_pts[i][j] = (float)v;
        }
    }

    ret = hand_eye_calibrate(cam_pts, base_pts, 5,
                             0.0f, 0.0f, 0.0f, 0.0f, &calib);
    printf("hand_eye_calibrate ret = %d\n", ret);
    if (ret != HAND_EYE_OK) {
        return 1;
    }

    printf("R =\n");
    for (i = 0; i < 3; i++) {
        printf("  [%9.5f %9.5f %9.5f]\n",
               calib.R[i][0], calib.R[i][1], calib.R[i][2]);
        for (j = 0; j < 3; j++) {
            double e = fabs((double)calib.R[i][j] - Rtrue[i][j]);
            if (e > max_r_err) {
                max_r_err = e;
            }
        }
    }
    printf("t = (%.4f, %.4f, %.4f)\n",
           calib.t[0], calib.t[1], calib.t[2]);
    printf("fk_camera = (%.4f, %.4f, %.4f)\n",
           calib.fk_camera[0], calib.fk_camera[1], calib.fk_camera[2]);
    printf("max R error = %.3e\n", max_r_err);

    t_err = sqrt((calib.t[0] - ttrue[0]) * (calib.t[0] - ttrue[0]) +
                 (calib.t[1] - ttrue[1]) * (calib.t[1] - ttrue[1]) +
                 (calib.t[2] - ttrue[2]) * (calib.t[2] - ttrue[2]));
    printf("t error = %.3e cm\n", t_err);
    printf("pos_error (t vs FK) = %.4f cm\n", calib.pos_error);
    printf("rms_error = %.6f cm\n", calib.rms_error);

    /* 任取一个相机点，检查转换结果 */
    cam[0] = 3.0f;
    cam[1] = -2.0f;
    cam[2] = 4.0f;
    if (hand_eye_camera_to_base(&calib, cam, base) == HAND_EYE_OK) {
        printf("camera (3,-2,4) -> base (%.3f, %.3f, %.3f)\n",
               base[0], base[1], base[2]);
    }

    return 0;
}
