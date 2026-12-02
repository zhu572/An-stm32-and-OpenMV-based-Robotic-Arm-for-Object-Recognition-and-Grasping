/**
 * @file    hand_eye.c
 * @brief   固定姿态手眼标定实现（像素 -> 基座 XY 平面单应）
 *
 * 求解方法：
 *   1. 对像素坐标和基座坐标分别做 Hartley 归一化，改善数值条件；
 *   2. 由 x = (h0 u + h1 v + h2) / (h6 u + h7 v + 1)
 *          y = (h3 u + h4 v + h5) / (h6 u + h7 v + 1)
 *      展开成 8 个未知数的线性方程，用最小二乘（法方程）求解；
 *   3. 反归一化得到最终单应矩阵 H；
 *   4. 计算标定点残差 RMS，并用正解记录标定姿态下的相机中心。
 *
 * 只依赖 math.h，C89 兼容。
 *
 * 上机注意：
 *   STM32 默认栈只有 1KB，标定用的 8x8 法方程和多个 3x3 临时矩阵如果都放
 *   栈上会溢出，因此这些大缓冲改为文件静态区。hand_eye_calibrate() 因此
 *   不可重入（单线程调用没有问题，标定过程本来就不会并发）。
 */
#include "hand_eye.h"
#include <math.h>

/* 标定用的大缓冲：放静态区以降低栈占用（见文件头说明） */
static double s_AtA[8][8];
static double s_Atb[8];
static double s_h[8];
static double s_row[8];
static double s_Tp[3][3];
static double s_Tb_inv[3][3];
static double s_Hn[3][3];
static double s_H[3][3];
static double s_tmp[3][3];

/**
 * @brief 3x3 矩阵乘法 C = A * B
 */
static void hand_eye_mat3_mul(double A[3][3],
                              double B[3][3],
                              double C[3][3])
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

/**
 * @brief 解 8 元线性方程组 A x = b（高斯消元，列主元）
 *
 * @return 1 成功；0 奇异
 */
static int hand_eye_solve8(double A[8][8], double b[8], double x[8])
{
    int i, j, k, p;
    double maxv, tmp, factor, sum;

    for (k = 0; k < 8; k++) {
        p = k;
        maxv = fabs(A[k][k]);
        for (i = k + 1; i < 8; i++) {
            if (fabs(A[i][k]) > maxv) {
                maxv = fabs(A[i][k]);
                p = i;
            }
        }
        if (maxv < 1e-12) {
            return 0;
        }
        if (p != k) {
            for (j = 0; j < 8; j++) {
                tmp = A[k][j];
                A[k][j] = A[p][j];
                A[p][j] = tmp;
            }
            tmp = b[k];
            b[k] = b[p];
            b[p] = tmp;
        }

        for (i = k + 1; i < 8; i++) {
            factor = A[i][k] / A[k][k];
            if (factor == 0.0) {
                continue;
            }
            for (j = k; j < 8; j++) {
                A[i][j] -= factor * A[k][j];
            }
            b[i] -= factor * b[k];
        }
    }

    for (i = 7; i >= 0; i--) {
        sum = b[i];
        for (j = i + 1; j < 8; j++) {
            sum -= A[i][j] * x[j];
        }
        x[i] = sum / A[i][i];
    }

    return 1;
}

void hand_eye_init(HandEyeCalib *calib)
{
    int i, j;

    if (calib == 0) {
        return;
    }

    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            calib->H[i][j] = (i == j) ? 1.0 : 0.0;
        }
        calib->camera_center[i] = 0.0f;
    }
    calib->plane_z = HAND_EYE_GRASP_Z;
    calib->rms_error = 0.0f;
    calib->point_count = 0;
    calib->valid = 0;
}

int hand_eye_set_plane_z(HandEyeCalib *calib, float z)
{
    if (calib == 0) {
        return HAND_EYE_ERR_ARG;
    }
    calib->plane_z = z;
    return HAND_EYE_OK;
}

int hand_eye_calibrate(HandEyeCalib *calib,
                       const float pix_pts[][2],
                       const float base_xy[][2],
                       int n,
                       float j1, float j2, float j3, float j4)
{
    double u0 = 0.0, v0 = 0.0, x0 = 0.0, y0 = 0.0;
    double d, s1, s2;
    double un, vn, xn, yn;
    double rms, w, px, py, ex, ey;
    float fk[3];
    int i, j, k;

    if (calib == 0 || pix_pts == 0 || base_xy == 0) {
        return HAND_EYE_ERR_ARG;
    }
    if (n < 4 || n > HAND_EYE_MAX_POINTS) {
        return HAND_EYE_ERR_POINTS;
    }

    hand_eye_init(calib);

    /* 1. 质心 */
    for (i = 0; i < n; i++) {
        u0 += (double)pix_pts[i][0];
        v0 += (double)pix_pts[i][1];
        x0 += (double)base_xy[i][0];
        y0 += (double)base_xy[i][1];
    }
    u0 /= (double)n;
    v0 /= (double)n;
    x0 /= (double)n;
    y0 /= (double)n;

    /* 2. 平均距离与归一化尺度 */
    d = 0.0;
    for (i = 0; i < n; i++) {
        double du = (double)pix_pts[i][0] - u0;
        double dv = (double)pix_pts[i][1] - v0;
        d += sqrt(du * du + dv * dv);
    }
    d /= (double)n;
    if (d < 1e-9) {
        return HAND_EYE_ERR_DEGENERATE;
    }
    s1 = sqrt(2.0) / d;

    d = 0.0;
    for (i = 0; i < n; i++) {
        double dx = (double)base_xy[i][0] - x0;
        double dy = (double)base_xy[i][1] - y0;
        d += sqrt(dx * dx + dy * dy);
    }
    d /= (double)n;
    if (d < 1e-9) {
        return HAND_EYE_ERR_DEGENERATE;
    }
    s2 = sqrt(2.0) / d;

    s_Tp[0][0] = s1; s_Tp[0][1] = 0.0; s_Tp[0][2] = -s1 * u0;
    s_Tp[1][0] = 0.0; s_Tp[1][1] = s1; s_Tp[1][2] = -s1 * v0;
    s_Tp[2][0] = 0.0; s_Tp[2][1] = 0.0; s_Tp[2][2] = 1.0;

    s_Tb_inv[0][0] = 1.0 / s2; s_Tb_inv[0][1] = 0.0; s_Tb_inv[0][2] = x0;
    s_Tb_inv[1][0] = 0.0; s_Tb_inv[1][1] = 1.0 / s2; s_Tb_inv[1][2] = y0;
    s_Tb_inv[2][0] = 0.0; s_Tb_inv[2][1] = 0.0; s_Tb_inv[2][2] = 1.0;

    /* 3. 法方程 AtA * h = Atb */
    for (i = 0; i < 8; i++) {
        s_Atb[i] = 0.0;
        for (j = 0; j < 8; j++) {
            s_AtA[i][j] = 0.0;
        }
    }

    for (i = 0; i < n; i++) {
        un = ((double)pix_pts[i][0] - u0) * s1;
        vn = ((double)pix_pts[i][1] - v0) * s1;
        xn = ((double)base_xy[i][0] - x0) * s2;
        yn = ((double)base_xy[i][1] - y0) * s2;

        /* x 方程 */
        for (j = 0; j < 8; j++) {
            s_row[j] = 0.0;
        }
        s_row[0] = un;
        s_row[1] = vn;
        s_row[2] = 1.0;
        s_row[6] = -xn * un;
        s_row[7] = -xn * vn;

        for (j = 0; j < 8; j++) {
            s_Atb[j] += s_row[j] * xn;
            for (k = 0; k < 8; k++) {
                s_AtA[j][k] += s_row[j] * s_row[k];
            }
        }

        /* y 方程 */
        for (j = 0; j < 8; j++) {
            s_row[j] = 0.0;
        }
        s_row[3] = un;
        s_row[4] = vn;
        s_row[5] = 1.0;
        s_row[6] = -yn * un;
        s_row[7] = -yn * vn;

        for (j = 0; j < 8; j++) {
            s_Atb[j] += s_row[j] * yn;
            for (k = 0; k < 8; k++) {
                s_AtA[j][k] += s_row[j] * s_row[k];
            }
        }
    }

    if (!hand_eye_solve8(s_AtA, s_Atb, s_h)) {
        return HAND_EYE_ERR_DEGENERATE;
    }

    s_Hn[0][0] = s_h[0]; s_Hn[0][1] = s_h[1]; s_Hn[0][2] = s_h[2];
    s_Hn[1][0] = s_h[3]; s_Hn[1][1] = s_h[4]; s_Hn[1][2] = s_h[5];
    s_Hn[2][0] = s_h[6]; s_Hn[2][1] = s_h[7]; s_Hn[2][2] = 1.0;

    /* 4. 反归一化：H = Tb^-1 * Hn * Tp */
    hand_eye_mat3_mul(s_Tb_inv, s_Hn, s_tmp);
    hand_eye_mat3_mul(s_tmp, s_Tp, s_H);

    if (fabs(s_H[2][2]) < 1e-12) {
        return HAND_EYE_ERR_DEGENERATE;
    }
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            s_H[i][j] /= s_H[2][2];
        }
    }

    /* 5. 残差 RMS */
    rms = 0.0;
    for (i = 0; i < n; i++) {
        w = s_H[2][0] * (double)pix_pts[i][0]
          + s_H[2][1] * (double)pix_pts[i][1]
          + s_H[2][2];
        if (fabs(w) < 1e-12) {
            return HAND_EYE_ERR_DEGENERATE;
        }
        px = (s_H[0][0] * (double)pix_pts[i][0]
            + s_H[0][1] * (double)pix_pts[i][1]
            + s_H[0][2]) / w;
        py = (s_H[1][0] * (double)pix_pts[i][0]
            + s_H[1][1] * (double)pix_pts[i][1]
            + s_H[1][2]) / w;

        ex = px - (double)base_xy[i][0];
        ey = py - (double)base_xy[i][1];
        rms += ex * ex + ey * ey;
    }
    rms = sqrt(rms / (double)n);

    /* 6. 正解相机中心（标定姿态） */
    if (arm_camera_fk(j1, j2, j3, j4,
                      &fk[0], &fk[1], &fk[2]) != ARM_FK_OK) {
        return HAND_EYE_ERR_ARG;
    }

    /* 7. 输出 */
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            calib->H[i][j] = s_H[i][j];
        }
        calib->camera_center[i] = fk[i];
    }
    calib->plane_z = HAND_EYE_GRASP_Z;
    calib->rms_error = (float)rms;
    calib->point_count = n;
    calib->valid = 1;

    return HAND_EYE_OK;
}

int hand_eye_calibrate_default(HandEyeCalib *calib)
{
    /* 按 “18.-3” = (18,-3)、“22.6” = (22,6) 解析 */
    static const float pix_pts[4][2] = {
        { 76.0f,  82.0f},
        {131.0f,  73.0f},
        {111.0f,  45.0f},
        { 51.0f,  77.0f}
    };
    static const float base_xy[4][2] = {
        {18.0f, -3.0f},
        {22.0f,  6.0f},
        {23.0f,  5.0f},
        {22.0f,  5.0f}
    };

    return hand_eye_calibrate(calib, pix_pts, base_xy, 4,
                              0.0f, 45.0f, 90.0f, -90.0f);
}

int hand_eye_pixel_to_base(const HandEyeCalib *calib,
                           float u, float v,
                           float *x, float *y, float *z)
{
    double w, px, py;

    if (calib == 0 || x == 0 || y == 0 || z == 0) {
        return HAND_EYE_ERR_ARG;
    }
    if (!calib->valid) {
        return HAND_EYE_ERR_NOT_CALIBRATED;
    }

    w = calib->H[2][0] * (double)u
      + calib->H[2][1] * (double)v
      + calib->H[2][2];
    if (fabs(w) < 1e-12) {
        return HAND_EYE_ERR_DEGENERATE;
    }

    px = (calib->H[0][0] * (double)u
        + calib->H[0][1] * (double)v
        + calib->H[0][2]) / w;
    py = (calib->H[1][0] * (double)u
        + calib->H[1][1] * (double)v
        + calib->H[1][2]) / w;

    *x = (float)px;
    *y = (float)py;
    *z = calib->plane_z;

    return HAND_EYE_OK;
}
