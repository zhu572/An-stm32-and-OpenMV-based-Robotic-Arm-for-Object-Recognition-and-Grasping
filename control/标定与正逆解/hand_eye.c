/**
 * @file    hand_eye.c
 * @brief   固定姿态多点手眼标定实现（相机 3D 点 -> 基座坐标）
 *
 * 求解方法：
 *   1. 求两组点的质心，把点对去中心化；
 *   2. 构造 3x3 协方差矩阵 S = sum(p_i * q_i^T)；
 *   3. 用 Horn 四元数法构造 4x4 对称矩阵 N，Jacobi 迭代求最大特征值
 *      对应的特征向量，得到旋转四元数；
 *   4. 四元数转旋转矩阵 R，平移 t = q_centroid - R * p_centroid；
 *   5. 计算残差 RMS，并用正解得到的相机中心校验 t。
 *
 * 只依赖 math.h，适合直接放进单片机工程。
 */
#include "hand_eye.h"
#include <math.h>

/**
 * @brief 判断点集是否退化（重合或共线）
 *
 * 找到距离最远的两点作为直线，检查其余点到该直线的最大距离。
 * 阈值 1e-6 cm^2 约等于偏离直线 0.001 cm。
 *
 * @return 1 退化；0 正常
 */
static int hand_eye_points_degenerate(float pts[][3], int n)
{
    int i, j, i0 = 0, i1 = 1;
    double maxd2 = -1.0;
    double dx, dy, dz, d2, line2;
    double vx, vy, vz, cx, cy, cz, area2, max_area2 = 0.0;

    if (n < 3) {
        return 1;
    }

    /* 找距离最远的一对点 */
    for (i = 0; i < n; i++) {
        for (j = i + 1; j < n; j++) {
            dx = (double)pts[j][0] - (double)pts[i][0];
            dy = (double)pts[j][1] - (double)pts[i][1];
            dz = (double)pts[j][2] - (double)pts[i][2];
            d2 = dx * dx + dy * dy + dz * dz;
            if (d2 > maxd2) {
                maxd2 = d2;
                i0 = i;
                i1 = j;
            }
        }
    }
    if (maxd2 < 1e-12) {
        return 1;                   /* 所有点重合 */
    }

    dx = (double)pts[i1][0] - (double)pts[i0][0];
    dy = (double)pts[i1][1] - (double)pts[i0][1];
    dz = (double)pts[i1][2] - (double)pts[i0][2];
    line2 = dx * dx + dy * dy + dz * dz;

    /* 各点到直线的距离平方 = |v x d|^2 / |d|^2 */
    for (i = 0; i < n; i++) {
        vx = (double)pts[i][0] - (double)pts[i0][0];
        vy = (double)pts[i][1] - (double)pts[i0][1];
        vz = (double)pts[i][2] - (double)pts[i0][2];

        cx = vy * dz - vz * dy;
        cy = vz * dx - vx * dz;
        cz = vx * dy - vy * dx;
        area2 = (cx * cx + cy * cy + cz * cz) / line2;
        if (area2 > max_area2) {
            max_area2 = area2;
        }
    }

    return (max_area2 < 1e-6) ? 1 : 0;
}

/**
 * @brief 对称 4x4 矩阵的 Jacobi 特征分解
 *
 * 输入 A（会被修改），输出 V；A 的对角线为特征值，V 的列为特征向量。
 */
static void hand_eye_jacobi4(double A[4][4], double V[4][4])
{
    int i, j, p, q, sweep;
    double T[4][4];
    double off, theta, t, c, s, apq, vip, viq;

    for (i = 0; i < 4; i++) {
        for (j = 0; j < 4; j++) {
            V[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }

    for (sweep = 0; sweep < 50; sweep++) {
        off = 0.0;
        for (p = 0; p < 4; p++) {
            for (q = p + 1; q < 4; q++) {
                off += A[p][q] * A[p][q];
            }
        }
        if (off < 1e-24) {
            break;
        }

        for (p = 0; p < 3; p++) {
            for (q = p + 1; q < 4; q++) {
                apq = A[p][q];
                if (fabs(apq) < 1e-15) {
                    continue;
                }

                theta = (A[q][q] - A[p][p]) / (2.0 * apq);
                if (theta >= 0.0) {
                    t = 1.0 / (theta + sqrt(theta * theta + 1.0));
                } else {
                    t = -1.0 / (-theta + sqrt(theta * theta + 1.0));
                }
                c = 1.0 / sqrt(t * t + 1.0);
                s = t * c;

                /* T = A * J（只改第 p、q 列） */
                for (i = 0; i < 4; i++) {
                    for (j = 0; j < 4; j++) {
                        T[i][j] = A[i][j];
                    }
                }
                for (i = 0; i < 4; i++) {
                    T[i][p] = c * A[i][p] - s * A[i][q];
                    T[i][q] = s * A[i][p] + c * A[i][q];
                }

                /* A = J^T * T（只改第 p、q 行） */
                for (j = 0; j < 4; j++) {
                    A[p][j] = c * T[p][j] - s * T[q][j];
                    A[q][j] = s * T[p][j] + c * T[q][j];
                }
                for (i = 0; i < 4; i++) {
                    if (i != p && i != q) {
                        for (j = 0; j < 4; j++) {
                            A[i][j] = T[i][j];
                        }
                    }
                }

                /* V = V * J */
                for (i = 0; i < 4; i++) {
                    vip = V[i][p];
                    viq = V[i][q];
                    V[i][p] = c * vip - s * viq;
                    V[i][q] = s * vip + c * viq;
                }
            }
        }
    }
}

void hand_eye_init(HandEyeCalib *calib)
{
    int i, j;

    if (calib == 0) {
        return;
    }

    for (i = 0; i < 3; i++) {
        calib->t[i] = 0.0f;
        calib->fk_camera[i] = 0.0f;
        for (j = 0; j < 3; j++) {
            calib->R[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    calib->pos_error = 0.0f;
    calib->rms_error = 0.0f;
    calib->point_count = 0;
    calib->valid = 0;
}

int hand_eye_calibrate(float cam_pts[][3],
                       float base_pts[][3],
                       int n,
                       float j1, float j2, float j3, float j4,
                       HandEyeCalib *calib)
{
    double cam_c[3] = {0.0, 0.0, 0.0};
    double base_c[3] = {0.0, 0.0, 0.0};
    double Sxx = 0.0, Sxy = 0.0, Sxz = 0.0;
    double Syx = 0.0, Syy = 0.0, Syz = 0.0;
    double Szx = 0.0, Szy = 0.0, Szz = 0.0;
    double N[4][4];
    double V[4][4];
    double q[4];
    double R[3][3];
    double t[3];
    double px, py, pz, qx, qy, qz;
    double norm, rms, ex, ey, ez;
    double fk[3];
    float fkf[3];
    int i, j, k;

    if (cam_pts == 0 || base_pts == 0 || calib == 0) {
        return HAND_EYE_ERR_ARG;
    }
    if (n < 3 || n > HAND_EYE_MAX_POINTS) {
        return HAND_EYE_ERR_POINTS;
    }
    if (hand_eye_points_degenerate(cam_pts, n) ||
        hand_eye_points_degenerate(base_pts, n)) {
        hand_eye_init(calib);
        return HAND_EYE_ERR_DEGENERATE;
    }

    hand_eye_init(calib);

    /* 1. 质心 */
    for (i = 0; i < n; i++) {
        cam_c[0] += (double)cam_pts[i][0];
        cam_c[1] += (double)cam_pts[i][1];
        cam_c[2] += (double)cam_pts[i][2];
        base_c[0] += (double)base_pts[i][0];
        base_c[1] += (double)base_pts[i][1];
        base_c[2] += (double)base_pts[i][2];
    }
    cam_c[0] /= (double)n;
    cam_c[1] /= (double)n;
    cam_c[2] /= (double)n;
    base_c[0] /= (double)n;
    base_c[1] /= (double)n;
    base_c[2] /= (double)n;

    /* 2. 协方差 S = sum((p - pc) * (q - qc)^T) */
    for (i = 0; i < n; i++) {
        px = (double)cam_pts[i][0] - cam_c[0];
        py = (double)cam_pts[i][1] - cam_c[1];
        pz = (double)cam_pts[i][2] - cam_c[2];
        qx = (double)base_pts[i][0] - base_c[0];
        qy = (double)base_pts[i][1] - base_c[1];
        qz = (double)base_pts[i][2] - base_c[2];

        Sxx += px * qx;
        Sxy += px * qy;
        Sxz += px * qz;
        Syx += py * qx;
        Syy += py * qy;
        Syz += py * qz;
        Szx += pz * qx;
        Szy += pz * qy;
        Szz += pz * qz;
    }

    /* 3. Horn 四元数法的 4x4 对称矩阵 */
    N[0][0] =  Sxx + Syy + Szz;
    N[0][1] =  Syz - Szy;
    N[0][2] =  Szx - Sxz;
    N[0][3] =  Sxy - Syx;

    N[1][0] =  N[0][1];
    N[1][1] =  Sxx - Syy - Szz;
    N[1][2] =  Sxy + Syx;
    N[1][3] =  Szx + Sxz;

    N[2][0] =  N[0][2];
    N[2][1] =  N[1][2];
    N[2][2] = -Sxx + Syy - Szz;
    N[2][3] =  Syz + Szy;

    N[3][0] =  N[0][3];
    N[3][1] =  N[1][3];
    N[3][2] =  N[2][3];
    N[3][3] = -Sxx - Syy + Szz;

    /* 4. 最大特征值对应的特征向量 = 旋转四元数 (w,x,y,z) */
    hand_eye_jacobi4(N, V);
    k = 0;
    for (i = 1; i < 4; i++) {
        if (N[i][i] > N[k][k]) {
            k = i;
        }
    }
    q[0] = V[0][k];
    q[1] = V[1][k];
    q[2] = V[2][k];
    q[3] = V[3][k];

    norm = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (norm < 1e-12) {
        return HAND_EYE_ERR_DEGENERATE;
    }
    q[0] /= norm;
    q[1] /= norm;
    q[2] /= norm;
    q[3] /= norm;

    /* 5. 四元数 -> 旋转矩阵 */
    R[0][0] = 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]);
    R[0][1] = 2.0 * (q[1] * q[2] - q[0] * q[3]);
    R[0][2] = 2.0 * (q[1] * q[3] + q[0] * q[2]);

    R[1][0] = 2.0 * (q[1] * q[2] + q[0] * q[3]);
    R[1][1] = 1.0 - 2.0 * (q[1] * q[1] + q[3] * q[3]);
    R[1][2] = 2.0 * (q[2] * q[3] - q[0] * q[1]);

    R[2][0] = 2.0 * (q[1] * q[3] - q[0] * q[2]);
    R[2][1] = 2.0 * (q[2] * q[3] + q[0] * q[1]);
    R[2][2] = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);

    /* 6. 平移 t = q_centroid - R * p_centroid */
    t[0] = base_c[0] - (R[0][0] * cam_c[0] + R[0][1] * cam_c[1] + R[0][2] * cam_c[2]);
    t[1] = base_c[1] - (R[1][0] * cam_c[0] + R[1][1] * cam_c[1] + R[1][2] * cam_c[2]);
    t[2] = base_c[2] - (R[2][0] * cam_c[0] + R[2][1] * cam_c[1] + R[2][2] * cam_c[2]);

    /* 7. 残差 RMS */
    rms = 0.0;
    for (i = 0; i < n; i++) {
        px = (double)cam_pts[i][0];
        py = (double)cam_pts[i][1];
        pz = (double)cam_pts[i][2];

        ex = R[0][0] * px + R[0][1] * py + R[0][2] * pz + t[0]
           - (double)base_pts[i][0];
        ey = R[1][0] * px + R[1][1] * py + R[1][2] * pz + t[1]
           - (double)base_pts[i][1];
        ez = R[2][0] * px + R[2][1] * py + R[2][2] * pz + t[2]
           - (double)base_pts[i][2];
        rms += ex * ex + ey * ey + ez * ez;
    }
    rms = sqrt(rms / (double)n);

    /* 8. 正解相机中心，作为安装尺寸的参考 */
    if (arm_camera_fk(j1, j2, j3, j4,
                      &fkf[0], &fkf[1], &fkf[2]) != ARM_FK_OK) {
        return HAND_EYE_ERR_ARG;
    }
    fk[0] = (double)fkf[0];
    fk[1] = (double)fkf[1];
    fk[2] = (double)fkf[2];

    /* 9. 输出 */
    for (i = 0; i < 3; i++) {
        calib->t[i] = (float)t[i];
        calib->fk_camera[i] = (float)fk[i];
        for (j = 0; j < 3; j++) {
            calib->R[i][j] = (float)R[i][j];
        }
    }
    calib->pos_error = (float)sqrt(
        (t[0] - fk[0]) * (t[0] - fk[0]) +
        (t[1] - fk[1]) * (t[1] - fk[1]) +
        (t[2] - fk[2]) * (t[2] - fk[2]));
    calib->rms_error = (float)rms;
    calib->point_count = n;
    calib->valid = 1;

    return HAND_EYE_OK;
}

int hand_eye_camera_to_base(const HandEyeCalib *calib,
                            const float cam[3],
                            float base[3])
{
    int i;

    if (calib == 0 || cam == 0 || base == 0) {
        return HAND_EYE_ERR_ARG;
    }
    if (!calib->valid) {
        return HAND_EYE_ERR_NOT_CALIBRATED;
    }

    for (i = 0; i < 3; i++) {
        base[i] = calib->R[i][0] * cam[0]
                + calib->R[i][1] * cam[1]
                + calib->R[i][2] * cam[2]
                + calib->t[i];
    }

    return HAND_EYE_OK;
}
