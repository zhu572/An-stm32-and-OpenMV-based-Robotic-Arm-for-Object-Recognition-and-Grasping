/**
 * @file    arm_ik.c
 * @brief   四自由度机械臂逆运动学求解（接口实现）
 *
 * 算法思路（与原“姿态解算演示程序”完全一致，只把参数和输入输出抽出来）：
 *   1. 由目标点在水平面的投影，求出底座回转角 j1 和肩关节到目标的水平距离 len；
 *   2. 令夹爪相对竖直方向的总俯仰角 j_all 从 0 度扫描到 180 度，
 *      每个 j_all 都把夹爪中心退到第三关节（腕），再用两节臂的余弦定理
 *      反解出 j2、j3，最后由 j4 = j_all - j2 - j3 得到腕关节角；
 *   3. 统计满足关节限位的候选解个数 n，取其中间那个作为最终解。
 *
 * 相对原程序的改动仅限数值实现，不改变上述思路：
 *   - 用 atan2 代替 atan(sin/cos)，修正 j2、j3 的象限和除零问题；
 *   - 对 acos 的输入做范围检查，目标不可达时返回错误码而不是产生 NaN；
 *   - 关节限位、扫描步长、连杆尺寸全部改为宏，便于改参数。
 */
#include "arm_ik.h"
#include <math.h>

#define ARM_PI 3.14159265358979323846

/* 角度 <-> 弧度 */
#define ARM_D2R(d) ((d) * (ARM_PI / 180.0))
#define ARM_R2D(r) ((r) * (180.0 / ARM_PI))

/**
 * @brief  尝试一个候选的总俯仰角 j_all，反解 j2/j3/j4
 *
 * @param  len    肩关节到目标点的水平距离（cm）
 * @param  high   目标点高度（cm）
 * @param  j_all  夹爪相对竖直方向的总俯仰角（rad）
 * @param  j2/j3/j4 [out] 反解出的三个关节角（度）
 *
 * @return 1 该候选解在关节限位内；0 不可达或超出限位
 */
static int arm_try_solution(double len, double high, double j_all,
                            double *j2, double *j3, double *j4)
{
    const double a1 = (double)ARM_BASE_HEIGHT;
    const double a2 = (double)ARM_LINK_1;
    const double a3 = (double)ARM_LINK_2;
    const double a4 = (double)ARM_LINK_3;

    double L;       /* 第三关节相对肩关节的水平坐标 */
    double H;       /* 第三关节相对肩关节的竖直坐标 */
    double c3, s3;  /* cos(j3), sin(j3) */
    double K1, K2, den;
    double c2, s2;  /* cos(j2), sin(j2) */
    double j2d, j3d, j4d;

    /* 夹爪中心退回到第三关节（腕）的位置 */
    L = len  - a4 * sin(j_all);
    H = high - a4 * cos(j_all) - a1;

    /* 余弦定理求肘关节 j3，取 s3 >= 0 的分支，j3 落在 [0, 180] */
    c3 = (L * L + H * H - a2 * a2 - a3 * a3) / (2.0 * a2 * a3);
    if (c3 > 1.0) {
        if (c3 > 1.0 + 1e-9) {
            return 0;               /* 目标太远，两节臂够不到 */
        }
        c3 = 1.0;                   /* 恰好伸直时的浮点误差修正 */
    }
    if (c3 < -1.0) {
        if (c3 < -1.0 - 1e-9) {
            return 0;               /* 目标太近，两节臂折不下 */
        }
        c3 = -1.0;
    }
    s3 = sqrt(1.0 - c3 * c3);
    j3d = ARM_R2D(atan2(s3, c3));

    /* 两节臂几何关系：L = K1*sin(j2) + K2*cos(j2)
                          H = K1*cos(j2) - K2*sin(j2) */
    K1 = a2 + a3 * c3;
    K2 = a3 * s3;
    den = K1 * K1 + K2 * K2;
    if (den < 1e-12) {
        return 0;
    }
    /* 直接由线性方程解出 sin(j2)、cos(j2)。
       注意不能写成 s2 = sqrt(1 - c2*c2)：那会强制 j2 落在 [0,180]，
       当肘部弯曲较大、真实 j2 为负时会得到位置错误的姿态。 */
    c2 = (K2 * L + K1 * H) / den;
    s2 = (K1 * L - K2 * H) / den;
    j2d = ARM_R2D(atan2(s2, c2));

    /* 总俯仰角 = j2 + j3 + j4 */
    j4d = ARM_R2D(j_all) - j2d - j3d;

    *j2 = j2d;
    *j3 = j3d;
    *j4 = j4d;

    return (j2d >= (double)ARM_J2_MIN && j2d <= (double)ARM_J2_MAX &&
            j3d >= (double)ARM_J3_MIN && j3d <= (double)ARM_J3_MAX &&
            j4d >= (double)ARM_J4_MIN && j4d <= (double)ARM_J4_MAX) ? 1 : 0;
}

int arm_solve_ik(float x, float y, float z,
                 float *j1, float *j2, float *j3, float *j4)
{
    double len;         /* 肩关节到目标点的水平距离 */
    double high;        /* 目标点高度 */
    double yp;          /* Y + 底座半径偏置 P */
    double jall;        /* 候选总俯仰角（rad） */
    double jj2, jj3, jj4;
    double j1d;
    int i, steps, n, m;

    if (j1 == 0 || j2 == 0 || j3 == 0 || j4 == 0) {
        return ARM_IK_ERR_ARG;
    }

    /* 目标点在水平面内相对肩关节的向量（P 为肩关节偏置） */
    yp   = (double)y + (double)ARM_BASE_RADIUS;
    len  = sqrt((double)x * (double)x + yp * yp);
    high = (double)z;

    /* 底座回转角：与水平投影方向一致（X=0 时 atan2 也能正确给出 +/-90 度） */
    j1d = ARM_R2D(atan2(yp, (double)x));

    /* 扫描步数：默认 0..180 度，步长 1 度，共 181 个候选 */
    if ((double)ARM_SCAN_STEP <= 0.0 ||
        (double)ARM_SCAN_MAX < (double)ARM_SCAN_MIN) {
        return ARM_IK_ERR_ARG;      /* 扫描参数配置非法 */
    }
    steps = (int)(((double)ARM_SCAN_MAX - (double)ARM_SCAN_MIN) /
                  (double)ARM_SCAN_STEP + 0.5);

    /* 第一遍：统计满足关节限位的候选解个数 n */
    n = 0;
    for (i = 0; i <= steps; i++) {
        jall = ARM_D2R((double)ARM_SCAN_MIN +
                       (double)ARM_SCAN_STEP * (double)i);
        if (arm_try_solution(len, high, jall, &jj2, &jj3, &jj4)) {
            n++;
        }
    }
    if (n == 0) {
        return ARM_IK_ERR_UNREACH;
    }

    /* 第二遍：取中间那个有效解（与原程序 n/2、(n+1)/2 的选择方式一致） */
    m = 0;
    for (i = 0; i <= steps; i++) {
        jall = ARM_D2R((double)ARM_SCAN_MIN +
                       (double)ARM_SCAN_STEP * (double)i);
        if (arm_try_solution(len, high, jall, &jj2, &jj3, &jj4)) {
            m++;
            if (m == n / 2 || m == (n + 1) / 2) {
                *j1 = (float)j1d;
                *j2 = (float)jj2;
                *j3 = (float)jj3;
                *j4 = (float)jj4;
                return ARM_IK_OK;
            }
        }
    }

    return ARM_IK_ERR_UNREACH;      /* 正常不会执行到这里 */
}
