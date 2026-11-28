/**
 * @file    arm_ik.h
 * @brief   四自由度机械臂逆运动学接口
 *
 * 机械臂结构（从下到上）：
 *   底座回转(j1) -> 第一关节/肩(j2) -> 第二关节/肘(j3) -> 第三关节/腕(j4) -> 夹爪中心
 *
 * 坐标定义：
 *   原点    ：底座回转轴与底面的交点
 *   +X/+Y   ：水平面内两轴，Z 轴竖直向上
 *   单位    ：统一使用 cm 和 度(deg)
 *
 * 零角度定义：
 *   所有关节 0 度均为“竖直向上/完全伸直”的位置；
 *   j1 是绕 Z 轴的回转角，0 度指向 +X 轴，逆时针为正。
 */
#ifndef ARM_IK_H
#define ARM_IK_H

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 机械臂几何参数（单位：cm） ==================== */
/* 只修改下面这几个宏即可适配不同尺寸的机械臂，求解算法无需改动。 */
#define ARM_BASE_HEIGHT     9.0f    /* a1：底座高度（底面 -> 第一关节/肩） */
#define ARM_LINK_1         10.4f    /* a2：第一关节 -> 第二关节 */
#define ARM_LINK_2          7.4f    /* a3：第二关节 -> 第三关节 */
#define ARM_LINK_3         13.5f    /* a4：第三关节 -> 夹爪中心 */
#define ARM_BASE_RADIUS     0.0f    /* P ：肩关节偏离底座回转轴的水平距离。
                                       原程序取 14cm，本尺寸未给出该偏置，
                                       默认 0 表示肩关节在回转轴上。 */

/* ==================== 关节限位（单位：度） ==================== */
/* 0 度为竖直向上，与原程序保持一致。 */
#define ARM_J2_MIN          0.0f
#define ARM_J2_MAX        180.0f
#define ARM_J3_MIN          0.0f
#define ARM_J3_MAX        180.0f
#define ARM_J4_MIN        -90.0f
#define ARM_J4_MAX         90.0f

/* ============== 自由角 j_all（夹爪相对竖直方向的总俯仰角）扫描参数 ============== */
/* 原程序让 j_all 从 0 度扫到 180 度，这里保持同样的思路，仅把参数提出来。 */
#define ARM_SCAN_MIN        0.0f
#define ARM_SCAN_MAX      180.0f
#define ARM_SCAN_STEP       1.0f

/* ==================== 返回值 ==================== */
#define ARM_IK_OK             0     /* 求解成功 */
#define ARM_IK_ERR_ARG       -1     /* 输出指针为空，或扫描参数配置非法 */
#define ARM_IK_ERR_UNREACH   -2     /* 目标点超出工作空间，或所有候选解都超限 */

/**
 * @brief  机械臂逆运动学求解（接口函数）
 *
 * @param  x, y, z  夹爪中心目标坐标，单位 cm
 * @param  j1  [out] 底座回转角（度），从下往上第 1 个
 * @param  j2  [out] 第一关节/肩角度（度），从下往上第 2 个
 * @param  j3  [out] 第二关节/肘角度（度），从下往上第 3 个
 * @param  j4  [out] 第三关节/腕角度（度），从下往上第 4 个
 *
 * @return ARM_IK_OK 求解成功；
 *         ARM_IK_ERR_ARG 传入空指针或扫描参数配置非法；
 *         ARM_IK_ERR_UNREACH 目标不可达或无满足限位的解。
 *
 * @note   四个角度按“从下到上”的顺序写入四个指针，可直接交给舵机控制函数使用。
 *         求解失败时四个输出指针的内容不会被修改。
 */
int arm_solve_ik(float x, float y, float z,
                 float *j1, float *j2, float *j3, float *j4);

#ifdef __cplusplus
}
#endif

#endif /* ARM_IK_H */
