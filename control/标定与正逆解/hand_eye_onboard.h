/**
 * @file    hand_eye_onboard.h
 * @brief   手眼标定“上机”运行层（STM32）
 *
 * 解决的问题：
 *   原来的 hand_eye_demo.c 把四组像素坐标写死在代码里，只能在电脑上跑。
 *   本模块把“摄像头输出的像素坐标”接到 hand_eye 标定/换算上：
 *
 *       OpenMV ──USART1──▶ hand_eye_camera ──▶ hand_eye ──▶ arm_ik ──▶ 关节角
 *
 *   上机流程（详见文件末尾注释）：
 *     1. HandEyeOnboard_Init()            初始化串口/标定结构
 *     2. HandEyeOnboard_CalibrateFromCamera()  现场用摄像头读 4 个点的像素坐标
 *        或 HandEyeOnboard_UseDefaultCalibration()  先用之前测好的数据
 *     3. 主循环调 HandEyeOnboard_Step()   有新目标时更新 x/y/z 和 j1..j4
 *
 * 依赖工程里的文件（不改动它们）：
 *   Hardware/Serial.c/.h      USART1 帧解析
 *   Hardware/OLED.c/.h        上机显示（可用 HAND_EYE_ONBOARD_USE_OLED=0 关掉）
 *   Delay/Delay.c/.h          毫秒延时
 *
 * 编译：
 *   Keil 工程里加入 hand_eye.c、arm_ik.c、arm_fk.c、hand_eye_camera.c、
 *   hand_eye_onboard.c，并把本目录加入 Include Path。
 *   Keil 选中 STM32F1 器件后会自动定义 STM32F10X_MD，本模块据此选择 STM32 实现。
 */
#ifndef HAND_EYE_ONBOARD_H
#define HAND_EYE_ONBOARD_H

#include <stdint.h>
#include "hand_eye.h"
#include "hand_eye_camera.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 是否用 OLED 显示现场标定提示和实时坐标（0 = 不用） */
#ifndef HAND_EYE_ONBOARD_USE_OLED
#define HAND_EYE_ONBOARD_USE_OLED 1
#endif

/* 现场标定的最大点数：点到 8 个即可，限制栈占用（STM32 默认栈只有 1KB） */
#ifndef HAND_EYE_ONBOARD_MAX_POINTS
#define HAND_EYE_ONBOARD_MAX_POINTS 8
#endif

/* 每个标定点取多少帧求平均、允许的最大抖动（像素） */
#ifndef HAND_EYE_CALIB_SAMPLES
#define HAND_EYE_CALIB_SAMPLES 4
#endif
#ifndef HAND_EYE_CALIB_TOL_PX
#define HAND_EYE_CALIB_TOL_PX 4.0f
#endif

/* 放好物体后等待稳定的默认时间（毫秒） */
#ifndef HAND_EYE_CALIB_SETTLE_MS
#define HAND_EYE_CALIB_SETTLE_MS 2000
#endif

/* 等待一帧有效坐标的默认超时（毫秒） */
#ifndef HAND_EYE_CALIB_TIMEOUT_MS
#define HAND_EYE_CALIB_TIMEOUT_MS 8000
#endif

/* ==================== 返回值 ==================== */
#define HAND_EYE_ONBOARD_OK             0
#define HAND_EYE_ONBOARD_NEW_TARGET     1    /* Step：拿到了新目标，坐标/关节角已更新 */
#define HAND_EYE_ONBOARD_NO_FRAME       0    /* Step：还没收到新帧 */
#define HAND_EYE_ONBOARD_TARGET_LOST   -1    /* Step：收到 'A' 无目标帧 */
#define HAND_EYE_ONBOARD_BAD_FRAME     -2    /* Step：帧坐标越界 */
#define HAND_EYE_ONBOARD_ERR_TRANSFORM -3    /* Step：像素 -> 基座换算失败 */
#define HAND_EYE_ONBOARD_IK_FAIL       -4    /* Step：逆解失败（点不可达） */
#define HAND_EYE_ONBOARD_ERR_ARG       -20   /* 参数为空/点数不合法 */
#define HAND_EYE_ONBOARD_ERR_TIMEOUT   -21   /* 等不到稳定的摄像头坐标 */
#define HAND_EYE_ONBOARD_ERR_CALIB     -22   /* 标定求解失败 */
#define HAND_EYE_ONBOARD_ERR_NO_CALIB  -23   /* 还没标定就调用 Step */

/* 上机运行状态 */
typedef struct {
    HandEyeCalib       calib;        /* 手眼标定结果 */
    HandEyeCameraFrame last_frame;   /* 最近一帧摄像头输出 */
    uint8_t            have_target;  /* 1 = x/y/z、j1..j4 是有效目标 */
    float              x, y, z;      /* 目标在基座坐标下的位置，cm */
    float              j1, j2, j3, j4; /* 逆解出的四个关节角，度 */
    uint32_t           frame_count;  /* 收到的帧数（有效目标） */
    uint32_t           lost_count;   /* 无目标帧数 */
    uint32_t           ik_fail_count;/* 逆解失败次数 */
} HandEyeOnboard;

/**
 * @brief  初始化：清空状态并初始化摄像头串口（USART1）
 *
 * @note   会调用 Serial_Init()，所以不需要再单独初始化 USART1。
 */
void HandEyeOnboard_Init(HandEyeOnboard *ctx);

/**
 * @brief  使用内置的四组标定数据（不需要现场重新采点）
 *
 * 数据与 hand_eye_calibrate_default() 一致。
 *
 * @return HAND_EYE_ONBOARD_OK 或错误码
 */
int HandEyeOnboard_UseDefaultCalibration(HandEyeOnboard *ctx);

/**
 * @brief  现场标定：用摄像头实时输出的像素坐标和已知基座坐标配对
 *
 * 流程（每个点）：
 *   1. OLED 显示当前是第几个点，提示把物体放到对应位置；
 *   2. 等待 settle_ms，让画面稳定；
 *   3. 连续取 HAND_EYE_CALIB_SAMPLES 帧，抖动不超过 HAND_EYE_CALIB_TOL_PX
 *      像素才算有效，取平均值作为该点的像素坐标；
 *   4. 全部点采完后调用 hand_eye_calibrate() 求单应矩阵。
 *
 * @param  ctx       运行状态
 * @param  base_xy   每个标定点对应的基座坐标 {x,y}，单位 cm
 * @param  n         点数，4..HAND_EYE_ONBOARD_MAX_POINTS
 * @param  settle_ms 放好物体后的等待时间；0 用 HAND_EYE_CALIB_SETTLE_MS
 * @param  timeout_ms 单点等待超时；0 用 HAND_EYE_CALIB_TIMEOUT_MS
 *
 * @return HAND_EYE_ONBOARD_OK 成功；
 *         HAND_EYE_ONBOARD_ERR_ARG 参数不合法；
 *         HAND_EYE_ONBOARD_ERR_TIMEOUT 某点等不到稳定坐标；
 *         HAND_EYE_ONBOARD_ERR_CALIB 标定方程求解失败。
 *
 * @note   标定期间机械臂必须保持在标定姿态（j1=0, j2=45, j3=90, j4=-90），
 *         本函数不会自动动机械臂。
 */
int HandEyeOnboard_CalibrateFromCamera(HandEyeOnboard *ctx,
                                       const float base_xy[][2],
                                       int n,
                                       uint32_t settle_ms,
                                       uint32_t timeout_ms);

/**
 * @brief  主循环里调用：读一帧 -> 像素转基座 -> 逆解
 *
 * 非阻塞，收到一帧就处理一帧。
 *
 * @return HAND_EYE_ONBOARD_NEW_TARGET 新目标，ctx->x/y/z、ctx->j1..j4 有效；
 *         HAND_EYE_ONBOARD_NO_FRAME     没有新帧，保持原值；
 *         负数                          丢失/越界/换算失败/逆解失败。
 */
int HandEyeOnboard_Step(HandEyeOnboard *ctx);

/**
 * @brief  等待一个有效目标（内部循环调用 Step）
 *
 * @param  timeout_ms 超时，0 表示只尝试一次
 * @return 1 拿到目标；0 超时；负数 最后一次错误
 */
int HandEyeOnboard_WaitTarget(HandEyeOnboard *ctx, uint32_t timeout_ms);

/**
 * @brief  把当前像素/基座坐标/关节角显示到 OLED（4 行）
 *
 * 需要先调用 OLED_Init()。HAND_EYE_ONBOARD_USE_OLED=0 时是空函数。
 */
void HandEyeOnboard_ShowOnOLED(const HandEyeOnboard *ctx);

/*
 * ==================== 典型用法（放在工程 User/main.c） ====================
 *
 *   #include "hand_eye_onboard.h"
 *   #include "OLED.h"
 *   #include "BusServo_Driver.h"
 *
 *   int main(void)
 *   {
 *       HandEyeOnboard ctx;
 *
 *       OLED_Init();
 *       Delay_Init();
 *       HandEyeOnboard_Init(&ctx);          // 内部会 Serial_Init()
 *       HandEyeOnboard_UseDefaultCalibration(&ctx);
 *
 *       while (1)
 *       {
 *           if (HandEyeOnboard_Step(&ctx) == HAND_EYE_ONBOARD_NEW_TARGET)
 *           {
 *               // ctx.x, ctx.y, ctx.z         目标基座坐标 (cm)
 *               // ctx.j1 ... ctx.j4           逆解关节角 (deg)
 *               // 需要动机械臂时，按实际舵机方向/零点换算后调用：
 *               //   BusServo_SetAngleTime(0, ctx.j1, 1000);
 *               //   BusServo_SetAngleTime(1, ctx.j2, 1000);
 *               //   ...
 *           }
 *       }
 *   }
 *
 * 现场标定用法：
 *   float base[4][2] = { {18,-3}, {22,6}, {23,5}, {22,5} };
 *   HandEyeOnboard_CalibrateFromCamera(&ctx, base, 4, 0, 0);
 */
#ifdef __cplusplus
}
#endif

#endif /* HAND_EYE_ONBOARD_H */
