/**
 * @file    hand_eye_onboard.c
 * @brief   手眼标定上机运行层实现（STM32）
 *
 * 数据流：
 *   USART1 帧（Serial_GetFrame） -> HandEyeCameraFrame
 *   -> hand_eye_pixel_to_base()  -> 基座 x/y/z
 *   -> arm_solve_ik()            -> 四个关节角
 *
 * 本文件只在 STM32 上编译；主机（GCC）下是空文件，不影响 hand_eye_demo 的构建。
 */
#include "hand_eye_onboard.h"

#if HAND_EYE_CAMERA_ON_STM32

#include "stm32f10x.h"
#include "Delay.h"

#if HAND_EYE_ONBOARD_USE_OLED
#include "OLED.h"
#endif

/**
 * @brief 连续取若干帧，抖动在容差内才认为“放稳了”
 *
 * @param  u,v        [out] 平均像素坐标
 * @param  timeout_ms 超时
 * @return 1 成功；0 超时
 */
static int hand_eye_onboard_capture_point(float *u, float *v,
                                          uint32_t timeout_ms)
{
    HandEyeCameraFrame f;
    uint32_t waited = 0;
    int got = 0;
    float sum_u = 0.0f;
    float sum_v = 0.0f;
    float min_u = 0.0f;
    float max_u = 0.0f;
    float min_v = 0.0f;
    float max_v = 0.0f;

    while (waited <= timeout_ms) {
        if (HandEyeCamera_Poll(&f)) {
            if (!HandEyeCamera_IsTarget(&f)) {
                got = 0;            /* 目标丢了，重新攒样本 */
            } else {
                if (got == 0) {
                    sum_u = 0.0f;
                    sum_v = 0.0f;
                    min_u = f.u;
                    max_u = f.u;
                    min_v = f.v;
                    max_v = f.v;
                }
                sum_u += f.u;
                sum_v += f.v;
                if (f.u < min_u) { min_u = f.u; }
                if (f.u > max_u) { max_u = f.u; }
                if (f.v < min_v) { min_v = f.v; }
                if (f.v > max_v) { max_v = f.v; }
                got++;

                if (got >= HAND_EYE_CALIB_SAMPLES) {
                    if ((max_u - min_u) <= HAND_EYE_CALIB_TOL_PX &&
                        (max_v - min_v) <= HAND_EYE_CALIB_TOL_PX) {
                        *u = sum_u / (float)got;
                        *v = sum_v / (float)got;
                        return 1;
                    }
                    got = 0;        /* 画面还在动，重新攒 */
                }
            }
        }

        Delay_ms(1);
        waited++;
    }

    return 0;
}

void HandEyeOnboard_Init(HandEyeOnboard *ctx)
{
    if (ctx == 0) {
        return;
    }

    /* 清空运行状态 */
    ctx->last_frame.color = HAND_EYE_CAMERA_NO_TARGET;
    ctx->last_frame.u     = 0.0f;
    ctx->last_frame.v     = 0.0f;
    ctx->have_target      = 0;
    ctx->x = 0.0f;
    ctx->y = 0.0f;
    ctx->z = 0.0f;
    ctx->j1 = 0.0f;
    ctx->j2 = 0.0f;
    ctx->j3 = 0.0f;
    ctx->j4 = 0.0f;
    ctx->frame_count   = 0;
    ctx->lost_count    = 0;
    ctx->ik_fail_count = 0;

    hand_eye_init(&ctx->calib);

    /* 初始化 USART1（PA9/PA10），复用工程里的 Serial.c */
    HandEyeCamera_Init();
}

int HandEyeOnboard_UseDefaultCalibration(HandEyeOnboard *ctx)
{
    int ret;

    if (ctx == 0) {
        return HAND_EYE_ONBOARD_ERR_ARG;
    }

    ret = hand_eye_calibrate_default(&ctx->calib);
    if (ret != HAND_EYE_OK) {
        return HAND_EYE_ONBOARD_ERR_CALIB;
    }

    return HAND_EYE_ONBOARD_OK;
}

int HandEyeOnboard_CalibrateFromCamera(HandEyeOnboard *ctx,
                                       const float base_xy[][2],
                                       int n,
                                       uint32_t settle_ms,
                                       uint32_t timeout_ms)
{
    float pix[HAND_EYE_ONBOARD_MAX_POINTS][2];
    int i;
    int ret;

    if (ctx == 0 || base_xy == 0) {
        return HAND_EYE_ONBOARD_ERR_ARG;
    }
    if (n < 4 || n > HAND_EYE_ONBOARD_MAX_POINTS) {
        return HAND_EYE_ONBOARD_ERR_ARG;
    }
    if (settle_ms == 0) {
        settle_ms = HAND_EYE_CALIB_SETTLE_MS;
    }
    if (timeout_ms == 0) {
        timeout_ms = HAND_EYE_CALIB_TIMEOUT_MS;
    }

    for (i = 0; i < n; i++) {
#if HAND_EYE_ONBOARD_USE_OLED
        OLED_Clear();
        OLED_ShowString(1, 1, "CALIB POINT");
        OLED_ShowNum(1, 13, (uint32_t)(i + 1), 1);
        OLED_ShowString(2, 1, "PLACE OBJECT");
        OLED_ShowString(3, 1, "WAIT...");
#endif
        /* 给操作者留出摆放时间 */
        Delay_ms(settle_ms);

        if (!hand_eye_onboard_capture_point(&pix[i][0], &pix[i][1],
                                            timeout_ms)) {
#if HAND_EYE_ONBOARD_USE_OLED
            OLED_Clear();
            OLED_ShowString(1, 1, "CALIB TIMEOUT");
            OLED_ShowNum(2, 1, (uint32_t)(i + 1), 1);
#endif
            return HAND_EYE_ONBOARD_ERR_TIMEOUT;
        }

#if HAND_EYE_ONBOARD_USE_OLED
        OLED_ShowString(2, 1, "OK ");
        OLED_ShowNum(2, 4, (uint32_t)(i + 1), 1);
#endif
    }

    ret = hand_eye_calibrate(&ctx->calib, (const float (*)[2])pix, base_xy, n,
                             0.0f, 45.0f, 90.0f, -90.0f);
    if (ret != HAND_EYE_OK) {
#if HAND_EYE_ONBOARD_USE_OLED
        OLED_Clear();
        OLED_ShowString(1, 1, "CALIB FAILED");
#endif
        return HAND_EYE_ONBOARD_ERR_CALIB;
    }

#if HAND_EYE_ONBOARD_USE_OLED
    OLED_Clear();
    OLED_ShowString(1, 1, "CALIB OK");
    OLED_ShowString(2, 1, "RMS(mm)");
    OLED_ShowNum(2, 9, (uint32_t)(ctx->calib.rms_error * 10.0f + 0.5f), 3);
#endif

    return HAND_EYE_ONBOARD_OK;
}

int HandEyeOnboard_Step(HandEyeOnboard *ctx)
{
    HandEyeCameraFrame f;
    int ret;

    if (ctx == 0) {
        return HAND_EYE_ONBOARD_ERR_ARG;
    }

    if (!HandEyeCamera_Poll(&f)) {
        return HAND_EYE_ONBOARD_NO_FRAME;
    }

    ctx->last_frame = f;

    if (!HandEyeCamera_IsTarget(&f)) {
        ctx->lost_count++;
        ctx->have_target = 0;
        return HAND_EYE_ONBOARD_TARGET_LOST;
    }

    ctx->frame_count++;

    if (!ctx->calib.valid) {
        ctx->have_target = 0;
        return HAND_EYE_ONBOARD_ERR_NO_CALIB;
    }

    ret = hand_eye_pixel_to_base(&ctx->calib, f.u, f.v,
                                 &ctx->x, &ctx->y, &ctx->z);
    if (ret != HAND_EYE_OK) {
        ctx->have_target = 0;
        return HAND_EYE_ONBOARD_ERR_TRANSFORM;
    }

    ret = arm_solve_ik(ctx->x, ctx->y, ctx->z,
                       &ctx->j1, &ctx->j2, &ctx->j3, &ctx->j4);
    if (ret != ARM_IK_OK) {
        ctx->ik_fail_count++;
        ctx->have_target = 0;
        return HAND_EYE_ONBOARD_IK_FAIL;
    }

    ctx->have_target = 1;
    return HAND_EYE_ONBOARD_NEW_TARGET;
}

int HandEyeOnboard_WaitTarget(HandEyeOnboard *ctx, uint32_t timeout_ms)
{
    uint32_t waited = 0;
    int ret;
    int last_err = HAND_EYE_ONBOARD_NO_FRAME;

    if (ctx == 0) {
        return HAND_EYE_ONBOARD_ERR_ARG;
    }

    for (;;) {
        ret = HandEyeOnboard_Step(ctx);
        if (ret == HAND_EYE_ONBOARD_NEW_TARGET) {
            return 1;
        }
        if (ret < 0) {
            last_err = ret;
        }
        if (waited >= timeout_ms) {
            return (last_err < 0) ? last_err : 0;
        }
        Delay_ms(1);
        waited++;
    }
}

void HandEyeOnboard_ShowOnOLED(const HandEyeOnboard *ctx)
{
#if HAND_EYE_ONBOARD_USE_OLED
    if (ctx == 0) {
        return;
    }

    OLED_ShowString(1, 1, "C");
    OLED_ShowChar(1, 2, (char)ctx->last_frame.color);
    OLED_ShowString(1, 4, "U");
    OLED_ShowNum(1, 5, (uint32_t)ctx->last_frame.u, 3);
    OLED_ShowString(1, 9, "V");
    OLED_ShowNum(1, 10, (uint32_t)ctx->last_frame.v, 3);

    if (ctx->have_target) {
        /* 坐标单位 0.1cm，关节角取整显示 */
        OLED_ShowString(2, 1, "X");
        OLED_ShowSignedNum(2, 2, (int32_t)(ctx->x * 10.0f), 4);
        OLED_ShowString(2, 7, "Y");
        OLED_ShowSignedNum(2, 8, (int32_t)(ctx->y * 10.0f), 4);

        OLED_ShowString(3, 1, "J1");
        OLED_ShowSignedNum(3, 3, (int32_t)ctx->j1, 4);
        OLED_ShowString(3, 8, "J2");
        OLED_ShowSignedNum(3, 9, (int32_t)ctx->j2, 4);

        OLED_ShowString(4, 1, "J3");
        OLED_ShowSignedNum(4, 3, (int32_t)ctx->j3, 4);
        OLED_ShowString(4, 8, "J4");
        OLED_ShowSignedNum(4, 9, (int32_t)ctx->j4, 4);
    } else {
        OLED_ShowString(2, 1, "NO TARGET     ");
        OLED_ShowString(3, 1, "              ");
        OLED_ShowString(4, 1, "              ");
    }
#else
    (void)ctx;
#endif
}

#endif /* HAND_EYE_CAMERA_ON_STM32 */
