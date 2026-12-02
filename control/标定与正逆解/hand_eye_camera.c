/**
 * @file    hand_eye_camera.c
 * @brief   摄像头像素坐标输入层实现
 *
 * STM32 侧：薄封装工程里的 Hardware/Serial.c
 *   Serial_Init() / Serial_GetFrame()
 *
 * 主机侧：用标准输入模拟 OpenMV 的像素输出，方便先在电脑上跑通标定流程。
 */
#include "hand_eye_camera.h"

#if HAND_EYE_CAMERA_ON_STM32

#include "stm32f10x.h"
#include "Serial.h"
#include "Delay.h"

static uint32_t s_frame_count = 0;
static uint32_t s_lost_count  = 0;
static uint32_t s_bad_count   = 0;

void HandEyeCamera_Init(void)
{
    s_frame_count = 0;
    s_lost_count  = 0;
    s_bad_count   = 0;
    Serial_Init();
}

int HandEyeCamera_Poll(HandEyeCameraFrame *frame)
{
    uint8_t color;
    uint8_t cx;
    uint8_t cy;

    if (frame == 0) {
        return 0;
    }
    /* 工程里的串口状态机已经校验过帧头/帧尾，这里直接取结果 */
    if (!Serial_GetFrame(&color, &cx, &cy)) {
        return 0;
    }

    frame->color = color;
    frame->u     = (float)cx;
    frame->v     = (float)cy;

    s_frame_count++;
    if (color == (uint8_t)HAND_EYE_CAMERA_NO_TARGET) {
        s_lost_count++;
    } else if (cx >= HAND_EYE_CAMERA_IMAGE_W || cy >= HAND_EYE_CAMERA_IMAGE_H) {
        s_bad_count++;
    }

    return 1;
}

int HandEyeCamera_Wait(HandEyeCameraFrame *frame, uint32_t timeout_ms)
{
    uint32_t waited = 0;

    if (frame == 0) {
        return 0;
    }

    for (;;) {
        if (HandEyeCamera_Poll(frame)) {
            return 1;
        }
        if (waited >= timeout_ms) {
            return 0;
        }
        Delay_ms(1);
        waited++;
    }
}

uint32_t HandEyeCamera_GetFrameCount(void)
{
    return s_frame_count;
}

uint32_t HandEyeCamera_GetLostCount(void)
{
    return s_lost_count;
}

uint32_t HandEyeCamera_GetBadCount(void)
{
    return s_bad_count;
}

#else  /* ==================== 主机模拟实现 ==================== */

#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>

static uint32_t s_frame_count = 0;
static uint32_t s_lost_count  = 0;
static uint32_t s_bad_count   = 0;
static int      s_eof         = 0;

void HandEyeCamera_Init(void)
{
    s_frame_count = 0;
    s_lost_count  = 0;
    s_bad_count   = 0;
    s_eof         = 0;
}

/**
 * @brief 解析一行输入
 *
 * 支持 "u v"、"color u v"、逗号分隔、'#' 注释。
 *
 * @return 1 解析出一帧；0 空行/格式不对（继续读下一行）
 */
static int parse_line(char *line, HandEyeCameraFrame *frame)
{
    char *p;
    char *tok0;
    char *tok1;
    char *tok2;
    char color;
    int u;
    int v;

    /* 去掉注释和行尾 */
    p = strchr(line, '#');
    if (p != 0) {
        *p = '\0';
    }
    p = strchr(line, '\r');
    if (p != 0) {
        *p = '\0';
    }
    p = strchr(line, '\n');
    if (p != 0) {
        *p = '\0';
    }

    /* 逗号当空格处理 */
    for (p = line; *p != '\0'; p++) {
        if (*p == ',') {
            *p = ' ';
        }
    }

    p = line;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p == '\0') {
        return 0;
    }

    tok0 = strtok(p, " \t");
    if (tok0 == 0) {
        return 0;
    }

    if (isdigit((unsigned char)tok0[0]) ||
        tok0[0] == '-' || tok0[0] == '+' || tok0[0] == '.') {
        /* "u v" */
        tok1 = strtok(0, " \t");
        if (tok1 == 0) {
            return 0;
        }
        color = 'X';                 /* 没给颜色，当作普通目标 */
        u = atoi(tok0);
        v = atoi(tok1);
    } else {
        /* "color u v" */
        color = tok0[0];
        tok1 = strtok(0, " \t");
        tok2 = strtok(0, " \t");
        if (tok1 == 0 || tok2 == 0) {
            return 0;
        }
        u = atoi(tok1);
        v = atoi(tok2);
    }

    /* 坐标越界：丢弃，避免把脏数据送进标定 */
    if (u < 0 || u >= HAND_EYE_CAMERA_IMAGE_W ||
        v < 0 || v >= HAND_EYE_CAMERA_IMAGE_H) {
        s_bad_count++;
        return 0;
    }

    frame->color = (uint8_t)color;
    frame->u     = (float)u;
    frame->v     = (float)v;
    return 1;
}

int HandEyeCamera_Poll(HandEyeCameraFrame *frame)
{
    char line[160];

    if (frame == 0) {
        return 0;
    }
    if (s_eof) {
        return 0;
    }

    while (fgets(line, (int)sizeof(line), stdin) != 0) {
        if (!parse_line(line, frame)) {
            continue;
        }

        s_frame_count++;
        if (frame->color == (uint8_t)HAND_EYE_CAMERA_NO_TARGET) {
            s_lost_count++;
        }
        return 1;
    }

    s_eof = 1;
    return 0;
}

int HandEyeCamera_Wait(HandEyeCameraFrame *frame, uint32_t timeout_ms)
{
    (void)timeout_ms;   /* 标准输入阻塞，超时由上层控制 */
    return HandEyeCamera_Poll(frame);
}

uint32_t HandEyeCamera_GetFrameCount(void)
{
    return s_frame_count;
}

uint32_t HandEyeCamera_GetLostCount(void)
{
    return s_lost_count;
}

uint32_t HandEyeCamera_GetBadCount(void)
{
    return s_bad_count;
}

#endif  /* HAND_EYE_CAMERA_ON_STM32 */

int HandEyeCamera_IsTarget(const HandEyeCameraFrame *frame)
{
    if (frame == 0) {
        return 0;
    }
    if (frame->color == (uint8_t)HAND_EYE_CAMERA_NO_TARGET) {
        return 0;
    }
    if (frame->u < 0.0f || frame->u >= (float)HAND_EYE_CAMERA_IMAGE_W ||
        frame->v < 0.0f || frame->v >= (float)HAND_EYE_CAMERA_IMAGE_H) {
        return 0;
    }
    if (frame->u == 0.0f && frame->v == 0.0f) {
        return 0;   /* OpenMV 丢失目标时发的就是 (0,0) */
    }
    return 1;
}
