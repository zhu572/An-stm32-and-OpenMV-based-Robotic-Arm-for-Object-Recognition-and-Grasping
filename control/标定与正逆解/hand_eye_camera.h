/**
 * @file    hand_eye_camera.h
 * @brief   摄像头像素坐标输入层（手眼标定的数据源）
 *
 * 作用：
 *   把“摄像头输出的像素坐标”统一成一种读取接口，让 hand_eye 标定/换算代码
 *   既能在电脑上调试，也能直接上 STM32 读 OpenMV 发来的串口帧。
 *
 * 两种实现（由编译环境自动选择）：
 *   1. STM32（Keil，定义了 STM32F10X_MD 等器件宏，或手动定义 HAND_EYE_ON_STM32）：
 *      直接复用工程里的 Hardware/Serial.c：
 *        - Serial_Init()  初始化 USART1（PA9/PA10，115200 8N1）
 *        - Serial_GetFrame() 取一帧
 *      帧格式与 OpenMV 的 view/main.py 完全一致：
 *        0x2C 0x12 color cx cy 0x5B
 *        color：'B' 蓝 / 'Y' 黄 / 'G' 绿 / 'R' 红 / 'A' 无目标
 *        cx,cy：QQVGA 160x120 下的色块中心
 *
 *   2. 主机（GCC/MinGW）：
 *      从标准输入按行读取，用来模拟 OpenMV 的输出：
 *        "76 82"        —— 只有 u v
 *        "B 76 82"      —— 颜色 + u v
 *        "76,82"        —— 逗号分隔也可以
 *        "# 注释"        —— '#' 之后忽略
 *        "A 0 0"        —— 无目标
 *      输入结束（EOF/Ctrl-D）后 Poll 一直返回 0。
 *
 * 注意：
 *   - 工程里 Serial.c 已经定义了 USART1_IRQHandler，本模块不再重复定义中断，
 *     避免链接冲突；上机时只要把 hand_eye*.c 加入 Keil 工程即可。
 *   - 像素坐标约定：U 向右 0..159，V 向下 0..119，左上角为 (0,0)。
 */
#ifndef HAND_EYE_CAMERA_H
#define HAND_EYE_CAMERA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 自动识别是否在 STM32 上编译：
 *   Keil 选中器件后会全局定义 STM32F10X_MD 等宏；
 *   工程同时定义了 USE_STDPERIPH_DRIVER，作为兜底判断；
 *   也可以手动定义 HAND_EYE_ON_STM32。 */
#if defined(HAND_EYE_ON_STM32) || defined(USE_STDPERIPH_DRIVER) || \
    defined(STM32F10X_LD) || defined(STM32F10X_LD_VL) || \
    defined(STM32F10X_MD) || defined(STM32F10X_MD_VL) || defined(STM32F10X_HD) || \
    defined(STM32F10X_HD_VL) || defined(STM32F10X_XL) || defined(STM32F10X_CL)
#define HAND_EYE_CAMERA_ON_STM32 1
#else
#define HAND_EYE_CAMERA_ON_STM32 0
#endif

/* 图像尺寸（QQVGA），与 OpenMV 设置一致 */
#define HAND_EYE_CAMERA_IMAGE_W 160
#define HAND_EYE_CAMERA_IMAGE_H 120

/* 无目标帧的颜色码 */
#define HAND_EYE_CAMERA_NO_TARGET 'A'

/* 一帧摄像头输出 */
typedef struct {
    uint8_t color;   /* 'B'/'Y'/'G'/'R'，'A' 表示画面里没有目标 */
    float   u;       /* 像素列 cx，0..159 */
    float   v;       /* 像素行 cy，0..119 */
} HandEyeCameraFrame;

/**
 * @brief  初始化摄像头数据源
 *
 * STM32：调用工程里的 Serial_Init()（USART1，PA9/PA10）。
 * 主机：只清空计数器和 EOF 状态。
 */
void HandEyeCamera_Init(void);

/**
 * @brief  取一帧（非阻塞）
 *
 * @param  frame  [out] 收到的帧
 * @return 1 收到一帧（可能是 'A' 无目标帧，需要自行判断）；
 *         0 当前没有新帧。
 */
int HandEyeCamera_Poll(HandEyeCameraFrame *frame);

/**
 * @brief  等待一帧
 *
 * STM32：每 1ms 轮询一次，直到收到帧或超时。
 * 主机：标准输入是阻塞的，timeout_ms 参数被忽略（一直等到输入或 EOF）。
 *
 * @param  frame      [out] 收到的帧
 * @param  timeout_ms 超时时间，0 表示只查询一次（等同于 Poll）
 * @return 1 收到；0 超时/没有输入。
 */
int HandEyeCamera_Wait(HandEyeCameraFrame *frame, uint32_t timeout_ms);

/**
 * @brief  判断一帧是否为有效目标
 *
 * 条件：颜色不是 'A'、坐标在 160x120 范围内、且不是 (0,0)。
 */
int HandEyeCamera_IsTarget(const HandEyeCameraFrame *frame);

/* 调试统计 */
uint32_t HandEyeCamera_GetFrameCount(void);   /* 收到的总帧数 */
uint32_t HandEyeCamera_GetLostCount(void);    /* 'A' 无目标帧数 */
uint32_t HandEyeCamera_GetBadCount(void);     /* 坐标越界帧数 */

#ifdef __cplusplus
}
#endif

#endif /* HAND_EYE_CAMERA_H */
