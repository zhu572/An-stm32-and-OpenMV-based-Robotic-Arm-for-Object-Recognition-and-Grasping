/**
 * @file    hand_eye_demo.c
 * @brief   手眼标定示例：标定 + 验证 + 像素坐标实时换算
 *
 * 两种运行方式：
 *
 *   1) 默认（不需要摄像头）：
 *        用内置的四组像素/基座数据标定，并验证、演示逆解。
 *
 *   2) -l / --live（读取“摄像头”输出的坐标）：
 *        像素坐标不再写死，而是从数据源读取：
 *          - 电脑上：从标准输入读，用来模拟 OpenMV 的输出；
 *          - 上机时：把 hand_eye_demo.c 的读取部分换成 hand_eye_onboard.c
 *                    使用的 hand_eye_camera（USART1 + 工程 Serial.c）。
 *        先读 4 帧作为标定点（分别对应内置的 4 个基座坐标），完成标定后
 *        继续读像素并实时输出基座坐标和逆解关节角。
 *
 * 输入格式（每行一帧，'#' 后为注释）：
 *   76 82           只有 u v
 *   B 76 82         颜色 + u v（B/Y/G/R，A 表示无目标）
 *   76,82           逗号分隔也可以
 *
 * 编译：
 *   gcc hand_eye_demo.c hand_eye.c hand_eye_camera.c arm_fk.c arm_ik.c \
 *       -o hand_eye_demo -lm
 *
 * 运行：
 *   ./hand_eye_demo                 使用内置数据标定
 *   ./hand_eye_demo -l              从标准输入读像素（模拟摄像头）
 *   ./hand_eye_demo -l < points.txt 从文件读像素
 */
#include <stdio.h>
#include <string.h>
#include "hand_eye.h"
#include "hand_eye_camera.h"

/* 四组标定点的基座坐标，cm（和内置数据一致） */
static const float k_base_xy[4][2] = {
    {18.0f, -3.0f},
    {22.0f,  6.0f},
    {23.0f,  5.0f},
    {22.0f,  5.0f}
};

static void print_usage(const char *name)
{
    printf("用法：%s [-l|--live] [-h|--help]\n", name);
    printf("  默认       : 用内置四组数据标定并验证\n");
    printf("  -l, --live : 从标准输入读取摄像头像素坐标（模拟上机流程）\n");
    printf("  -h, --help : 显示帮助\n");
    printf("\n输入格式：每行一帧，如 \"76 82\"、\"B 76 82\"、\"A 0 0\"\n");
}

static void print_calib(const HandEyeCalib *calib)
{
    int i;

    printf("标定成功，点数=%d，RMS=%.6f cm\n",
           calib->point_count, calib->rms_error);
    printf("标定姿态下正解相机中心 = (%.3f, %.3f, %.3f) cm\n",
           calib->camera_center[0],
           calib->camera_center[1],
           calib->camera_center[2]);
    printf("抓取高度（底座底部）= %.3f cm\n", calib->plane_z);

    printf("H =\n");
    for (i = 0; i < 3; i++) {
        printf("  [%13.9f %13.9f %13.9f]\n",
               calib->H[i][0], calib->H[i][1], calib->H[i][2]);
    }
}

/* 默认模式：内置数据标定 */
static int run_default(void)
{
    float pix_pts[4][2] = {
        { 76.0f,  82.0f},
        {131.0f,  73.0f},
        {111.0f,  45.0f},
        { 51.0f,  77.0f}
    };
    HandEyeCalib calib;
    float x, y, z;
    float j1, j2, j3, j4;
    int i, ret;

    /* 1. 标定 */
    ret = hand_eye_calibrate(&calib, pix_pts, k_base_xy, 4,
                             0.0f, 45.0f, 90.0f, -90.0f);
    if (ret != HAND_EYE_OK) {
        printf("hand_eye_calibrate failed: %d\n", ret);
        return 1;
    }

    print_calib(&calib);

    /* 2. 验证四组标定点 */
    printf("\n标定点验证：\n");
    for (i = 0; i < 4; i++) {
        hand_eye_pixel_to_base(&calib, pix_pts[i][0], pix_pts[i][1],
                               &x, &y, &z);
        printf("  pixel(%3.0f,%3.0f) -> base(%7.3f,%7.3f), 实际(%5.1f,%5.1f)\n",
               pix_pts[i][0], pix_pts[i][1], x, y,
               k_base_xy[i][0], k_base_xy[i][1]);
    }

    /* 3. 示例：图像中心像素 -> 基座坐标 -> 逆解 */
    hand_eye_pixel_to_base(&calib, 80.0f, 60.0f, &x, &y, &z);
    printf("\n图像中心 (80,60) -> 基座 (%.3f, %.3f, %.3f) cm\n", x, y, z);

    ret = arm_solve_ik(x, y, z, &j1, &j2, &j3, &j4);
    if (ret == ARM_IK_OK) {
        printf("逆解：j1=%.2f, j2=%.2f, j3=%.2f, j4=%.2f deg\n",
               j1, j2, j3, j4);
    } else {
        printf("逆解失败：该点不可达（ret=%d），可调整 plane_z 或标定平面\n", ret);
    }

    return 0;
}

/* 实时模式：像素坐标来自摄像头（主机用标准输入模拟） */
static int run_live(void)
{
    float pix_pts[4][2];
    HandEyeCalib calib;
    HandEyeCameraFrame frame;
    float x, y, z;
    float j1, j2, j3, j4;
    int i, ret;

    HandEyeCamera_Init();

    printf("等待摄像头输出 4 个标定点像素坐标...\n");
    for (i = 0; i < 4; i++) {
        do {
            if (!HandEyeCamera_Wait(&frame, 0)) {
                printf("摄像头输入提前结束，只收到 %d 个点\n", i);
                return 1;
            }
        } while (!HandEyeCamera_IsTarget(&frame));

        pix_pts[i][0] = frame.u;
        pix_pts[i][1] = frame.v;
        printf("  标定点 %d：颜色 %c，pixel(%3.0f,%3.0f) -> base(%5.1f,%5.1f)\n",
               i + 1, (char)frame.color, frame.u, frame.v,
               k_base_xy[i][0], k_base_xy[i][1]);
    }

    ret = hand_eye_calibrate(&calib, pix_pts, k_base_xy, 4,
                             0.0f, 45.0f, 90.0f, -90.0f);
    if (ret != HAND_EYE_OK) {
        printf("hand_eye_calibrate failed: %d\n", ret);
        return 1;
    }

    print_calib(&calib);

    printf("\n进入实时换算：继续输入像素坐标，输出基座坐标和逆解（EOF 结束）\n");
    while (HandEyeCamera_Wait(&frame, 0)) {
        if (!HandEyeCamera_IsTarget(&frame)) {
            printf("  无目标帧（C=%c, U=%.0f, V=%.0f）\n",
                   (char)frame.color, frame.u, frame.v);
            continue;
        }

        ret = hand_eye_pixel_to_base(&calib, frame.u, frame.v, &x, &y, &z);
        if (ret != HAND_EYE_OK) {
            printf("  像素换算失败：%d\n", ret);
            continue;
        }

        printf("  pixel(%3.0f,%3.0f) -> base(%6.2f,%6.2f,%5.2f) cm",
               frame.u, frame.v, x, y, z);

        ret = arm_solve_ik(x, y, z, &j1, &j2, &j3, &j4);
        if (ret == ARM_IK_OK) {
            printf("  -> j1=%.1f j2=%.1f j3=%.1f j4=%.1f\n",
                   j1, j2, j3, j4);
        } else {
            printf("  -> 不可达\n");
        }
    }

    printf("输入结束。共收到 %u 帧，无目标 %u 帧，越界 %u 帧。\n",
           (unsigned int)HandEyeCamera_GetFrameCount(),
           (unsigned int)HandEyeCamera_GetLostCount(),
           (unsigned int)HandEyeCamera_GetBadCount());

    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        if (strcmp(argv[1], "-h") == 0 || strcmp(argv[1], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        }
        if (strcmp(argv[1], "-l") == 0 || strcmp(argv[1], "--live") == 0) {
            return run_live();
        }
        print_usage(argv[0]);
        return 1;
    }

    return run_default();
}
