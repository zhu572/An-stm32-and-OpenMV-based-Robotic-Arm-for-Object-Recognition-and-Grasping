/**
 * @file    camera_demo.c
 * @brief   摄像头中心正解接口调用示例：输入四个关节角，输出摄像头中心坐标
 *
 * 编译（MinGW / GCC）：
 *   gcc camera_demo.c arm_fk.c -o camera_demo -lm
 *
 * 运行后输入 j1 j2 j3 j4（单位：度），例如：
 *   0 0 0 0
 */
#include <stdio.h>
#include "arm_fk.h"

int main(void)
{
    float j1, j2, j3, j4;
    float x, y, z;
    int ret;

    printf("请输入四个关节角 j1 j2 j3 j4 (deg): ");
    fflush(stdout);

    if (scanf("%f %f %f %f", &j1, &j2, &j3, &j4) != 4) {
        printf("输入格式错误，应为四个数字。\n");
        return 1;
    }

    /* 正解接口：输入四个角度，输出摄像头中心坐标 */
    ret = arm_camera_fk(j1, j2, j3, j4, &x, &y, &z);

    if (ret != ARM_FK_OK) {
        printf("正解失败：输出指针为空。\n");
        return 1;
    }

    printf("j1=%.2f, j2=%.2f, j3=%.2f, j4=%.2f deg\n", j1, j2, j3, j4);
    printf("摄像头中心: x=%.2f, y=%.2f, z=%.2f cm\n", x, y, z);

    /* 后续函数可直接引用 x、y、z，例如：
       vision_project(x, y, z);
       trajectory_add_point(x, y, z); */

    return 0;
}
