/**
 * @file    main.c
 * @brief   逆解接口调用示例：从外部输入 x y z，输出从下到上的四个关节角
 *
 * 编译（MinGW / GCC）：
 *   gcc main.c arm_ik.c -o arm_ik_demo -lm
 *
 * 运行后依次输入夹爪中心坐标（单位 cm），例如：
 *   0 20 20
 */
#include <stdio.h>
#include "arm_ik.h"

int main(void)
{
    float x, y, z;
    float j1, j2, j3, j4;
    int ret;

    printf("请输入夹爪中心坐标 x y z (cm): ");
    fflush(stdout);

    if (scanf("%f %f %f", &x, &y, &z) != 3) {
        printf("输入格式错误，应为三个数字。\n");
        return 1;
    }

    /* 接口调用：四个角度分别写入 j1..j4，从下到上 */
    ret = arm_solve_ik(x, y, z, &j1, &j2, &j3, &j4);

    if (ret != ARM_IK_OK) {
        if (ret == ARM_IK_ERR_ARG) {
            printf("求解失败：输出指针为空。\n");
        } else {
            printf("求解失败：目标点 (%.2f, %.2f, %.2f) 不可达或超出关节限位。\n",
                   x, y, z);
        }
        return 1;
    }

    printf("目标点 (%.2f, %.2f, %.2f) cm\n", x, y, z);
    printf("j1(底座): %.2f deg\n", j1);
    printf("j2(肩)  : %.2f deg\n", j2);
    printf("j3(肘)  : %.2f deg\n", j3);
    printf("j4(腕)  : %.2f deg\n", j4);

    /* 下一个函数可直接使用这四个角度，例如：
       servo_set_angle(1, j1);
       servo_set_angle(2, j2);
       servo_set_angle(3, j3);
       servo_set_angle(4, j4); */

    return 0;
}
