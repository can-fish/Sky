#ifndef TOOLS_TEST_SKY_TEST_H
#define TOOLS_TEST_SKY_TEST_H

#include <stdio.h>

static int sky_test_failures = 0;

/* 条件不成立时记一次失败并打印位置 */
#define CHECK(cond, msg) \
    do { \
        if (!(cond)) { \
            sky_test_failures++; \
            printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, msg); \
        } \
    } while (0)

/* 同 CHECK，附带一个数值便于定位 */
#define CHECKV(cond, msg, val) \
    do { \
        if (!(cond)) { \
            sky_test_failures++; \
            printf("  FAIL %s:%d  %s (val=%ld)\n", __FILE__, __LINE__, msg, (long)(val)); \
        } \
    } while (0)

/* 返回进程退出码：0 = 全部通过 */
static int sky_test_result(void)
{
    if (sky_test_failures != 0)
    {
        printf("结果：%d 项失败\n", sky_test_failures);
        return 1;
    }
    printf("结果：全部通过\n");
    return 0;
}

#endif /* TOOLS_TEST_SKY_TEST_H */
