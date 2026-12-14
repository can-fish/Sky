#include "user/isr.h"
#include "user/isr_config.h"

/*
 * ISR 安装骨架。W3 板级 bring-up 时在此按 isr_config.h 的登记表
 * 完成优先级安装与绑核；模板期无中断源，保持空实现。
 * 注意（架构 §4 第 7 条）：中断内禁止解析、日志与算法，
 * 只允许采集、确认与有界入队。
 */

void sky_isr_init(void)
{
    /* W3 TODO: 按 isr_config.h 逐项安装 */
}
