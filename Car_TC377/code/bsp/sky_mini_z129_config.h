#ifndef SKY_MINI_Z129_CONFIG_H
#define SKY_MINI_Z129_CONFIG_H

/* 当前车未安装转向角编码器，默认释放 P4 和 P8。装车后只选一种接口。 */
#define SKY_Z129_OFF    0
#define SKY_Z129_SPI    1   /* P4，逐飞 SPI 绝对角度版 */
#define SKY_Z129_AB     2   /* P8，正交 A/B，四倍频 */
#define SKY_Z129_DIR    3   /* P8，脉冲上升沿 + 方向 */
#ifndef SKY_Z129_MODE
#define SKY_Z129_MODE   SKY_Z129_OFF
#endif

#define SKY_Z129_REG6_EXPECTED    0x1Cu /* 对应工程随附逐飞绝对值编码器驱动的回读判据 */
#ifndef SKY_Z129_PULSES_PER_REV
#define SKY_Z129_PULSES_PER_REV   0u    /* 增量版每圈 A 相周期数或脉冲数，0 表示未知 */
#endif
#define SKY_Z129_ZERO_RAW         (-1)  /* SPI 固定零位 0..4095，-1 表示上电需标定 */
#define SKY_Z129_REVERSED         0     /* 使右转为正。与舵机反向配置相互独立 */
#define SKY_Z129_RATIO_NUM        1u    /* 转向角 / 编码器轴角，默认直连 */
#define SKY_Z129_RATIO_DEN        1u
#define SKY_Z129_LIMIT_CDEG       9000u /* 超过 ±90° 的观测标无效，不限制舵机输出 */
#define SKY_Z129_STABLE_COUNTS    4     /* 标定窗口内相对首样本最大偏差 */
#define SKY_Z129_ZERO_SAMPLES     32u

#if SKY_Z129_MODE == SKY_Z129_SPI
#define SKY_Z129_MODULUS 4096u
#define SKY_Z129_CPR     4096u
#elif SKY_Z129_MODE == SKY_Z129_AB || SKY_Z129_MODE == SKY_Z129_DIR
#define SKY_Z129_MODULUS 65536u  /* GPT12 自由运行计数器，回绕周期与每圈计数无关 */
#define SKY_Z129_CPR (SKY_Z129_PULSES_PER_REV * (SKY_Z129_MODE == SKY_Z129_AB ? 4u : 1u))
#elif SKY_Z129_MODE != SKY_Z129_OFF
#error "Select a mini-Z-129 interface"
#endif

#if SKY_Z129_ZERO_RAW < -1 || SKY_Z129_ZERO_RAW > 4095 || \
    (SKY_Z129_MODE != SKY_Z129_OFF && SKY_Z129_MODE != SKY_Z129_SPI && SKY_Z129_ZERO_RAW != -1) || \
    (SKY_Z129_REVERSED != 0 && SKY_Z129_REVERSED != 1) || SKY_Z129_PULSES_PER_REV > 65535u || \
    SKY_Z129_RATIO_NUM < 1 || SKY_Z129_RATIO_DEN < 1 || SKY_Z129_RATIO_NUM > 1000u || SKY_Z129_RATIO_DEN > 1000u || \
    SKY_Z129_LIMIT_CDEG < 1 || SKY_Z129_LIMIT_CDEG > 18000u || SKY_Z129_ZERO_SAMPLES < 2 || \
    SKY_Z129_ZERO_SAMPLES > 255 || SKY_Z129_STABLE_COUNTS < 0 || SKY_Z129_STABLE_COUNTS > 1024
#error "Invalid steering encoder calibration"
#endif

#endif
