#ifndef SKY_TAU1201_CONFIG_H
#define SKY_TAU1201_CONFIG_H

/* 默认接 V2.5 底板无线串口插座 P15 的 3 脚。切勿与无线模块共用该输入。 */
#define SKY_GPS_P10_6 2   /* ASCLIN2 RXD */
#define SKY_GPS_P15_7 3   /* ASCLIN3 RXA，逐飞示例的核心板管脚 */
#ifndef SKY_GPS_RX
#define SKY_GPS_RX SKY_GPS_P10_6
#endif
#ifndef SKY_GPS_BAUD
#define SKY_GPS_BAUD 115200u
#endif
#define SKY_GPS_POLL_US 500u
#ifndef SKY_GPS_TIMEOUT_MS
#define SKY_GPS_TIMEOUT_MS 1800u   /* 先兼容每秒更新一次的模块 */
#endif
#ifndef SKY_GPS_MIN_COG_MM_S
#define SKY_GPS_MIN_COG_MM_S 500u  /* 低速时不发布运动航向 */
#endif
#if SKY_GPS_RX != SKY_GPS_P10_6 && SKY_GPS_RX != SKY_GPS_P15_7
#error "Select GPS RX on P10.6 or P15.7"
#endif
#if SKY_GPS_BAUD < 4800u || SKY_GPS_BAUD > 115200u || SKY_GPS_TIMEOUT_MS < 100u || SKY_GPS_TIMEOUT_MS > 10000u
#error "Invalid TAU1201 UART or freshness configuration"
#endif

#endif
