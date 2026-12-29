#ifndef SKY_CHASSIS_H
#define SKY_CHASSIS_H

/* 名义尺寸。轮距为轮心间距，不能当作整车碰撞宽度。 */
#define SKY_TIRE_DIAMETER_MM 72u
#define SKY_FRONT_TIRE_WIDTH_MM 25u
#define SKY_REAR_TIRE_WIDTH_MM 30u
#define SKY_TRACK_WIDTH_MM 178u
#define SKY_WHEELBASE_MM 220u

/* R 车模齿数图：Z1 驱动 Z2，同轴 Z3 驱动 Z4。直行时电机转数 / 车轮转数。 */
#define SKY_NOMINAL_MOTOR_TURNS_PER_WHEEL ((44.0f / 27.0f) * (30.0f / 12.0f))

/* 默认使用原厂两级传动。设为 0 可禁用毫米换算，接地判断独立。 */
#ifndef SKY_MOTOR_TURNS_PER_WHEEL
#define SKY_MOTOR_TURNS_PER_WHEEL SKY_NOMINAL_MOTOR_TURNS_PER_WHEEL
#endif
#define SKY_ROLL_MM (3.14159265f * SKY_TIRE_DIAMETER_MM)
#endif
