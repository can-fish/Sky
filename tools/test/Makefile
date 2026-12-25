# TC377 纯逻辑模块的主机测试与假电机模拟（不依赖任何芯片库，PC 上直接跑）
#
#   make          协议、共享数据、PI、姿态、GPS、航向、单航点与非阻塞台架（要求 GCC + pthread）
#   make legacy   另行恢复旧仲裁和测试模式源码后运行旧测试
#   make sim      同样需要旧模块及 python + matplotlib
#
# make 内置的 CC=cc 会压过 ?=，这里显式改掉默认值
ifeq ($(origin CC),default)
CC      := gcc
endif
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O1 -g

ROOT    := ../..
CAR     := $(ROOT)/Car_TC377
INC     := -I$(CAR)
PI_C    := $(CAR)/code/control/sky_speed_pi.c
GPS_SRC := $(CAR)/code/bsp/sky_tau1201.c $(CAR)/code/estimator/sky_gps.c mocks/tau1201_mock.c
GPS_HDR := $(CAR)/code/bsp/sky_tau1201.h $(CAR)/code/bsp/sky_tau1201_config.h mocks/tau1201_mock.h \
           $(CAR)/code/estimator/sky_gps.h $(CAR)/code/services/sky_periodic.h $(CAR)/code/common/sky_stamp.h
ATT_C   := $(CAR)/code/estimator/sky_attitude.c
HEADING_C := $(CAR)/code/estimator/sky_heading.c
HCTRL_C := $(CAR)/code/control/sky_heading_ctrl.c
GEO_C   := $(CAR)/code/estimator/sky_geo.c
WP_C    := $(CAR)/code/mission/sky_waypoint.c
WP_HDR  := $(CAR)/code/mission/sky_waypoint.h $(CAR)/code/mission/sky_waypoint_config.h
ATT_HDR := $(wildcard $(CAR)/code/estimator/*.h) $(CAR)/code/bsp/sky_imu660ra.h \
           $(CAR)/code/bsp/sky_imu660ra_config.h $(CAR)/code/bsp/sky_mini_z129_config.h $(CAR)/code/common/sky_stamp.h
GATE_C  := $(CAR)/code/safety/sky_gate.c
MODE_C  := $(CAR)/code/app/sky_test_mode.c
HDRS    := $(CAR)/code/control/sky_speed_pi.h $(CAR)/code/safety/sky_gate.h \
           $(CAR)/code/app/sky_test_mode.h $(CAR)/code/common/sky_stamp.h sky_test.h

ifeq ($(OS),Windows_NT)
EXE  := .exe
OUT  ?= $(TEMP)/sky_sim
else
EXE  :=
OUT  ?= /tmp/sky_sim
endif

.PHONY: all test protocol shared pi attitude gps heading heading_ctrl geo waypoint bench legacy sim clean
all: test

test: protocol shared pi attitude gps heading heading_ctrl geo waypoint bench

protocol:
	$(MAKE) -C $(ROOT)/Common/test test

SHARED_SRC := test_shared.c $(CAR)/code/common/sky_shared.c $(CAR)/code/services/sky_log.c
SHARED_HDR := $(wildcard $(CAR)/code/common/*.h) $(CAR)/code/services/sky_log.h sky_test.h
shared: test_shared$(EXE)
	./test_shared$(EXE)

test_shared$(EXE): $(SHARED_SRC) $(SHARED_HDR)
	$(CC) $(CFLAGS) $(INC) -pthread -o $@ $(SHARED_SRC)

pi: test_speed_pi$(EXE)
	./test_speed_pi$(EXE)

test_speed_pi$(EXE): test_speed_pi.c $(PI_C) $(CAR)/code/control/sky_speed_pi.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_speed_pi.c $(PI_C)

attitude: test_attitude$(EXE)
	./test_attitude$(EXE)

test_attitude$(EXE): test_attitude.c $(ATT_C) $(ATT_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_attitude.c $(ATT_C) -lm

gps: test_gps$(EXE)
	./test_gps$(EXE)

test_gps$(EXE): test_gps.c $(GPS_SRC) $(GPS_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -Imocks -o $@ test_gps.c $(GPS_SRC)

heading: test_heading$(EXE)
	./test_heading$(EXE)

test_heading$(EXE): test_heading.c $(HEADING_C) $(ATT_HDR) $(GPS_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_heading.c $(HEADING_C) -lm

heading_ctrl: test_heading_ctrl$(EXE)
	./test_heading_ctrl$(EXE)

test_heading_ctrl$(EXE): test_heading_ctrl.c $(HCTRL_C) $(CAR)/code/control/sky_heading_ctrl.h \
                         $(CAR)/code/control/sky_heading_ctrl_config.h $(ATT_HDR) $(GPS_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_heading_ctrl.c $(HCTRL_C) -lm

geo: test_geo$(EXE)
	./test_geo$(EXE)

test_geo$(EXE): test_geo.c $(GEO_C) $(CAR)/code/estimator/sky_geo.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_geo.c $(GEO_C) -lm

waypoint: test_waypoint$(EXE)
	./test_waypoint$(EXE)

test_waypoint$(EXE): test_waypoint.c $(WP_C) $(GEO_C) $(WP_HDR) $(CAR)/code/estimator/sky_geo.h \
                      $(HCTRL_C) $(CAR)/code/control/sky_heading_ctrl.h \
                      $(CAR)/code/control/sky_heading_ctrl_config.h $(ATT_HDR) $(GPS_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_waypoint.c $(WP_C) $(GEO_C) $(HCTRL_C) -lm

# 复用应用、控制、仲裁、执行器、IMU 驱动和诊断。主机替换 GPIO、PWM、TIM、SPI、UART 和时钟。
BENCH_SRC := test_bench.c $(GPS_SRC) $(HEADING_C) $(GEO_C) $(WP_C) $(CAR)/code/app/sky_bench.c \
             $(CAR)/code/actuator/sky_bldc.c \
             $(PI_C) $(CAR)/code/control/sky_speed.c $(HCTRL_C) \
             $(CAR)/code/actuator/sky_servo.c $(CAR)/code/actuator/sky_steer_angle.c \
             $(CAR)/code/bsp/sky_mini_z129.c $(CAR)/code/bsp/sky_key.c \
             $(CAR)/code/bsp/sky_imu660ra.c $(CAR)/code/estimator/sky_imu.c $(ATT_C) mocks/imu660ra_mock.c \
             $(CAR)/code/app/sky_app.c $(GATE_C) $(CAR)/code/services/sky_debug.c \
             $(CAR)/code/actuator/sky_bldc_feedback.c $(CAR)/code/services/sky_log.c
BENCH_HDR := mocks/IfxPort.h $(GPS_HDR) $(CAR)/code/app/sky_bench.h $(CAR)/code/actuator/sky_bldc.h \
             mocks/imu660ra_mock.h $(CAR)/code/bsp/sky_imu660ra_init.inc $(ATT_HDR) \
             $(wildcard $(CAR)/code/control/*.h) $(WP_HDR) $(CAR)/code/estimator/sky_geo.h \
             $(CAR)/code/actuator/sky_servo.h $(CAR)/code/actuator/sky_servo_config.h \
             $(CAR)/code/actuator/sky_steer_angle.h $(CAR)/code/bsp/sky_mini_z129.h \
             $(CAR)/code/bsp/sky_mini_z129_config.h \
             $(CAR)/code/bsp/sky_servo_pwm.h \
             $(CAR)/code/actuator/sky_bldc_feedback.h $(CAR)/code/bsp/sky_speed_capture.h \
             $(CAR)/code/app/sky_app.h $(CAR)/code/safety/sky_gate.h \
             $(CAR)/code/bsp/sky_key.h $(CAR)/code/bsp/sky_pwm.h $(CAR)/code/bsp/sky_uart.h \
             $(CAR)/code/services/sky_periodic.h $(CAR)/code/services/sky_time.h \
             $(CAR)/code/services/sky_debug.h $(CAR)/code/services/sky_log.h \
             $(wildcard $(CAR)/code/common/*.h) sky_test.h
bench: test_bench$(EXE)
	./test_bench$(EXE)

test_bench$(EXE): $(BENCH_SRC) $(BENCH_HDR)
	$(CC) $(CFLAGS) $(INC) -Imocks -o $@ $(BENCH_SRC) -lm

ifeq ($(words $(wildcard $(PI_C) $(GATE_C) $(MODE_C))),3)
legacy: test_speed_pi$(EXE) test_gate$(EXE) test_mode_RAMP$(EXE) \
      test_mode_STEPS$(EXE) test_mode_FIX$(EXE) test_mode_TRACK$(EXE)
	./test_speed_pi$(EXE)
	./test_gate$(EXE)
	./test_mode_RAMP$(EXE)
	./test_mode_STEPS$(EXE)
	./test_mode_FIX$(EXE)
	./test_mode_TRACK$(EXE)

test_gate$(EXE): test_gate.c $(GATE_C) $(HDRS)
	$(CC) $(CFLAGS) $(INC) -o $@ test_gate.c $(GATE_C)

# 同一份测试源码按 SKY_TEST_MODE 各编一份，逐模式核对时间表
define MODE_TEST
test_mode_$(1)$(EXE): test_test_mode.c $(PI_C) $(GATE_C) $(MODE_C) $(HDRS)
	$(CC) $(CFLAGS) $(INC) -DSKY_TEST_MODE=SKY_TEST_MODE_$(1) -o $$@ test_test_mode.c $(PI_C) $(GATE_C) $(MODE_C)
endef
$(foreach m,RAMP STEPS FIX TRACK,$(eval $(call MODE_TEST,$(m))))

sim: sim_motor$(EXE)
	mkdir -p "$(OUT)"
	./sim_motor$(EXE) "$(OUT)"
	python plot_sim.py "$(OUT)"

sim_motor$(EXE): sim_motor.c $(PI_C) $(GATE_C) $(MODE_C) $(HDRS)
	$(CC) $(CFLAGS) $(INC) -DSKY_TEST_MODE=SKY_TEST_MODE_TRACK -o $@ sim_motor.c $(PI_C) $(GATE_C) $(MODE_C) -lm

else
legacy sim:
	$(error Legacy sources absent. Use make test for this checkout)
endif

clean:
	rm -f test_shared$(EXE) test_bench$(EXE) test_speed_pi$(EXE) test_attitude$(EXE) test_gps$(EXE) test_heading$(EXE) test_heading_ctrl$(EXE) test_geo$(EXE) test_waypoint$(EXE) test_gate$(EXE) test_mode_*$(EXE) sim_motor$(EXE)
