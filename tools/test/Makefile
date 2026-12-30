# 纯逻辑模块的主机测试与假电机模拟（不依赖任何芯片库，PC 上直接跑）
#
#   make          协议、共享数据、PI、姿态、GPS、航向、单航点、非阻塞台架、PWM 驱动保护、路线、地面融合与跟踪（要求 GCC + pthread）
#   make track_report   生成 V0.17 右偏起步的 CSV 和离线轨迹图（额外需要 Node.js）
#   make pace_report    生成 V0.19 越野调速 CSV 和离线曲线（额外需要 Node.js）
#   make race_report    生成 V0.20 全赛程 CSV 和离线报告（额外需要 Node.js）
#   make wing_report    生成 V0.21 翼面及舵机响应 CSV 和离线报告（额外需要 Node.js）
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
PWM_GUARD := $(ROOT)/Car_TC264/code
INC     := -I$(CAR)
DRIVE_PWM_HDR := $(ROOT)/Common/protocol/sky_drive_pwm.h
PI_C    := $(CAR)/code/control/sky_speed_pi.c
GPS_SRC := $(CAR)/code/bsp/sky_tau1201.c $(CAR)/code/estimator/sky_gps.c mocks/tau1201_mock.c
GPS_HDR := $(CAR)/code/bsp/sky_tau1201.h $(CAR)/code/bsp/sky_tau1201_config.h mocks/tau1201_mock.h \
           $(CAR)/code/estimator/sky_gps.h $(CAR)/code/services/sky_periodic.h $(CAR)/code/common/sky_stamp.h
ATT_C   := $(CAR)/code/estimator/sky_attitude.c
HEADING_C := $(CAR)/code/estimator/sky_heading.c
HCTRL_C := $(CAR)/code/control/sky_heading_ctrl.c
GEO_C   := $(CAR)/code/estimator/sky_geo.c
POSE_C  := $(CAR)/code/estimator/sky_pose.c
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

.PHONY: all test protocol shared pi attitude gps heading heading_ctrl geo waypoint bench pwm_guard course route ground track track_report slalom slalom_report pace pace_report race race_report wing wing_report legacy sim clean
all: test

.PHONY: ground_run localization
test: localization
LOCAL_SRC := test_localization.c $(CAR)/code/app/sky_survey.c $(CAR)/code/estimator/sky_odometry.c $(POSE_C) $(GEO_C)
localization: test_localization$(EXE)
	./test_localization$(EXE)

test_localization$(EXE): $(LOCAL_SRC) $(CAR)/code/common/sky_chassis.h $(CAR)/code/common/sky_survey.h $(CAR)/code/estimator/sky_odometry.h
	$(CC) $(CFLAGS) $(INC) -o $@ $(LOCAL_SRC) -lm
test: protocol shared pi attitude gps heading heading_ctrl geo waypoint bench display dl1b pwm_guard course route ground ground_run track slalom pace race wing

.PHONY: display
display: test_display$(EXE)
	./test_display$(EXE)

DISPLAY_SRC := test_display.c $(CAR)/code/app/sky_display.c $(CAR)/code/common/sky_shared.c
test_display$(EXE): $(DISPLAY_SRC) $(DRIVE_PWM_HDR) $(CAR)/code/common/sky_vision.h $(CAR)/code/common/sky_cones.h $(CAR)/code/common/sky_display.h $(CAR)/code/common/sky_trial.h \
                   $(CAR)/code/app/sky_lcd_font.inc $(CAR)/code/common/sky_chassis.h $(CAR)/code/bsp/sky_st7789.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ $(DISPLAY_SRC)

.PHONY: dl1b
dl1b: test_dl1b$(EXE)
	./test_dl1b$(EXE)

test_dl1b$(EXE): test_dl1b.c $(CAR)/code/bsp/sky_dl1b.c $(CAR)/code/bsp/sky_dl1b.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_dl1b.c $(CAR)/code/bsp/sky_dl1b.c

GROUND_RUN_C := $(CAR)/code/mission/sky_ground_run.c
ground_run: test_ground_run$(EXE)
	./test_ground_run$(EXE)

test_ground_run$(EXE): test_ground_run.c $(GROUND_RUN_C) $(GROUND_RUN_C:.c=.h) $(CAR)/code/common/sky_ground_observation.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_ground_run.c $(GROUND_RUN_C) -lm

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

gps: test_gps$(EXE) test_gps_survey$(EXE)
	./test_gps$(EXE)
	./test_gps_survey$(EXE)

GPS_SURVEY_SRC := test_gps_survey.c $(GPS_SRC) $(GEO_C) $(CAR)/code/app/sky_survey.c
test_gps_survey$(EXE): $(GPS_SURVEY_SRC) $(GPS_HDR) $(CAR)/code/estimator/sky_motion.h $(CAR)/code/common/sky_survey.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -Imocks -o $@ $(GPS_SURVEY_SRC) -lm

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
BENCH_SRC := test_bench.c $(CAR)/code/app/sky_workers.c $(GPS_SRC) $(HEADING_C) $(GEO_C) $(WP_C) $(CAR)/code/app/sky_bench.c $(CAR)/code/app/sky_menu.c \
             $(CAR)/code/common/sky_shared.c $(CAR)/code/mission/sky_ground_run.c $(CAR)/code/app/sky_trial_control.c \
             $(CAR)/code/actuator/sky_bldc.c $(CAR)/code/estimator/sky_odometry.c $(POSE_C) $(CAR)/code/app/sky_survey.c $(CAR)/code/mission/sky_project_run.c \
             $(PI_C) $(CAR)/code/control/sky_speed.c $(HCTRL_C) \
             $(CAR)/code/actuator/sky_servo.c $(CAR)/code/actuator/sky_steer_angle.c \
             $(CAR)/code/bsp/sky_mini_z129.c $(CAR)/code/bsp/sky_key.c \
             $(CAR)/code/bsp/sky_imu660ra.c $(CAR)/code/estimator/sky_imu.c $(ATT_C) mocks/imu660ra_mock.c \
             $(CAR)/code/app/sky_app.c $(GATE_C) $(CAR)/code/services/sky_debug.c \
             $(CAR)/code/actuator/sky_bldc_feedback.c $(CAR)/code/services/sky_log.c
BENCH_HDR := $(CAR)/code/app/sky_vision_link.inc $(CAR)/code/common/sky_vision.h $(CAR)/code/common/sky_cones.h $(PWM_GUARD)/bldc_speed_feedback.h $(CAR)/code/app/sky_workers.h mocks/IfxPort.h $(GPS_HDR) $(CAR)/code/app/sky_bench.h $(CAR)/code/actuator/sky_bldc.h \
             $(CAR)/code/app/sky_trial_control.h mocks/imu660ra_mock.h $(CAR)/code/bsp/sky_imu660ra_init.inc $(ATT_HDR) \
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
             $(wildcard $(CAR)/code/common/*.h) $(CAR)/code/mission/sky_ground_run.h sky_test.h
bench: test_bench$(EXE)
	./test_bench$(EXE)

test_bench$(EXE): $(BENCH_SRC) $(BENCH_HDR) $(DRIVE_PWM_HDR) $(ROOT)/Common/protocol/sky_driver_diag.h
	$(CC) $(CFLAGS) $(INC) -Imocks -I$(PWM_GUARD) -o $@ $(BENCH_SRC) -lm

PWM_GUARD_SRC := test_pwm_guard.c pwm_pair.c $(PWM_GUARD)/bldc_pwm_guard.c $(CAR)/code/actuator/sky_bldc.c
PWM_GUARD_HDR := $(PWM_GUARD)/bldc_pwm_guard.h $(PWM_GUARD)/bldc_monitor.h $(PWM_GUARD)/bldc_stop.h \
                 $(CAR)/code/actuator/sky_bldc.h \
                 $(CAR)/code/bsp/sky_pwm.h $(GATE_C:.c=.h) $(CAR)/code/app/sky_app.h \
                 $(CAR)/code/actuator/sky_bldc_feedback.h $(wildcard $(CAR)/code/control/sky_speed*.h) \
                 $(CAR)/code/common/sky_contracts.h $(CAR)/code/common/sky_stamp.h sky_test.h
pwm_guard: test_pwm_guard$(EXE)
	./test_pwm_guard$(EXE)

test_pwm_guard$(EXE): $(PWM_GUARD_SRC) $(PWM_GUARD_HDR) $(DRIVE_PWM_HDR) $(PWM_GUARD)/bldc_pot.h $(ROOT)/Common/protocol/sky_driver_diag.h
	$(CC) $(CFLAGS) $(INC) -I$(PWM_GUARD) -o $@ $(PWM_GUARD_SRC) -lm

ROUTE_SRC := $(CAR)/code/mission/sky_route.c $(CAR)/code/mission/sky_course.c
ROUTE_HDR := $(CAR)/code/mission/sky_route.h $(CAR)/code/mission/sky_course.h \
             $(CAR)/code/common/sky_contracts.h $(CAR)/code/common/sky_stamp.h sky_test.h
route: test_route$(EXE)
	./test_route$(EXE)

test_route$(EXE): test_route.c $(ROUTE_SRC) $(ROUTE_HDR)
	$(CC) $(CFLAGS) $(INC) -o $@ test_route.c $(ROUTE_SRC) -lm

COURSE_SRC := test_course.c $(ROUTE_SRC) $(CAR)/code/app/sky_course_replay.c
COURSE_HDR := $(ROUTE_HDR) $(CAR)/code/app/sky_course_replay.h $(CAR)/code/app/sky_replay_line.h \
              $(CAR)/code/services/sky_periodic.h $(CAR)/code/bsp/sky_uart.h
course: test_course$(EXE)
	./test_course$(EXE)

test_course$(EXE): $(COURSE_SRC) $(COURSE_HDR)
	$(CC) $(CFLAGS) $(INC) -o $@ $(COURSE_SRC) -lm

GROUND_SRC := $(CAR)/code/estimator/sky_ground.c $(GEO_C)
GROUND_REPLAY_SRC := $(GROUND_SRC) $(ATT_C) $(HEADING_C) $(ROUTE_SRC) $(CAR)/code/app/sky_ground_replay.c
ground: test_ground$(EXE) test_ground_replay$(EXE)
	./test_ground$(EXE)
	./test_ground_replay$(EXE)

test_ground$(EXE): test_ground.c $(GROUND_SRC) $(GPS_HDR) $(ATT_HDR) $(ROUTE_HDR)
	$(CC) $(CFLAGS) $(INC) -o $@ test_ground.c $(GROUND_SRC) -lm

test_ground_replay$(EXE): test_ground_replay.c $(GROUND_REPLAY_SRC) $(GPS_HDR) $(ATT_HDR) $(COURSE_HDR) \
                         $(CAR)/code/app/sky_ground_replay.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_ground_replay.c $(GROUND_REPLAY_SRC) -lm

TRACK_SRC := $(CAR)/code/control/sky_track.c $(ROUTE_SRC)
TRACK_HDR := $(CAR)/code/control/sky_track.h $(ROUTE_HDR) $(ATT_HDR) $(GPS_HDR)
TRACK_REPLAY_SRC := $(TRACK_SRC) $(GROUND_SRC) $(ATT_C) $(HEADING_C) $(CAR)/code/app/sky_track_replay.c
track: test_track$(EXE) test_track_replay$(EXE)
	./test_track$(EXE)
	./test_track_replay$(EXE)

track_report: test_track_replay$(EXE) plot_track.js
	node -e "require('node:fs').mkdirSync('out', {recursive: true})"
	./test_track_replay$(EXE) out/V0.17_track.csv
	node plot_track.js out/V0.17_track.csv out/V0.17_track.html

test_track$(EXE): test_track.c $(TRACK_SRC) $(TRACK_HDR)
	$(CC) $(CFLAGS) $(INC) -o $@ test_track.c $(TRACK_SRC) -lm

test_track_replay$(EXE): test_track_replay.c $(TRACK_REPLAY_SRC) $(TRACK_HDR) $(CAR)/code/app/sky_track_replay.h \
                        $(CAR)/code/app/sky_replay_line.h $(CAR)/code/bsp/sky_uart.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_track_replay.c $(TRACK_REPLAY_SRC) -lm

SLALOM_SRC := $(CAR)/code/mission/sky_slalom.c
SLALOM_HDR := $(CAR)/code/mission/sky_slalom.h $(ROUTE_HDR)
SLALOM_REPLAY_SRC := $(SLALOM_SRC) $(TRACK_REPLAY_SRC) $(CAR)/code/app/sky_slalom_replay.c
slalom: test_slalom$(EXE) test_slalom_replay$(EXE)
	./test_slalom$(EXE)
	./test_slalom_replay$(EXE)

slalom_report: test_slalom_replay$(EXE) plot_slalom.js
	node -e "require('node:fs').mkdirSync('out', {recursive: true})"
	./test_slalom_replay$(EXE) out/V0.18_slalom.json
	node plot_slalom.js out/V0.18_slalom.json out/V0.18_slalom.html

test_slalom$(EXE): test_slalom.c $(SLALOM_SRC) $(SLALOM_HDR)
	$(CC) $(CFLAGS) $(INC) -o $@ test_slalom.c $(SLALOM_SRC) -lm

test_slalom_replay$(EXE): test_slalom_replay.c $(SLALOM_REPLAY_SRC) $(SLALOM_HDR) $(TRACK_HDR) \
                          $(CAR)/code/app/sky_slalom_replay.h $(CAR)/code/app/sky_track_replay.h \
                          $(CAR)/code/app/sky_replay_line.h $(CAR)/code/bsp/sky_uart.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_slalom_replay.c $(SLALOM_REPLAY_SRC) -lm

PACE_SRC := $(SLALOM_REPLAY_SRC) $(CAR)/code/mission/sky_pace.c $(CAR)/code/app/sky_pace_replay.c
PACE_HDR := $(SLALOM_HDR) $(TRACK_HDR) $(CAR)/code/mission/sky_pace.h $(CAR)/code/app/sky_pace_replay.h \
            $(CAR)/code/app/sky_slalom_replay.h $(CAR)/code/app/sky_track_replay.h \
            $(CAR)/code/app/sky_replay_line.h $(CAR)/code/bsp/sky_uart.h

pace: test_pace_replay$(EXE)
	./test_pace_replay$(EXE)

pace_report: test_pace_replay$(EXE) plot_pace.js
	node -e "require('node:fs').mkdirSync('out', {recursive: true})"
	./test_pace_replay$(EXE) out/V0.19_pace.csv
	node plot_pace.js out/V0.19_pace.csv out/V0.19_pace.html

test_pace_replay$(EXE): test_pace_replay.c test_pace.c $(PACE_SRC) $(PACE_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_pace_replay.c test_pace.c $(PACE_SRC) -lm

RACE_SRC := $(PACE_SRC) $(CAR)/code/mission/sky_dispatch.c $(CAR)/code/app/sky_race_replay.c
RACE_HDR := $(PACE_HDR) $(CAR)/code/mission/sky_dispatch.h $(CAR)/code/app/sky_race_replay.h

race: test_race_replay$(EXE)
	./test_race_replay$(EXE)

race_report: test_race_replay$(EXE) plot_race.js
	node -e "require('node:fs').mkdirSync('out', {recursive: true})"
	./test_race_replay$(EXE) out/V0.20_race.csv
	node plot_race.js out/V0.20_race.csv out/V0.20_race.html

test_race_replay$(EXE): test_race_replay.c test_dispatch.c $(RACE_SRC) $(RACE_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_race_replay.c test_dispatch.c $(RACE_SRC) -lm

WING_SRC := $(RACE_SRC) $(CAR)/code/control/sky_wing.c $(CAR)/code/app/sky_wing_replay.c
WING_HDR := $(RACE_HDR) $(CAR)/code/control/sky_wing.h $(CAR)/code/app/sky_wing_replay.h

wing: test_wing_replay$(EXE)
	./test_wing_replay$(EXE)

wing_report: test_wing_replay$(EXE) plot_wing.js
	node -e "require('node:fs').mkdirSync('out', {recursive: true})"
	./test_wing_replay$(EXE) out/V0.21_wing.csv
	node plot_wing.js out/V0.21_wing.csv out/V0.21_wing.html

test_wing_replay$(EXE): test_wing_replay.c test_wing.c $(WING_SRC) $(WING_HDR) sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ test_wing_replay.c test_wing.c $(WING_SRC) -lm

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


POSE_TEST_SRC := test_pose_plan.c $(POSE_C) $(GEO_C) $(CAR)/code/estimator/sky_odometry.c \
                 $(CAR)/code/app/sky_survey.c $(CAR)/code/mission/sky_project_run.c
.PHONY: pose_plan pose_report
test: pose_plan
pose_plan: test_pose_plan$(EXE)
	./test_pose_plan$(EXE)

test_pose_plan$(EXE): $(POSE_TEST_SRC) $(ATT_HDR) $(CAR)/code/mission/sky_project_run.h $(CAR)/code/common/sky_survey.h sky_test.h
	$(CC) $(CFLAGS) $(INC) -o $@ $(POSE_TEST_SRC) -lm

pose_report: test_pose_plan$(EXE) plot_pose_plan.js
	node -e "require('node:fs').mkdirSync('out', {recursive: true})"
	./test_pose_plan$(EXE) out/sky_pose_sim.csv
	node plot_pose_plan.js out/sky_pose_sim.csv out/sky_pose_sim.html

clean:
	rm -f test_gps_survey$(EXE)
	rm -f test_pose_plan$(EXE)
	rm -f test_display$(EXE)
	rm -f test_dl1b$(EXE)
	rm -f test_wing_replay$(EXE)
	rm -f test_race_replay$(EXE)
	rm -f test_pace_replay$(EXE)
	rm -f test_slalom$(EXE) test_slalom_replay$(EXE)
	rm -f test_track$(EXE) test_track_replay$(EXE)
	rm -f test_ground$(EXE) test_ground_replay$(EXE) test_ground_run$(EXE) test_localization$(EXE)
	rm -f test_shared$(EXE) test_bench$(EXE) test_speed_pi$(EXE) test_attitude$(EXE) test_gps$(EXE) test_heading$(EXE) test_heading_ctrl$(EXE) test_geo$(EXE) test_waypoint$(EXE) test_pwm_guard$(EXE) test_course$(EXE) test_route$(EXE) test_gate$(EXE) test_mode_*$(EXE) sim_motor$(EXE)
