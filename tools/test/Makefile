# TC377 纯逻辑模块的主机测试与假电机模拟（不依赖任何芯片库，PC 上直接跑）
#
#   make          精简工程：协议、共享数据与日志（要求 GCC + pthread）
#   make legacy   另行恢复旧 PI、仲裁和测试模式源码后运行旧测试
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

.PHONY: all test protocol shared legacy sim clean
all: test

test: protocol shared

protocol:
	$(MAKE) -C $(ROOT)/Common/test test

SHARED_SRC := test_shared.c $(CAR)/code/common/sky_shared.c $(CAR)/code/services/sky_log.c
SHARED_HDR := $(wildcard $(CAR)/code/common/*.h) $(CAR)/code/services/sky_log.h sky_test.h
shared: test_shared$(EXE)
	./test_shared$(EXE)

test_shared$(EXE): $(SHARED_SRC) $(SHARED_HDR)
	$(CC) $(CFLAGS) $(INC) -pthread -o $@ $(SHARED_SRC)

ifeq ($(words $(wildcard $(PI_C) $(GATE_C) $(MODE_C))),3)
legacy: test_speed_pi$(EXE) test_gate$(EXE) test_mode_RAMP$(EXE) \
      test_mode_STEPS$(EXE) test_mode_FIX$(EXE) test_mode_TRACK$(EXE)
	./test_speed_pi$(EXE)
	./test_gate$(EXE)
	./test_mode_RAMP$(EXE)
	./test_mode_STEPS$(EXE)
	./test_mode_FIX$(EXE)
	./test_mode_TRACK$(EXE)

test_speed_pi$(EXE): test_speed_pi.c $(PI_C) $(HDRS)
	$(CC) $(CFLAGS) $(INC) -o $@ test_speed_pi.c $(PI_C)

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
	rm -f test_shared$(EXE) test_speed_pi$(EXE) test_gate$(EXE) test_mode_*$(EXE) sim_motor$(EXE)
