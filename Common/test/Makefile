# Common/protocol 主机测试（不依赖任何芯片库，可在 PC 上直接跑）
# make 内置的 CC=cc 会压过 ?=，这里显式改掉默认值
ifeq ($(origin CC),default)
CC      := gcc
endif
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O1 -g
PROTO   := ../protocol
SRC     := test_protocol.c $(PROTO)/crc16.c $(PROTO)/cobs.c $(PROTO)/frame.c
INC     := -I$(PROTO)

ifeq ($(OS),Windows_NT)
BIN := test_protocol.exe
RUN := ./$(BIN)
else
BIN := test_protocol
RUN := ./$(BIN)
endif

all: test

test: $(BIN)
	$(RUN)

$(BIN): $(SRC) $(wildcard $(PROTO)/*.h)
	$(CC) $(CFLAGS) $(INC) -o $(BIN) $(SRC)

clean:
	rm -f test_protocol test_protocol.exe

.PHONY: all test clean
