CC ?= gcc
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -O2 -Iinclude
LDFLAGS ?= -lm

TARGET := bin/smartev
SOURCES := src/main.c src/smartev.c

.PHONY: all clean test asan package
all: $(TARGET)

$(TARGET): $(SOURCES) include/smartev.h
	@mkdir -p bin
	$(CC) $(CFLAGS) $(SOURCES) -o $@ $(LDFLAGS)

test: $(TARGET)
	@./tests/smoke_test.sh
	@./tests/telemetry_test.sh
	@./tests/live_control_test.sh
	@./tests/bridge_live_test.sh
	@./tests/manual_inputs_test.sh

asan:
	@mkdir -p bin
	$(CC) $(CFLAGS) -fsanitize=address,undefined -fno-omit-frame-pointer $(SOURCES) -o bin/smartev-asan $(LDFLAGS) -fsanitize=address,undefined
	ASAN_OPTIONS=detect_leaks=1 ./bin/smartev-asan 80

package:
	@./package.sh

clean:
	rm -rf bin
