CC ?= gcc
CFLAGS = -std=c11 -O2 -g -Wall -Wextra -Werror -pedantic -Iecho/inc -DES_TEST_HOOKS -pthread
SRC = echo/src/echo_sentinel_core.c tests/test_echo_sentinel.c

test: build/test_echo
	./build/test_echo

build/test_echo: $(SRC) echo/inc/echo_sentinel.h
	mkdir -p build evidence
	$(CC) $(CFLAGS) $(SRC) -o $@

sanitize: $(SRC)
	mkdir -p build evidence
	$(CC) $(CFLAGS) -fsanitize=address,undefined -fno-sanitize-recover=all $(SRC) -o build/test_asan
	./build/test_asan

tsan: $(SRC)
	mkdir -p build evidence
	$(CC) $(CFLAGS) -fsanitize=thread $(SRC) -o build/test_tsan
	./build/test_tsan

mutants:
	./tests/mutants.sh

clean:
	rm -rf build

.PHONY: test sanitize tsan mutants clean
