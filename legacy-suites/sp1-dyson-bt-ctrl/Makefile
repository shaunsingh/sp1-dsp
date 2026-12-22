CC ?= cc
CFLAGS = -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iproto
SRCS = proto/cybt_avrcp.c proto/dyson_zone_attr.c tests/test_cybt_avrcp.c
BIN = test_cybt_avrcp

.PHONY: test clean

test: $(BIN)
	./$(BIN)

$(BIN): $(SRCS) proto/cybt_avrcp.h proto/dyson_zone_attr.h
	$(CC) $(CFLAGS) $(SRCS) -o $(BIN)

clean:
	rm -f $(BIN)
