CC ?= cc
CFLAGS := -std=c11 -O2 -Wall -Wextra -pedantic -fPIC -Iinclude
LDFLAGS := -shared -lm

SRC_FILES := src/controller.c src/trajectory_generator.c
SRC_LIB := src/librocket.so

.PHONY: src student clean

src: $(SRC_LIB)

student: src

$(SRC_LIB): $(SRC_FILES) include/rocket_api.h
	$(CC) $(CFLAGS) $(SRC_FILES) -o $(SRC_LIB) $(LDFLAGS)

clean:
	rm -f $(SRC_LIB)
