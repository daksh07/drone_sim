CC = gcc
CFLAGS = -Wall -Wextra -O2 -std=c11 -Iinclude
LDFLAGS = -lm

SRC = src/quat.c src/dynamics.c src/mixer.c src/controller.c src/sensors.c src/estimator.c src/main.c
OBJ = $(SRC:.c=.o)
BIN = drone_sim

all: $(BIN)

$(BIN): $(OBJ)
	$(CC) $(OBJ) -o $(BIN) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

run: $(BIN)
	./$(BIN)

clean:
	rm -f $(OBJ) $(BIN) sim_log.csv

.PHONY: all run clean
