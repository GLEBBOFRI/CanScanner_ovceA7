CC = clang
CFLAGS = -std=c17 -Wall -Wextra -Wpedantic -Werror -O2 -g -I./src
BUILD_DIR = build

SRC_COMMON = src/bus/can_frame.c src/sim/can_dump_parser.c src/sim/can_bus_sim.c
ISOTP_SRC = src/isotp/isotp_fsm.c src/isotp/isotp.c
UDS_SRC = src/uds/uds_dtc.c src/uds/uds_client.c
DISPLAY_SRC = src/display/tm1637.c src/display/display_engine.c src/display/ssd1306.c
OLED_PREVIEW_SRC = src/display/ssd1306.c src/sim/oled_preview.c
VM_SRC = src/vm/vm.c
MODEL_SRC = src/model/oil_thermal_observer.c
PIPELINE_SRC = $(SRC_COMMON) $(ISOTP_SRC) $(UDS_SRC) $(DISPLAY_SRC) $(VM_SRC) $(MODEL_SRC)

HOST_OLED_SRC = $(SRC_COMMON) $(ISOTP_SRC) $(UDS_SRC) $(VM_SRC) $(OLED_PREVIEW_SRC)
APP_SRC = src/main.c $(HOST_OLED_SRC)
CLI_SRC = sim/vcan_cli.c $(HOST_OLED_SRC)

TEST_SRC = tests/test_can_sim.c $(SRC_COMMON)
TEST_ISOTP_SRC = tests/test_isotp.c $(ISOTP_SRC) $(SRC_COMMON)
TEST_UDS_SRC = tests/test_uds.c $(UDS_SRC) $(ISOTP_SRC) $(SRC_COMMON)
TEST_DISPLAY_SRC = tests/test_display.c $(DISPLAY_SRC)
TEST_SSD1306_SRC = tests/test_ssd1306.c $(DISPLAY_SRC)
TEST_VM_SRC = tests/test_vm.c $(VM_SRC)
TEST_OIL_OBSERVER_SRC = tests/test_oil_observer.c $(MODEL_SRC) src/uds/obd_live.c src/uds/vehicle_aux.c src/isotp/isotp_fsm.c src/bus/can_frame.c
TEST_ADVERSARIAL_SRC = tests/test_adversarial_isotp_uds.c $(UDS_SRC) $(ISOTP_SRC) $(SRC_COMMON)
STRESS_VM_SRC = tests/stress_vm.c $(VM_SRC)
STRESS_HARDWARE_SRC = tests/stress_hardware.c $(DISPLAY_SRC)

E2E_SRC = tests/e2e/e2e_runner.c \
          tests/e2e/test_tier1_features.c \
          tests/e2e/test_tier2_boundaries.c \
          tests/e2e/test_tier3_cross.c \
          tests/e2e/test_tier4_workloads.c \
          $(PIPELINE_SRC)
E2E_CFLAGS = $(CFLAGS) -I./tests/e2e

ALL_BINS = $(BUILD_DIR)/vcan_cli \
           $(BUILD_DIR)/telemetry_app \
           $(BUILD_DIR)/test_can_sim \
           $(BUILD_DIR)/test_isotp \
           $(BUILD_DIR)/test_uds \
           $(BUILD_DIR)/test_display \
           $(BUILD_DIR)/test_ssd1306 \
           $(BUILD_DIR)/test_vm \
           $(BUILD_DIR)/test_oil_observer \
           $(BUILD_DIR)/test_adversarial \
           $(BUILD_DIR)/test_adversarial_ble_wire \
           $(BUILD_DIR)/test_vehicle_aux \
           $(BUILD_DIR)/e2e_runner \
           $(BUILD_DIR)/stress_vm \
           $(BUILD_DIR)/stress_hardware

.PHONY: all clean test e2e_test stress_test check test_adversarial run firmware

all: $(ALL_BINS)

$(ALL_BINS): $(wildcard src/*/*.h firmware/include/*.h tests/e2e/*.h)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/telemetry_app: $(APP_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(APP_SRC) -o $(BUILD_DIR)/telemetry_app

$(BUILD_DIR)/vcan_cli: $(CLI_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(CLI_SRC) -o $(BUILD_DIR)/vcan_cli

$(BUILD_DIR)/e2e_runner: $(E2E_SRC) | $(BUILD_DIR)
	$(CC) $(E2E_CFLAGS) $(E2E_SRC) -o $(BUILD_DIR)/e2e_runner

$(BUILD_DIR)/test_can_sim: $(TEST_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_SRC) -o $(BUILD_DIR)/test_can_sim

$(BUILD_DIR)/test_isotp: $(TEST_ISOTP_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_ISOTP_SRC) -o $(BUILD_DIR)/test_isotp

$(BUILD_DIR)/test_uds: $(TEST_UDS_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_UDS_SRC) -o $(BUILD_DIR)/test_uds

$(BUILD_DIR)/test_display: $(TEST_DISPLAY_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_DISPLAY_SRC) -o $(BUILD_DIR)/test_display

$(BUILD_DIR)/test_ssd1306: $(TEST_SSD1306_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_SSD1306_SRC) -o $(BUILD_DIR)/test_ssd1306

$(BUILD_DIR)/test_vm: $(TEST_VM_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_VM_SRC) -o $(BUILD_DIR)/test_vm

$(BUILD_DIR)/test_oil_observer: $(TEST_OIL_OBSERVER_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_OIL_OBSERVER_SRC) -o $(BUILD_DIR)/test_oil_observer

$(BUILD_DIR)/test_adversarial: $(TEST_ADVERSARIAL_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_ADVERSARIAL_SRC) -o $(BUILD_DIR)/test_adversarial

$(BUILD_DIR)/test_adversarial_ble_wire: tests/test_adversarial_ble_wire.c src/display/ssd1306.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I./firmware/include $(filter %.c,$^) -o $@

$(BUILD_DIR)/test_vehicle_aux: tests/test_vehicle_aux.c src/uds/vehicle_aux.c src/isotp/isotp_fsm.c src/bus/can_frame.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(filter %.c,$^) -o $@

$(BUILD_DIR)/stress_vm: $(STRESS_VM_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(STRESS_VM_SRC) -o $(BUILD_DIR)/stress_vm

$(BUILD_DIR)/stress_hardware: $(STRESS_HARDWARE_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(STRESS_HARDWARE_SRC) -o $(BUILD_DIR)/stress_hardware

test: $(BUILD_DIR)/test_can_sim $(BUILD_DIR)/test_isotp $(BUILD_DIR)/test_uds $(BUILD_DIR)/test_display $(BUILD_DIR)/test_ssd1306 $(BUILD_DIR)/test_vm $(BUILD_DIR)/test_oil_observer $(BUILD_DIR)/test_adversarial $(BUILD_DIR)/test_adversarial_ble_wire $(BUILD_DIR)/test_vehicle_aux
	./$(BUILD_DIR)/test_can_sim
	./$(BUILD_DIR)/test_isotp
	./$(BUILD_DIR)/test_uds
	./$(BUILD_DIR)/test_display
	./$(BUILD_DIR)/test_ssd1306
	./$(BUILD_DIR)/test_vm
	./$(BUILD_DIR)/test_oil_observer
	./$(BUILD_DIR)/test_adversarial
	./$(BUILD_DIR)/test_adversarial_ble_wire
	./$(BUILD_DIR)/test_vehicle_aux

e2e_test: $(BUILD_DIR)/e2e_runner
	./$(BUILD_DIR)/e2e_runner

stress_test: $(BUILD_DIR)/stress_vm $(BUILD_DIR)/stress_hardware
	./$(BUILD_DIR)/stress_vm
	./$(BUILD_DIR)/stress_hardware

check: test e2e_test stress_test

PIO ?= pio
firmware:
	$(PIO) run -d firmware

test_adversarial: $(BUILD_DIR)/test_adversarial
	./$(BUILD_DIR)/test_adversarial

run: $(BUILD_DIR)/telemetry_app
	./$(BUILD_DIR)/telemetry_app

clean:
	rm -rf $(BUILD_DIR)
