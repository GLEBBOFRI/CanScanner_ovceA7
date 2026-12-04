cmake_minimum_required(VERSION 3.15)
project(CanScanner_ovceA7 C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Wpedantic -Werror -O2 -g)

include_directories(src)

set(COMMON_SOURCES
    src/bus/can_frame.c
    src/sim/can_dump_parser.c
    src/sim/can_bus_sim.c
)

set(ISOTP_SOURCES
    src/isotp/isotp_fsm.c
    src/isotp/isotp.c
)

set(UDS_SOURCES
    src/uds/uds_dtc.c
    src/uds/uds_client.c
)

set(DISPLAY_SOURCES
    src/display/tm1637.c
    src/display/display_engine.c
    src/display/ssd1306.c
)

set(VM_SOURCES
    src/vm/vm.c
)

set(MODEL_SOURCES
    src/model/oil_thermal_observer.c
)

set(PIPELINE_SOURCES
    ${COMMON_SOURCES}
    ${ISOTP_SOURCES}
    ${UDS_SOURCES}
    ${DISPLAY_SOURCES}
    ${VM_SOURCES}
    ${MODEL_SOURCES}
)

set(HOST_OLED_SOURCES
    ${COMMON_SOURCES} ${ISOTP_SOURCES} ${UDS_SOURCES} ${VM_SOURCES}
    src/display/ssd1306.c src/sim/oled_preview.c
)
add_executable(telemetry_app src/main.c ${HOST_OLED_SOURCES})
add_executable(vcan_cli sim/vcan_cli.c ${HOST_OLED_SOURCES})

add_executable(test_can_sim tests/test_can_sim.c ${COMMON_SOURCES})
add_executable(test_isotp tests/test_isotp.c ${ISOTP_SOURCES} ${COMMON_SOURCES})
add_executable(test_uds tests/test_uds.c ${UDS_SOURCES} ${ISOTP_SOURCES} ${COMMON_SOURCES})
add_executable(test_display tests/test_display.c ${DISPLAY_SOURCES})
add_executable(test_ssd1306 tests/test_ssd1306.c ${DISPLAY_SOURCES})
add_executable(test_vm tests/test_vm.c ${VM_SOURCES})
add_executable(test_oil_observer tests/test_oil_observer.c ${MODEL_SOURCES}
    src/uds/obd_live.c src/uds/vehicle_aux.c src/isotp/isotp_fsm.c src/bus/can_frame.c)
add_executable(test_adversarial tests/test_adversarial_isotp_uds.c ${UDS_SOURCES} ${ISOTP_SOURCES} ${COMMON_SOURCES})
add_executable(test_adversarial_ble_wire tests/test_adversarial_ble_wire.c src/display/ssd1306.c)
target_include_directories(test_adversarial_ble_wire PRIVATE firmware/include)
add_executable(test_vehicle_aux tests/test_vehicle_aux.c src/uds/vehicle_aux.c src/isotp/isotp_fsm.c src/bus/can_frame.c)

set(E2E_SOURCES
    tests/e2e/e2e_runner.c
    tests/e2e/test_tier1_features.c
    tests/e2e/test_tier2_boundaries.c
    tests/e2e/test_tier3_cross.c
    tests/e2e/test_tier4_workloads.c
    ${PIPELINE_SOURCES}
)
add_executable(e2e_runner ${E2E_SOURCES})
target_include_directories(e2e_runner PRIVATE tests/e2e)

add_executable(stress_vm tests/stress_vm.c ${VM_SOURCES})
add_executable(stress_hardware tests/stress_hardware.c ${DISPLAY_SOURCES})

foreach(assert_test test_oil_observer test_can_sim test_display test_vm test_ssd1306 test_adversarial_ble_wire test_vehicle_aux)
    target_compile_options(${assert_test} PRIVATE -UNDEBUG)
endforeach()

enable_testing()
add_test(NAME can_sim_tests COMMAND test_can_sim)
add_test(NAME isotp_tests COMMAND test_isotp)
add_test(NAME uds_tests COMMAND test_uds)
add_test(NAME display_tests COMMAND test_display)
add_test(NAME ssd1306_tests COMMAND test_ssd1306)
add_test(NAME vm_tests COMMAND test_vm)
add_test(NAME oil_observer_tests COMMAND test_oil_observer)
add_test(NAME adversarial_tests COMMAND test_adversarial)
add_test(NAME ble_wire_tests COMMAND test_adversarial_ble_wire)
add_test(NAME vehicle_aux_tests COMMAND test_vehicle_aux)
add_test(NAME e2e_tests COMMAND e2e_runner)
add_test(NAME stress_vm_tests COMMAND stress_vm)
add_test(NAME stress_hardware_tests COMMAND stress_hardware)

set_tests_properties(can_sim_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(isotp_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(uds_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(display_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(ssd1306_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(vm_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(oil_observer_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(adversarial_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(e2e_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(stress_vm_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
set_tests_properties(stress_hardware_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
