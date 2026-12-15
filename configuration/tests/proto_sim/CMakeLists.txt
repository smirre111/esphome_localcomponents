cmake_minimum_required(VERSION 3.16)
project(loradevices_proto_sim C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4 /permissive- /Zc:__cplusplus)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Coverage gate (opt-in). Build with -DPROTO_SIM_COVERAGE=ON to instrument
# the proto_sim + real_* libraries; CI then runs scripts/run_coverage.sh
# which invokes gcovr and enforces the line-coverage threshold.
option(PROTO_SIM_COVERAGE "Instrument tests for line-coverage measurement" OFF)
if(PROTO_SIM_COVERAGE)
    if(MSVC)
        message(FATAL_ERROR "Coverage instrumentation requires gcc/clang")
    endif()
    add_compile_options(--coverage -O0 -g)
    add_link_options(--coverage)
endif()

# ----------------------------------------------------------------------------
# Where the node repository (BlindsESP) lives.
#
# Half this suite compiles REAL node source — the dependency-free policy
# headers, Scheduler.cpp, CmdDispatcher.cpp — so the path to the other repo is
# load-bearing, not a convenience. It used to be two hardcoded Windows paths
# repeated in four places; on any other machine every node-side target silently
# vanished and the suite still reported a cheerful pass on what remained.
#
# Override with -DBLINDS_ESP_ROOT=/path/to/BlindsESP, or set BLINDS_ESP_ROOT in
# the environment. Otherwise the first candidate that actually contains the
# node source wins.
# ----------------------------------------------------------------------------
if(NOT BLINDS_ESP_ROOT AND DEFINED ENV{BLINDS_ESP_ROOT})
    set(BLINDS_ESP_ROOT $ENV{BLINDS_ESP_ROOT})
endif()
if(NOT BLINDS_ESP_ROOT)
    foreach(_candidate
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../BlindsESP
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../blindsesp
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../../BlindsESP
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../../blindsesp
            $ENV{HOME}/BlindsESP
            $ENV{HOME}/blindsesp
            /mnt/c/Development/PlatformIO/PlatformIO/BlindsESP
            C:/Development/PlatformIO/PlatformIO/BlindsESP)
        if(EXISTS ${_candidate}/main/include/FrameCrypto.h)
            set(BLINDS_ESP_ROOT ${_candidate})
            break()
        endif()
    endforeach()
endif()
set(BLINDS_ESP_ROOT "${BLINDS_ESP_ROOT}" CACHE PATH "Path to the BlindsESP node repository")

if(BLINDS_ESP_ROOT AND EXISTS ${BLINDS_ESP_ROOT}/main/include/FrameCrypto.h)
    get_filename_component(BLINDS_ESP_ROOT ${BLINDS_ESP_ROOT} ABSOLUTE)
    message(STATUS "BlindsESP node source: ${BLINDS_ESP_ROOT}")
    set(NODE_TREE_FOUND ON)
else()
    set(NODE_TREE_FOUND OFF)
    # Review P2: without the node tree every node-side target and every
    # cross-repo drift gate is missing. In CI that is a failure, not a pass.
    if(DEFINED ENV{CI})
        message(FATAL_ERROR
            "BlindsESP node source NOT found (CI is set). Pass -DBLINDS_ESP_ROOT=/path/to/BlindsESP.")
    endif()
    message(WARNING
        "BlindsESP node source NOT found. Every node-side target and every "
        "cross-repo drift gate is MISSING; ctest reports node_tree_present as "
        "Skipped. Pass -DBLINDS_ESP_ROOT=/path/to/BlindsESP to build them.")
endif()
set(BLINDS_ESP_MAIN    ${BLINDS_ESP_ROOT}/main)
set(BLINDS_ESP_INCLUDE ${BLINDS_ESP_ROOT}/main/include)

include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# Real protobuf-c stubs (the same generated C file the ESPHome firmware
# compiles). Compiled into our test library so the wire format under test
# is byte-identical to production.
set(BLINDSPROTO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/blindsproto)

find_package(PkgConfig REQUIRED)
pkg_check_modules(PROTOBUF_C REQUIRED libprotobuf-c)

add_library(proto_sim STATIC
    sim/sim_clock.cpp
    sim/sim_radio.cpp
    sim/wire_codec.cpp
    sim/crypto.cpp
    ${BLINDSPROTO_DIR}/blinds.pb-c.c
)
# FrameCrypto.h: the sim builds the frames the tests assert against, so it must
# use the SAME wire-format code as production rather than its own reference
# implementation — otherwise sim and hub can be wrong together and stay green.

target_include_directories(proto_sim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${BLINDSPROTO_DIR}
    ${BLINDS_ESP_INCLUDE}
    ${PROTOBUF_C_INCLUDE_DIRS}
)
# mbedcrypto carries AES-GCM and SHA-256.
target_link_libraries(proto_sim PUBLIC ${PROTOBUF_C_LIBRARIES} mbedcrypto)
target_link_directories(proto_sim PUBLIC ${PROTOBUF_C_LIBRARY_DIRS})

enable_testing()
include(GoogleTest)

function(add_scenario name)
    add_executable(${name} scenarios/${name}.cpp)
    target_link_libraries(${name} PRIVATE proto_sim GTest::gtest GTest::gtest_main)
    gtest_discover_tests(${name})
endfunction()

# Schema-drift gates (review P2: a gate that cannot run says so -- CTest shows
# it as Skipped, never Passed).
#   stub_pair_hub_vs_node        the two COMMITTED stub sets are identical; no
#                                compiler needed, so it always runs
#   schema_drift_hub_vs_esphome  the node's blinds.proto regenerates the hub's
#   schema_drift_hub_vs_node     ... and the node's committed stubs (needs the
#                                protoc-c that generated them; Skipped otherwise)
set(ESPHOME_STUB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/blindsproto)
set(HUB_PROTO_DIR    ${BLINDS_ESP_ROOT}/proto)
set(NODE_STUB_C_DIR  ${BLINDS_ESP_ROOT}/components/blinds/src)
set(NODE_STUB_H_DIR  ${BLINDS_ESP_ROOT}/components/blinds/include)
if(NOT NODE_TREE_FOUND)
    add_test(NAME node_tree_present
             COMMAND ${CMAKE_COMMAND} -E echo
                     "SKIPPED: BlindsESP node tree not found; no cross-repo gate can run")
    set_tests_properties(node_tree_present PROPERTIES SKIP_REGULAR_EXPRESSION "SKIPPED:")
else()
    add_test(NAME stub_pair_hub_vs_node
             COMMAND ${CMAKE_COMMAND}
                     "-DPAIRS=${ESPHOME_STUB_DIR}/blinds.pb-c.c|${NODE_STUB_C_DIR}/blinds.pb-c.c;${ESPHOME_STUB_DIR}/blinds.pb-c.h|${NODE_STUB_H_DIR}/blinds.pb-c.h"
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_files_equal.cmake)
    set_tests_properties(stub_pair_hub_vs_node PROPERTIES LABELS "schema_drift")

    find_program(PROTOC_C_EXECUTABLE protoc-c)
    if(NOT PROTOC_C_EXECUTABLE)
        add_test(NAME schema_drift_protoc_missing
                 COMMAND ${CMAKE_COMMAND} -E echo
                         "SKIPPED: protoc-c not found; the regenerate-and-compare gates did not run")
        set_tests_properties(schema_drift_protoc_missing PROPERTIES
            SKIP_REGULAR_EXPRESSION "SKIPPED:" LABELS "schema_drift")
    else()
        # The hub-authoritative .proto must regenerate stubs identical to the
        # committed ones on both sides. Catches "edited the proto but forgot to
        # regenerate" and semantic drift, whatever the formatting. Drift is not
        # a build error: mismatched stubs compile and link and fail on the air.
        add_test(NAME schema_drift_hub_vs_esphome
                 COMMAND ${CMAKE_COMMAND}
                         -DPROTOC_C=${PROTOC_C_EXECUTABLE}
                         -DPROTO_DIR=${HUB_PROTO_DIR}
                         -DCOMPARE_AGAINST=${ESPHOME_STUB_DIR}
                         -DOUT_DIR=${CMAKE_BINARY_DIR}/stub_regen_hub
                         -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_stub_drift.cmake)
        add_test(NAME schema_drift_hub_vs_node
                 COMMAND ${CMAKE_COMMAND}
                         -DPROTOC_C=${PROTOC_C_EXECUTABLE}
                         -DPROTO_DIR=${HUB_PROTO_DIR}
                         -DCOMPARE_C_AGAINST=${NODE_STUB_C_DIR}
                         -DCOMPARE_H_AGAINST=${NODE_STUB_H_DIR}
                         -DOUT_DIR=${CMAKE_BINARY_DIR}/stub_regen_node
                         -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_stub_drift.cmake)
        set_tests_properties(schema_drift_hub_vs_esphome schema_drift_hub_vs_node PROPERTIES
            LABELS "schema_drift" SKIP_REGULAR_EXPRESSION "SKIPPED:")
    endif()
endif()


add_scenario(auto_mode_proto_test)   # P0: automatic-mode schema + frame budget

# ----------------------------------------------------------------------------
# Shared, dependency-free timing/geometry headers (docs/test-plan.md section 2,
# layer L0/L1). These compile with nothing but <stdint.h>, so they are tested
# here rather than on a roof, and both firmware images include the same file.
# ----------------------------------------------------------------------------
set(SHARED_HDR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_client)

function(add_header_test name)
    add_executable(${name} scenarios/${name}.cpp)
    target_include_directories(${name} PRIVATE ${SHARED_HDR_DIR} ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(${name} PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(${name})
endfunction()
# Tests of NODE-ONLY policy headers (review D5: the hub firmware includes none of
# them): compiled against the node tree, so they need it -- without it they are
# missing like every other node-side target (and CI fails at configure).
# Hub headers the test also uses come from SHARED_HDR_DIR, after the node's.
function(add_node_header_test name)
    if(NOT NODE_TREE_FOUND)
        return()
    endif()
    add_executable(${name} scenarios/${name}.cpp)
    target_include_directories(${name} PRIVATE ${BLINDS_ESP_INCLUDE} ${SHARED_HDR_DIR} ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(${name} PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(${name})
endfunction()

add_header_test(lora_timing_test)
add_header_test(timed_grid_test)
add_header_test(mode_a_geometry_test)
add_header_test(timed_mode_policy_test)
add_header_test(class_a_windows_test)
add_header_test(mode_a_reliability_test)
add_header_test(mac_funnel_test)
add_node_header_test(mac_sublayers_test)
add_node_header_test(phase_tracker_test)
add_node_header_test(grid_state_test)
add_header_test(air_channel_test)
add_header_test(tx_queue_test)
add_node_header_test(ack_cache_test)
add_header_test(mixed_mode_test)
add_node_header_test(mode_test_policy_test)
add_header_test(pending_data_test)
add_header_test(single_shot_ack_wait_test)
add_header_test(delivery_policy_test)
add_node_header_test(mode_b_supervisor_test)
add_node_header_test(group_plan_test)
add_node_header_test(group_positions_test)
add_header_test(sleep_model_test)
add_header_test(session_diag_test)
add_header_test(uplink_demux_test)
target_include_directories(uplink_demux_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/shims)   # esphome/components/lora_client/MacWire.h

# ----------------------------------------------------------------------------
# Phase 3: compile the REAL production lora_client.cpp against host shims.
# The library produced here exposes esphome::lora_tracker::LORAListener as
# defined in the production headers — no parallel implementation.
# ----------------------------------------------------------------------------
set(LORA_CLIENT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_client)
set(SHIM_DIR        ${CMAKE_CURRENT_SOURCE_DIR}/shims)
set(NODE_SHIM_DIR   ${CMAKE_CURRENT_SOURCE_DIR}/shims_node)

# PSA Crypto headers ship with libmbedtls-dev on Ubuntu; mbedcrypto already
# linked via proto_sim.
add_library(real_lora_client STATIC
    ${LORA_CLIENT_DIR}/lora_client.cpp
    ${LORA_CLIENT_DIR}/lora_client_bench.cpp      # stage 5: the bench streams (ModeTest, drift, MAC ping)
    ${LORA_CLIENT_DIR}/lora_client_delivery.cpp   # stage 5: the MAC delivery service
    ${LORA_CLIENT_DIR}/lora_client_session.cpp    # stage 5: receive pipeline, MAC-1/MAC-2 session, v1 framing
    ${LORA_CLIENT_DIR}/lora_client_timing.cpp     # stage 5: per-node link timing and grid publication
    # MAC-2 (stage S2): keys, KDF, Encrypt-then-CMAC, the session key store.
    ${LORA_CLIENT_DIR}/HubLinkSecurity.cpp
    # S8: the hub's MAC wire v1 bodies (compiled in both configurations).
    ${LORA_CLIENT_DIR}/HubWire.cpp
    ${LORA_CLIENT_DIR}/GroupCoordinator.cpp   # the room command: plan, seal, hand to the host
    ${LORA_CLIENT_DIR}/GroupHubHost.cpp          # the production GroupHost: member listeners + the tracker
    ${LORA_CLIENT_DIR}/lora_client_group.cpp     # a listener's side of a room command
    # The hub predicts an auto-mode node's wake with the NODE'S own scheduler,
    # vendored rather than re-implemented — see Scheduler.h's banner.
    ${LORA_CLIENT_DIR}/Scheduler.cpp
    ${SHIM_DIR}/esphome/core/component.cpp
    ${SHIM_DIR}/esphome/components/lora_tracker/lora_tracker.cpp
    ${SHIM_DIR}/esp_random.c
    # esp_timer_* — the hub paces the drift-test grid with a hardware timer
    # rather than the FreeRTOS tick, so this target needs the stubs too.
    ${SHIM_DIR}/esp_timer_stub.c
)
target_include_directories(real_lora_client
    BEFORE PUBLIC
        ${SHIM_DIR}                    # esphome/core/*, esp_bt_defs.h, esp_random.h
        ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_client  # shared timing headers
        ${LORA_CLIENT_DIR}             # the production lora_client.h + lora_client_node.h
        ${BLINDSPROTO_DIR}             # blinds.pb-c.h
        ${CMAKE_CURRENT_SOURCE_DIR}    # sim/* used by the shims
        ${PROTOBUF_C_INCLUDE_DIRS}
)
target_link_libraries(real_lora_client PUBLIC proto_sim mbedcrypto)
# Tier-1 (docs/mac-separation-implementation-plan.md): lora_client.cpp now
# sources its key from LORA_FLEET_KEY (normally lora_tracker's cg.add_define
# from YAML) rather than a bare literal. MUST match
# shims_node/sdkconfig.h's CONFIG_BLINDS_LORA_FLEET_KEY and
# sim/crypto.cpp's kKeyString exactly, or cross-encryption between this real
# hub code and the sim/node sides fails to decrypt. Test-only value, never
# the real fleet key.
target_compile_definitions(real_lora_client PRIVATE LORA_FLEET_KEY="ProtoSimTestKeyNotReal")

# Phase 3 scenario that drives the real LORAListener through the same
# SimClock/SimRadio harness the model-based tests use.
add_executable(real_lora_client_test scenarios/real_lora_client_test.cpp)
# real_lora_cover is declared below; a target name in link libraries is resolved
# at generate time, so the order here does not matter. The client tests that need
# a REAL child node (the deferred config push replays REGISTER into it) use it.
target_link_libraries(real_lora_client_test
    PRIVATE real_lora_client real_lora_cover GTest::gtest GTest::gtest_main)
gtest_discover_tests(real_lora_client_test)

add_executable(group_coordinator_test scenarios/group_coordinator_test.cpp)
target_link_libraries(group_coordinator_test
    PRIVATE real_lora_client real_lora_cover GTest::gtest GTest::gtest_main)
gtest_discover_tests(group_coordinator_test)

add_executable(group_host_test scenarios/group_host_test.cpp)
target_link_libraries(group_host_test
    PRIVATE real_lora_client real_lora_cover GTest::gtest GTest::gtest_main)
gtest_discover_tests(group_host_test)

# ----------------------------------------------------------------------------
# Phase 3 hub-cover: compile the REAL LoraCoverComponent against shims so
# the cover entity's protocol path (control() → CMD_OPERATION on the wire,
# set_response() handling CoverPosition replies) runs as production code.
# ----------------------------------------------------------------------------
set(LORACOVER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/loracover)
add_library(real_lora_cover STATIC
    ${LORACOVER_DIR}/cover/lora_cover.cpp
    ${LORACOVER_DIR}/sensor/lora_sensor.cpp   # S6: the sensor child, host-tested
)
target_include_directories(real_lora_cover
    BEFORE PUBLIC
        ${SHIM_DIR}
        ${LORACOVER_DIR}/cover         # lora_cover.h
        ${LORACOVER_DIR}/sensor        # lora_sensor.h
        ${LORA_CLIENT_DIR}              # lora_client.h, lora_client_node.h
        ${BLINDSPROTO_DIR}              # blinds.pb-c.h
        ${CMAKE_CURRENT_SOURCE_DIR}     # sim/*
        ${PROTOBUF_C_INCLUDE_DIRS}
)
target_link_libraries(real_lora_cover PUBLIC real_lora_client proto_sim)
target_compile_options(real_lora_cover PRIVATE
    -Wno-unused-parameter -Wno-sign-compare -Wno-format)

# ----------------------------------------------------------------------------
# The REAL lora_tracker.cpp, compiled at last.
#
# Until this target existed no test compiled it — the suite substituted a shim
# class wholesale. That blind spot hid two defects that only review caught: a
# msgid that wedges the link after ~1024 MAC pings, and a TimedGrid.h include
# inside #ifdef USE_OTA that breaks any ESPHome build without OTA. Neither is
# exotic; both are invisible if the file never reaches a compiler.
#
# The SX1278 driver is replaced by a recorder (shims/lora_hal_stub.cpp): this
# target is about the tracker's own logic — burst structure, per-frame TX
# policy, the grid anchor — not about modelling a radio. Timing behaviour lives
# in sim/air_channel.h, which does model it.
#
# NOTE: sendTask() is an infinite loop and is NOT run here. Tests call the
# transmit functions directly, which is where the logic under test lives.
# ----------------------------------------------------------------------------
set(LORA_TRACKER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_tracker)

# lora_client.h (and the cover headers) reach the tracker through the ESPHome
# path esphome/components/lora_tracker/lora_tracker.h. Every other target
# resolves that to the shim class in shims/; this one must resolve it to the
# production header, or the real class and the shim class both land in the
# translation unit and collide. A generated overlay, searched ahead of
# SHIM_DIR, redirects just that one path.
set(TRACKER_OVERLAY ${CMAKE_CURRENT_BINARY_DIR}/tracker_overlay)
file(MAKE_DIRECTORY ${TRACKER_OVERLAY}/esphome/components/lora_tracker)
file(WRITE ${TRACKER_OVERLAY}/esphome/components/lora_tracker/lora_tracker.h
     "#pragma once\n#include \"${LORA_TRACKER_DIR}/lora_tracker.h\"\n")

add_library(real_lora_tracker STATIC
    ${LORA_TRACKER_DIR}/lora_tracker.cpp
    ${LORA_TRACKER_DIR}/mac_mgmt.cpp     # S5: the MAC management unit
    ${SHIM_DIR}/lora_hal_stub.cpp
    ${SHIM_DIR}/esphome/core/component.cpp
    ${SHIM_DIR}/esp_random.c
    ${SHIM_DIR}/esp_timer_stub.c
)
# NODE_SHIM_DIR comes LAST of the header dirs on purpose: it carries a lora.h
# of its own (the node's driver stub), and the hub's production lora.h must
# win. Only its freertos/ and driver/ subtrees are wanted here.
target_include_directories(real_lora_tracker BEFORE PUBLIC
    ${TRACKER_OVERLAY}              # real tracker header at the ESPHome path
    ${SHIM_DIR}
    ${LORA_TRACKER_DIR}             # the production lora.h
    ${LORA_CLIENT_DIR}
    ${BLINDSPROTO_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROTOBUF_C_INCLUDE_DIRS}
    ${NODE_SHIM_DIR}                # FreeRTOS + driver/spi_master shims
)
target_link_libraries(real_lora_tracker PUBLIC proto_sim)
target_compile_options(real_lora_tracker PRIVATE
    -Wno-unused-parameter -Wno-sign-compare -Wno-format)

# ----------------------------------------------------------------------------
# The REAL SX1278 driver (lora_tracker/lora.cpp), over a recording SPI bus.
#
# One level below real_lora_tracker: that target stubs the driver entirely, so
# nothing checked what the driver puts on the bus. The FIFO fill did one SPI
# transaction PER BYTE — 153 of them for a 152 B frame, each with its own mutex
# acquisition, all of it sitting between the decision to send and the radio
# firing. Rewriting that to a burst write is only safe if something can see the
# transaction shape, which is what shims_hub/spi_stub.cpp exists for.
#
# The fake radio answers reads from a flat register file and appends FIFO
# writes to a vector. It does not model modulation, timing or IRQs — those live
# in sim/air_channel.h and in the policy headers.
# ----------------------------------------------------------------------------
set(HUB_SHIM_DIR ${CMAKE_CURRENT_SOURCE_DIR}/shims_hub)
add_library(real_lora_driver STATIC
    ${LORA_TRACKER_DIR}/lora.cpp
    ${HUB_SHIM_DIR}/spi_stub.cpp
    # esp_timer, for the TX-done wait's timeout and its completion stamp. The
    # harness owns this clock, so a test can watch the timeout fire without
    # actually waiting half a second.
    ${SHIM_DIR}/esp_timer_stub.c
)
target_include_directories(real_lora_driver BEFORE PUBLIC
    ${HUB_SHIM_DIR}                 # driver/spi_master.h, driver/gpio.h, soc/
    ${SHIM_DIR}                     # esphome/core/hal.h
    ${LORA_TRACKER_DIR}             # lora.h
    ${NODE_SHIM_DIR}                # FreeRTOS, esp_log.h, esp_attr.h
)
target_compile_options(real_lora_driver PRIVATE
    -Wno-unused-parameter -Wno-sign-compare -Wno-format)

add_executable(real_lora_driver_test scenarios/real_lora_driver_test.cpp)
target_link_libraries(real_lora_driver_test
    PRIVATE real_lora_driver GTest::gtest GTest::gtest_main)
gtest_discover_tests(real_lora_driver_test)

add_executable(real_lora_tracker_test scenarios/real_lora_tracker_test.cpp)
target_link_libraries(real_lora_tracker_test
    PRIVATE real_lora_tracker GTest::gtest GTest::gtest_main)
gtest_discover_tests(real_lora_tracker_test)

# S8 / W3: the hub side of MAC wire v1 -- HubWire, the v1 MAC-2 calls, MAC-0's
# WireBurstFrame, the node-owned shared vectors; end to end through the real
# listener.
add_executable(mac_wire_v1_test scenarios/mac_wire_v1_test.cpp)
target_link_libraries(mac_wire_v1_test
    PRIVATE real_lora_client real_lora_cover GTest::gtest GTest::gtest_main)
gtest_discover_tests(mac_wire_v1_test)
add_executable(mac_wire_v1_tracker_test scenarios/mac_wire_v1_tracker_test.cpp)
target_link_libraries(mac_wire_v1_tracker_test
    PRIVATE real_lora_tracker GTest::gtest GTest::gtest_main)
gtest_discover_tests(mac_wire_v1_tracker_test)

# ----------------------------------------------------------------------------
# S0 golden frames (docs/mac-separation-layering-plan.md): byte-exact wire
# output of every hub producer, captured before the MAC separation refactor.
# Re-record ONLY on a deliberate wire change: PROTO_SIM_GOLDEN_RECORD=1.
# ----------------------------------------------------------------------------
set(PROTO_SIM_GOLDEN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/golden)
add_executable(golden_frames_test scenarios/golden_frames_test.cpp)
target_link_libraries(golden_frames_test
    PRIVATE real_lora_client real_lora_cover GTest::gtest GTest::gtest_main)
target_compile_definitions(golden_frames_test PRIVATE
    PROTO_SIM_GOLDEN_DIR="${PROTO_SIM_GOLDEN_DIR}")
gtest_discover_tests(golden_frames_test)

# Ratcheting layering lint (tools/layer_lint.py): counts of MAC/APP boundary
# crossings may only fall, and a fall must lower tools/layer_lint_baseline.json
# in the same commit.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME layer_lint_hub
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/layer_lint.py)
    # tools/restart_soak.py parses the hub's session-diagnostics entities and
    # log lines; its self-test pins that parsing without hardware.
    add_test(NAME restart_soak_selftest
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/restart_soak.py --selftest)
endif()

add_executable(golden_tracker_frames_test scenarios/golden_tracker_frames_test.cpp)
target_link_libraries(golden_tracker_frames_test
    PRIVATE real_lora_tracker GTest::gtest GTest::gtest_main)
target_compile_definitions(golden_tracker_frames_test PRIVATE
    PROTO_SIM_GOLDEN_DIR="${PROTO_SIM_GOLDEN_DIR}")
gtest_discover_tests(golden_tracker_frames_test)

add_executable(real_lora_cover_test scenarios/real_lora_cover_test.cpp)
target_link_libraries(real_lora_cover_test
    PRIVATE real_lora_cover GTest::gtest GTest::gtest_main)
gtest_discover_tests(real_lora_cover_test)

# ----------------------------------------------------------------------------
# Phase 3 node side: compile the REAL production CmdDispatcher.cpp against
# host shims for FreeRTOS + ESP-IDF + sibling classes (MotorCtrl, SystemCtrl,
# LoraInterface). Tasks are NOT spawned; tests drive onReceiveNew() and pump
# the TX queue by hand.
# ----------------------------------------------------------------------------

# Vendored-file drift gates. The node owns these files; the hub carries copies
# under local_components/lora_client/ because the ESPHome build compiles only
# local_components/. A mismatch compiles and links on both sides and fails only
# on the air (or, for the timing headers, as a window armed at the wrong
# microsecond). The list is cmake/vendored_shared_headers.txt; review P2: a
# missing vendored copy is a configure error and a missing source a failing
# gate -- neither silently drops its gate.
set(LORA_CLIENT_VEND_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_client)
set(VENDORED_LIST ${CMAKE_CURRENT_SOURCE_DIR}/cmake/vendored_shared_headers.txt)
if(NODE_TREE_FOUND)
    file(STRINGS ${VENDORED_LIST} _vendored_lines)
    foreach(_line ${_vendored_lines})
        string(STRIP "${_line}" _line)
        if(_line STREQUAL "" OR _line MATCHES "^#")
            continue()
        endif()
        get_filename_component(_base ${_line} NAME)
        set(_src  ${BLINDS_ESP_ROOT}/${_line})
        set(_vend ${LORA_CLIENT_VEND_DIR}/${_base})
        if(NOT EXISTS ${_vend})
            message(FATAL_ERROR "vendored copy missing: ${_vend} (listed in ${VENDORED_LIST})")
        endif()
        string(REGEX REPLACE "\\.(h|cpp)$" "" _stem ${_base})
        string(TOLOWER ${_stem} _stem)
        set(_align "")
        if(_base MATCHES "\\.cpp$")
            set(_stem "${_stem}_impl")
            # QUOTED: an unquoted # starts a CMake comment.
            set(_align "-DALIGN_ON=#include")
        endif()
        if(_stem STREQUAL "framecrypto")
            set(_stem "wire_format")
        endif()
        add_test(NAME ${_stem}_drift_hub_vs_node
                 COMMAND ${CMAKE_COMMAND}
                         -DSOURCE_HEADER=${_src}
                         -DVENDORED_HEADER=${_vend}
                         "${_align}"
                         -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_header_drift.cmake)
        set_tests_properties(${_stem}_drift_hub_vs_node PROPERTIES LABELS "schema_drift")
    endforeach()
    # ...and regen_stubs.sh syncs exactly that list.
    add_test(NAME vendor_list_hub_vs_node
             COMMAND ${CMAKE_COMMAND}
                     -DREGEN_SCRIPT=${BLINDS_ESP_ROOT}/proto/regen_stubs.sh
                     -DHUB_LIST=${VENDORED_LIST}
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_vendor_list.cmake)
    set_tests_properties(vendor_list_hub_vs_node PROPERTIES LABELS "schema_drift")
endif()


# P3: the schedule arithmetic is dependency-free by design (only <stdint.h> and
# <time.h>), so it compiles directly from the production source with no shims
# and no staging — the calendar logic under test is byte-for-byte what the node
# runs.
if(EXISTS ${BLINDS_ESP_MAIN}/Scheduler.cpp)
    add_executable(scheduler_test
        scenarios/scheduler_test.cpp
        ${BLINDS_ESP_MAIN}/Scheduler.cpp)
    target_include_directories(scheduler_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(scheduler_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(scheduler_test)
endif()

# Same rule for the boot policy: BootPolicy.h is header-only and
# dependency-free precisely so the reset classification and the
# reference-move decision are covered here rather than only on hardware.
if(EXISTS ${BLINDS_ESP_MAIN}/include/BootPolicy.h)
    add_executable(boot_policy_test scenarios/boot_policy_test.cpp)
    target_include_directories(boot_policy_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(boot_policy_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(boot_policy_test)
endif()

# AutoModePolicy.h is header-only and dependency-free for the same reason
# BootPolicy.h is: the arithmetic that decides when a battery node wakes and
# whether it acts is verified here rather than on a roof.
if(EXISTS ${BLINDS_ESP_MAIN}/include/AutoModePolicy.h)
    add_executable(auto_mode_policy_test
        scenarios/auto_mode_policy_test.cpp
        ${BLINDS_ESP_MAIN}/Scheduler.cpp)
    target_include_directories(auto_mode_policy_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(auto_mode_policy_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(auto_mode_policy_test)
endif()

# MotorPolicy.h is the motor FSM's decisions, extracted so they can be tested
# without a motor. It includes common.h, which pulls esp_log.h and driver/gpio.h,
# so this one also needs the ESP-IDF shims — unlike the other policy headers.
if(EXISTS ${BLINDS_ESP_MAIN}/include/MotorPolicy.h)
    add_executable(motor_policy_test scenarios/motor_policy_test.cpp)
    target_include_directories(motor_policy_test PRIVATE
        ${BLINDS_ESP_MAIN}/include
        ${NODE_SHIM_DIR})
    target_link_libraries(motor_policy_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(motor_policy_test)
endif()

# DriftEstimator.h fits node-vs-hub clock drift from burst arrival times. The
# signal is ~28 us against ~10 us of interrupt jitter, so the fit matters more
# than the idea — hence a host test with realistic jitter injected.
if(EXISTS ${BLINDS_ESP_MAIN}/include/DriftEstimator.h)
    add_executable(drift_estimator_test scenarios/drift_estimator_test.cpp)
    target_include_directories(drift_estimator_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(drift_estimator_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(drift_estimator_test)
endif()

# SleepClockCorrection.h removes what ESP-IDF 6.0 adds to esp_timer on each light
# sleep (nominal 32 kHz period, truncated) from the node's MAC-0 timebase. The
# measured +51 ppm step between sleep on and off rests on this arithmetic.
if(EXISTS ${BLINDS_ESP_MAIN}/include/SleepClockCorrection.h)
    add_executable(sleep_clock_correction_test scenarios/sleep_clock_correction_test.cpp)
    target_include_directories(sleep_clock_correction_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(sleep_clock_correction_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(sleep_clock_correction_test)
endif()

# Mode C, MAC-0: the wake clock. WakeClockFit.h is the hub's fit (hub tree),
# BeaconTicks.h the node's tick stamp at a beacon's T0 (node tree); one test
# covers both ends of the same measurement.
if(EXISTS ${BLINDS_ESP_MAIN}/include/BeaconTicks.h)
    add_executable(wake_clock_fit_test scenarios/wake_clock_fit_test.cpp)
    target_include_directories(wake_clock_fit_test PRIVATE ${SHARED_HDR_DIR} ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(wake_clock_fit_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(wake_clock_fit_test)
endif()

# ScheduleText.h is the compact schedule format. A parser is the one place a
# typo becomes silent data loss, so it is dependency-free and tested here — the
# entity version of schedule editing could not be mistyped, and this format only
# beats it if bad input is rejected with a reason rather than half-applied.
if(EXISTS ${BLINDS_ESP_MAIN}/include/ScheduleText.h)
    add_executable(schedule_text_test scenarios/schedule_text_test.cpp)
    target_include_directories(schedule_text_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(schedule_text_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(schedule_text_test)
endif()

# OnboardingGate.h is hub-only (the node never sees it), so it is included from
# the hub's own component directory rather than the shared node headers.
add_executable(onboarding_gate_test scenarios/onboarding_gate_test.cpp)
target_include_directories(onboarding_gate_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_client)
target_link_libraries(onboarding_gate_test PRIVATE GTest::gtest GTest::gtest_main)
gtest_discover_tests(onboarding_gate_test)

# TimeSyncPolicy.h is hub-only, header-only and dependency-free.
add_executable(timesync_policy_test scenarios/timesync_policy_test.cpp)
target_include_directories(timesync_policy_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../local_components/lora_client)
target_link_libraries(timesync_policy_test PRIVATE GTest::gtest GTest::gtest_main)
gtest_discover_tests(timesync_policy_test)

# FrameCrypto.h is header-only and dependency-free (no PSA) so the AEAD wire
# format — AAD layout, IV derivation, direction bit — is pinned byte for byte
# here. Every mistake in it produces the same opaque psa_aead_decrypt: -149.
if(EXISTS ${BLINDS_ESP_MAIN}/include/FrameCrypto.h)
    add_executable(frame_crypto_test scenarios/frame_crypto_test.cpp)
    target_include_directories(frame_crypto_test PRIVATE ${BLINDS_ESP_MAIN}/include)
    target_link_libraries(frame_crypto_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(frame_crypto_test)
endif()

if(EXISTS ${BLINDS_ESP_MAIN}/CmdDispatcher.cpp)
    # Quoted-include searches the dir of the FILE doing the include first
    # (no compiler flag overrides that). We copy the production source +
    # headers we need into a staging dir, and place sibling-class shims
    # (MotorCtrl/SystemCtrl/LoraInterface/Packet/myinterrupts) at the same
    # path so `#include "MotorCtrl.h"` from CmdDispatcher.h finds the shim
    # instead of the real ESP-IDF-laden file.
    set(NODE_STAGE ${CMAKE_BINARY_DIR}/node_stage)
    file(MAKE_DIRECTORY ${NODE_STAGE})
    # The node owns the list of sources and headers a host build of the real
    # CmdDispatcher needs (test/node_dispatcher_sources.cmake), so splitting
    # CmdDispatcher.cpp into more translation units does not break this build.
    # A node tree older than that list gets the list as it was.
    set(_node_dispatcher_list ${BLINDS_ESP_ROOT}/test/node_dispatcher_sources.cmake)
    if(EXISTS ${_node_dispatcher_list})
        include(${_node_dispatcher_list})
    else()
        set(NODE_DISPATCHER_SOURCES CmdDispatcher.cpp SessionManager.cpp comm_utils.c)
        set(NODE_DISPATCHER_STAGED_HEADERS CmdDispatcher.h SessionManager.h comm_utils.h common.h
                                           Packet.h MotorPolicy.h)
        set(NODE_DISPATCHER_PLAIN_SOURCES Scheduler.cpp)
    endif()
    # Staged next to the shims: a quoted include searches the including file's
    # own directory first. (MotorPolicy.h must be staged too: it includes
    # "common.h", and an unstaged copy would pull in a second common.h.)
    set(NODE_STAGED_SOURCES "")
    foreach(_src ${NODE_DISPATCHER_SOURCES})
        configure_file(${BLINDS_ESP_MAIN}/${_src} ${NODE_STAGE}/${_src} COPYONLY)
        list(APPEND NODE_STAGED_SOURCES ${NODE_STAGE}/${_src})
    endforeach()
    foreach(_hdr ${NODE_DISPATCHER_STAGED_HEADERS})
        configure_file(${BLINDS_ESP_MAIN}/include/${_hdr} ${NODE_STAGE}/${_hdr} COPYONLY)
    endforeach()
    set(NODE_PLAIN_SOURCES "")
    foreach(_src ${NODE_DISPATCHER_PLAIN_SOURCES})
        list(APPEND NODE_PLAIN_SOURCES ${BLINDS_ESP_MAIN}/${_src})
    endforeach()
    # S3 (node 449b673): SessionManager.h includes the MAC-1 Sequencer.h, quoted --
    # so it must sit next to it in the stage.
    configure_file(${BLINDS_ESP_MAIN}/include/Sequencer.h ${NODE_STAGE}/Sequencer.h COPYONLY)
    # Drop the sibling shims into the same staging directory.
    foreach(shim MotorCtrl.h SystemCtrl.h LoraInterface.h myinterrupts.h)
        configure_file(${NODE_SHIM_DIR}/${shim} ${NODE_STAGE}/${shim} COPYONLY)
    endforeach()

    add_library(real_cmd_dispatcher STATIC
        ${NODE_STAGED_SOURCES}
        ${NODE_PLAIN_SOURCES}
        ${NODE_SHIM_DIR}/esp_idf_stubs.c
        ${NODE_SHIM_DIR}/host_clock.c
        ${NODE_SHIM_DIR}/extern_stubs.cpp
    )
    target_include_directories(real_cmd_dispatcher
        BEFORE PUBLIC
            ${NODE_STAGE}                 # CmdDispatcher.h + sibling shims
            ${NODE_SHIM_DIR}              # FreeRTOS, ESP-IDF
            ${BLINDS_ESP_MAIN}/include    # Scheduler.h (dependency-free)
            ${BLINDSPROTO_DIR}            # blinds.pb-c.h
            ${PROTOBUF_C_INCLUDE_DIRS}
    )
    target_link_libraries(real_cmd_dispatcher PUBLIC ${PROTOBUF_C_LIBRARIES} mbedcrypto)
    target_compile_options(real_cmd_dispatcher PRIVATE
        -Wno-sign-compare -Wno-format -Wno-unused-function -Wno-unused-variable
        -Wno-unused-but-set-variable -Wno-format-extra-args -Wno-unused-parameter)

    # SessionManager is deliberately constructible on its own — no motor, no
    # radio, no mutexes — so its tests link only the class and the NVS shim.
    add_executable(session_manager_test
        scenarios/session_manager_test.cpp
        ${NODE_STAGE}/SessionManager.cpp
        ${NODE_SHIM_DIR}/esp_idf_stubs.c
        ${NODE_SHIM_DIR}/host_clock.c
    )
    target_include_directories(session_manager_test
        BEFORE PRIVATE ${NODE_STAGE} ${NODE_SHIM_DIR})
    target_link_libraries(session_manager_test PRIVATE GTest::gtest GTest::gtest_main)
    gtest_discover_tests(session_manager_test)

    # host_clock.c is listed on the EXECUTABLE, not only on the static library
    # it also belongs to. A definition of time()/gettimeofday() inside an
    # archive is never pulled in: the linker already has libc's, so the archive
    # member resolves nothing and is skipped. Naming the source here puts the
    # object in the link unconditionally, which is what makes the interposition
    # actually happen.
    add_executable(real_cmd_dispatcher_test
        scenarios/real_cmd_dispatcher_test.cpp
        ${NODE_SHIM_DIR}/host_clock.c)
    target_link_libraries(real_cmd_dispatcher_test
        PRIVATE real_cmd_dispatcher proto_sim GTest::gtest GTest::gtest_main)
    gtest_discover_tests(real_cmd_dispatcher_test)

    # Tier 3 (docs/mac-separation-implementation-plan.md section 2(b)):
    # comm_utils.c's Encrypt-then-CMAC primitives (CMAC compute/verify,
    # CTR), exercised directly against the real production C file rather
    # than through CmdDispatcher's call sites.
    add_executable(comm_utils_tier3_test
        scenarios/comm_utils_tier3_test.cpp
        ${NODE_SHIM_DIR}/host_clock.c)
    target_link_libraries(comm_utils_tier3_test
        PRIVATE real_cmd_dispatcher proto_sim GTest::gtest GTest::gtest_main)
    gtest_discover_tests(comm_utils_tier3_test)
    # ------------------------------------------------------------------
    # THE SEAM: the real hub and the real node in one process.
    #
    # Nothing linked both before. real_lora_client_test links one side,
    # real_cmd_dispatcher_test the other, and the end-to-end scenarios drive
    # hand-written mirrors in sim/hub_model.cpp and sim/node_model.cpp. Every
    # defect found by the third design review lived in that gap, and each was
    # guarded by a test that restated ONE side's own arithmetic: the hub's RX1
    # aim asserted against the expression send_into_rx1_ evaluates, a placed
    # frame asserted against nextClearT0ForSlotUs. Those pass while the frame
    # lands in the wrong millisecond, because the missing conversion is missing
    # from the assertion too.
    #
    # A second compilation of the node rather than a link against
    # real_cmd_dispatcher: that archive owns its own esp_timer and esp_random,
    # and so does the hub's. The strong duplicates are exactly esp_random,
    # esp_timer_* and proto_sim_timer_reset, plus sched::* (Scheduler.cpp is
    # vendored both sides and differs only by its banner — scheduler_drift_hub_vs_node
    # gates that, so taking the hub's copy here is safe). The node's copy is
    # compiled with PROTO_SIM_EXTERNAL_ESP_TIMER so the HUB's settable clock
    # serves both halves; a seam test where each side reads its own clock could
    # not assert anything about arrival versus window, which is its whole point.
    add_library(real_cmd_dispatcher_seam STATIC
        ${NODE_STAGED_SOURCES}
        ${NODE_SHIM_DIR}/esp_idf_stubs.c
        ${NODE_SHIM_DIR}/extern_stubs.cpp
    )
    target_compile_definitions(real_cmd_dispatcher_seam PRIVATE PROTO_SIM_EXTERNAL_ESP_TIMER)
    target_include_directories(real_cmd_dispatcher_seam
        BEFORE PUBLIC
            ${NODE_STAGE}
            ${NODE_SHIM_DIR}
            ${BLINDS_ESP_MAIN}/include
            ${BLINDSPROTO_DIR}
            ${PROTOBUF_C_INCLUDE_DIRS}
    )
    target_link_libraries(real_cmd_dispatcher_seam PUBLIC ${PROTOBUF_C_LIBRARIES} mbedcrypto)
    target_compile_options(real_cmd_dispatcher_seam PRIVATE
        -Wno-sign-compare -Wno-format -Wno-unused-function -Wno-unused-variable
        -Wno-unused-but-set-variable -Wno-format-extra-args -Wno-unused-parameter)

    # host_clock.c on the EXECUTABLE for the interposition reason above.
    add_executable(seam_test
        scenarios/seam_test.cpp
        ${NODE_SHIM_DIR}/host_clock.c)
    # Node includes come FIRST so the node's sources see their own shims; the
    # hub side is already compiled into its archive.
    target_include_directories(seam_test BEFORE PRIVATE ${NODE_STAGE} ${NODE_SHIM_DIR})
    target_link_libraries(seam_test
        PRIVATE real_cmd_dispatcher_seam real_lora_client proto_sim
                GTest::gtest GTest::gtest_main)
    gtest_discover_tests(seam_test)

    # Hand-kept mirrors that no drift gate sees (review P2.5 / P3): HubFrames.h
    # vs NodeFrames.h, HubWire kRoutes vs PortMap.h, PortTable.h vs MacWirePdu.h.
    add_executable(mirror_tables_test scenarios/mirror_tables_test.cpp)
    # Node includes FIRST: the hub shims forward <MacWire.h> etc., which must
    # resolve to the same file the node headers include (one #pragma once).
    target_include_directories(mirror_tables_test BEFORE PRIVATE ${BLINDS_ESP_INCLUDE})
    target_link_libraries(mirror_tables_test
        PRIVATE real_lora_client proto_sim GTest::gtest GTest::gtest_main)
    gtest_discover_tests(mirror_tables_test)

    # ------------------------------------------------------------------
    # END TO END. The seam test asserts GEOMETRY — does the hub's frame land
    # in the node's window. This one asserts CONVERSATIONS: login to session,
    # command to ack, a lost ack recovered, a superseded command, a schedule
    # push confirmed. Same two static libraries, same clock, same air.
    #
    # It exists because every end-to-end scenario before it drove hand-written
    # mirrors (sim/hub_model.cpp, sim/node_model.cpp) that agree with each other
    # by construction. Nothing asserted that the REAL hub and the REAL node can
    # hold a conversation, and the node's whole uplink path — processTxCommand,
    # where every frame it sends is built — was unreachable from the harness
    # until its body was split out of the task loop.
    #
    # No ESPHome entity, no Home Assistant: the hub is driven through the same
    # API its automations call, and what is asserted is protocol state.
    add_executable(e2e_test
        scenarios/e2e_test.cpp
        ${NODE_SHIM_DIR}/host_clock.c)
    target_include_directories(e2e_test BEFORE PRIVATE ${NODE_STAGE} ${NODE_SHIM_DIR})
    target_link_libraries(e2e_test
        PRIVATE real_cmd_dispatcher_seam real_lora_client proto_sim
                GTest::gtest GTest::gtest_main)
    gtest_discover_tests(e2e_test)

    # ------------------------------------------------------------------
    # §11b's LAST STRUCTURAL GAP: LoraInterface.cpp compiled at all.
    #
    # Every other node target shims LoraInterface.h wholesale, which is why
    # that file has never been compiled by the harness — and why two defects
    # this year were invisible: the uplink-aim call site went in untested, and a
    # log line inside the aimed critical path was caught by reading the diff
    # rather than by any test. Every fix in it was made blind.
    #
    # This target uses the REAL header and the REAL driver header
    # (components/lora/include/lora.h), with the driver IMPLEMENTATION replaced
    # by a recorder — the same arrangement real_lora_tracker has had on the hub
    # side since it landed. Using the real driver header rather than a
    # paraphrase is the point: a signature that drifts is a build error here
    # instead of a surprise on the roof.
    #
    # CmdDispatcher.cpp is RECOMPILED rather than linked from
    # real_cmd_dispatcher, because that archive was built against the
    # LoraInterface SHIM. Linking the two would put two different layouts of
    # the same class in one binary. Same reason real_cmd_dispatcher_seam
    # recompiles it.
    set(IFACE_STAGE ${CMAKE_BINARY_DIR}/iface_stage)
    file(MAKE_DIRECTORY ${IFACE_STAGE})
    # frtosTasks.cpp joins them as of T-1's last increment. It is the whole
    # interrupt path — the DIO0 handler that pairs TxDone with lastTxLen(), and
    # the DIO1 RX_TIMEOUT branch that is the only source of noteMarkMissed() and
    # therefore of demotion — and no test in either repository had ever compiled
    # it, let alone run it. Two real defects were fixed blind in there.
    set(IFACE_STAGED_SOURCES "")
    foreach(f ${NODE_DISPATCHER_SOURCES} LoraInterface.cpp frtosTasks.cpp)
        configure_file(${BLINDS_ESP_MAIN}/${f} ${IFACE_STAGE}/${f} COPYONLY)
        list(APPEND IFACE_STAGED_SOURCES ${IFACE_STAGE}/${f})
    endforeach()
    foreach(h ${NODE_DISPATCHER_STAGED_HEADERS} LoraInterface.h myinterrupts.h frtosTasks.h)
        configure_file(${BLINDS_ESP_MAIN}/include/${h} ${IFACE_STAGE}/${h} COPYONLY)
    endforeach()
    # Only the siblings that are genuinely not under test here.
    foreach(shim MotorCtrl.h SystemCtrl.h)
        configure_file(${NODE_SHIM_DIR}/${shim} ${IFACE_STAGE}/${shim} COPYONLY)
    endforeach()

    add_library(real_lora_interface STATIC
        ${IFACE_STAGED_SOURCES}
        ${NODE_PLAIN_SOURCES}
        ${NODE_SHIM_DIR}/lora_hal_stub_node.cpp
        ${NODE_SHIM_DIR}/adc_stub.c
        ${NODE_SHIM_DIR}/esp_idf_stubs.c
        ${NODE_SHIM_DIR}/host_clock.c
        ${NODE_SHIM_DIR}/extern_stubs.cpp
        # The generated stubs, compiled INTO this target rather than taken from
        # proto_sim: that library carries the hub's esp_timer and esp_random,
        # and linking it here would put two of each in one binary — the same
        # reason real_cmd_dispatcher_seam recompiles what it needs.
        ${BLINDSPROTO_DIR}/blinds.pb-c.c
    )
    target_include_directories(real_lora_interface
        BEFORE PUBLIC
            ${IFACE_STAGE}                      # real LoraInterface.h wins
            # BEFORE the node shims, which carry a 13-line lora.h of their own
            # (all CmdDispatcher ever needed). Here the REAL driver header has
            # to win, or the file under test sees a paraphrase of the API it
            # actually calls — which is the drift this target exists to remove.
            ${BLINDS_ESP_ROOT}/components/lora/include
            ${NODE_SHIM_DIR}                    # FreeRTOS, ESP-IDF, the recorder
            ${BLINDS_ESP_MAIN}/include
            ${BLINDSPROTO_DIR}
            ${PROTOBUF_C_INCLUDE_DIRS}
    )
    # This target has the real spawnTaskBatteryMonitor / spawnTaskMotorCurrentMonitor
    # from frtosTasks.cpp, so extern_stubs.cpp must not define them too.
    target_compile_definitions(real_lora_interface PRIVATE PROTO_SIM_HAVE_REAL_FRTOSTASKS)
    target_link_libraries(real_lora_interface PUBLIC ${PROTOBUF_C_LIBRARIES} mbedcrypto)
    target_compile_options(real_lora_interface PRIVATE
        -Wno-sign-compare -Wno-format -Wno-unused-function -Wno-unused-variable
        -Wno-unused-but-set-variable -Wno-format-extra-args -Wno-unused-parameter)

    add_executable(real_lora_interface_test
        scenarios/real_lora_interface_test.cpp
        # The interrupt path, in the same binary because it needs the same real
        # LoraInterface and the same recording HAL. See its banner: this is the
        # last of T-1.
        scenarios/frtos_tasks_test.cpp
        ${NODE_SHIM_DIR}/host_clock.c)
    target_include_directories(real_lora_interface_test BEFORE PRIVATE
        ${IFACE_STAGE}
        ${BLINDS_ESP_ROOT}/components/lora/include
        ${NODE_SHIM_DIR})
    target_link_libraries(real_lora_interface_test
        PRIVATE real_lora_interface GTest::gtest GTest::gtest_main)
    gtest_discover_tests(real_lora_interface_test)
else()
    message(STATUS "BlindsESP node source not found at ${BLINDS_ESP_MAIN} — "
                   "skipping real_cmd_dispatcher target")
endif()
