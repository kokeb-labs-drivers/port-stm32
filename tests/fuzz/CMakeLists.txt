# Fuzz target of the port's input path: received CAN frames, over FDCAN (the G4 build) and bxCAN (the F4 build). Each
# build is replayed over its seed corpus by CTest on every compiler; with KB_PORT_STM32_BUILD_FUZZERS (Clang) the
# libFuzzer executables fuzz_<name> are built too (ci-tools ru-host-quality runs them).
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Kokeb Labs
function(kb_port_stm32_fuzz name variant)
  string(REGEX REPLACE "^fuzz_" "" _stem "${name}") # fuzz_replay_<stem>: not a libFuzzer target (ci-tools)
  set(_sources "${CMAKE_CURRENT_SOURCE_DIR}/fuzz_can_rx.cpp")
  add_executable(fuzz_replay_${_stem} "${_harness}/kb_fuzz_replay_main.cpp" ${_sources})
  set(_targets fuzz_replay_${_stem})
  if(KB_PORT_STM32_BUILD_FUZZERS)
    add_executable(${name} ${_sources})
    target_link_options(${name} PRIVATE -fsanitize=fuzzer)
    list(APPEND _targets ${name})
  endif()
  foreach(_target IN LISTS _targets)
    target_compile_options(${_target} PRIVATE -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wshadow -Werror)
    # Every object of the port: the fake HAL calls the port's callbacks, and a target that uses CAN alone would not
    # pull them from the archive (GNU ld takes only what is referenced when it reads it).
    target_sources(${_target} PRIVATE $<TARGET_OBJECTS:${variant}>)
    target_link_libraries(${_target} PRIVATE ${variant} ${variant}_dma ${variant} kb::interfaces_host)
  endforeach()
  add_test(NAME fuzz_replay_${_stem} COMMAND fuzz_replay_${_stem} "${CMAKE_CURRENT_SOURCE_DIR}/corpus/${name}")
endfunction()

kb_port_stm32_fuzz(fuzz_can_rx_fdcan kb_port_stm32_g4)
kb_port_stm32_fuzz(fuzz_can_rx_bxcan kb_port_stm32_f4)
