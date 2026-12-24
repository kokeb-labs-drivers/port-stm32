# Fuzz target of the port's input path: received CAN frames, over FDCAN (the G4 build) and bxCAN (the F4 build). Each
# build is replayed over its seed corpus by CTest on every compiler; with KB_PORT_STM32_BUILD_FUZZERS (Clang) the
# libFuzzer executables fuzz_<name> are built too (ci-tools ru-host-quality runs them).
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Kokeb Labs
function(kb_port_stm32_fuzz name variant)
  set(_sources "${CMAKE_CURRENT_SOURCE_DIR}/fuzz_can_rx.cpp")
  add_executable(${name}_replay "${_harness}/kb_fuzz_replay_main.cpp" ${_sources})
  set(_targets ${name}_replay)
  if(KB_PORT_STM32_BUILD_FUZZERS)
    add_executable(${name} ${_sources})
    target_link_options(${name} PRIVATE -fsanitize=fuzzer)
    list(APPEND _targets ${name})
  endif()
  foreach(_target IN LISTS _targets)
    target_compile_options(${_target} PRIVATE -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wshadow -Werror)
    # The port again after its DMA model, as the tests link it: the fake and the model call back into the port.
    target_link_libraries(${_target} PRIVATE ${variant} ${variant}_dma ${variant} kb::interfaces_host)
  endforeach()
  add_test(NAME ${name}_replay COMMAND ${name}_replay "${CMAKE_CURRENT_SOURCE_DIR}/corpus/${name}")
endfunction()

kb_port_stm32_fuzz(fuzz_can_rx_fdcan kb_port_stm32_g4)
kb_port_stm32_fuzz(fuzz_can_rx_bxcan kb_port_stm32_f4)
