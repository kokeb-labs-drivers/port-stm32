# Host tests of the STM32 port (docs/testing.md): the logic and the boundary files built unchanged against the HAL
# fakes (a link seam per HAL call) in two family variants, G4-like and F4-like; the concept and *Ref proofs; one
# translation unit per public header; and compile-fail tests of misuse.
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Kokeb Labs
set(_harness "${KB_PORT_STM32_KB_CORE_DIR}/tests/harness")
set(_fakes "${CMAKE_CURRENT_SOURCE_DIR}/fakes/stm32")
# A fuzz build instruments everything below, the port and the fakes included, so the fuzzer gets coverage feedback
# and ASan and UBSan see the code under test, not only the target file.
if(KB_PORT_STM32_BUILD_FUZZERS)
  add_compile_options(-fsanitize=fuzzer-no-link,address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
list(TRANSFORM KB_PORT_STM32_LOGIC_SOURCES PREPEND "${PROJECT_SOURCE_DIR}/" OUTPUT_VARIABLE _logic)
list(TRANSFORM KB_PORT_STM32_BOUNDARY_SOURCES PREPEND "${PROJECT_SOURCE_DIR}/" OUTPUT_VARIABLE _boundary)
set(_vectors "${PROJECT_SOURCE_DIR}/${KB_PORT_STM32_VECTOR_SOURCE}")
# The DMA boundary on host: kb-core's DMA-and-cache model behind the same sdk:: calls (dma_model/).
set(_dma_model "${CMAKE_CURRENT_SOURCE_DIR}/dma_model/dma_model.cpp")

# One variant: the fake HAL of a family and the port over it. `defines` selects the family.
function(kb_port_stm32_variant name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "DEFINES")
  add_library(${name}_hal STATIC "${_fakes}/fake_stm32_hal.cpp")
  target_include_directories(${name}_hal PUBLIC "${_fakes}" "${_fakes}/include")
  target_compile_definitions(${name}_hal PUBLIC ${ARG_DEFINES})
  # The fake runs the port's interrupt entry points as the hardware would (irq.hpp).
  target_link_libraries(${name}_hal PRIVATE kb_port_stm32_api)
  target_compile_options(${name}_hal PRIVATE -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wshadow -Wundef
                         -Werror)
  add_library(${name} STATIC ${_logic} ${_boundary} ${_vectors})
  target_compile_options(${name} PRIVATE ${KB_PORT_STM32_STRICT_FLAGS})
  target_include_directories(${name} PRIVATE "${PROJECT_SOURCE_DIR}/src")
  # The model of the DMA boundary (test code: the fakes' flags, not the strict set).
  add_library(${name}_dma STATIC "${_dma_model}")
  target_include_directories(${name}_dma PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/dma_model" PRIVATE "${PROJECT_SOURCE_DIR}/src")
  target_compile_definitions(${name}_dma PUBLIC ${ARG_DEFINES})
  target_link_libraries(${name}_dma PUBLIC kb_port_stm32_api kb::dma_host)
  target_compile_options(${name}_dma PRIVATE -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wshadow -Wundef
                         -Werror)
  # The fake HAL headers stand where the HAL's would: -isystem, like the SDK on target.
  target_include_directories(${name} SYSTEM PRIVATE "${_fakes}/include")
  target_link_libraries(${name} PUBLIC kb_port_stm32_api ${name}_hal)
  # The model is linked by the test executables after the port (it calls back into it: HandleDmaIrq); it is not a
  # dependency of the port library, so the scan build (kb_port_stm32_scan) never compiles it beside the real boundary.
  target_link_libraries(${name}_dma PRIVATE ${name})
endfunction()

kb_port_stm32_variant(kb_port_stm32_g4 DEFINES KB_PORT_STM32_G4)
# The target-only DMA boundary compiled over the fakes too (not linked: the tests link dma_model/ in its place), so the
# MISRA scan and clang-tidy see it in both family variants (channels and DMAMUX on G4, streams on F4).
list(TRANSFORM KB_PORT_STM32_DMA_BOUNDARY_SOURCES PREPEND "${PROJECT_SOURCE_DIR}/" OUTPUT_VARIABLE _dma_boundary)
function(kb_port_stm32_dma_boundary name variant)
  add_library(${name} OBJECT EXCLUDE_FROM_ALL ${_dma_boundary})
  target_compile_options(${name} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:${KB_PORT_STM32_STRICT_FLAGS}>
                         $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Wpedantic -Werror>)
  target_include_directories(${name} PRIVATE "${PROJECT_SOURCE_DIR}/src")
  target_include_directories(${name} SYSTEM PRIVATE "${_fakes}/include")
  target_link_libraries(${name} PRIVATE kb_port_stm32_api ${variant}_hal)
endfunction()
kb_port_stm32_variant(kb_port_stm32_f4 DEFINES KB_PORT_STM32_F4 KB_FAKE_STM32F4)
# What the MISRA scans build (ci-misra.yml): the port in both family variants.
kb_port_stm32_dma_boundary(kb_port_stm32_dma_boundary_g4 kb_port_stm32_g4)
kb_port_stm32_dma_boundary(kb_port_stm32_dma_boundary_f4 kb_port_stm32_f4)
add_custom_target(kb_port_stm32_scan)
add_dependencies(kb_port_stm32_scan kb_port_stm32_g4 kb_port_stm32_f4 kb_port_stm32_dma_boundary_g4
                 kb_port_stm32_dma_boundary_f4)

set(_tests test_error.cpp test_i2c.cpp test_spi.cpp test_uart.cpp test_gpio.cpp test_adc.cpp test_pwm.cpp test_can.cpp
    test_time.cpp test_log.cpp test_clock_read.cpp test_completion.cpp test_contracts.cpp test_dma.cpp test_spi_dma.cpp
    test_adc_stream.cpp test_dma_conformance.cpp test_irq.cpp test_watchdog.cpp test_timer_cut.cpp
    test_vectors.cpp test_wiring.cpp test_release.cpp)
foreach(_v IN ITEMS g4 f4)
  set(_name kb_port_stm32_tests_${_v})
  add_executable(${_name} "${_harness}/kb_test_main.cpp" ${_tests})
  target_compile_options(${_name} PRIVATE ${KB_PORT_STM32_STRICT_FLAGS})
  target_include_directories(${_name} PRIVATE "${_harness}" "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}/src")
  target_compile_definitions(${_name} PRIVATE _GLIBCXX_ASSERTIONS=1)
  target_link_libraries(${_name} PRIVATE kb_port_stm32_${_v} kb_port_stm32_${_v}_dma kb_port_stm32_${_v}
                        kb::interfaces_host)
  add_test(NAME ${_name} COMMAND ${_name})
endforeach()

# The real DMA boundary over fake registers (dma_boundary/): the same port, with the boundary linked where the
# tests above link the host model.
foreach(_v IN ITEMS g4 f4)
  set(_name kb_port_stm32_dma_boundary_tests_${_v})
  add_executable(${_name} "${_harness}/kb_test_main.cpp" dma_boundary/test_dma_boundary.cpp
                 dma_boundary/fake_dma_regs.cpp)
  target_compile_options(${_name} PRIVATE -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wshadow -Wundef -Werror)
  target_include_directories(${_name} PRIVATE "${_harness}" "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}/src")
  target_compile_definitions(${_name} PRIVATE _GLIBCXX_ASSERTIONS=1)
  target_link_libraries(${_name} PRIVATE kb_port_stm32_dma_boundary_${_v} kb_port_stm32_${_v} kb::interfaces_host)
  add_test(NAME ${_name} COMMAND ${_name})
endforeach()

# The configure-time RTOS logic (cmake/kb_port_stm32_rtos.cmake): every KB_RTOS spelling, the FreeRTOSConfig.h read.
add_test(NAME kb_port_stm32_rtos_config
         COMMAND ${CMAKE_COMMAND} "-DROOT=${PROJECT_SOURCE_DIR}" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/test_rtos.cmake")

# Each public header compiles on its own as ISO C++20 with the strict flags.
set(_headers adc adc_stream can dma error gpio i2c irq log port pwm spi spi_dma time uart version watchdog)
set(_checks "")
foreach(_h IN LISTS _headers)
  set(_check "${CMAKE_CURRENT_BINARY_DIR}/header_checks/${_h}.cpp")
  file(WRITE "${_check}.in" "// Generated: kb/port/stm32/${_h}.hpp compiles on its own.\n#include \"kb/port/stm32/${_h}.hpp\"\n")
  configure_file("${_check}.in" "${_check}" COPYONLY)
  list(APPEND _checks "${_check}")
endforeach()
add_library(kb_port_stm32_header_checks OBJECT ${_checks})
target_compile_options(kb_port_stm32_header_checks PRIVATE ${KB_PORT_STM32_STRICT_FLAGS})
target_link_libraries(kb_port_stm32_header_checks PRIVATE kb_port_stm32_api)

# Compile-fail tests: each file must fail to build, for the reason in its "EXPECT: <regex>" line.
foreach(_file IN ITEMS ref_from_wrong_contract.cpp controller_copied.cpp output_pin_as_input.cpp dma_dtcm_for_dma1.cpp
                      dma_priority_bits.cpp dma_engine_not_dma.cpp spi_frame_over_staging.cpp adc_frame_not_samples.cpp)
  set(_src "${CMAKE_CURRENT_SOURCE_DIR}/compile_fail/${_file}")
  get_filename_component(_stem "${_src}" NAME_WE)
  file(STRINGS "${_src}" _expect REGEX "EXPECT: ")
  string(REGEX REPLACE ".*EXPECT: " "" _expect "${_expect}")
  set(_target kb_port_stm32_compile_fail_${_stem})
  add_library(${_target} OBJECT EXCLUDE_FROM_ALL "${_src}")
  target_compile_options(${_target} PRIVATE ${KB_PORT_STM32_STRICT_FLAGS})
  target_link_libraries(${_target} PRIVATE kb_port_stm32_api)
  add_test(NAME ${_target} COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target ${_target})
  # One at a time: concurrent builds of one Ninja tree race on its deps log, and the failure would count as the
  # expected one not found (a spurious mutation kill).
  set_tests_properties(${_target} PROPERTIES PASS_REGULAR_EXPRESSION "${_expect}" RESOURCE_LOCK build_tree)
endforeach()

add_subdirectory(fuzz)

# The source layout (tools/check_layout.py): one source per public header, one boundary file per HAL component;
# and the checker's own test. Needs python3 with PyYAML (the preflight and the CI images have it).
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  execute_process(COMMAND "${Python3_EXECUTABLE}" -c "import yaml" RESULT_VARIABLE _kb_yaml OUTPUT_QUIET ERROR_QUIET)
endif()
if(Python3_Interpreter_FOUND AND _kb_yaml EQUAL 0)
  add_test(NAME kb_port_stm32_layout
           COMMAND "${Python3_EXECUTABLE}" -I "${PROJECT_SOURCE_DIR}/tools/check_layout.py" --root "${PROJECT_SOURCE_DIR}")
  add_test(NAME kb_port_stm32_layout_checker
           COMMAND "${Python3_EXECUTABLE}" -I "${PROJECT_SOURCE_DIR}/tools/test_check_layout.py")
else()
  message(STATUS "kb_port_stm32: python3 with PyYAML not found, the layout tests are not registered")
endif()
