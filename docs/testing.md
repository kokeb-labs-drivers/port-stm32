# Testing and CI

## Host tests over HAL fakes

The port's logic (`src/*.cpp`, one per public header) and its boundary files (`src/boundary/*.cpp`, one per HAL
component) are built unchanged on the host
against `tests/fakes/stm32`: one-line headers with the HAL's names (`stm32g4xx_hal.h`, `stm32f4xx_hal.h`) over one
declaration file with the register blocks, handle types and macros the boundary files use, and `fake_stm32_hal.cpp`,
which defines every HAL function they call. That is a link seam per HAL call: the tests inject any
`HAL_StatusTypeDef` and `ErrorCode` into any function (`fake::Fail`), drive a small model of each peripheral (pin
levels, I2C devices that ACK or NACK, the BUSY flag, SPI and UART bytes, ADC values, running timer counters, a
3-deep CAN FIFO with overrun, error counters and bus-off), stop `HAL_GetTick()` to prove no wait reads it, advance
the DWT counter, and re-enter the port from inside a HAL call or a time read (`fake::Hook`) to prove each lock. The
interrupt APIs (`*_IT`) call the port's HAL callbacks at once, as the interrupt would, and the UART model runs the
port's handler while a transmit interrupt is enabled; `fake::Stall` holds an area's interrupts to prove every
timeout and its stop-and-restore. Each variant has only the macros its family's HAL has (the F4 fake has no 7-bit
UART word).

The DMA boundary files (`src/boundary/dma.cpp`, `spi_dma.cpp`, `adc_stream.cpp`) are the exception:
the port's tests link `tests/dma_model/dma_model.cpp` in their place, the same `sdk::` calls over kb-core's host
DMA-and-cache model (`kb::dma::host::Machine`, `DmaEngine`, `HwRing`). kb-core's conformance suite T1 to T18 runs
against the port's real classes through the adapter rigs of `tests/dma_model/port_rig.hpp`; the result per case is in
[DMA](dma.md). The real boundary files are linked by `tests/dma_boundary`, which checks the registers and bits
each call writes and reads. The cache maintenance and MPU code of those files is Cortex-M7 only: neither host variant
compiles it, so no host test covers it.
Because each variant now builds and runs these files, `gcovr.cfg` tells gcovr to count a function that the two
families define on different lines separately.

| Test | Proves |
| --- | --- |
| `kb_port_stm32_tests_g4` | Every member of every type, every refusal and every HAL error path, over a G4-like device: I2C v2 (TIMINGR), FDCAN, ADC calibration; the `*Ref` of each contract at run time; the clock's read rule over every interleaving of its reads with the wrap interrupt (`test_clock_read.cpp`); the waits with the HAL tick stopped and with no clock at all (`test_completion.cpp`) |
| `kb_port_stm32_tests_f4` | The same tests over an F4-like device: I2C v1 (ClockSpeed), bxCAN, no ADC calibration, the SR-register UART flags |
| `test_dma_conformance.cpp` (in both variants) | kb-core's DMA conformance suite T1 to T18 on the port, in the `Maintained` (AXI) and `NonCacheable` (D2) regions; T1, T2 and T7 also with a defect in the boundary model, which they catch |
| `test_dma.cpp`, `test_spi_dma.cpp`, `test_adc_stream.cpp` | The DMA layer: B31 (a flag with nothing in flight cleared, counted, no re-entry), B32 (NVIC priority read back), B33 (conversion count against the frame, one-shot fallback), the SPI order, errors, quarantine and recovery, the ADC stream's supervision, overrun, seqlock and start rules |
| `test_release.cpp` | After `Release()` or `DisableInterrupt()` objects refuse calls, and a released input leaves a shared EXTI line alone |
| `test_vectors.cpp` | Each vector of `src/boundary/vectors.cpp` reaches the instance its name says, unowned and open (the DMA vectors are in `tests/dma_boundary`) |
| `test_wiring.cpp` | Every instance the fake devices have: its clock, NVIC lines and priority, pins and the HAL Init fields of its configuration |
| `kb_port_stm32_dma_boundary_tests_g4`, `_f4` | The real DMA, SPI-by-DMA and ADC-stream boundary over fake registers: stream or channel selection, control words, flag and clear bits, NVIC lines, data-cache maintenance and the MPU check |
| `test_watchdog.cpp` | The IWDG `Watchdog`: the window arithmetic over several oscillator frequencies, the register sequence and the bounded update wait, the kick refused before the arm, one window only, the reset cause read and cleared once and each RCC flag's reason, the debug-freeze readout, and kb-core's host `FakeWatchdog` scenario run on both |
| `test_timer_cut.cpp` | `TimerCut`: the two register writes with no HAL call, the idle-high refusal, the unlatched behaviour, the pad read-back, the `StopLine` shape (`tests/stop_line_concept.hpp` mirrors kb-core's concept until the pin vendors the runtime part) |
| `kb_port_stm32_compile_fail_*` | Misuse is a compile error: a `*Ref` of the wrong contract, a copied controller, an output pin as an input, a DTCM buffer for DMA1, a stream priority outside the implemented bits, an engine that is not DMA1/2, a driver frame above the staging buffers, an ADC frame that is not 16-bit samples |
| `kb_port_stm32_header_checks` | Each public header compiles on its own as ISO C++20 with the strict flags |
| `fuzz_replay_can_rx_*` | The fuzz target of `tests/fuzz` over its seed corpora: received CAN frames through the FIFO, the interrupt, the ring and `Receive()`, on FDCAN and on bxCAN |
| `static_assert`s in `port.hpp`, beside each type and in the tests | Each type satisfies its concepts and converts to its `*Ref`; `Cycles()` and `CompareFor()` at compile time |

```bash
cmake -S . -B build -G Ninja -DKB_PORT_STM32_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build
```

## Local pre-flight

`tools/preflight.sh` runs what CI runs, before a push: the kb-core copy check, clang-format 20, the tests with Clang
(strict flags) and GCC at -O2, ASan and UBSan, coverage at the high level's limits (lines 85 %, branches 75 %),
lizard (CCN 15, 60 lines, 6 parameters), clang-tidy 20, `misra_lint --strict`, the handbook check, the layering
check and the platform-free build. Not in the pre-flight: MC/DC (GCC 14), fuzzing, mutation testing and
`tools/arm_checks.sh`. clang-tidy's configuration is checked with `--verify-config`, and a clang-tidy
that reports a configuration error fails the step (the host job's clang-tidy 18 once rejected a key and reported
nothing). The MISRA scan runs in the ci-tools MISRA image; the firmware builds need the Arm GNU toolchain.

The firmware builds run `tools/check_vectors.cmake` after each link: every vector of the port's vector object and
every HAL callback of the port's library must be a strong symbol of the firmware, not `Default_Handler`. Checked
on the firmware before this check existed, it reports every vector as weak.

## CI

Every check is a caller of a `kokeb-labs/ci-tools` reusable workflow at `@v1`, joined by one gate
(`CI gate / gate`). No ThreadSanitizer job: no host test of this port starts a thread.

| Caller | Reusable workflow | What |
| --- | --- | --- |
| `ci-host.yml` | `ru-host-ci` | GCC and Clang builds, the tests, clang-tidy 18 and cppcheck over `inc/` and `src/`, failing on findings |
| `ci-quality.yml` | `ru-host-quality` | Coverage, sanitizers and complexity at level high, MC/DC gated at 84 % (measured 84.3 %), and libFuzzer with ASan and UBSan on `tests/fuzz` (120 s per target) |
| `ci-misra.yml` | `ru-misra` | MISRA C++:2023 and the KB-CPP20 profile, host and Cortex-M traced builds, the boundary files' records |
| `ci-cpp-lint.yml` | `ru-cpp-lint` | clang-format 20 and clang-tidy 20 |
| `ci-cross-build.yml` | `ru-cross-build` | The platform-free logic for Cortex-M0+, M4F and M7F |
| `ci-cmake-matrix.yml` | `ru-cmake-matrix` | `port_selftest.elf` compiled and linked against the pinned HAL for G4, H7, F4 and L4 (bare metal) and for G4 under FreeRTOS, each with the vector check |
| `ci-layering.yml` | `ru-layering` | HAL headers only in boundary files, the poison build of the platform-free code |
| `ci-mutation.yml` | `ru-mutation` | Mutation testing of `inc/` and `src/`, failing below an 80 % kill rate (`_config/mutation-equivalents.yml` lists the mutants that cannot change behaviour): changed lines on a pull request, everything on `main` and tags |
| `ci-sbom.yml` | own job | The SPDX 2.3 SBOM of the release assets with the vendored kb-core and the pinned HAL, CMSIS and FreeRTOS commits (`tools/sbom_vendored.py`), kept as an artifact |
| `ci-target-checks.yml` | own job | `tools/arm_checks.sh`: the G4 and H7 firmware reproduces byte for byte; size, static RAM, stack-frame and no-heap budgets of the port's objects for G4, F4, L4 and H7 (`tools/size_budgets.json`) |
| `ci-docs.yml` | `ru-mkdocs-publish` | The strict site build and its checks |
| `ci-handbook.yml` | `ru-handbook-check` | The handbook's rules for a library at level high |
| `ci-dco.yml` | `dco` | Every commit of a pull request is signed off |

## Not verified here

The port has not been run on hardware by this repository's CI: the host tests prove the logic and the HAL call
sequence against fakes, and the firmware builds prove it compiles and links against the real HAL of each family.
Behaviour on silicon (TIMINGR at the bus, the interrupt-driven transfers and their timeouts, I2C recovery of a real
stuck slave and of a BUSY flag that stays set, FDCAN and bxCAN bus-off recovery and receive bursts, ADC accuracy,
UART at high baud rates under interrupt load, the FreeRTOS example) needs a bench run per family. The earlier
implementation's hardware observations that shaped these rules are quoted where they apply (I2C, UART, SPI, clock,
integration); they were made on STM32H7 hardware, not with this port. The DMA layer has its own bench kit
(`tests/target/dma/`, built in CI) and procedure: [Bench verification](assurance/bench/README.md).
