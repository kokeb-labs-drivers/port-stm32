# Integration: CubeMX, interrupts, RTOS and caches

## What the port owns

The port owns the HAL handles of every peripheral instance it opens (they live in its boundary files), the
interrupt vectors of those peripherals, and these HAL callbacks, which it defines (they are weak in the HAL):

| Peripheral | HAL callbacks the port defines |
| --- | --- |
| I2C | `HAL_I2C_MasterTxCpltCallback`, `HAL_I2C_MasterRxCpltCallback`, `HAL_I2C_ErrorCallback`, `HAL_I2C_AbortCpltCallback` |
| SPI | `HAL_SPI_TxCpltCallback`, `HAL_SPI_TxRxCpltCallback`, `HAL_SPI_ErrorCallback` |
| ADC | `HAL_ADC_ConvCpltCallback`, `HAL_ADC_ErrorCallback` |
| FDCAN (G4, H7) | `HAL_FDCAN_RxFifo0Callback`, `HAL_FDCAN_TxBufferCompleteCallback` |
| bxCAN (F4, L4) | `HAL_CAN_RxFifo0MsgPendingCallback`, `HAL_CAN_ErrorCallback`, `HAL_CAN_TxMailbox{0,1,2}CompleteCallback`, `HAL_CAN_TxMailbox{0,1,2}AbortCallback` |

Each callback looks up the handle in the port's table and does nothing for a handle the port does not own. The
UART, EXTI and clock interrupts do not use HAL callbacks: the port's own handlers read the registers.

With `USE_HAL_*_REGISTER_CALLBACKS` set to 1 in the HAL configuration, `HAL_*_Init` installs these same functions as
the handle's callbacks, so the port works either way.

## A CubeMX project

- **The vectors.** With `KB_PORT_STM32_VECTORS=ON` (the default) the port's vector file defines **every**
  USART/UART/LPUART, I2C event and error, SPI, ADC, FDCAN line 0 or bxCAN TX/RX0/SCE, EXTI and TIM2/TIM5 vector the
  device has, whether or not a port object uses the instance. For a peripheral CubeMX (or other code) keeps, name its
  vectors in `KB_PORT_STM32_VECTORS_EXCLUDE` (for example `-DKB_PORT_STM32_VECTORS_EXCLUDE="USART1_IRQHandler"`):
  the port does not define them, and the generated handlers stay. A vector the port serves for an instance no port
  object owns switches its NVIC line off at the first interrupt (UART, I2C, SPI, CAN, a shared ADC vector with no
  open instance), so a peripheral left enabled by other code cannot make it re-enter forever; that peripheral then
  gets no interrupts, so exclude its vectors. EXTI lines are grouped in vectors (`EXTI9_5`, `EXTI15_10`): a line no
  `InputPin` owns is cleared and not served; to serve a line of the application, exclude the vector and call
  `HandleExtiIrq()` from the application's handler for the port's lines. `KB_PORT_STM32_VECTORS=OFF` drops the whole
  file. The clock's `TIM2`/`TIM5` vector switches its NVIC line off when no `Clock` runs on that timer. A shared ADC
  vector (`ADC1_2` on G4 and L4, `ADC` on F4 and H7) with one instance the port's and another the application's must
  be excluded: the application's handler then calls `HandleAdcIrq()` for the port's instances and
  `HAL_ADC_IRQHandler()` for its own (the port switches a shared vector off only when none of its instances is open).
  A vector defined twice is a link error, never a silent override; `tools/check_vectors.cmake` checks after
  the link that every vector the port defines is its strong symbol (an excluded one is not checked).
- **Leave the port's peripherals unconfigured in CubeMX** (no init code, no NVIC entry): the port initialises them in
  `EnsureReady()`. Drop the generated callback functions listed above.
- **Drop the `HAL_*_MspInit` / `HAL_*_MspDeInit` bodies** of the port's peripherals: the port configures its pins
  itself, and an `MspDeInit` that resets pins would run on every SPI mode change (`SpiConfigure` re-initialises).
- **The HAL time base**: with FreeRTOS, CubeMX moves the HAL time base off SysTick to a TIMx (often at the lowest
  priority). That is fine for the port, whose waits never read it; but it must run whenever tasks run, because the
  HAL's own initialisation waits read it (see [How the port waits](waits.md)). Never call `EnsureReady()` inside a
  critical section or with BASEPRI raised.

## Interrupt priorities

NVIC priority numbers are the unshifted ones of `HAL_NVIC_SetPriority` (0 to 15 with 4 priority bits). Under
FreeRTOS, an interrupt that calls the RTOS must have a priority number at or above (that is, at or below in
urgency) `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`:

| Interrupt | Default | Calls the RTOS |
| --- | --- | --- |
| UART (`UartConfig::irq_priority`) | 5 | Yes (a semaphore give) |
| I2C event and error (`I2cConfig::irq_priority`) | 5 | Yes |
| SPI (`SpiBusConfig::irq_priority`) | 5 | Yes |
| ADC (`AdcConfig::irq_priority`, the instance's first channel's) | 5 | Yes |
| CAN (`CanConfig::irq_priority`) | 5 | Yes |
| EXTI (`InputConfig::irq_priority`) | 5 | Only if the application's callback does |
| Clock wrap (`ClockConfig::irq_priority`) | 1 | No (it may stay above the syscall limit) |

The defaults match `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` = 5, the value in the example's
`FreeRTOSConfig.h` and a common one. Set `KB_PORT_STM32_MIN_RTOS_IRQ_PRIORITY` (CMake) to that value: `EnsureReady()`
of `Uart`, `I2cController`, `SpiBus`, `AdcChannel` and `CanController` then refuses an `irq_priority` below it, or
above 15, with `InvalidArgument`, so no RTOS-calling interrupt can run above the syscall limit. It is 0 by default
(bare metal: no limit); the FreeRTOS example sets 5. EXTI and the clock wrap are not checked (their handlers do not
call the RTOS unless the application's EXTI callback does).

## RTOS objects and start-up order

`EnsureReady()` creates the object's `kb::rtos` mutexes and semaphores. Call it after the scheduler runs (in the
first task), never from a static constructor: an RTOS object created before the scheduler can leave BASEPRI
raised until the scheduler starts, which stops the HAL time base. The example under `EXAMPLE_RTOS=FREERTOS` does
this.

A board that must reach a device before the scheduler runs (for example a power IC checked before the clocks are
raised) sets `I2cConfig::before_scheduler` on an `I2cController` used only there. That controller creates no
`kb::rtos` object and takes no lock, its waits poll the completion flag bounded by the DWT cycle counter and the poll
cap, and its bus recovery spins instead of sleeping. One context uses it; it is `Release()`d before the scheduler
starts, and the controller the application makes afterwards (without the flag) takes the instance again. The I2C
vectors must be served (by the port's vector file, or by the application calling `HandleI2cIrq()`) and the interrupt
must be unmasked: before any RTOS call BASEPRI is 0.

## One HAL per image

By default the port fetches the STM32Cube HAL and CMSIS at pinned commits ([SOUP](soup.md)). An application whose
BSP already vendors a HAL (pinned in its own `vendor.lock`) sets `KB_PORT_STM32_HAL_TARGET` to that library target:
the port then fetches nothing and links it, so the image holds one HAL, at the BSP's version. The target must build
the HAL modules the port uses (`hal`, `hal_cortex`, `hal_rcc`, `hal_gpio`, `hal_dma`, `hal_i2c`, ... as listed in
`cmake/kb_port_stm32_hal.cmake`) and carry the device macro, `USE_HAL_DRIVER` and the HAL configuration's include
folder; the port adds `KB_PORT_STM32_<family>` and, on a dual-core H7, `CORE_CM7`.

A BSP's HAL configuration enables only the modules its board uses. A boundary file whose module is left out (an ADC
or FDCAN the board does not have) cannot compile against it: name its component in `KB_PORT_STM32_BOUNDARY_EXCLUDE`
(for example `adc;can`) and the port does not build it. That peripheral's classes are then not usable in the image;
a call to one fails at link time, never at run time.

## Caches and DMA (H7)

Interrupt-driven transfers are CPU copies: they need no cache maintenance, and caller buffers may be anywhere the CPU
can reach, D-cache on or off. DMA transfers ([DMA](dma.md)) never use a caller buffer: they go through port-owned
`kb::dma::Buffer`s the board places in a DMA region. The board's start-up owns the MPU (the D2 window: one region,
non-cacheable, shareable) and the caches; the port reads the MPU back at start and refuses a mismatch. A board's DMA
buffer sections are loaded like `.data` (a `kb::dma::Buffer` holds its data address), not NOLOAD.

The port's DMA vectors (`DMA1_Stream0_IRQHandler` ... or `DMA1_Channel1_IRQHandler` ...) dispatch to the started
`DmaStream` and disable the line of a stream the port does not own. An application that keeps a DMA vector for
itself names it in `KB_PORT_STM32_VECTORS_EXCLUDE` and calls `kb::port::stm32::HandleDmaIrq(engine, stream)` for the
port's streams.

The rules behind the DMA layer on STM32H7 (observed with an earlier implementation on STM32H7 hardware):

- DMA buffers are 32-byte aligned and sized to whole cache lines; the D-cache is cleaned before a transmit and
  invalidated before the CPU reads received data, or the buffers are in an MPU region marked non-cacheable;
- invalidating the D-cache after a CPU copy into a cacheable buffer discards the data just written, so the
  maintenance belongs to DMA buffers only;
- DMA1 and DMA2 cannot reach DTCM: no DMA buffer there;
- on the Cortex-M4 of a dual-core part, byte and half-word loads from FMC SDRAM can return wrong data (errata
  ES0445): no such buffers.

## Dual-core H7

The port supports the Cortex-M7 of the H7 parts. A dual-core part (`STM32H745xx`, `STM32H747xx`, `STM32H755xx`,
`STM32H757xx`) is built for one core per build tree, named by `KB_PORT_STM32_CORE`:

- `cm7` is the only value supported today. The port adds `CORE_CM7` (the CMSIS device header needs it) and
  `KB_PORT_STM32_CORE_CM7` itself; the application does not define either. Use `-DKB_ARM_CORE=cortex-m7f` with the
  toolchain file. The port's clock is TIM2, as on every H7. The example board is `h747_cm7`.
- `cm4` is refused at configure time, and a build with `CORE_CM4` stops at compile time: on the second core the EXTI
  pending bits are in the core-2 registers (`C2PR1`), the port's clock and tables are per core, and the peripherals
  are shared between the cores.
- A dual-core part with no `KB_PORT_STM32_CORE` is refused, and so is the variable on any other part.

An image for the Cortex-M7 does not start the Cortex-M4: the application and the option bytes decide how the second
core is booted.
