# The interrupt mask for kb-core's atomics

kb-core's read-modify-write helpers (`kb/utils/atomic_rmw.hpp`) compile to a masked sequence on cores that have no
atomic read-modify-write instructions: Armv6-M (Cortex-M0, M0+) and Armv8-M Baseline (Cortex-M23). The sequence calls
two functions that the port defines (`kb/port/stm32/irq.hpp`, `src/irq.cpp`):

```cpp
extern "C" uint32_t kb_port_irq_save(void) noexcept;     // mask interrupts, return the state to restore
extern "C" void kb_port_irq_restore(uint32_t state) noexcept;
```

- **Save** reads `PRIMASK` and then masks interrupts (`CPSID i`); it returns the `PRIMASK` it read.
- **Restore** writes that value back, so a pair inside another pair, or inside a section that already masked
  interrupts, leaves interrupts masked until the outermost restore. Pairs nest.
- **Both go through** the port's existing `sdk::IrqMask()` and `sdk::IrqRestore()` (`src/boundary/time.cpp`, CMSIS
  `__get_PRIMASK`, `__disable_irq`, `__set_PRIMASK`), the pair the port's own few-instruction sections use. There is
  one mask implementation and no new HAL or CMSIS include.
- **Single core only.** A multi-core Armv6-M part would also take a hardware spin lock; no STM32 has one, so the
  port takes none.

## Defined on every family

The STM32 families this port serves (G4, H7, F4, L4) have Cortex-M4 or M7 cores, which have the exclusive-access
instructions, so kb-core never calls the pair there. The port defines it anyway, with no `#if` on the core: the code
is the same three PRIMASK lines on every Cortex-M, it costs nothing when unreferenced (an unreferenced archive member
is not linked), and a future M0+ or M23 STM32 part links without a port change. A port that left the pair out on a
core that needs it would fail to link, naming the functions.

## Dependency

The pair is called by a kb-core that contains ADR-0039. The port's pinned copy (`third_party/kb-core.lock`) predates
it, so nothing in this repository calls the functions yet; the host tests call them directly. Re-pin to a kb-core
release that contains ADR-0039 once it is tagged ([kb-core dependency](kb-core-dependency.md)).
