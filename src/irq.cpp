// The interrupt-mask pair kb-core's read-modify-write helpers call on cores without atomic
// instructions (kb/utils/atomic_rmw.hpp, kb-core ADR-0039). Platform-free: PRIMASK is reached only
// through sdk::IrqMask() and sdk::IrqRestore() (src/boundary/time.cpp), the same pair the port's
// own short sections use, so the port has one mask implementation. Single-core parts only: no
// STM32 has a multi-core Armv6-M core or a hardware spin lock, so nothing else is taken here.
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The port-stm32 authors
#include <cstdint>

#include "kb/port/stm32/irq.hpp"
#include "sdk.hpp"

// The names and the C linkage are kb-core's contract; both are declared in irq.hpp.
extern "C" {

uint32_t kb_port_irq_save(void) noexcept {
  return kb::port::stm32::sdk::IrqMask();
}

void kb_port_irq_restore(uint32_t state) noexcept {
  kb::port::stm32::sdk::IrqRestore(state);
}

} // extern "C"
