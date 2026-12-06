// The interrupt-mask pair of kb-core's read-modify-write helpers (kb_port_irq_save,
// kb_port_irq_restore) over the fake PRIMASK. Test code. SPDX-License-Identifier: MIT Copyright (c)
// 2026 The port-stm32 authors
#include "kb/port/stm32/irq.hpp"
#include "support.hpp"

KB_TEST("irq mask: save masks interrupts and restore unmasks them") {
  Fresh();
  KB_CHECK_EQ(__get_PRIMASK(), 0U);
  const uint32_t state = kb_port_irq_save();
  KB_CHECK_EQ(state, 0U); // interrupts were enabled
  KB_CHECK_EQ(__get_PRIMASK(), 1U);
  kb_port_irq_restore(state);
  KB_CHECK_EQ(__get_PRIMASK(), 0U);
}

KB_TEST("irq mask: nested pairs restore the outer state, in either interrupt context") {
  Fresh();
  const uint32_t outer = kb_port_irq_save();
  const uint32_t inner = kb_port_irq_save();
  KB_CHECK_EQ(inner, 1U); // already masked: the inner restore keeps it masked
  kb_port_irq_restore(inner);
  KB_CHECK_EQ(__get_PRIMASK(), 1U);
  kb_port_irq_restore(outer);
  KB_CHECK_EQ(__get_PRIMASK(), 0U);

  __set_PRIMASK(1U); // called from a section that already masked
  const uint32_t masked = kb_port_irq_save();
  kb_port_irq_restore(masked);
  KB_CHECK_EQ(__get_PRIMASK(), 1U);
  __set_PRIMASK(0U);
}
