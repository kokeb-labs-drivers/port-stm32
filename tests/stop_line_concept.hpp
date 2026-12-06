// The kb::runtime::StopLine concept of kb-core
// (components/lib/runtime/inc/kb/runtime/stop_line.hpp), written out here because the pinned
// kb-core copy vendors the utils, rtos, dma and interfaces parts and not the runtime part
// (kb-core's `layout.py vendor`). A line that satisfies this satisfies the original: the three
// members, the same types. Remove this file when a re-pin brings kb/runtime/stop_line.hpp and
// include that instead. Test code. SPDX-License-Identifier: MIT Copyright (c) 2026 The port-stm32
// authors
#ifndef KB_PORT_STM32_TEST_STOP_LINE_CONCEPT_HPP
#define KB_PORT_STM32_TEST_STOP_LINE_CONCEPT_HPP

#include <concepts>

#include "kb/utils/result.hpp"

namespace stop_line_mirror {

template <typename L>
concept StopLine = requires(L& l, const L& cl) {
  { L::kRegisterLevel } -> std::convertible_to<bool>;
  { l.Cut() } noexcept;
  { cl.ReadBack() } noexcept -> std::same_as<kb::Result<bool>>; // true = at the safe level
};

// Stage 1 of kb::runtime::CutAll(): every line cut, in order, register-level lines only.
template <StopLine... Lines>
void CutAll(Lines&... lines) noexcept {
  static_assert((Lines::kRegisterLevel && ...), "stage 1 cuts register-level lines only");
  (lines.Cut(), ...);
}

} // namespace stop_line_mirror

#endif // KB_PORT_STM32_TEST_STOP_LINE_CONCEPT_HPP
