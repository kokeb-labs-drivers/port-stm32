// Boundary file (deviations/boundary-files.yml): the independent watchdog's registers, the RCC
// reset flags and the debug unit's freeze bit, behind sdk.hpp. The HAL's own IWDG start waits on
// HAL_GetTick(), which the port never relies on, so the start is the register sequence of the
// reference manual with a wait bounded in core cycles. Every decision is in src/watchdog.cpp.
// SPDX-License-Identifier: MIT Copyright (c) 2026 The port-stm32 authors
#include <cstdint>

#include "kb/port/stm32/error.hpp"
#include "kb/port/stm32/watchdog.hpp"
#include "sdk.hpp"
#if defined(KB_PORT_STM32_G4)
#include "stm32g4xx_hal.h"
#elif defined(KB_PORT_STM32_H7)
#include "stm32h7xx_hal.h"
#elif defined(KB_PORT_STM32_F4)
#include "stm32f4xx_hal.h"
#elif defined(KB_PORT_STM32_L4)
#include "stm32l4xx_hal.h"
#else
#error "define one of KB_PORT_STM32_G4, KB_PORT_STM32_H7, KB_PORT_STM32_F4, KB_PORT_STM32_L4"
#endif

namespace kb::port::stm32::sdk {

namespace {
constexpr uint32_t kKeyReload = 0xAAAAU; // IWDG_KR: reload the counter
constexpr uint32_t kKeyEnable = 0xCCCCU; // IWDG_KR: start the watchdog
constexpr uint32_t kKeyAccess = 0x5555U; // IWDG_KR: allow writes to PR and RLR
// The longest the PR and RLR update may take: five low-speed clock cycles of the slowest
// oscillator (17 kHz on F4) at the largest prescaler is about 90 ms. It runs once, at boot.
constexpr uint32_t kUpdateMs = 120U;
constexpr uint32_t kMsPerSecond = 1000U;

[[nodiscard]] IWDG_TypeDef* IwdgOf(uint8_t instance) noexcept {
  IWDG_TypeDef* iwdg = nullptr;
  if (instance == 1U) {
#if defined(IWDG1)
    iwdg = IWDG1;
#else
    iwdg = IWDG;
#endif
  } else if (instance == 2U) {
#if defined(IWDG2)
    iwdg = IWDG2;
#endif
  } else {
    iwdg = nullptr; // no such instance
  }
  return iwdg;
}

[[nodiscard]] bool ResetFlag(uint32_t flag) noexcept {
  return __HAL_RCC_GET_FLAG(flag) != 0U;
}

// The two watchdog flags of the family: IWDG and WWDG (STM32H7 names the first cores' instances).
[[nodiscard]] bool WatchdogReset() noexcept {
#if defined(RCC_FLAG_IWDG1RST)
  return ResetFlag(RCC_FLAG_IWDG1RST) || ResetFlag(RCC_FLAG_WWDG1RST);
#else
  return ResetFlag(RCC_FLAG_IWDGRST) || ResetFlag(RCC_FLAG_WWDGRST);
#endif
}

[[nodiscard]] bool LowPowerReset() noexcept {
#if defined(RCC_FLAG_LPWR1RST)
  return ResetFlag(RCC_FLAG_LPWR1RST) || ResetFlag(RCC_FLAG_LPWR2RST);
#else
  return ResetFlag(RCC_FLAG_LPWRRST);
#endif
}

// Parts with a power-on flag (F4, H7) tell it from a brown-out; the others set BORRSTF for both.
[[nodiscard]] uint32_t PowerFlags() noexcept {
  uint32_t flags = 0U;
#if defined(RCC_FLAG_PORRST)
  flags |= ResetFlag(RCC_FLAG_PORRST) ? reset_flag::kPower : 0U;
  flags |= ResetFlag(RCC_FLAG_BORRST) ? reset_flag::kBrownout : 0U;
#else
  flags |= ResetFlag(RCC_FLAG_BORRST) ? reset_flag::kPower : 0U;
#endif
  return flags;
}
} // namespace

bool IwdgExists(uint8_t instance) noexcept {
  return IwdgOf(instance) != nullptr;
}

uint32_t IwdgStart(uint8_t instance, const IwdgSetting& setting) noexcept {
  IWDG_TypeDef* const iwdg = IwdgOf(instance);
  uint32_t code = VendorCode(hal::kError, 0U);
  if (iwdg != nullptr) {
    // The window register (WINR) is not written: it resets to its maximum, which disables the
    // window, on F4, G4, L4 and H7, and nothing in this port enables it.
    iwdg->KR = kKeyEnable;
    iwdg->KR = kKeyAccess;
    iwdg->PR = setting.prescaler;
    iwdg->RLR = setting.reload;
    const uint32_t bound = (CoreClockHz() / kMsPerSecond) * kUpdateMs;
    const uint32_t start = Cycles();
    while (((iwdg->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) && ((Cycles() - start) < bound)) {
      // bounded: the update flags clear within a few low-speed clock cycles
    }
    if ((iwdg->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) == 0U) {
      iwdg->KR = kKeyReload;
      code = VendorCode(hal::kOk, 0U);
    } else {
      code = VendorCode(hal::kTimeout, 0U);
    }
  }
  return code;
}

void IwdgReload(uint8_t instance) noexcept {
  IWDG_TypeDef* const iwdg = IwdgOf(instance);
  if (iwdg != nullptr) {
    iwdg->KR = kKeyReload;
  }
}

DebugFreeze IwdgDebugFreeze(uint8_t instance) noexcept {
  DebugFreeze freeze = DebugFreeze::Unknown;
  uint32_t bits = 0U;
  bool known = false;
#if defined(DBGMCU_APB4FZ1_DBG_IWDG1)
  known = instance == 1U;
  bits = DBGMCU->APB4FZ1 & DBGMCU_APB4FZ1_DBG_IWDG1;
#elif defined(DBGMCU_APB1FZR1_DBG_IWDG_STOP)
  known = instance == 1U;
  bits = DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_IWDG_STOP;
#elif defined(DBGMCU_APB1_FZ_DBG_IWDG_STOP)
  known = instance == 1U;
  bits = DBGMCU->APB1FZ & DBGMCU_APB1_FZ_DBG_IWDG_STOP;
#else
  static_cast<void>(instance); // no readout on this family
#endif
  if (known) {
    freeze = (bits != 0U) ? DebugFreeze::Frozen : DebugFreeze::Runs;
  }
  return freeze;
}

uint32_t ResetFlagsTake() noexcept {
  uint32_t flags = PowerFlags();
  flags |= ResetFlag(RCC_FLAG_PINRST) ? reset_flag::kPin : 0U;
  flags |= ResetFlag(RCC_FLAG_SFTRST) ? reset_flag::kSoftware : 0U;
  flags |= WatchdogReset() ? reset_flag::kWatchdog : 0U;
  flags |= LowPowerReset() ? reset_flag::kLowPower : 0U;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  return flags;
}

} // namespace kb::port::stm32::sdk
