// Watchdog: the window arithmetic, the arm rules (refuse a second window, refuse a kick before the
// arm), the reset cause latched once per boot. Platform-free; every register access goes through
// sdk.hpp (src/boundary/iwdg.cpp). SPDX-License-Identifier: MIT Copyright (c) 2026 The port-stm32
// authors
#include "kb/port/stm32/watchdog.hpp"

// State shared with interrupts and tasks needs lock-free std::atomic (as in uart.hpp).
// misra-lint: ignore KB-CPP-012
#include <atomic>
#include <cstdint>

#include "kb/port/stm32/error.hpp"
#include "kb/utils/reset_reason.hpp"
#include "kb/utils/status.hpp"
#include "kb/utils/time.hpp"
#include "sdk.hpp"
#include "state.hpp"

namespace kb::port::stm32 {

namespace {
constexpr uint8_t kPrescalerCodes = 7U;   // IWDG_PR 0 to 6: divide by 4 to 256
constexpr uint32_t kSmallestDivider = 4U; // at code 0
constexpr uint32_t kReloadTicks = 4096U;  // the 12-bit reload holds 1 to 4096 ticks
constexpr uint64_t kMsPerSecond = 1000U;

[[nodiscard]] bool HasFlag(uint32_t flags, uint32_t flag) noexcept {
  return (flags & flag) != 0U;
}

// The reset flags, read and cleared by the first caller of the boot; every later caller gets the
// same reason.
[[nodiscard]] kb::utils::ResetReason LatchedResetCause() noexcept {
  const IrqGuard guard{};
  PortState& state = sdk::State();
  if (!state.reset_taken.load()) {
    const kb::utils::ResetReason reason = MapResetFlags(sdk::ResetFlagsTake());
    state.reset_cause.store(static_cast<uint8_t>(reason));
    state.reset_taken.store(true);
  }
  return static_cast<kb::utils::ResetReason>(state.reset_cause.load());
}

constexpr uint8_t kIdle = 0U;
constexpr uint8_t kArming = 1U;
constexpr uint8_t kArmed = 2U;
constexpr uint32_t kPrescalerShift = 16U;

// The prescaler and reload of a setting in one word, for the shared state.
[[nodiscard]] uint32_t Pack(const IwdgSetting& setting) noexcept {
  return (uint32_t{setting.prescaler} << kPrescalerShift) | setting.reload;
}
} // namespace

IwdgSetting ComputeIwdgSetting(kb::Milliseconds window, uint32_t lsi_hz) noexcept {
  IwdgSetting setting{};
  if ((window.Count() > 0U) && (lsi_hz > 0U)) {
    // ticks = window x lsi / (1000 x divider), rounded up
    const uint64_t scaled = uint64_t{window.Count()} * lsi_hz;
    for (uint8_t code = 0U; (code < kPrescalerCodes) && !setting.ok; ++code) {
      const uint64_t per_tick = kMsPerSecond * (uint64_t{kSmallestDivider} << code);
      const uint64_t ticks = (scaled + per_tick - 1U) / per_tick;
      if (ticks <= kReloadTicks) {
        setting.prescaler = code;
        setting.reload = static_cast<uint16_t>(ticks - 1U);
        setting.ok = true;
      }
    }
  }
  return setting;
}

kb::Milliseconds IwdgTimeout(const IwdgSetting& setting, uint32_t lsi_hz) noexcept {
  uint64_t ms = 0U;
  if (setting.ok && (lsi_hz > 0U)) {
    const uint64_t ticks = uint64_t{setting.reload} + 1U;
    const uint64_t divider = uint64_t{kSmallestDivider} << setting.prescaler;
    ms = ((ticks * divider * kMsPerSecond) + lsi_hz - 1U) / lsi_hz;
  }
  return kb::Milliseconds{static_cast<uint32_t>(ms)};
}

kb::utils::ResetReason MapResetFlags(uint32_t flags) noexcept {
  kb::utils::ResetReason reason = kb::utils::ResetReason::Unknown;
  if (HasFlag(flags, reset_flag::kWatchdog)) {
    reason = kb::utils::ResetReason::Watchdog;
  } else if (HasFlag(flags, reset_flag::kSoftware)) {
    reason = kb::utils::ResetReason::Software;
  } else if (HasFlag(flags, reset_flag::kPower)) {
    reason = kb::utils::ResetReason::PowerOn;
  } else if (HasFlag(flags, reset_flag::kBrownout)) {
    reason = kb::utils::ResetReason::Brownout;
  } else if (HasFlag(flags, reset_flag::kPin)) {
    reason = kb::utils::ResetReason::External;
  } else if (HasFlag(flags, reset_flag::kLowPower)) {
    reason = kb::utils::ResetReason::Other;
  } else {
    reason = kb::utils::ResetReason::Unknown;
  }
  return reason;
}

Watchdog::~Watchdog() noexcept {
  if (ready_) {
    sdk::State().iwdgs[config_.instance].owned.store(false);
  }
}

kb::Status Watchdog::EnsureReady() noexcept {
  kb::Status status = kb::Status::Ok;
  if (!ready_) {
    if ((config_.instance >= kIwdgs) || !sdk::IwdgExists(config_.instance)) {
      status = error_.Set(kb::Status::InvalidArgument, port_code::kInvalidArgument);
    } else if (sdk::State().iwdgs[config_.instance].owned.exchange(true)) {
      status = error_.Set(kb::Status::Busy, port_code::kOwned);
    } else {
      cause_ = LatchedResetCause();
      ready_ = true;
      status = error_.Clear();
    }
  }
  return status;
}

kb::Status Watchdog::startHardware(const IwdgSetting& setting) noexcept {
  IwdgEntry& entry = sdk::State().iwdgs[config_.instance];
  uint8_t expected = kIdle;
  kb::Status status = kb::Status::Busy;
  if (entry.phase.compare_exchange_strong(expected, kArming)) {
    const uint32_t code = sdk::IwdgStart(config_.instance, setting);
    status = error_.Set(MapHalStatus(code & 0xFFU), code);
    if (status == kb::Status::Ok) {
      entry.setting.store(Pack(setting));
      entry.phase.store(kArmed, std::memory_order_release);
    } else {
      entry.phase.store(kIdle);
    }
  } else if (expected == kArmed) {
    status = (entry.setting.load() == Pack(setting))
                 ? error_.Clear()
                 : error_.Set(kb::Status::AlreadyStarted, port_code::kConflict);
  } else {
    static_cast<void>(error_.Set(status, port_code::kOwned)); // another call is arming
  }
  return status;
}

kb::Status Watchdog::Arm(kb::Milliseconds window) noexcept {
  kb::Status status = EnsureReady();
  if (status == kb::Status::Ok) {
    const IwdgSetting setting = ComputeIwdgSetting(window, config_.lsi_hz);
    if (setting.ok) {
      status = startHardware(setting);
    } else {
      status = error_.Set(kb::Status::InvalidArgument, port_code::kInvalidArgument);
    }
  }
  return status;
}

void Watchdog::Kick() noexcept {
  if (Armed()) {
    sdk::IwdgReload(config_.instance);
  } else {
    static_cast<void>(refused_.fetch_add(1U, std::memory_order_relaxed));
  }
}

bool Watchdog::Armed() const noexcept {
  return ready_ &&
         (sdk::State().iwdgs[config_.instance].phase.load(std::memory_order_acquire) == kArmed);
}

DebugFreeze Watchdog::DebugFreezeState() const noexcept {
  return sdk::IwdgDebugFreeze(config_.instance);
}

} // namespace kb::port::stm32
