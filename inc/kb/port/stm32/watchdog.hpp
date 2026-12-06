/**
 * @file watchdog.hpp
 * @brief `kb::port::stm32::Watchdog`: the independent watchdog (IWDG) of an STM32, which satisfies
 * `kb::iface::Watchdog`.
 *
 * | Call | What |
 * | --- | --- |
 * | `EnsureReady()` | Claims the instance and latches the reset cause (read once per boot, see
 * below) | | `Arm(window)` | Starts the IWDG with the smallest prescaler whose 12-bit reload holds
 * `window`, rounded up; once started it cannot be stopped | | `Kick()` | One write of the reload
 * key; refused (counted, nothing written) until `Arm()` has succeeded | | `ResetCause()` | Why the
 * part last reset, from the latched flags | | `DebugFreezeState()` | Whether the debug unit stops
 * the IWDG while the core is halted (read only) |
 *
 * The window is computed from `lsi_hz`, the frequency of the low-speed oscillator that clocks the
 * IWDG. The oscillator is an RC with a wide tolerance, so a window is only as exact as that
 * frequency: give the highest frequency the part's data sheet allows and the watchdog never bites
 * early; measure the real period on the bench before relying on it.
 *
 * The reset flags of the RCC are read and cleared once for the whole port (the first object to be
 * ready takes them; later objects get the same cause). Nothing else may clear them before.
 *
 * | Result of `Arm()` | Meaning |
 * | --- | --- |
 * | `Ok` | Armed, or already armed with the same hardware window |
 * | `InvalidArgument` | Window 0 or longer than the prescaler 256 and reload 4096 hold |
 * | `AlreadyStarted` | Armed with another window |
 * | `Busy` | The instance belongs to another object, or another call is arming |
 * | `Timeout` | The IWDG did not take the values in time; it runs at its reset window, so the part
 * resets unless the application arms again |
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 The port-stm32 authors
 */
#ifndef KB_PORT_STM32_WATCHDOG_HPP
#define KB_PORT_STM32_WATCHDOG_HPP

// State shared with interrupts and tasks needs lock-free std::atomic (as in uart.hpp).
// misra-lint: ignore KB-CPP-012
#include <atomic>
#include <cstdint>

#include "kb/interfaces/watchdog.hpp"
#include "kb/port/stm32/error.hpp"
#include "kb/utils/reset_reason.hpp"
#include "kb/utils/result.hpp"
#include "kb/utils/status.hpp"
#include "kb/utils/time.hpp"

namespace kb::port::stm32 {

/** @brief One IWDG. */
struct WatchdogConfig {
  uint8_t instance{1U};    ///< 1 is IWDG (IWDG1 on STM32H7); 2 is IWDG2 where the device has it.
  uint32_t lsi_hz{32000U}; ///< The low-speed oscillator frequency the window is computed for.
};

/** @brief The prescaler code (0 divides by 4, 6 by 256) and reload of a window. */
struct IwdgSetting {
  uint8_t prescaler{0U}; ///< IWDG_PR: the divider is 4 shifted left by this.
  uint16_t reload{0U};   ///< IWDG_RLR, 0 to 4095: the timeout is reload + 1 ticks.
  bool ok{false};        ///< False when the window is 0, `lsi_hz` is 0 or the window is too long.
};

/**
 * @brief The setting for `window` at `lsi_hz`: the smallest prescaler whose reload holds the window
 * rounded up to a whole tick, so the timeout is never shorter than `window` at `lsi_hz`.
 */
[[nodiscard]] IwdgSetting ComputeIwdgSetting(kb::Milliseconds window, uint32_t lsi_hz) noexcept;

/** @brief The timeout of `setting` at `lsi_hz`, in whole milliseconds rounded up. */
[[nodiscard]] kb::Milliseconds IwdgTimeout(const IwdgSetting& setting, uint32_t lsi_hz) noexcept;

/** @brief The reset flags the boundary reports: the port's own bits, one per kind of reset. */
namespace reset_flag {
inline constexpr uint32_t kPin = 1U; ///< The reset pin.
inline constexpr uint32_t kPower =
    2U; ///< Power-on, or power-on and brown-out where the part has one flag.
inline constexpr uint32_t kBrownout = 4U;  ///< Brown-out (parts with a separate power-on flag).
inline constexpr uint32_t kSoftware = 8U;  ///< A requested restart.
inline constexpr uint32_t kWatchdog = 16U; ///< The independent or the window watchdog.
inline constexpr uint32_t kLowPower = 32U; ///< An illegal low-power mode entry.
} // namespace reset_flag

/**
 * @brief The reason of a set of `reset_flag` bits. Several can be set at once (a power-on also sets
 * the pin flag on some parts): the most specific wins, in the order watchdog, software, power-on,
 * brown-out, pin, low-power; no flag is `Unknown`.
 */
[[nodiscard]] kb::utils::ResetReason MapResetFlags(uint32_t flags) noexcept;

/** @brief Whether the debug unit stops the IWDG while the core is halted. */
enum class DebugFreeze : uint8_t {
  Unknown = 0, ///< The family or instance has no readout in this port.
  Runs = 1,    ///< The IWDG keeps counting while halted: a halted core is reset.
  Frozen = 2,  ///< The IWDG stops while halted: a bench test must not rely on a reset there.
};

/** @brief One IWDG; satisfies kb::iface::Watchdog. */
class Watchdog {
public:
  /** @brief Keeps `config`. */
  explicit Watchdog(const WatchdogConfig& config) noexcept : config_(config) {}
  Watchdog(const Watchdog&) = delete;
  Watchdog& operator=(const Watchdog&) = delete;
  Watchdog(Watchdog&&) = delete;
  Watchdog& operator=(Watchdog&&) = delete;
  /** @brief Gives the instance back; a running IWDG keeps running. */
  ~Watchdog() noexcept;

  /** @brief Claims the instance and latches the reset cause. Idempotent. */
  [[nodiscard]] kb::Status EnsureReady() noexcept;
  /** @brief Starts the IWDG for `window` (calls EnsureReady() first). See the table above. */
  [[nodiscard]] kb::Status Arm(kb::Milliseconds window) noexcept;
  /** @brief Reloads the counter; never blocks. Before a successful Arm() nothing is written. */
  void Kick() noexcept;
  /** @brief The latched reset cause; `Unknown` before EnsureReady() (or Arm()) has succeeded. */
  [[nodiscard]] kb::utils::ResetReason ResetCause() const noexcept {
    return cause_;
  }
  /** @brief The debug-freeze bit of the instance, read from the debug unit (changes nothing). */
  [[nodiscard]] DebugFreeze DebugFreezeState() const noexcept;
  /** @brief True once Arm() has succeeded. */
  [[nodiscard]] bool Armed() const noexcept {
    return phase_.load(std::memory_order_acquire) == kArmed;
  }
  /** @brief The kicks Kick() refused because the IWDG was not armed. */
  [[nodiscard]] uint32_t RefusedKicks() const noexcept {
    return refused_.load(std::memory_order_relaxed);
  }
  /** @brief The last Arm() or EnsureReady() status and its vendor code in Detail(). */
  [[nodiscard]] kb::Result<void> LastError() const noexcept {
    return error_.Get();
  }

private:
  static constexpr uint8_t kIdle = 0U;
  static constexpr uint8_t kArming = 1U;
  static constexpr uint8_t kArmed = 2U;

  [[nodiscard]] kb::Status startHardware(const IwdgSetting& setting) noexcept;

  WatchdogConfig config_;
  LastErrorRecord error_;
  IwdgSetting armed_setting_{};
  kb::utils::ResetReason cause_{kb::utils::ResetReason::Unknown};
  std::atomic<uint8_t> phase_{kIdle};
  std::atomic<uint32_t> refused_{0U};
  bool ready_{false};
};

static_assert(kb::iface::Watchdog<Watchdog>, "Watchdog satisfies kb::iface::Watchdog");

} // namespace kb::port::stm32

#endif // KB_PORT_STM32_WATCHDOG_HPP
