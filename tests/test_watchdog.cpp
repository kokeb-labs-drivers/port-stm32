// Watchdog over the fake IWDG, RCC reset flags and debug unit: the window arithmetic, the arm
// rules, the refused kick before the arm, the reset cause read once, the debug-freeze readout, and
// the kb-core Watchdog contract (the host fake's scenario run on both). Test code.
// SPDX-License-Identifier: MIT Copyright (c) 2026 Kokeb Labs
#include <array>
#include <cstdint>
#include <vector>

#include "kb/interfaces/host/host.hpp"
#include "kb/interfaces/interfaces.hpp"
#include "sdk.hpp"
#include "support.hpp"

namespace {
using kb::utils::ResetReason;
namespace flag = stm::reset_flag;

constexpr uint32_t kKeyReload = 0xAAAAU;
constexpr uint32_t kKeyEnable = 0xCCCCU;
constexpr uint32_t kKeyAccess = 0x5555U;

// A new boot: the port has not read the reset flags yet (a test seam, the state is the port's).
void NewBoot() {
  stm::sdk::State().reset_taken.store(false);
  for (stm::IwdgEntry& entry : stm::sdk::State().iwdgs) {
    entry.phase.store(0U);
  }
}

const std::vector<uint32_t>& Keys() {
  return fake::IwdgKeys();
}

// The statuses the kb-core contract test checks, in its order, for any Watchdog.
template <typename Dog>
std::array<Status, 6> ContractScenario(Dog& dog) {
  std::array<Status, 6> seen{};
  seen[0] = dog.Arm(kb::Milliseconds{0U});
  seen[1] = dog.Arm(kb::Milliseconds{kb_test::Rt(40000U)});
  seen[2] = dog.Arm(kb::Milliseconds{100U});
  seen[3] = dog.Arm(kb::Milliseconds{100U});
  seen[4] = dog.Arm(kb::Milliseconds{200U});
  dog.Kick();
  seen[5] = dog.Arm(kb::Milliseconds{100U});
  return seen;
}
} // namespace

static_assert(kb::iface::Watchdog<stm::Watchdog>);
static_assert(!std::is_copy_constructible_v<stm::Watchdog>);

KB_TEST("watchdog: the setting is the smallest prescaler, rounded up, and never short") {
  stm::IwdgSetting s = stm::ComputeIwdgSetting(kb::Milliseconds{100U}, 32000U);
  KB_REQUIRE(s.ok);
  KB_CHECK_EQ(s.prescaler, 0U); // /4: 800 ticks of 125 us
  KB_CHECK_EQ(s.reload, 799U);
  s = stm::ComputeIwdgSetting(kb::Milliseconds{1U}, 32000U);
  KB_CHECK_EQ(s.reload, 7U);
  s = stm::ComputeIwdgSetting(kb::Milliseconds{1000U}, 32000U);
  KB_CHECK_EQ(s.prescaler, 1U); // 8000 ticks at /4 do not fit; /8 gives 4000
  KB_CHECK_EQ(s.reload, 3999U);
  s = stm::ComputeIwdgSetting(kb::Milliseconds{32768U}, 32000U);
  KB_CHECK(s.ok); // the longest: /256, 4096 ticks
  KB_CHECK_EQ(s.prescaler, 6U);
  KB_CHECK_EQ(s.reload, 4095U);
  KB_CHECK(!stm::ComputeIwdgSetting(kb::Milliseconds{32769U}, 32000U).ok);
  KB_CHECK(!stm::ComputeIwdgSetting(kb::Milliseconds{0U}, 32000U).ok);
  KB_CHECK(!stm::ComputeIwdgSetting(kb::Milliseconds{100U}, 0U).ok);
  // Every window gets a timeout at least as long, and less than one tick of the next prescaler up.
  for (const uint32_t lsi : {17000U, 30000U, 32000U, 47000U}) {
    for (uint32_t ms = 1U; ms <= 32000U; ms += (ms < 100U) ? 1U : 997U) {
      const stm::IwdgSetting set = stm::ComputeIwdgSetting(kb::Milliseconds{ms}, lsi);
      if (set.ok) {
        const uint32_t timeout = stm::IwdgTimeout(set, lsi).Count();
        KB_CHECK(timeout >= ms);
        KB_CHECK(timeout <= ms + 1U + (ms / 2000U) + (1024U * 1000U / lsi));
      }
    }
  }
  KB_CHECK_EQ(stm::IwdgTimeout(stm::IwdgSetting{}, 32000U).Count(), 0U);
}

KB_TEST("watchdog: reset flags map to a reason, the most specific first") {
  KB_CHECK(stm::MapResetFlags(0U) == ResetReason::Unknown);
  KB_CHECK(stm::MapResetFlags(flag::kWatchdog | flag::kPin) == ResetReason::Watchdog);
  KB_CHECK(stm::MapResetFlags(flag::kSoftware | flag::kPin) == ResetReason::Software);
  KB_CHECK(stm::MapResetFlags(flag::kPower | flag::kBrownout | flag::kPin) == ResetReason::PowerOn);
  KB_CHECK(stm::MapResetFlags(flag::kBrownout | flag::kPin) == ResetReason::Brownout);
  KB_CHECK(stm::MapResetFlags(flag::kPin) == ResetReason::External);
  KB_CHECK(stm::MapResetFlags(flag::kLowPower) == ResetReason::Other);
}

KB_TEST("watchdog: a kick before the arm is refused and writes nothing") {
  Fresh();
  NewBoot();
  stm::Watchdog dog{stm::WatchdogConfig{}};
  dog.Kick();
  KB_CHECK(Keys().empty());
  KB_CHECK_EQ(dog.RefusedKicks(), 1U);
  KB_REQUIRE(dog.EnsureReady() == Status::Ok);
  dog.Kick();
  KB_CHECK(Keys().empty());
  KB_CHECK_EQ(dog.RefusedKicks(), 2U);
  KB_CHECK(!dog.Armed());
  KB_REQUIRE(dog.Arm(kb::Milliseconds{100U}) == Status::Ok);
  KB_CHECK(dog.Armed());
  dog.Kick();
  KB_CHECK_EQ(dog.RefusedKicks(), 2U);
  const std::vector<uint32_t> expected{kKeyEnable, kKeyAccess, kKeyReload, kKeyReload};
  KB_CHECK(Keys() == expected); // started, programmed, reloaded by the arm, then the kick
}

KB_TEST("watchdog: arm programs the prescaler and reload; the same window again is Ok") {
  Fresh();
  NewBoot();
  stm::Watchdog dog{stm::WatchdogConfig{}};
  KB_CHECK_EQ(dog.Arm(kb::Milliseconds{0U}), Status::InvalidArgument);
  KB_CHECK_EQ(dog.Arm(kb::Milliseconds{32769U}), Status::InvalidArgument);
  KB_CHECK(Keys().empty()); // a refused window starts nothing
  KB_CHECK_EQ(dog.Arm(kb::Milliseconds{1000U}), Status::Ok);
  KB_CHECK_EQ(kb_fake_iwdg[1].PR, 1U);
  KB_CHECK_EQ(kb_fake_iwdg[1].RLR, 3999U);
  const size_t keys = Keys().size();
  KB_CHECK_EQ(dog.Arm(kb::Milliseconds{1000U}), Status::Ok);
  KB_CHECK_EQ(Keys().size(), keys); // nothing written again
  KB_CHECK_EQ(dog.Arm(kb::Milliseconds{500U}), Status::AlreadyStarted);
  KB_CHECK(FailedWith(dog.LastError(), Status::AlreadyStarted, stm::port_code::kConflict));
  KB_CHECK_EQ(kb_fake_iwdg[1].RLR, 3999U);
}

KB_TEST("watchdog: the update flags are waited for, within a bound") {
  Fresh();
  NewBoot();
  {
    stm::Watchdog dog{stm::WatchdogConfig{}};
    fake::IwdgBusyReads(3U);
    KB_CHECK_EQ(dog.Arm(kb::Milliseconds{100U}), Status::Ok); // busy for three reads, then clear
    KB_REQUIRE(!Keys().empty());
    KB_CHECK_EQ(Keys().back(), kKeyReload);
  }
  Fresh();
  NewBoot();
  stm::Watchdog stuck{stm::WatchdogConfig{}};
  fake::IwdgBusyReads(1000000U);
  fake::SetCycleStep(100000U); // 48 ms at 16 MHz is 768000 cycles
  KB_CHECK_EQ(stuck.Arm(kb::Milliseconds{100U}), Status::Timeout);
  KB_CHECK(!stuck.Armed());
  KB_REQUIRE(!Keys().empty());
  KB_CHECK(Keys().back() == kKeyAccess); // never reloaded: the part resets at its default window
  stuck.Kick();
  KB_CHECK_EQ(stuck.RefusedKicks(), 1U);
  fake::IwdgBusyReads(0U);
  KB_CHECK_EQ(stuck.Arm(kb::Milliseconds{100U}), Status::Ok); // a retry is allowed
  KB_CHECK(stuck.Armed());
}

KB_TEST("watchdog: the reset cause is read and cleared once, then shared") {
  Fresh();
  NewBoot();
  fake::ResetFlags(RCC_FLAG_IWDGRST | RCC_FLAG_PINRST);
  stm::Watchdog dog{stm::WatchdogConfig{}};
  KB_CHECK(dog.ResetCause() == ResetReason::Unknown); // not read before it is ready
  KB_REQUIRE(dog.EnsureReady() == Status::Ok);
  KB_CHECK(dog.ResetCause() == ResetReason::Watchdog);
  KB_CHECK_EQ(fake::Calls("RCC_ClearResetFlags"), 1U);
  KB_CHECK_EQ(kb_fake_rcc_flags, 0U);
  fake::ResetFlags(RCC_FLAG_SFTRST); // a later reset flag is not this boot's cause
  stm::WatchdogConfig second{};
  second.instance = kF4 ? 1U : 2U;
  {
    stm::Watchdog other{second};
    if (kF4) {
      KB_CHECK_EQ(other.EnsureReady(), Status::Busy); // F4 has one IWDG, and it is taken
    } else {
      KB_CHECK_EQ(other.EnsureReady(), Status::Ok);
      KB_CHECK(other.ResetCause() == ResetReason::Watchdog);
    }
  }
  KB_CHECK_EQ(fake::Calls("RCC_ClearResetFlags"), 1U);
}

KB_TEST("watchdog: each kind of reset flag gives its reason") {
  struct Row {
    uint32_t hw;
    ResetReason reason;
  };
  const std::array<Row, 5> rows{
      {{RCC_FLAG_PINRST, ResetReason::External},
       {RCC_FLAG_SFTRST, ResetReason::Software},
       {RCC_FLAG_WWDGRST, ResetReason::Watchdog},
       {RCC_FLAG_LPWRRST, ResetReason::Other},
       {RCC_FLAG_BORRST, kF4 ? ResetReason::Brownout : ResetReason::PowerOn}}};
  for (const Row& row : rows) {
    Fresh();
    NewBoot();
    fake::ResetFlags(row.hw);
    stm::Watchdog dog{stm::WatchdogConfig{}};
    KB_REQUIRE(dog.EnsureReady() == Status::Ok);
    KB_CHECK(dog.ResetCause() == row.reason);
  }
#if defined(RCC_FLAG_PORRST)
  Fresh();
  NewBoot();
  fake::ResetFlags(RCC_FLAG_PORRST | RCC_FLAG_BORRST | RCC_FLAG_PINRST);
  stm::Watchdog dog{stm::WatchdogConfig{}};
  KB_REQUIRE(dog.EnsureReady() == Status::Ok);
  KB_CHECK(dog.ResetCause() == ResetReason::PowerOn);
#endif
}

KB_TEST("watchdog: the instance is checked, claimed and given back") {
  Fresh();
  NewBoot();
  stm::WatchdogConfig bad{};
  bad.instance = 0U;
  stm::Watchdog none{bad};
  KB_CHECK_EQ(none.EnsureReady(), Status::InvalidArgument);
  KB_CHECK_EQ(none.Arm(kb::Milliseconds{100U}), Status::InvalidArgument);
  bad.instance = 9U;
  stm::Watchdog far{bad};
  KB_CHECK_EQ(far.EnsureReady(), Status::InvalidArgument);
  KB_CHECK(Keys().empty());
  {
    stm::Watchdog first{stm::WatchdogConfig{}};
    KB_REQUIRE(first.EnsureReady() == Status::Ok);
    stm::Watchdog again{stm::WatchdogConfig{}};
    KB_CHECK_EQ(again.EnsureReady(), Status::Busy);
    KB_CHECK(FailedWith(again.LastError(), Status::Busy, stm::port_code::kOwned));
  }
  stm::Watchdog later{stm::WatchdogConfig{}};
  KB_CHECK_EQ(later.EnsureReady(), Status::Ok);
#if !defined(KB_FAKE_STM32F4)
  stm::WatchdogConfig two{};
  two.instance = 2U;
  stm::Watchdog second{two};
  KB_CHECK_EQ(second.Arm(kb::Milliseconds{100U}), Status::Ok);
  KB_CHECK_EQ(kb_fake_iwdg[2].RLR, 799U);
#endif
}

KB_TEST("watchdog: what an instance was armed with outlives the object that armed it") {
  Fresh();
  NewBoot();
  {
    stm::Watchdog first{stm::WatchdogConfig{}};
    KB_REQUIRE(first.Arm(kb::Milliseconds{100U}) == Status::Ok);
  }
  stm::Watchdog second{stm::WatchdogConfig{}};
  KB_CHECK(!second.Armed()); // not ready yet
  KB_CHECK_EQ(second.Arm(kb::Milliseconds{200U}), Status::AlreadyStarted);
  KB_CHECK_EQ(kb_fake_iwdg[1].RLR, 799U); // the running window was not rewritten
  const size_t keys = Keys().size();
  KB_CHECK_EQ(second.Arm(kb::Milliseconds{100U}), Status::Ok);
  KB_CHECK_EQ(Keys().size(), keys);
  KB_CHECK(second.Armed());
  second.Kick();
  KB_CHECK_EQ(second.RefusedKicks(), 0U);
  KB_CHECK_EQ(Keys().size(), keys + 1U);
}

KB_TEST("watchdog: the debug-freeze bit is read and never written") {
  Fresh();
  stm::Watchdog dog{stm::WatchdogConfig{}};
  KB_CHECK(dog.DebugFreezeState() == stm::DebugFreeze::Runs);
  fake::DebugFreezeIwdg(true);
  KB_CHECK(dog.DebugFreezeState() == stm::DebugFreeze::Frozen);
  fake::DebugFreezeIwdg(false);
  KB_CHECK(dog.DebugFreezeState() == stm::DebugFreeze::Runs);
  stm::WatchdogConfig two{};
  two.instance = 2U;
  stm::Watchdog second{two};
  KB_CHECK(second.DebugFreezeState() == stm::DebugFreeze::Unknown); // no readout of the second
  KB_CHECK(Keys().empty());
}

KB_TEST("watchdog: the kb-core contract scenario gives the host fake's answers") {
  Fresh();
  NewBoot();
  kb::iface::host::FakeWatchdog reference{};
  stm::Watchdog dog{stm::WatchdogConfig{}};
  KB_CHECK(ContractScenario(dog) == ContractScenario(reference));
  kb::iface::WatchdogRef ref{dog};
  KB_CHECK(ref.Context() == &dog);
  ref.Kick();
  KB_CHECK_EQ(dog.RefusedKicks(), 0U);
  KB_CHECK(ref.ResetCause() == dog.ResetCause());
}

KB_TEST(
    "watchdog: the shortest window and oscillator are accepted; the timeout is not overstated") {
  KB_CHECK(stm::ComputeIwdgSetting(kb::Milliseconds{1U}, 1U).ok);
  stm::IwdgSetting s{};
  s.ok = true;
  s.prescaler = 0U; // /4
  s.reload = 999U;
  KB_CHECK_EQ(stm::IwdgTimeout(s, 32000U).Count(), 125U); // exactly 125 ms
  s.reload = 0U;
  KB_CHECK_EQ(stm::IwdgTimeout(s, 1U).Count(), 4000U);
}

KB_TEST("watchdog: with no reset flag set the cause is unknown") {
  Fresh();
  NewBoot();
  fake::ResetFlags(0U);
  stm::Watchdog dog{stm::WatchdogConfig{}};
  KB_REQUIRE(dog.EnsureReady() == Status::Ok);
  KB_CHECK(dog.ResetCause() == ResetReason::Unknown);
}
