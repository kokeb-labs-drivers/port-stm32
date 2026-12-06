// TimerCut over the fake timers: the register-only cut, its latch against the PwmChannel, its
// read-back of the pad, and the StopLine shape. Test code.
// SPDX-License-Identifier: MIT Copyright (c) 2026 The port-stm32 authors
#include "stop_line_concept.hpp"
#include "support.hpp"

namespace {
using kb::iface::Duty;
namespace sl = stop_line_mirror;

constexpr uint8_t kTimer = 4U;
constexpr uint8_t kChannel = 3U;
constexpr int kPortC = 2;

stm::PwmConfig Pwm() {
  stm::PwmConfig c{};
  c.timer = kTimer;
  c.channel = kChannel;
  c.pin = PinId{GpioPort::C, 8U, 2U};
  c.frequency_hz = 1000U;
  return c;
}

stm::TimerCutConfig CutOf(const stm::PwmConfig& pwm) {
  stm::TimerCutConfig c{};
  c.timer = pwm.timer;
  c.channel = pwm.channel;
  c.pin = pwm.pin;
  return c;
}

// The channel's compare register in the fake (CCR[0] is channel 1).
volatile uint32_t& Compare() {
  return kb_fake_tim[kTimer].CCR[kChannel - 1U];
}
} // namespace

static_assert(sl::StopLine<stm::TimerCut>);
static_assert(stm::TimerCut::kRegisterLevel);
static_assert(!sl::StopLine<stm::OutputPin>);
static_assert(!std::is_copy_constructible_v<stm::TimerCut>);

KB_TEST("timer cut: refuses what the device lacks and a timer no PwmChannel runs") {
  Fresh();
  stm::TimerCut early{CutOf(Pwm())};
  KB_CHECK_EQ(early.EnsureReady(), Status::NotReady); // nothing has started the timer
  KB_CHECK(!early.ReadBack().IsOk());
  KB_CHECK_EQ(early.ReadBack().Error(), Status::NotReady);
  stm::PwmChannel pwm{Pwm()};
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok);
  const auto refused = [](stm::TimerCutConfig c) {
    stm::TimerCut cut{c};
    return cut.EnsureReady() == Status::InvalidArgument;
  };
  stm::TimerCutConfig c = CutOf(Pwm());
  c.timer = 6U; // a basic timer: no channels
  KB_CHECK(refused(c));
  c = CutOf(Pwm());
  c.channel = 0U;
  KB_CHECK(refused(c));
  c = CutOf(Pwm());
  c.channel = 5U;
  KB_CHECK(refused(c));
  c = CutOf(Pwm());
  c.pin = PinId{};
  KB_CHECK(refused(c));
  KB_CHECK_EQ(early.EnsureReady(), Status::Ok); // the timer runs now
  KB_CHECK_EQ(early.EnsureReady(), Status::Ok);
}

KB_TEST("timer cut: before it is ready it writes nothing") {
  Fresh();
  stm::PwmChannel pwm{Pwm()};
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok);
  KB_REQUIRE(pwm.SetDuty(Duty{2500U}) == Status::Ok);
  KB_REQUIRE(pwm.Enable(true) == Status::Ok);
  const uint32_t duty = Compare();
  KB_CHECK(duty != 0U);
  stm::TimerCut cut{CutOf(Pwm())}; // EnsureReady() not called
  cut.Cut();
  KB_CHECK_EQ(Compare(), duty);
  KB_CHECK(!cut.IsCut());
}

KB_TEST("timer cut: two register writes, no HAL call, the output low at once") {
  Fresh();
  stm::PwmChannel pwm{Pwm()};
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok);
  KB_REQUIRE(pwm.SetDuty(Duty{2500U}) == Status::Ok);
  KB_REQUIRE(pwm.Enable(true) == Status::Ok);
  stm::TimerCut cut{CutOf(Pwm())};
  KB_REQUIRE(cut.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(Compare(), stm::PwmChannel::CompareFor(Duty{2500U}, pwm.Reload()));
  kb_fake_tim[kTimer].EGR = 0U;
  const uint32_t calls = fake::TotalCalls();
  cut.Cut();
  KB_CHECK_EQ(fake::TotalCalls(), calls); // no HAL function, no counted access
  KB_CHECK_EQ(Compare(), 0U);
  KB_CHECK_EQ(kb_fake_tim[kTimer].EGR, TIM_EGR_UG); // the compare is taken now
  KB_CHECK(cut.IsCut());
  cut.Cut(); // again: the same
  KB_CHECK_EQ(Compare(), 0U);
  cut.Rearm();
}

KB_TEST("timer cut: the cut is latched against the channel's own writes until Rearm") {
  Fresh();
  stm::PwmConfig config = Pwm();
  config.idle_high = true; // disabled it would sit high: the cut still holds it low
  stm::PwmChannel pwm{config};
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok);
  KB_REQUIRE(pwm.SetDuty(Duty{5000U}) == Status::Ok);
  KB_REQUIRE(pwm.Enable(true) == Status::Ok);
  stm::TimerCut cut{CutOf(config)};
  KB_REQUIRE(cut.EnsureReady() == Status::Ok);
  cut.Cut();
  KB_CHECK_EQ(pwm.SetDuty(Duty{7500U}), Status::Busy);
  KB_CHECK(FailedWith(pwm.LastError(), Status::Busy, stm::port_code::kCut));
  KB_CHECK_EQ(Compare(), 0U);
  KB_CHECK_EQ(pwm.Enable(true), Status::Busy);
  KB_CHECK_EQ(pwm.Enable(false), Status::Busy); // idle high is not written either
  KB_CHECK_EQ(Compare(), 0U);
  KB_CHECK_EQ(pwm.SetFrequencyHz(2000U), Status::Ok); // the period changes, the output stays low
  KB_CHECK_EQ(Compare(), 0U);
  cut.Rearm();
  KB_CHECK(!cut.IsCut());
  KB_CHECK_EQ(Compare(), 0U); // nothing drives it until the owner does
  KB_CHECK_EQ(pwm.Enable(true), Status::Ok);
  KB_CHECK_EQ(Compare(), stm::PwmChannel::CompareFor(Duty{7500U}, pwm.Reload()));
}

KB_TEST("timer cut: a channel opened again after a cut starts low and says so on the first duty") {
  Fresh();
  stm::TimerCut cut{CutOf(Pwm())};
  {
    stm::PwmChannel first{Pwm()};
    KB_REQUIRE(first.EnsureReady() == Status::Ok);
    KB_REQUIRE(cut.EnsureReady() == Status::Ok);
    cut.Cut();
  }
  stm::PwmChannel second{Pwm()};
  KB_REQUIRE(second.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(Compare(), 0U);
  KB_CHECK_EQ(second.SetDuty(Duty{5000U}), Status::Busy);
  cut.Rearm();
  KB_CHECK_EQ(second.SetDuty(Duty{5000U}), Status::Ok);
}

KB_TEST("timer cut: the read-back is the pad, so a stuck output shows") {
  Fresh();
  stm::PwmChannel pwm{Pwm()};
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok);
  stm::TimerCut cut{CutOf(Pwm())};
  KB_REQUIRE(cut.EnsureReady() == Status::Ok);
  cut.Cut();
  fake::ForceLevel(kPortC, 8, 0);
  kb::Result<bool> low = cut.ReadBack();
  KB_REQUIRE(low.IsOk());
  KB_CHECK(low.Value());          // low is the safe level
  fake::ForceLevel(kPortC, 8, 1); // a shorted or stuck-high output
  kb::Result<bool> high = cut.ReadBack();
  KB_REQUIRE(high.IsOk());
  KB_CHECK(!high.Value());
  cut.Rearm();
}

KB_TEST("timer cut: CutAll over two lines cuts both, in order") {
  Fresh();
  stm::PwmChannel a{Pwm()};
  stm::PwmConfig other = Pwm();
  other.channel = 4U;
  other.pin = PinId{GpioPort::C, 9U, 2U};
  stm::PwmChannel b{other};
  KB_REQUIRE(a.EnsureReady() == Status::Ok);
  KB_REQUIRE(b.EnsureReady() == Status::Ok);
  KB_REQUIRE(a.SetDuty(Duty{5000U}) == Status::Ok);
  KB_REQUIRE(b.SetDuty(Duty{5000U}) == Status::Ok);
  KB_REQUIRE(a.Enable(true) == Status::Ok);
  KB_REQUIRE(b.Enable(true) == Status::Ok);
  stm::TimerCut cut_a{CutOf(Pwm())};
  stm::TimerCut cut_b{CutOf(other)};
  KB_REQUIRE(cut_a.EnsureReady() == Status::Ok);
  KB_REQUIRE(cut_b.EnsureReady() == Status::Ok);
  sl::CutAll(cut_a, cut_b);
  KB_CHECK_EQ(kb_fake_tim[kTimer].CCR[2], 0U);
  KB_CHECK_EQ(kb_fake_tim[kTimer].CCR[3], 0U);
  cut_a.Rearm();
  cut_b.Rearm();
}
