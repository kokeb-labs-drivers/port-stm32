// After Release() (or DisableInterrupt()) an object is as it was before it
// started: every later call is refused or starts again. Test code.
// SPDX-License-Identifier: MIT Copyright (c) 2026 Kokeb Labs
#include <array>
#include <cstdint>

#include "kb/port/stm32/gpio.hpp"
#include "kb/port/stm32/i2c.hpp"
#include "kb/port/stm32/pwm.hpp"
#include "kb/port/stm32/spi.hpp"
#include "support.hpp"

using kb::iface::Duty;

namespace {
void Nothing(void*) noexcept {}
} // namespace

KB_TEST("release: a released output and input pin are not ready and drive nothing") {
  Fresh();
  stm::OutputConfig out{};
  out.pin = PinId{GpioPort::B, 3U, 0U};
  stm::OutputPin output{out};
  KB_REQUIRE(output.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(output.Release(), Status::Ok);
  const std::size_t writes = fake::GpioWrites().size();
  KB_CHECK_EQ(output.Set(kb::iface::Level::High), Status::NotReady);
  KB_CHECK_EQ(fake::GpioWrites().size(), writes);
  stm::InputConfig in{};
  in.pin = PinId{GpioPort::D, 4U, 0U};
  stm::InputPin input{in};
  KB_REQUIRE(input.EnsureReady() == Status::Ok);
  KB_REQUIRE(input.EnableInterrupt(kb::iface::Edge::Rising, Nothing, nullptr) == Status::Ok);
  KB_CHECK_EQ(input.DisableInterrupt(), Status::Ok);
  KB_CHECK_EQ(input.EnableInterrupt(kb::iface::Edge::Rising, Nothing, nullptr), Status::Ok);
  KB_CHECK_EQ(input.Release(), Status::Ok);
  kb::iface::Level level{};
  KB_CHECK_EQ(input.Get(level), Status::NotReady);
}

KB_TEST("release: a released PWM channel refuses a duty and an enable") {
  Fresh();
  stm::PwmConfig c{};
  c.timer = 3U;
  c.channel = 2U;
  c.pin = PinId{GpioPort::B, 5U, 2U};
  c.frequency_hz = 3000U;
  stm::PwmChannel pwm{c};
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok);
  KB_REQUIRE(pwm.Enable(true) == Status::Ok);
  KB_CHECK_EQ(pwm.Release(), Status::Ok);
  KB_CHECK_EQ(pwm.SetDuty(Duty{5000U}), Status::NotReady);
  KB_CHECK_EQ(pwm.Enable(true), Status::NotReady);
  KB_REQUIRE(pwm.EnsureReady() == Status::Ok); // it starts again, disabled
  KB_CHECK_EQ(kb_fake_tim[3].CCR[1], 0U);
}

KB_TEST("release: a released I2C controller and SPI bus and device refuse transfers") {
  Fresh();
  stm::I2cConfig i{};
  i.instance = 1U;
  i.scl = PinId{GpioPort::B, 8U, 4U};
  i.sda = PinId{GpioPort::B, 9U, 4U};
  stm::I2cController i2c{i};
  KB_REQUIRE(i2c.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(i2c.Release(), Status::Ok);
  const std::array<uint8_t, 1> tx{1U};
  KB_CHECK_EQ(i2c.Write(0x50U, tx), Status::NotReady);
  stm::SpiBusConfig s{};
  s.instance = 1U;
  s.sck = PinId{GpioPort::A, 5U, 5U};
  s.miso = PinId{GpioPort::A, 6U, 5U};
  s.mosi = PinId{GpioPort::A, 7U, 5U};
  SystemCoreClock = 170000000U; // the interrupt-driven ceiling follows the core clock
  stm::SpiBus bus{s};
  stm::SpiDeviceConfig d{};
  d.cs = PinId{GpioPort::B, 6U, 0U};
  d.mode = 3U;
  d.clock_hz = 4000000U;
  stm::SpiDevice device{bus, d};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(device.EnsureReady(), Status::Ok);
  KB_CHECK_EQ(device.Release(), Status::Ok);
  std::array<uint8_t, 1> rx{};
  KB_CHECK_EQ(device.Transfer(tx, rx), Status::NotReady);
  KB_CHECK_EQ(bus.Release(), Status::Ok);
  stm::SpiDevice late{bus, d};
  KB_CHECK_EQ(late.Transfer(tx, rx), Status::NotReady);
}

KB_TEST("release: releasing an input leaves the EXTI line another port's pin took over") {
  Fresh();
  stm::InputConfig a{};
  a.pin = PinId{GpioPort::D, 4U, 0U};
  stm::InputConfig b{};
  b.pin = PinId{GpioPort::E, 4U, 0U};
  stm::InputPin first{a};
  stm::InputPin second{b};
  KB_REQUIRE(first.EnsureReady() == Status::Ok);
  KB_REQUIRE(second.EnsureReady() == Status::Ok);
  uint32_t calls = 0U;
  const auto count = [](void* n) noexcept { ++*static_cast<uint32_t*>(n); };
  KB_REQUIRE(first.EnableInterrupt(kb::iface::Edge::Rising, count, &calls) == Status::Ok);
  KB_CHECK_EQ(first.DisableInterrupt(), Status::Ok);
  KB_REQUIRE(second.EnableInterrupt(kb::iface::Edge::Rising, count, &calls) == Status::Ok);
  KB_CHECK_EQ(first.Release(), Status::Ok);
  fake::ExtiPending(4);
  stm::HandleExtiIrq(4U, 4U);
  KB_CHECK_EQ(calls, 1U);
}
