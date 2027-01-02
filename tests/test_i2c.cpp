// I2cController over the fake HAL I2C: TIMINGR, every member, every result, the interrupt-driven
// transfers and their bounded waits, the handle restore, the BUSY reset and the bit-banged
// recovery.
// Test code. SPDX-License-Identifier: MIT
// Copyright (c) 2026 Kokeb Labs
#include <array>

#include "support.hpp"

namespace {
using kb::iface::I2cFailure;
constexpr uint8_t kDev = 0x20U;
constexpr int kPortB = 1;

stm::I2cConfig Config() {
  stm::I2cConfig c{};
  c.instance = 1U;
  c.scl = PinId{GpioPort::B, 8U, 4U};
  c.sda = PinId{GpioPort::B, 9U, 4U};
  c.clock_hz = 400000U;
  return c;
}

// Checks a TIMINGR against the I2C specification's minimum times (in kernel clock ticks).
bool Meets(uint32_t kernel, uint32_t bus, const stm::I2cTiming& t) {
  const double tick = (t.presc + 1.0) / kernel;
  const double low = (t.scll + 1.0) * tick;
  const double high = (t.sclh + 1.0) * tick;
  const double period = low + high;
  const bool fast = bus > 100000U;
  return (low >= (fast ? 1.3e-6 : 4.7e-6)) && (high >= (fast ? 0.6e-6 : 4.0e-6)) &&
         (period <= (1.0 / bus) * 1.001) && (period >= (1.0 / bus) * 0.85);
}

void ReenterWrite(void* context) {
  const std::array<uint8_t, 1> b{0x00U};
  KB_CHECK_EQ(static_cast<stm::I2cController*>(context)->Write(kDev, b), Status::Busy);
}
} // namespace

KB_TEST("i2c timing: standard and fast mode meet the specification at common kernel clocks") {
  for (const uint32_t kernel : {16000000U, 64000000U, 80000000U, 170000000U}) {
    for (const uint32_t bus : {100000U, 400000U}) {
      bool ok = false;
      const stm::I2cTiming t = stm::ComputeI2cTiming(kernel, bus, ok);
      KB_CHECK(ok);
      KB_CHECK(Meets(kernel, bus, t));
      KB_CHECK(t.scldel <= 15U);
      KB_CHECK(t.sdadel <= 15U);
    }
  }
  bool ok = false;
  const stm::I2cTiming plus = stm::ComputeI2cTiming(64000000U, 1000000U, ok);
  KB_CHECK(ok);
  KB_CHECK(plus.Register() != 0U);
  static_cast<void>(stm::ComputeI2cTiming(16000000U, 9999U, ok));
  KB_CHECK(!ok);
  static_cast<void>(stm::ComputeI2cTiming(16000000U, 1000001U, ok));
  KB_CHECK(!ok);
  static_cast<void>(stm::ComputeI2cTiming(1000000U, 400000U, ok)); // kernel too slow
  KB_CHECK(!ok);
  static_cast<void>(stm::ComputeI2cTiming(4000000000U, 10000U, ok)); // no prescaler is large enough
  KB_CHECK(!ok);
  constexpr stm::I2cTiming t{1U, 2U, 3U, 4U, 5U};
  static_assert(t.Register() == 0x10230405U);
}

KB_TEST("i2c: a bad configuration is refused and nothing is touched") {
  Fresh();
  const auto refused = [](stm::I2cConfig c) {
    stm::I2cController bus{c};
    return bus.EnsureReady() == Status::InvalidArgument;
  };
  stm::I2cConfig c = Config();
  c.instance = 7U;
  KB_CHECK(refused(c));
  c = Config();
  c.scl = PinId{};
  KB_CHECK(refused(c));
  c = Config();
  c.sda.af = 16U;
  KB_CHECK(refused(c));
  c = Config();
  c.sda.port = GpioPort::K; // no such port on the fake device
  KB_CHECK(refused(c));
  c = Config();
  c.clock_hz = 5000U;
  KB_CHECK(refused(c));
  c = Config();
  c.clock_hz = 2000000U;
  KB_CHECK(refused(c));
  c = Config();
  c.timeout = kb::Milliseconds{0U};
  KB_CHECK(refused(c));
  if (!kF4) {
    c = Config();
    c.kernel_clock_hz = 1000U; // no TIMINGR can be computed
    KB_CHECK(refused(c));
  }
  KB_CHECK_EQ(fake::Calls("HAL_I2C_Init"), 0U);
  c = Config();
  c.clock_hz = 1000000U; // Fast-mode Plus: I2C v2 only
  KB_CHECK_EQ(refused(c), kF4);
}

KB_TEST("i2c: EnsureReady clocks the instance, sets the pins and initialises the HAL once") {
  Fresh();
  stm::I2cController bus{Config()};
  const std::array<uint8_t, 1> tx{1U};
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::NotReady);
  KB_CHECK_EQ(bus.RecoverBus(), Status::NotReady);
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(bus.EnsureReady(), Status::Ok);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_Init"), 1U);
  KB_CHECK(fake::ClockEnabled("I2C1"));
  KB_CHECK_EQ(fake::ModeOf(kPortB, 8), GPIO_MODE_AF_OD);
  KB_CHECK_EQ(fake::AlternateOf(kPortB, 9), 4U);
  if (kF4) {
    KB_CHECK_EQ(fake::I2cInit().ClockSpeed, 400000U);
  } else {
    KB_CHECK(fake::I2cInit().Timing != 0U);
    KB_CHECK_EQ(fake::Calls("HAL_I2CEx_ConfigAnalogFilter"), 1U);
  }
  KB_CHECK(bus.Config().clock_hz == 400000U);
  KB_CHECK_EQ(bus.Release(), Status::Ok);
  KB_CHECK_EQ(bus.Release(), Status::Ok);
}

KB_TEST("i2c: a raw TIMINGR is used as given; internal pull-ups") {
  Fresh();
  stm::I2cConfig c = Config();
  c.timing = 0x10802D9BU;
  c.internal_pullups = true;
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  if (!kF4) {
    KB_CHECK_EQ(fake::I2cInit().Timing, 0x10802D9BU);
  }
  KB_CHECK_EQ(fake::PullOf(kPortB, 8), GPIO_PULLUP);
}

KB_TEST("i2c: HAL failures while initialising are reported") {
  Fresh();
  stm::I2cController bus{Config()};
  fake::Fail("HAL_I2C_Init", HAL_ERROR, 0x20U);
  KB_CHECK_EQ(bus.EnsureReady(), Status::Fault);
  KB_CHECK(FailedWith(bus.LastError(), Status::Fault, Code(HAL_ERROR, 0x20U)));
  if (!kF4) {
    fake::Fail("HAL_I2CEx_ConfigAnalogFilter", HAL_BUSY);
    KB_CHECK_EQ(bus.EnsureReady(), Status::Busy);
  }
  KB_CHECK_EQ(bus.EnsureReady(), Status::Ok);
  fake::Fail("HAL_I2C_DeInit", HAL_ERROR);
  KB_CHECK_EQ(bus.Release(), Status::Fault);
}

KB_TEST("i2c: write, write-read of any length with a repeated START, and read") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 3> tx{0x06U, 0xA5U, 0x5AU};
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok);
  KB_CHECK_EQ(fake::I2cWritten().size(), 3U);
  KB_CHECK_EQ(fake::I2cLastOptions(), I2C_FIRST_AND_LAST_FRAME);
  const std::array<uint8_t, 2> reply{0x12U, 0x34U};
  fake::I2cReply(reply);
  std::array<uint8_t, 2> rx{};
  KB_CHECK_EQ(bus.WriteRead(kDev, std::span<const uint8_t>{tx}.first(1), rx), Status::Ok);
  KB_CHECK_EQ(fake::I2cWritten().size(), 1U);
  KB_CHECK_EQ(fake::I2cLastOptions(), I2C_LAST_FRAME); // the read after the write, no STOP between
  KB_CHECK_EQ(rx[1], 0x34U);
  // Three bytes or more before the repeated START (was Unsupported with HAL_I2C_Mem_Read).
  rx = {};
  KB_CHECK_EQ(bus.WriteRead(kDev, tx, rx), Status::Ok);
  KB_CHECK_EQ(fake::I2cWritten().size(), 3U);
  KB_CHECK_EQ(rx[0], 0x12U);
  rx = {};
  KB_CHECK_EQ(bus.Read(kDev, rx), Status::Ok);
  KB_CHECK_EQ(fake::I2cLastOptions(), I2C_FIRST_AND_LAST_FRAME);
  KB_CHECK_EQ(rx[0], 0x12U);
  KB_CHECK(bus.LastFailure() == I2cFailure::None);
  KB_CHECK_EQ(bus.Stats().transfers, 4U);
  KB_CHECK(bus.LastError().IsOk());
  KB_CHECK_EQ(fake::Calls("HAL_I2C_Master_Transmit_IT"), 0U); // no probe anywhere
}

KB_TEST("i2c: arguments outside the contract are refused before the bus") {
  Fresh();
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 3> tx{0U, 1U, 2U};
  std::array<uint8_t, 1> rx{};
  KB_CHECK_EQ(bus.Write(0x07U, tx), Status::InvalidArgument);
  KB_CHECK_EQ(bus.Write(0x78U, tx), Status::InvalidArgument);
  KB_CHECK_EQ(bus.WriteRead(kDev, std::span<const uint8_t>{}, rx), Status::InvalidArgument);
  KB_CHECK_EQ(bus.WriteRead(kDev, tx, std::span<uint8_t>{}), Status::InvalidArgument);
  KB_CHECK_EQ(bus.Read(kDev, std::span<uint8_t>{}), Status::InvalidArgument);
  static std::array<uint8_t, 0x10000U> big{}; // one byte more than the HAL's uint16_t length
  KB_CHECK_EQ(bus.Write(kDev, big), Status::InvalidArgument);
  KB_CHECK_EQ(bus.Read(kDev, big), Status::InvalidArgument);
  KB_CHECK_EQ(bus.Stats().transfers, 0U);
}

KB_TEST("i2c: timeouts above the port maximum are refused; init never probes") {
  Fresh();
  stm::I2cConfig c = Config();
  c.timeout = kb::Milliseconds{stm::kMaxTimeout.Count() + 1U};
  stm::I2cController too_long{c};
  KB_CHECK_EQ(too_long.EnsureReady(), Status::InvalidArgument);
  c.timeout = kb::Milliseconds{0xFFFFFFFFU}; // HAL_MAX_DELAY: would be "forever" in the HAL
  stm::I2cController forever{c};
  KB_CHECK_EQ(forever.EnsureReady(), Status::InvalidArgument);
  c.timeout = stm::kMaxTimeout;
  stm::I2cController longest{c};
  KB_CHECK_EQ(longest.EnsureReady(), Status::Ok);
  KB_CHECK_EQ(fake::I2cFrames(), 0U); // nothing on the bus at start
}

KB_TEST("i2c: an empty write probes; a write NACK is not split unless nack_probe is set") {
  Fresh();
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 1> tx{0U};
  KB_CHECK_EQ(bus.Write(kDev, std::span<const uint8_t>{}), Status::NoDevice);
  KB_CHECK(bus.LastFailure() == I2cFailure::AddressNack);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Nack); // unsplit: no address-only frame follows
  KB_CHECK(FailedWith(bus.LastError(), Status::Nack, Code(HAL_ERROR, HAL_I2C_ERROR_AF)));
  KB_CHECK_EQ(fake::Calls("HAL_I2C_Master_Transmit_IT"), 1U); // only the explicit probe
  std::array<uint8_t, 1> rx{};
  KB_CHECK_EQ(bus.Read(kDev, rx), Status::NoDevice); // a read's NACK is the address's
  fake::I2cPresent(kDev, true);
  KB_CHECK_EQ(bus.Write(kDev, std::span<const uint8_t>{}), Status::Ok);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_DeInit"), 0U); // a NACK never resets the peripheral
  KB_CHECK_EQ(bus.Stats().failures, 3U);
  KB_CHECK_EQ(bus.Release(), Status::Ok);

  stm::I2cConfig c = Config();
  c.nack_probe = true;
  stm::I2cController probing{c};
  KB_REQUIRE(probing.EnsureReady() == Status::Ok);
  fake::I2cPresent(kDev, false);
  KB_CHECK_EQ(probing.Write(kDev, tx), Status::NoDevice);
  KB_CHECK(probing.LastFailure() == I2cFailure::AddressNack);
  fake::I2cPresent(kDev, true);
  fake::I2cDataNack(true);
  KB_CHECK_EQ(probing.Write(kDev, tx), Status::Nack);
  KB_CHECK(probing.LastFailure() == I2cFailure::DataNack);
}

KB_TEST("i2c: a transfer that never completes times out on the port clock, the handle restored") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cConfig c = Config();
  c.timeout = kb::Milliseconds{5U};
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 1> tx{0U};
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 1);
  fake::SetTickStep(0U); // the HAL tick stands still: the wait must not depend on it
  fake::Stall("I2C", true);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Timeout);
  KB_CHECK(bus.LastFailure() == I2cFailure::Timeout);
  KB_CHECK(FailedWith(bus.LastError(), Status::Timeout, Code(HAL_TIMEOUT, HAL_I2C_ERROR_TIMEOUT)));
  KB_CHECK(fake::CyclesRead() > 0U); // measured on the DWT (or the port clock), not HAL_GetTick
  fake::Stall("I2C", false);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok); // the restored handle works again
  fake::Fail("i2c_error", HAL_ERROR, HAL_I2C_ERROR_ARLO);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::BusError);
  KB_CHECK(bus.LastFailure() == I2cFailure::Bus);
  KB_CHECK_EQ(bus.Stats().recoveries, 0U);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_DeInit"), 0U);
}

KB_TEST("i2c: BUSY that stays set with idle lines resets the peripheral (PE), then recovers") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 1> tx{0U};
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 1);
  fake::I2cBusyFlag(true); // after an error: BUSY set, both lines high
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::BusError);
  KB_CHECK(bus.LastFailure() == I2cFailure::Bus);
  KB_CHECK_EQ(bus.Stats().recoveries, 1U);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_DeInit"), 1U); // the reset: PE low, SWRST on F4
  KB_CHECK_EQ(fake::Calls("HAL_I2C_Init"), 2U);
  KB_CHECK(fake::IrqEnabled(I2C1_EV_IRQn));
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok); // the next transfer works without the application
}

KB_TEST("i2c: the data registers are flushed and stale CR2 transfer fields cleared each time") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
#if !defined(KB_FAKE_STM32F4)
  {
    kb_fake_i2c[1].ISR |= I2C_ISR_TXIS | I2C_ISR_RXNE; // TXIS left latched by an earlier call
    kb_fake_i2c[1].CR2 = I2C_CR2_NBYTES | I2C_CR2_AUTOEND | I2C_CR2_RD_WRN;
    kb_fake_i2c[1].TXDR = 0x77U;
    const std::array<uint8_t, 1> tx{0x01U};
    KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok);
    KB_CHECK_EQ(fake::I2cRegs(1).TXDR, 0U);               // the dummy byte that clears TXIS
    KB_CHECK((fake::I2cRegs(1).ISR & I2C_ISR_TXE) != 0U); // the flush
    KB_CHECK_EQ(fake::I2cRegs(1).CR2 & (I2C_CR2_NBYTES | I2C_CR2_AUTOEND | I2C_CR2_RD_WRN), 0U);
  }
#endif
}

KB_TEST("i2c: a stuck line is recovered by the nine clocks") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 1> tx{0U};
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 0); // SDA held low by a slave
  fake::Fail("HAL_I2C_Master_Seq_Transmit_IT", HAL_BUSY);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::BusError);
  KB_CHECK(bus.LastFailure() == I2cFailure::BusStuck);
  KB_CHECK_EQ(bus.Stats().recoveries, 1U);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_DeInit"), 1U);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_Init"), 2U); // the peripheral again after the nine clocks
  KB_CHECK_EQ(fake::ModeOf(kPortB, 8), GPIO_MODE_AF_OD);
}

KB_TEST("i2c: RecoverBus clocks SCL until SDA is released, makes a STOP and checks the lines") {
  Fresh();
  stm::I2cConfig c = Config();
  c.auto_recover = false;
  c.internal_pullups = true;
  c.timeout = kb::Milliseconds{2U};
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 0);
  std::array<uint8_t, 1> rx{};
  fake::I2cPresent(kDev, true);
  fake::Stall("I2C", true);
  KB_CHECK_EQ(bus.Read(kDev, rx), Status::BusError);
  fake::Stall("I2C", false);
  KB_CHECK(bus.LastFailure() == I2cFailure::BusStuck);
  KB_CHECK_EQ(bus.Stats().recoveries, 0U);
  KB_CHECK_EQ(bus.RecoverBus(), Status::BusError); // SDA still low
  KB_CHECK(bus.LastFailure() == I2cFailure::BusStuck);
  KB_CHECK_EQ(fake::PullOf(kPortB, 9), GPIO_PULLUP); // the configured pull stays while recovering
  KB_CHECK(fake::CyclesRead() > 0U); // the half periods were timed on the cycle counter
  fake::ForceLevel(kPortB, 9, -1);
  fake::ForceLevel(kPortB, 8, -1);
  KB_CHECK_EQ(bus.RecoverBus(), Status::Ok);
  KB_CHECK(bus.LastFailure() == I2cFailure::None);
  fake::Fail("HAL_I2C_Init", HAL_ERROR);
  KB_CHECK_EQ(bus.RecoverBus(), Status::Fault);
  KB_CHECK_EQ(bus.Stats().recoveries, 3U);
}

KB_TEST("i2c: a call while the controller is held is Busy") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 1> tx{0U};
  fake::Hook("HAL_I2C_Master_Seq_Transmit_IT", ReenterWrite, &bus);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok);
  fake::Hook(
      "HAL_I2C_DeInit",
      [](void* context) {
        KB_CHECK_EQ(static_cast<stm::I2cController*>(context)->RecoverBus(), Status::Busy);
      },
      &bus);
  KB_CHECK_EQ(bus.RecoverBus(), Status::Ok);
  KB_CHECK_EQ(bus.Stats().lock_timeouts, 2U);
}

KB_TEST("i2c: one controller per instance; free again after Release or a failed start") {
  Fresh();
  stm::I2cController first{Config()};
  stm::I2cController second{Config()};
  fake::Fail("HAL_I2C_Init", HAL_ERROR);
  KB_CHECK_EQ(first.EnsureReady(), Status::Fault);
  KB_REQUIRE(second.EnsureReady() == Status::Ok); // the failed start left the instance free
  KB_CHECK(fake::IrqEnabled(I2C1_EV_IRQn) && fake::IrqEnabled(I2C1_ER_IRQn));
  KB_CHECK_EQ(first.EnsureReady(), Status::Busy);
  KB_CHECK(FailedWith(first.LastError(), Status::Busy, stm::port_code::kOwned));
  KB_CHECK_EQ(second.Release(), Status::Ok);
  KB_CHECK(!fake::IrqEnabled(I2C1_EV_IRQn));
  KB_CHECK_EQ(first.EnsureReady(), Status::Ok);
  stm::HandleI2cIrq(1U, false); // the vectors reach the HAL's handlers of the open instance
  stm::HandleI2cIrq(1U, true);
  stm::HandleI2cIrq(2U, false); // not open: nothing
  stm::HandleI2cIrq(9U, false);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_EV_IRQHandler"), 1U);
  KB_CHECK_EQ(fake::Calls("HAL_I2C_ER_IRQHandler"), 1U);
}

KB_TEST("i2c: a failed re-initialisation in recovery leaves the controller not ready") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 0);        // SDA held low: a failure starts the recovery
  fake::Fail("HAL_I2C_Init", HAL_ERROR); // the re-initialisation after the nine clocks fails
  const std::array<uint8_t, 1> tx{0U};
  fake::Fail("HAL_I2C_Master_Seq_Transmit_IT", HAL_BUSY);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::BusError);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::NotReady); // never a transfer on a null handle
  fake::ForceLevel(kPortB, 9, -1);
  fake::ForceLevel(kPortB, 8, -1);
  KB_CHECK_EQ(bus.EnsureReady(), Status::Ok); // started again by its owner
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok);
}

KB_TEST("i2c: a recovery that finds SCL held low is counted apart and sends no clocks") {
  Fresh();
  stm::I2cConfig c = Config();
  c.auto_recover = false;
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  fake::ForceLevel(kPortB, 8, 0); // SCL held low by a device
  fake::ForceLevel(kPortB, 9, 1);
  const uint32_t writes = fake::Calls("HAL_GPIO_WritePin");
  KB_CHECK_EQ(bus.RecoverBus(), Status::BusError);
  KB_CHECK_EQ(bus.Stats().scl_held, 1U);
  KB_CHECK(fake::Calls("HAL_GPIO_WritePin") - writes <= 4U); // the pins set and a STOP, no clocks
}

KB_TEST("i2c: an interrupt of an instance the port does not own is switched off") {
  Fresh();
  HAL_NVIC_EnableIRQ(I2C2_EV_IRQn); // as an application that owns I2C2 would
  stm::HandleI2cIrq(2U, false);
  KB_CHECK(!fake::IrqEnabled(I2C2_EV_IRQn)); // no endless re-entry
}

KB_TEST("i2c: SCL that rises late (or a short clock stretch) is waited for, then the bus clocked") {
  Fresh();
  stm::I2cConfig c = Config();
  c.auto_recover = false;
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  fake::ForceLevelFor(kPortB, 8, 0, 50U); // SCL low for its first 50 reads, then released
  fake::ForceLevelFor(kPortB, 9, 0, 3U);  // SDA held by a slave for a few clocks
  const uint32_t writes = fake::Calls("HAL_GPIO_WritePin");
  KB_CHECK_EQ(bus.RecoverBus(), Status::Ok);
  KB_CHECK_EQ(bus.Stats().scl_held, 0U);                    // not given up on the first low read
  KB_CHECK(fake::Calls("HAL_GPIO_WritePin") - writes > 4U); // the clocks were sent
}

KB_TEST("i2c: before the scheduler: no RTOS object or lock, transfers and recovery still run") {
  Fresh();
  fake::I2cPresent(kDev, true);
  stm::I2cConfig c = Config();
  c.before_scheduler = true;
  c.timeout = kb::Milliseconds{5U};
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  // No mutex was made: a locked call would be refused (Busy); this one runs on its own.
  const std::array<uint8_t, 2> tx{0x00U, 0x7CU};
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok);
  const std::array<uint8_t, 1> reply{0x7CU};
  fake::I2cReply(reply);
  std::array<uint8_t, 1> rx{};
  KB_CHECK_EQ(bus.WriteRead(kDev, std::span<const uint8_t>{tx}.first(1), rx), Status::Ok);
  KB_CHECK_EQ(rx[0], 0x7CU);
  KB_CHECK_EQ(bus.Stats().lock_timeouts, 0U);
  // A transfer that never completes ends on the poll cap and the cycle counter, not on RTOS sleeps.
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 1);
  fake::SetTickStep(0U);
  fake::Stall("I2C", true);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Timeout);
  KB_CHECK(bus.LastFailure() == I2cFailure::Timeout);
  fake::Stall("I2C", false);
  KB_CHECK_EQ(bus.Write(kDev, tx), Status::Ok);
  // The recovery waits for a late SCL by spinning (1 ms per read, inside the release window), then
  // clocks the bus.
  fake::SetTickStep(1U);
  fake::ForceLevelFor(kPortB, 8, 0, 2U);
  fake::ForceLevelFor(kPortB, 9, 0, 3U);
  KB_CHECK_EQ(bus.RecoverBus(), Status::Ok);
  KB_CHECK_EQ(bus.Stats().scl_held, 0U);
  // Released before the scheduler starts: a controller made after it takes the instance again.
  KB_CHECK_EQ(bus.Release(), Status::Ok);
  stm::I2cController later{Config()};
  KB_CHECK_EQ(later.EnsureReady(), Status::Ok);
  KB_CHECK_EQ(later.Write(kDev, tx), Status::Ok);
}

namespace {
// UM10204 table 10: the minimum low, high and data set-up times and the maximum
// rise and fall times of standard mode, fast mode and fast-mode plus, in
// nanoseconds.
struct SpecTimes {
  uint64_t low, high, setup, rise, fall;
};
constexpr SpecTimes SpecOf(uint32_t bus) {
  if (bus <= 100000U) {
    return {.low = 4700U, .high = 4000U, .setup = 250U, .rise = 1000U, .fall = 300U};
  }
  if (bus <= 400000U) {
    return {.low = 1300U, .high = 600U, .setup = 100U, .rise = 300U, .fall = 300U};
  }
  return {.low = 500U, .high = 260U, .setup = 50U, .rise = 120U, .fall = 120U};
}

// Whether `n` prescaled ticks cover `ns`, without rounding.
constexpr bool Covers(uint64_t n, uint64_t presc, uint64_t kernel, uint64_t ns) {
  return (n * (presc + 1U) * 1000000000ULL) >= (ns * kernel);
}
// The fewest prescaled ticks that cover `ns`.
constexpr uint64_t Ticks(uint64_t presc, uint64_t kernel, uint64_t ns) {
  uint64_t n = 0U;
  while (!Covers(n, presc, kernel, ns)) {
    ++n;
  }
  return n;
}
// Whether prescaler `p` can hold the specification's times in the field widths
// of RM0440 (SCLDEL and SDADEL 4 bits, SCLL and SCLH 8 bits, each but SDADEL
// counting from one).
constexpr bool Feasible(uint64_t p, uint32_t kernel, uint32_t bus) {
  const SpecTimes s = SpecOf(bus);
  const uint64_t scldel = Ticks(p, kernel, s.rise + s.setup);
  const uint64_t sdadel = Ticks(p, kernel, s.fall);
  const uint64_t low = Ticks(p, kernel, s.low);
  const uint64_t high = Ticks(p, kernel, s.high);
  const uint64_t period = kernel / ((p + 1U) * bus);
  if ((scldel < 1U) || (scldel > 16U) || (sdadel > 15U) || (period < (low + high))) {
    return false;
  }
  const uint64_t scll = low + ((period - low - high) / 2U);
  return (scll <= 256U) && ((period - scll) <= 256U);
}
} // namespace

namespace {
// The result of ComputeI2cTiming against the specification's times, computed apart from the port.
void CheckTiming(uint32_t kernel, uint32_t bus) {
  uint32_t first = 16U; // PRESC is 4 bits
  for (uint32_t p = 0U; (p < 16U) && (first == 16U); ++p) {
    first = Feasible(p, kernel, bus) ? p : first;
  }
  bool ok = false;
  const stm::I2cTiming t = stm::ComputeI2cTiming(kernel, bus, ok);
  KB_CHECK_EQ(ok, (first < 16U) && (kernel >= (4U * bus)));
  if (!ok) {
    return;
  }
  const SpecTimes s = SpecOf(bus);
  KB_CHECK_EQ(t.presc, first);
  KB_CHECK_EQ(uint64_t{t.scldel} + 1U, Ticks(first, kernel, s.rise + s.setup));
  KB_CHECK_EQ(uint64_t{t.sdadel}, Ticks(first, kernel, s.fall));
  const uint64_t period = kernel / ((first + 1U) * uint64_t{bus});
  KB_CHECK_EQ(uint64_t{t.scll} + 1U + t.sclh + 1U, period);
  const uint64_t spare = period - Ticks(first, kernel, s.low) - Ticks(first, kernel, s.high);
  KB_CHECK_EQ(uint64_t{t.scll} + 1U, Ticks(first, kernel, s.low) + (spare / 2U));
}
} // namespace

KB_TEST("i2c timing: the smallest prescaler that fits, with every field at its minimum or split") {
  const std::array<uint32_t, 10> kernels{4000000U,  8000000U,  16000000U,  32000000U,  42000000U,
                                         48000000U, 64000000U, 170000000U, 240000000U, 550000000U};
  const std::array<uint32_t, 9> buses{10000U,  50000U,  99999U,  100000U, 100001U,
                                      250000U, 400000U, 400001U, 1000000U};
  for (const uint32_t kernel : kernels) {
    for (const uint32_t bus : buses) {
      CheckTiming(kernel, bus);
    }
  }
}

KB_TEST(
    "i2c: the recovery waveform: lines released high, nine low-high clocks, then SDA low-high") {
  Fresh();
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 0); // SDA never released
  const std::size_t before = fake::GpioWrites().size();
  KB_CHECK_EQ(bus.RecoverBus(), Status::BusError);
  std::vector<fake::GpioWrite> want{{kPortB, 8, true}, {kPortB, 9, true}};
  for (int i = 0; i < 9; ++i) {
    want.push_back({kPortB, 8, false});
    want.push_back({kPortB, 8, true});
  }
  want.push_back({kPortB, 9, false});
  want.push_back({kPortB, 9, true});
  const std::vector<fake::GpioWrite> got(
      fake::GpioWrites().begin() + static_cast<std::ptrdiff_t>(before), fake::GpioWrites().end());
  KB_CHECK(got == want);
}

KB_TEST("i2c timing: inputs on the edge of a field width or of a specification time") {
  struct Case {
    uint32_t kernel;
    uint32_t bus;
  };
  // 4 ticks a period; SCLDEL at 16; SCLL at 256; no prescaler below 16 fits; exact tick counts.
  const std::array<Case, 9> cases{{{400000U, 99999U},
                                   {430000U, 99999U},
                                   {25000000U, 25000U},
                                   {51000000U, 10000U},
                                   {46000000U, 10000U},
                                   {82000000U, 10000U},
                                   {10000000U, 100000U},
                                   {10000000U, 400000U},
                                   {50000000U, 1000000U}}};
  for (const Case& c : cases) {
    CheckTiming(c.kernel, c.bus);
  }
}

KB_TEST("i2c: the first and last value of each argument range is accepted") {
  Fresh();
  fake::I2cPresent(stm::kI2cFirstAddress, true);
  fake::I2cPresent(stm::kI2cLastAddress, true);
  stm::I2cConfig c = Config();
  c.clock_hz = 10000U;
  stm::I2cController bus{c};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const std::array<uint8_t, 1> tx{0U};
  KB_CHECK_EQ(bus.Write(stm::kI2cFirstAddress, tx), Status::Ok);
  KB_CHECK_EQ(bus.Write(stm::kI2cLastAddress, tx), Status::Ok);
  static std::array<uint8_t, 0xFFFFU> longest{}; // the HAL's uint16_t length, to the byte
  KB_CHECK_EQ(bus.Write(stm::kI2cFirstAddress, longest), Status::Ok);
  KB_CHECK_EQ(bus.Read(stm::kI2cFirstAddress, longest), Status::Ok);
}

KB_TEST("i2c: recovery sends nine clocks while SDA stays low, none otherwise, then a STOP") {
  Fresh();
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  const auto writes = [&bus](Status expected) {
    const uint32_t before = fake::Calls("HAL_GPIO_WritePin");
    KB_CHECK_EQ(bus.RecoverBus(), expected);
    return fake::Calls("HAL_GPIO_WritePin") - before;
  };
  fake::ForceLevel(kPortB, 8, 1);
  fake::ForceLevel(kPortB, 9, 1);
  const uint32_t idle = writes(Status::Ok); // releasing the lines and the STOP only
  fake::ForceLevel(kPortB, 9, 0);
  KB_CHECK_EQ(writes(Status::BusError),
              idle + 18U); // nine clocks, low then high
  KB_CHECK_EQ(fake::Driven(kPortB, 8), 1);
  KB_CHECK_EQ(fake::Driven(kPortB, 9), 1);
  KB_CHECK_EQ(bus.Stats().scl_held, 0U);
  fake::ForceLevel(kPortB, 9, 1);
  fake::ForceLevel(kPortB, 8, 0); // SCL held low: nothing can be clocked
  KB_CHECK_EQ(writes(Status::BusError), idle);
  KB_CHECK_EQ(bus.Stats().scl_held, 1U);
}

KB_TEST("i2c: F4 has no fast-mode plus, one hertz above 400 kHz included") {
  Fresh();
  stm::I2cConfig c = Config();
  c.clock_hz = 400001U;
  stm::I2cController bus{c};
  KB_CHECK_EQ(bus.EnsureReady(), kF4 ? Status::InvalidArgument : Status::Ok);
}

namespace {
struct RecoveryPins {
  uint32_t writes{0U};
  uint32_t push_pull{0U};
};
void CheckOpenDrain(void* context) {
  auto& seen = *static_cast<RecoveryPins*>(context);
  ++seen.writes;
  for (const int pin : {8, 9}) {
    if (fake::ModeOf(kPortB, pin) == GPIO_MODE_OUTPUT_PP) {
      ++seen.push_pull;
    }
  }
}
} // namespace

KB_TEST("i2c: recovery drives SCL and SDA only as open-drain outputs, never push-pull") {
  Fresh();
  stm::I2cController bus{Config()};
  KB_REQUIRE(bus.EnsureReady() == Status::Ok);
  fake::ForceLevelFor(kPortB, 9, 0, 3U); // a slave holds SDA for a few clocks
  RecoveryPins seen{};
  for (int i = 0; i < 64; ++i) { // a hook runs once: one per write
    fake::Hook("HAL_GPIO_WritePin", CheckOpenDrain, &seen);
  }
  KB_CHECK_EQ(bus.RecoverBus(), Status::Ok);
  KB_CHECK(seen.writes > 4U); // the clocks and the STOP
  KB_CHECK_EQ(seen.push_pull, 0U);
}

KB_TEST("i2c timing: the register field widths are the limits (PRESC, SCLDEL, SCLL)") {
  struct Case {
    uint32_t kernel, bus, presc, scldel, sdadel, sclh, scll;
  };
  // Worked from the specification's times: a period exactly low + high, SCLDEL
  // at its 16th step, SCLL at 256 and next to it.
  constexpr std::array<Case, 4> kFits{{{400000U, 99999U, 0U, 0U, 1U, 1U, 1U},
                                       {25000000U, 25000U, 1U, 15U, 4U, 245U, 253U},
                                       {51000000U, 10000U, 9U, 6U, 2U, 253U, 255U},
                                       {46000000U, 10000U, 9U, 5U, 2U, 228U, 230U}}};
  for (const Case& c : kFits) {
    bool ok = false;
    const stm::I2cTiming t = stm::ComputeI2cTiming(c.kernel, c.bus, ok);
    KB_CHECK(ok);
    KB_CHECK_EQ(t.presc, c.presc);
    KB_CHECK_EQ(t.scldel, c.scldel);
    KB_CHECK_EQ(t.sdadel, c.sdadel);
    KB_CHECK_EQ(t.sclh, c.sclh);
    KB_CHECK_EQ(t.scll, c.scll);
  }
  bool ok = true;
  static_cast<void>(stm::ComputeI2cTiming(82000000U, 10000U,
                                          ok)); // would need a 17th prescaler
  KB_CHECK(!ok);
  ok = true;
  static_cast<void>(
      stm::ComputeI2cTiming(430000U, 99999U, ok)); // the period is shorter than low + high
  KB_CHECK(!ok);
}

KB_TEST("i2c timing: a field of one tick, the smallest each side of SCL can have, is accepted") {
  struct Case {
    uint32_t kernel, bus, sdadel, sclh, scll;
  };
  constexpr std::array<Case, 2> kFits{{{40000U, 10000U, 1U, 1U, 1U}, // low and high one tick each
                                       {1600000U, 400000U, 1U, 0U, 2U}}}; // SCLH one tick
  for (const Case& c : kFits) {
    bool ok = false;
    const stm::I2cTiming t = stm::ComputeI2cTiming(c.kernel, c.bus, ok);
    KB_CHECK(ok);
    KB_CHECK_EQ(t.presc, 0U);
    KB_CHECK_EQ(t.sdadel, c.sdadel);
    KB_CHECK_EQ(t.sclh, c.sclh);
    KB_CHECK_EQ(t.scll, c.scll);
  }
}
