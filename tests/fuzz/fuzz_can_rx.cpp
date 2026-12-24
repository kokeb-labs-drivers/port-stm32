// Fuzzes the CAN receive path (the hardware FIFO, the receive interrupt, the port's ring and
// Receive()) over the fake HAL: FDCAN in the G4 build, bxCAN in the F4 build. Any sequence of
// arriving frames (any data length code), Receive() calls and held-off interrupts. A delivered
// frame is one that arrived, unchanged but for the length (at most 8), in order; a gap is reported
// as Overflow first. Host-only test code. SPDX-License-Identifier: MIT Copyright (c) 2026 Kokeb
// Labs
#include <cstddef>
#include <cstdint>
#include <vector>

#include "fake_stm32_hal.hpp"
#include "fuzz_input.hpp"
#include "kb/port/stm32/can.hpp"
#include "kb/port/stm32/gpio.hpp"

namespace {
namespace stm = kb::port::stm32;

stm::CanConfig Config() {
  stm::CanConfig c{};
  c.controller = 1U;
  c.tx = stm::PinId{stm::GpioPort::A, 12U, 9U};
  c.rx = stm::PinId{stm::GpioPort::A, 11U, 9U};
  c.bitrate = 500000U;
  return c;
}

// The first two data bytes carry the frame's number, so a delivered frame can be matched.
void Feed(FuzzInput& in, uint8_t op, std::vector<fake::Frame>& arrived) {
  fake::Frame frame{};
  frame.id = in.Long();
  frame.extended = (op & 4U) != 0U;
  frame.remote = (op & 8U) != 0U;
  frame.dlc = ((op & 16U) != 0U) ? in.Long() : uint32_t{in.Byte()};
  const std::size_t number = arrived.size();
  frame.data[0] = static_cast<uint8_t>(number & 0xFFU);
  frame.data[1] = static_cast<uint8_t>((number >> 8U) & 0xFFU);
  for (std::size_t i = 2U; i < 8U; ++i) {
    frame.data[i] = in.Byte();
  }
  arrived.push_back(frame);
  fake::CanFeed(frame);
}
} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, std::size_t size) {
  fake::Reset();
  FuzzInput in{data, size};
  stm::CanController can{Config()};
  FUZZ_CHECK(can.EnsureReady() == kb::Status::Ok);
  std::vector<fake::Frame> arrived;
  std::size_t next = 0U; // the lowest number the next delivered frame may have
  bool overflow = false;
  while (!in.Done() && (arrived.size() < 4096U)) {
    const uint8_t op = in.Byte();
    switch (op & 3U) {
    case 0U:
    case 1U:
      Feed(in, op, arrived);
      break;
    case 2U:
      fake::CanRxInterrupt((op & 4U) != 0U);
      break;
    default: {
      kb::iface::CanFrame got{};
      const kb::Status status = can.Receive(got, kb::Milliseconds{0U});
      if (status == kb::Status::Ok) {
        const std::size_t number =
            static_cast<std::size_t>(got.data[0]) | (static_cast<std::size_t>(got.data[1]) << 8U);
        FUZZ_CHECK((number >= next) && (number < arrived.size()));
        FUZZ_CHECK((number == next) || overflow);
        const fake::Frame& want = arrived[number];
        FUZZ_CHECK((got.id == want.id) && (got.extended == want.extended));
        FUZZ_CHECK((got.remote == want.remote) && (got.dlc == ((want.dlc > 8U) ? 8U : want.dlc)));
        for (std::size_t i = 0U; i < 8U; ++i) {
          FUZZ_CHECK(got.data[i] == want.data[i]);
        }
        next = number + 1U;
      } else {
        FUZZ_CHECK((status == kb::Status::Overflow) || (status == kb::Status::Timeout));
        overflow = overflow || (status == kb::Status::Overflow);
      }
      break;
    }
    }
  }
  return 0;
}
