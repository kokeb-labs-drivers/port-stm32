// The real DMA boundary (src/boundary/dma.cpp, spi_dma.cpp, adc_stream.cpp) over fake registers:
// which stream or channel each call reaches, which bits it writes and reads, at their positions in
// the reference manuals (RM0090 for the F4 streams, RM0440 for the G4 channels and DMAMUX). Test
// code. SPDX-License-Identifier: MIT
// Copyright (c) 2026 Kokeb Labs
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "kb/port/stm32/dma.hpp"
#include "kb/port/stm32/irq.hpp"
#include "kb/port/stm32/spi_dma.hpp"
#include "sdk.hpp"
#include "support.hpp"

namespace sdk = kb::port::stm32::sdk;
namespace d = kb::dma;
using stm::DmaWidth;

namespace {

constexpr bool kStreams = kF4;
constexpr uint8_t kFirst = kStreams ? 0U : 1U; // the first stream or channel number of an engine
constexpr uint32_t kIllegal = stm::port_code::kInvalidArgument;

// The streams of the device by dispatch index (0 to 15), with their NVIC lines.
const std::array<IRQn_Type, 16> kIrqs{
#if defined(KB_FAKE_STM32F4)
    DMA1_Stream0_IRQn, DMA1_Stream1_IRQn, DMA1_Stream2_IRQn, DMA1_Stream3_IRQn,
    DMA1_Stream4_IRQn, DMA1_Stream5_IRQn, DMA1_Stream6_IRQn, DMA1_Stream7_IRQn,
    DMA2_Stream0_IRQn, DMA2_Stream1_IRQn, DMA2_Stream2_IRQn, DMA2_Stream3_IRQn,
    DMA2_Stream4_IRQn, DMA2_Stream5_IRQn, DMA2_Stream6_IRQn, DMA2_Stream7_IRQn};
#else
    DMA1_Channel1_IRQn, DMA1_Channel2_IRQn, DMA1_Channel3_IRQn, DMA1_Channel4_IRQn,
    DMA1_Channel5_IRQn, DMA1_Channel6_IRQn, DMA1_Channel7_IRQn, DMA1_Channel8_IRQn,
    DMA2_Channel1_IRQn, DMA2_Channel2_IRQn, DMA2_Channel3_IRQn, DMA2_Channel4_IRQn,
    DMA2_Channel5_IRQn, DMA2_Channel6_IRQn, DMA2_Channel7_IRQn, DMA2_Channel8_IRQn};
#endif

struct Regs {
  volatile uint32_t* control;
  volatile uint32_t* items;
  volatile uint32_t* peripheral;
  volatile uint32_t* memory;
};
Regs RegsOf(std::size_t index) {
#if defined(KB_FAKE_STM32F4)
  DMA_Stream_TypeDef& s = kb_fake_dma_stream[index];
  return {&s.CR, &s.NDTR, &s.PAR, &s.M0AR};
#else
  DMA_Channel_TypeDef& s = kb_fake_dma_channel[index];
  return {&s.CCR, &s.CNDTR, &s.CPAR, &s.CMAR};
#endif
}

void Clear() {
  Fresh();
  std::memset(static_cast<void*>(kb_fake_dma), 0, sizeof(kb_fake_dma));
#if defined(KB_FAKE_STM32F4)
  std::memset(static_cast<void*>(kb_fake_dma_stream), 0, sizeof(kb_fake_dma_stream));
#else
  std::memset(static_cast<void*>(kb_fake_dma_channel), 0, sizeof(kb_fake_dma_channel));
  std::memset(static_cast<void*>(kb_fake_dmamux), 0, sizeof(kb_fake_dmamux));
#endif
}

struct Stream {
  uint8_t engine;
  uint8_t stream;
  std::size_t index;
};
std::array<Stream, 16> AllStreams() {
  std::array<Stream, 16> all{};
  for (std::size_t i = 0U; i < 16U; ++i) {
    all[i] = {static_cast<uint8_t>((i / 8U) + 1U), static_cast<uint8_t>((i % 8U) + kFirst), i};
  }
  return all;
}

sdk::DmaProgram Program(const Stream& s, DmaWidth width, d::Direction dir, d::ChannelMode mode,
                        d::ChannelPriority priority, uint16_t request) {
  sdk::DmaProgram p{};
  p.assignment.engine = s.engine;
  p.assignment.stream = s.stream;
  p.assignment.request = request;
  p.assignment.priority = priority;
  p.assignment.mode = mode;
  p.peripheral = {0x40013030U, width, dir};
  return p;
}

} // namespace

KB_TEST("dma boundary: the dispatch index of every engine and stream number") {
  for (uint8_t engine = 0U; engine < 4U; ++engine) {
    for (uint8_t stream = 0U; stream < 12U; ++stream) {
      const bool has =
          ((engine == 1U) || (engine == 2U)) && (stream >= kFirst) && (stream < (kFirst + 8U));
      const uint8_t want =
          has ? static_cast<uint8_t>(((engine - 1U) * 8U) + (stream - kFirst)) : sdk::kDmaNoIndex;
      KB_CHECK_EQ(sdk::DmaIndex(engine, stream), want);
    }
  }
}

KB_TEST("dma boundary: the request numbers of the family's router") {
  const uint16_t last = kF4 ? 7U : 127U; // CHSEL, or DMAMUX request ID
  KB_CHECK(sdk::DmaRequestValid(0U));
  KB_CHECK(sdk::DmaRequestValid(last));
  KB_CHECK(!sdk::DmaRequestValid(static_cast<uint16_t>(last + 1U)));
}

KB_TEST("dma boundary: configure writes the control word of exactly its stream") {
  const std::array<DmaWidth, 3> widths{DmaWidth::Byte, DmaWidth::HalfWord, DmaWidth::Word};
  for (const Stream& s : AllStreams()) {
    for (uint32_t size = 0U; size < 3U; ++size) {
      for (const bool out : {false, true}) {
        Clear();
        const auto dir = out ? d::Direction::ToDevice : d::Direction::FromDevice;
        const auto mode = out ? d::ChannelMode::Normal : d::ChannelMode::Circular;
        const auto priority = out ? d::ChannelPriority::VeryHigh : d::ChannelPriority::Medium;
        const uint16_t request = 5U;
        KB_CHECK_EQ(sdk::DmaConfigure(Program(s, widths[size], dir, mode, priority, request)),
                    stm::hal::kOk);
        const auto level = static_cast<uint32_t>(priority);
        // F4 RM0090 SxCR: MINC 10, PSIZE 11, MSIZE 13, PL 16, DIR 6, CIRC 8, CHSEL 25.
        // G4 RM0440 CCRx: MINC 7, PSIZE 8, MSIZE 10, PL 12, DIR 4, CIRC 5.
        const uint32_t want =
            kF4 ? (0x400U | (size << 11U) | (size << 13U) | (level << 16U) |
                   (out ? 0x40U : 0x100U) | (static_cast<uint32_t>(request) << 25U))
                : (0x80U | (size << 8U) | (size << 10U) | (level << 12U) | (out ? 0x10U : 0x20U));
        for (std::size_t i = 0U; i < 16U; ++i) {
          KB_CHECK_EQ(*RegsOf(i).control, (i == s.index) ? want : 0U);
          KB_CHECK_EQ(*RegsOf(i).peripheral, (i == s.index) ? 0x40013030U : 0U);
#if !defined(KB_FAKE_STM32F4)
          KB_CHECK_EQ(kb_fake_dmamux[i].CCR, (i == s.index) ? uint32_t{request} : 0U);
#endif
        }
        KB_CHECK(fake::ClockEnabled((s.engine == 2U) ? "DMA2" : "DMA1"));
        KB_CHECK(!fake::ClockEnabled((s.engine == 2U) ? "DMA1" : "DMA2"));
        KB_CHECK_EQ(fake::ClockEnabled("DMAMUX1"), !kF4);
      }
    }
  }
}

KB_TEST("dma boundary: a stream the family does not have is refused and nothing is written") {
  const std::array<Stream, 4> bad{{{0U, kFirst, 0U},
                                   {3U, kFirst, 0U},
                                   {1U, static_cast<uint8_t>(kFirst + 8U), 0U},
                                   {2U, static_cast<uint8_t>(kFirst + 8U), 0U}}};
  for (const Stream& s : bad) {
    Clear();
    KB_CHECK_EQ(sdk::DmaConfigure(Program(s, DmaWidth::Byte, d::Direction::ToDevice,
                                          d::ChannelMode::Normal, d::ChannelPriority::Low, 1U)),
                kIllegal);
    for (std::size_t i = 0U; i < 16U; ++i) {
      KB_CHECK_EQ(*RegsOf(i).control, 0U);
    }
    sdk::DmaArm(s.engine, s.stream, 0x20000000U, 4U, stm::kDmaFlagComplete);
    sdk::DmaDisable(s.engine, s.stream);
    sdk::DmaReset(s.engine, s.stream);
    sdk::DmaClearFlag(s.engine, s.stream, stm::kDmaFlagComplete);
    sdk::DmaIrqEnable(s.engine, s.stream, true);
    KB_CHECK(!sdk::DmaEnabled(s.engine, s.stream));
    KB_CHECK_EQ(sdk::DmaRemaining(s.engine, s.stream), 0U);
    KB_CHECK_EQ(sdk::DmaFlags(s.engine, s.stream), 0U);
    for (const IRQn_Type irq : kIrqs) {
      KB_CHECK(!fake::IrqEnabled(irq));
    }
    for (std::size_t i = 0U; i < 16U; ++i) {
      KB_CHECK_EQ(*RegsOf(i).control, 0U);
      KB_CHECK_EQ(*RegsOf(i).memory, 0U);
    }
  }
}

KB_TEST("dma boundary: arm sets the address, count and exactly the asked interrupt enables") {
  struct Enable {
    uint32_t flag;
    uint32_t bit;
  };
  // DMEIE exists on the F4 streams only.
  const std::array<Enable, 4> enables{{{stm::kDmaFlagComplete, kF4 ? 0x10U : 0x2U},
                                       {stm::kDmaFlagHalf, kF4 ? 0x8U : 0x4U},
                                       {stm::kDmaFlagTransferError, kF4 ? 0x4U : 0x8U},
                                       {stm::kDmaFlagDirectError, kF4 ? 0x2U : 0x0U}}};
  constexpr uint32_t kEn = 1U;
  constexpr uint32_t kKept = 0x400U; // a bit that is not an enable
  for (const Stream& s : AllStreams()) {
    for (const Enable& e : enables) {
      Clear();
      const Regs r = RegsOf(s.index);
      *r.control = kKept | (kF4 ? 0x1EU : 0xEU); // every enable left from the transfer before
      sdk::DmaArm(s.engine, s.stream, 0x20001000U, 77U, e.flag);
      KB_CHECK_EQ(*r.control, kKept | e.bit | kEn);
      KB_CHECK_EQ(*r.memory, 0x20001000U);
      KB_CHECK_EQ(*r.items, 77U);
    }
  }
}

KB_TEST("dma boundary: enabled, disable, remaining and reset act on their stream") {
  for (const Stream& s : AllStreams()) {
    Clear();
    const Regs r = RegsOf(s.index);
    KB_CHECK(!sdk::DmaEnabled(s.engine, s.stream));
    *r.control = 0x401U;
    *r.items = 0x12345U;
    KB_CHECK(sdk::DmaEnabled(s.engine, s.stream));
    KB_CHECK_EQ(sdk::DmaRemaining(s.engine, s.stream), 0x2345U); // NDTR / CNDTR are 16 bits
    sdk::DmaDisable(s.engine, s.stream);
    KB_CHECK_EQ(*r.control, 0x400U);
    KB_CHECK(!sdk::DmaEnabled(s.engine, s.stream));
    sdk::DmaReset(s.engine, s.stream);
    KB_CHECK_EQ(*r.control, 0U);
    KB_CHECK_EQ(*r.items, 0U);
  }
}

KB_TEST("dma boundary: each flag is read and cleared at its own bit") {
  struct Bit {
    uint32_t flag;
    uint32_t bit;
  };
#if defined(KB_FAKE_STM32F4)
  // LISR/HISR: six bits per stream from 0, 6, 16 and 22; FEIF 0, DMEIF 2, TEIF 3, HTIF 4, TCIF 5.
  const std::array<Bit, 5> bits{{{stm::kDmaFlagFifoError, 0U},
                                 {stm::kDmaFlagDirectError, 2U},
                                 {stm::kDmaFlagTransferError, 3U},
                                 {stm::kDmaFlagHalf, 4U},
                                 {stm::kDmaFlagComplete, 5U}}};
  const std::array<uint32_t, 4> shifts{0U, 6U, 16U, 22U};
#else
  // ISR: four bits per channel; GIF 0, TCIF 1, HTIF 2, TEIF 3.
  const std::array<Bit, 3> bits{
      {{stm::kDmaFlagComplete, 1U}, {stm::kDmaFlagHalf, 2U}, {stm::kDmaFlagTransferError, 3U}}};
#endif
  for (const Stream& s : AllStreams()) {
    for (const Bit& b : bits) {
      Clear();
      DMA_TypeDef& e = kb_fake_dma[s.engine];
#if defined(KB_FAKE_STM32F4)
      const bool low = s.stream < 4U;
      const uint32_t value = 1U << (shifts[s.stream % 4U] + b.bit);
      (low ? e.LISR : e.HISR) = value;
      KB_CHECK_EQ(sdk::DmaFlags(s.engine, s.stream), b.flag);
      sdk::DmaClearFlag(s.engine, s.stream, b.flag);
      KB_CHECK_EQ(e.LIFCR, low ? value : 0U);
      KB_CHECK_EQ(e.HIFCR, low ? 0U : value);
#else
      const uint32_t value = 1U << ((4U * (s.stream - 1U)) + b.bit);
      e.ISR = value;
      KB_CHECK_EQ(sdk::DmaFlags(s.engine, s.stream), b.flag);
      sdk::DmaClearFlag(s.engine, s.stream, b.flag);
      KB_CHECK_EQ(e.IFCR, value);
#endif
    }
  }
}

KB_TEST("dma boundary: the NVIC line of each stream takes the priority and is switched") {
  for (const Stream& s : AllStreams()) {
    Clear();
    const IRQn_Type irq = kIrqs[s.index];
    sdk::DmaIrqPriority(s.engine, s.stream, 9U);
    KB_CHECK_EQ(fake::IrqPriority(irq), 9U);
    KB_CHECK_EQ(sdk::DmaIrqPriorityRead(s.engine, s.stream), 9U);
    sdk::DmaIrqEnable(s.engine, s.stream, true);
    KB_CHECK(fake::IrqEnabled(irq));
    sdk::DmaIrqEnable(s.engine, s.stream, false);
    KB_CHECK(!fake::IrqEnabled(irq));
  }
}

extern "C" {
#if defined(KB_FAKE_STM32F4)
void DMA1_Stream0_IRQHandler(void);
void DMA1_Stream1_IRQHandler(void);
void DMA1_Stream2_IRQHandler(void);
void DMA1_Stream3_IRQHandler(void);
void DMA1_Stream4_IRQHandler(void);
void DMA1_Stream5_IRQHandler(void);
void DMA1_Stream6_IRQHandler(void);
void DMA1_Stream7_IRQHandler(void);
void DMA2_Stream0_IRQHandler(void);
void DMA2_Stream1_IRQHandler(void);
void DMA2_Stream2_IRQHandler(void);
void DMA2_Stream3_IRQHandler(void);
void DMA2_Stream4_IRQHandler(void);
void DMA2_Stream5_IRQHandler(void);
void DMA2_Stream6_IRQHandler(void);
void DMA2_Stream7_IRQHandler(void);
#else
void DMA1_Channel1_IRQHandler(void);
void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void);
void DMA1_Channel4_IRQHandler(void);
void DMA1_Channel5_IRQHandler(void);
void DMA1_Channel6_IRQHandler(void);
void DMA1_Channel7_IRQHandler(void);
void DMA1_Channel8_IRQHandler(void);
void DMA2_Channel1_IRQHandler(void);
void DMA2_Channel2_IRQHandler(void);
void DMA2_Channel3_IRQHandler(void);
void DMA2_Channel4_IRQHandler(void);
void DMA2_Channel5_IRQHandler(void);
void DMA2_Channel6_IRQHandler(void);
void DMA2_Channel7_IRQHandler(void);
void DMA2_Channel8_IRQHandler(void);
#endif
}

KB_TEST("dma boundary: the vector of an unowned stream switches off its own line only") {
  const std::array<void (*)(void), 16> vectors{
#if defined(KB_FAKE_STM32F4)
      DMA1_Stream0_IRQHandler, DMA1_Stream1_IRQHandler, DMA1_Stream2_IRQHandler,
      DMA1_Stream3_IRQHandler, DMA1_Stream4_IRQHandler, DMA1_Stream5_IRQHandler,
      DMA1_Stream6_IRQHandler, DMA1_Stream7_IRQHandler, DMA2_Stream0_IRQHandler,
      DMA2_Stream1_IRQHandler, DMA2_Stream2_IRQHandler, DMA2_Stream3_IRQHandler,
      DMA2_Stream4_IRQHandler, DMA2_Stream5_IRQHandler, DMA2_Stream6_IRQHandler,
      DMA2_Stream7_IRQHandler};
#else
      DMA1_Channel1_IRQHandler, DMA1_Channel2_IRQHandler, DMA1_Channel3_IRQHandler,
      DMA1_Channel4_IRQHandler, DMA1_Channel5_IRQHandler, DMA1_Channel6_IRQHandler,
      DMA1_Channel7_IRQHandler, DMA1_Channel8_IRQHandler, DMA2_Channel1_IRQHandler,
      DMA2_Channel2_IRQHandler, DMA2_Channel3_IRQHandler, DMA2_Channel4_IRQHandler,
      DMA2_Channel5_IRQHandler, DMA2_Channel6_IRQHandler, DMA2_Channel7_IRQHandler,
      DMA2_Channel8_IRQHandler};
#endif
  for (std::size_t v = 0U; v < vectors.size(); ++v) {
    Clear();
    for (const IRQn_Type irq : kIrqs) {
      HAL_NVIC_EnableIRQ(irq);
    }
    vectors[v]();
    for (std::size_t i = 0U; i < kIrqs.size(); ++i) {
      KB_CHECK_EQ(fake::IrqEnabled(kIrqs[i]), i != v);
    }
  }
}

KB_TEST("dma boundary: the stop bound is 10 us of cycles, never below 1024") {
  Clear();
  SystemCoreClock = 16000000U;
  KB_CHECK_EQ(sdk::DmaStopBoundCycles(), 1024U);
  SystemCoreClock = 102400000U;
  KB_CHECK_EQ(sdk::DmaStopBoundCycles(), 1024U);
  SystemCoreClock = 170000000U;
  KB_CHECK_EQ(sdk::DmaStopBoundCycles(), 1700U);
}

// --- SPI by DMA ----------------------------------------------------------------------------------

namespace {
constexpr uint8_t kSpiCount = kF4 ? 6U : 4U; // the SPIs of the fake device

void ClearSpi() {
  Clear();
  std::memset(static_cast<void*>(kb_fake_spi), 0, sizeof(kb_fake_spi));
}
} // namespace

KB_TEST("spi dma boundary: the data register of each instance; none for a missing one") {
  for (uint8_t i = 1U; i <= kSpiCount; ++i) {
    const auto want = reinterpret_cast<std::uintptr_t>(&kb_fake_spi[i].DR);
    KB_CHECK_EQ(sdk::SpiDmaTxRegister(i), want);
    KB_CHECK_EQ(sdk::SpiDmaRxRegister(i), want);
  }
  for (const uint8_t missing : {uint8_t{0U}, uint8_t{kF4 ? 7U : 5U}, uint8_t{7U}}) {
    KB_CHECK_EQ(sdk::SpiDmaTxRegister(missing), 0U);
    KB_CHECK_EQ(sdk::SpiDmaRxRegister(missing), 0U);
  }
}

KB_TEST("spi dma boundary: prepare, go and finish write the request enables of one instance") {
  for (uint8_t i = 1U; i <= kSpiCount; ++i) {
    ClearSpi();
    KB_CHECK_EQ(sdk::SpiDmaPrepare(i, 0U), kIllegal);
    KB_CHECK_EQ(sdk::SpiDmaPrepare(i, 0x10000U), kIllegal);
    KB_CHECK_EQ(kb_fake_spi[i].CR2, 0U);
    KB_CHECK_EQ(sdk::SpiDmaPrepare(i, 1U), stm::hal::kOk);
    KB_CHECK_EQ(sdk::SpiDmaPrepare(i, 0xFFFFU), stm::hal::kOk);
    KB_CHECK_EQ(kb_fake_spi[i].CR2, 0x1U); // RXDMAEN first
    KB_CHECK_EQ(kb_fake_spi[i].CR1, 0U);
    sdk::SpiDmaGo(i);
    KB_CHECK_EQ(kb_fake_spi[i].CR2, 0x3U);  // then TXDMAEN
    KB_CHECK_EQ(kb_fake_spi[i].CR1, 0x40U); // then SPE
    kb_fake_spi[i].CR2 = 0x8003U;
    sdk::SpiDmaFinish(i);
    KB_CHECK_EQ(kb_fake_spi[i].CR2, 0x8000U);
    for (uint8_t other = 1U; other <= kSpiCount; ++other) {
      if (other != i) {
        KB_CHECK_EQ(kb_fake_spi[other].CR1, 0U);
        KB_CHECK_EQ(kb_fake_spi[other].CR2, 0U);
      }
    }
  }
  KB_CHECK_EQ(sdk::SpiDmaPrepare(0U, 4U), kIllegal);
  sdk::SpiDmaGo(0U);
  sdk::SpiDmaFinish(0U);
}

KB_TEST("spi dma boundary: each error flag and busy are read from SR") {
  ClearSpi();
  struct Flag {
    uint32_t sr;
    uint32_t error;
  };
  const std::array<Flag, 3> flags{
      {{0x40U, sdk::kSpiDmaOverrun}, {0x20U, sdk::kSpiDmaModeFault}, {0x10U, sdk::kSpiDmaCrc}}};
  for (const Flag& f : flags) {
    kb_fake_spi[2].SR = f.sr;
    KB_CHECK_EQ(sdk::SpiDmaErrors(2U), f.error);
    KB_CHECK(sdk::SpiDmaIdle(2U));
  }
  kb_fake_spi[2].SR = 0x80U; // BSY
  KB_CHECK_EQ(sdk::SpiDmaErrors(2U), 0U);
  KB_CHECK(!sdk::SpiDmaIdle(2U));
  KB_CHECK_EQ(sdk::SpiDmaErrors(0U), 0U);
  KB_CHECK(sdk::SpiDmaIdle(0U)); // nothing to wait for
}

// --- ADC stream ----------------------------------------------------------------------------------

namespace {
constexpr uint8_t kAdcCount = 2U; // ADC1 and ADC2 of the fake device

void ClearAdc() {
  Clear();
  std::memset(static_cast<void*>(kb_fake_adc), 0, sizeof(kb_fake_adc));
}
} // namespace

KB_TEST("adc stream boundary: open refuses a missing instance and a bad channel count") {
  ClearAdc();
  const std::array<uint8_t, 17> many{};
  const std::array<uint8_t, 1> one{3U};
  const auto medium = stm::AdcSampling::Medium;
  KB_CHECK_EQ(sdk::AdcStreamOpen(0U, one, medium, 0U), kIllegal);
  KB_CHECK_EQ(sdk::AdcStreamOpen(6U, one, medium, 0U), kIllegal);
  KB_CHECK_EQ(sdk::AdcStreamOpen(1U, std::span<const uint8_t>{}, medium, 0U), kIllegal);
  KB_CHECK_EQ(sdk::AdcStreamOpen(1U, many, medium, 0U), kIllegal);
  KB_CHECK_EQ(fake::Calls("HAL_ADC_Init"), 0U);
  KB_CHECK_EQ(sdk::AdcStreamOpen(1U, std::span{many}.first(16U), medium, 0U), stm::hal::kOk);
  KB_CHECK_EQ(fake::Calls("HAL_ADC_ConfigChannel"), 16U);
}

KB_TEST("adc stream boundary: open calibrates once and configures every channel") {
  ClearAdc();
  const std::array<uint8_t, 3> channels{1U, 2U, 7U};
#if defined(KB_FAKE_STM32F4)
  const std::array<uint32_t, 3> times{ADC_SAMPLETIME_15CYCLES, ADC_SAMPLETIME_84CYCLES,
                                      ADC_SAMPLETIME_480CYCLES};
  const uint32_t last_channel = 7U;
#else
  const std::array<uint32_t, 3> times{ADC_SAMPLETIME_6CYCLES_5, ADC_SAMPLETIME_47CYCLES_5,
                                      ADC_SAMPLETIME_640CYCLES_5};
  const uint32_t last_channel = __LL_ADC_DECIMAL_NB_TO_CHANNEL(7U);
#endif
  for (std::size_t t = 0U; t < times.size(); ++t) {
    KB_CHECK_EQ(sdk::AdcStreamOpen(2U, channels, static_cast<stm::AdcSampling>(t), 0U),
                stm::hal::kOk);
    KB_CHECK_EQ(fake::AdcLastChannel(), last_channel);
    KB_CHECK_EQ(fake::AdcLastSampling(), times[t]);
  }
  KB_CHECK_EQ(fake::Calls("HAL_ADC_ConfigChannel"), 9U);
  KB_CHECK_EQ(fake::Calls("HAL_ADCEx_Calibration_Start"), kF4 ? 0U : 3U);
  fake::Fail("HAL_ADC_Init", HAL_ERROR, 4U);
  KB_CHECK_EQ(sdk::AdcStreamOpen(2U, channels, stm::AdcSampling::Short, 0U), Code(HAL_ERROR, 4U));
  KB_CHECK_EQ(fake::Calls("HAL_ADC_ConfigChannel"), 9U); // nothing after a failed init
  fake::Fail("HAL_ADC_ConfigChannel", HAL_BUSY, 2U);
  KB_CHECK_EQ(sdk::AdcStreamOpen(2U, channels, stm::AdcSampling::Short, 0U), Code(HAL_BUSY, 2U));
  KB_CHECK_EQ(fake::Calls("HAL_ADC_ConfigChannel"), 10U); // stops at the first failure
}

KB_TEST("adc stream boundary: length, data register, DMA bits, overrun, stop and close") {
  for (uint8_t i = 1U; i <= kAdcCount; ++i) {
    ClearAdc();
    ADC_TypeDef& a = kb_fake_adc[i];
    const std::array<uint8_t, 2> channels{0U, 1U};
    KB_REQUIRE(sdk::AdcStreamOpen(i, channels, stm::AdcSampling::Medium, 0U) == stm::hal::kOk);
    a.SQR1 = kF4 ? (5U << 20U) : 5U; // L = conversions - 1
    KB_CHECK_EQ(sdk::AdcStreamConversions(i), 6U);
    KB_CHECK_EQ(sdk::AdcStreamDataRegister(i), reinterpret_cast<std::uintptr_t>(&a.DR));
    KB_CHECK_EQ(sdk::AdcStreamStart(i), stm::hal::kOk);
    KB_CHECK_EQ(kF4 ? a.CR2 : a.CFGR, kF4 ? 0x300U : 0x3U);
    KB_CHECK(!sdk::AdcStreamTakeOverrun(i));
    (kF4 ? a.SR : a.ISR) = kF4 ? 0x20U : 0x10U;
    KB_CHECK(sdk::AdcStreamTakeOverrun(i));
    KB_CHECK_EQ(kF4 ? a.SR : a.ISR, kF4 ? ~0x20U : 0x10U); // rc_w0 on F4, rc_w1 on G4
    (kF4 ? a.CR2 : a.CFGR) |= 0x80000000U;
    KB_CHECK_EQ(sdk::AdcStreamStop(i), stm::hal::kOk);
    KB_CHECK_EQ(kF4 ? a.CR2 : a.CFGR, 0x80000000U);
    KB_CHECK_EQ(sdk::AdcStreamClose(i), stm::hal::kOk);
    KB_CHECK_EQ(fake::Calls("HAL_ADC_DeInit"), 1U);
  }
  ClearAdc();
  for (const uint8_t missing : {uint8_t{0U}, uint8_t{6U}}) {
    KB_CHECK_EQ(sdk::AdcStreamConversions(missing), 0U);
    KB_CHECK_EQ(sdk::AdcStreamDataRegister(missing), 0U);
    KB_CHECK_EQ(sdk::AdcStreamStart(missing), kIllegal);
    KB_CHECK(!sdk::AdcStreamTakeOverrun(missing));
    KB_CHECK_EQ(sdk::AdcStreamStop(missing), kIllegal);
    KB_CHECK_EQ(sdk::AdcStreamClose(missing), kIllegal);
  }
}

KB_TEST("adc stream boundary: the channels are ranked in order, with the scan Init and clock") {
  const std::array<uint8_t, 16> channels{15U, 14U, 13U, 12U, 11U, 10U, 9U, 8U,
                                         7U,  6U,  5U,  4U,  3U,  2U,  1U, 0U};
#if defined(KB_FAKE_STM32F4)
  const std::array<uint32_t, 16> ranks{1U, 2U,  3U,  4U,  5U,  6U,  7U,  8U,
                                       9U, 10U, 11U, 12U, 13U, 14U, 15U, 16U};
  const std::array<const char*, 3> clocks{"ADC1", "ADC2", "ADC3"};
#else
  const std::array<uint32_t, 16> ranks{
      ADC_REGULAR_RANK_1,  ADC_REGULAR_RANK_2,  ADC_REGULAR_RANK_3,  ADC_REGULAR_RANK_4,
      ADC_REGULAR_RANK_5,  ADC_REGULAR_RANK_6,  ADC_REGULAR_RANK_7,  ADC_REGULAR_RANK_8,
      ADC_REGULAR_RANK_9,  ADC_REGULAR_RANK_10, ADC_REGULAR_RANK_11, ADC_REGULAR_RANK_12,
      ADC_REGULAR_RANK_13, ADC_REGULAR_RANK_14, ADC_REGULAR_RANK_15, ADC_REGULAR_RANK_16};
  const std::array<const char*, 5> clocks{"ADC12", "ADC12", "ADC345", "ADC345", "ADC345"};
#endif
  for (uint8_t n = 1U; n <= clocks.size(); ++n) {
    ClearAdc();
    KB_CHECK_EQ(sdk::AdcStreamOpen(n, channels, stm::AdcSampling::Short, 0x0340U), stm::hal::kOk);
    for (const char* name : {"ADC1", "ADC2", "ADC3", "ADC12", "ADC345"}) {
      KB_CHECK_EQ(fake::ClockEnabled(name), std::strcmp(name, clocks[n - 1U]) == 0);
    }
    const ADC_InitTypeDef& i = fake::AdcInit();
    KB_CHECK_EQ(i.ClockPrescaler, ADC_CLOCK_SYNC_PCLK_DIV4);
    KB_CHECK_EQ(i.ContinuousConvMode, DISABLE); // one pass per trigger
    KB_CHECK_EQ(i.DiscontinuousConvMode, DISABLE);
    KB_CHECK_EQ(i.ExternalTrigConv, 0x0340U);
    KB_CHECK_EQ(i.ExternalTrigConvEdge, ADC_EXTERNALTRIGCONVEDGE_RISING);
    KB_CHECK_EQ(i.NbrOfConversion, 16U);
    KB_CHECK_EQ(i.EOCSelection, ADC_EOC_SEQ_CONV);
    KB_CHECK_EQ(i.Resolution, ADC_RESOLUTION_12B);
    KB_CHECK_EQ(i.DataAlign, ADC_DATAALIGN_RIGHT);
    KB_CHECK_EQ(i.DMAContinuousRequests, ENABLE); // requests go on: the ring is circular
#if defined(KB_FAKE_STM32F4)
    KB_CHECK_EQ(i.ScanConvMode, ENABLE);
#else
    KB_CHECK_EQ(i.ScanConvMode, ADC_SCAN_ENABLE);
    KB_CHECK_EQ(i.Overrun, ADC_OVR_DATA_PRESERVED); // an overrun stops the requests visibly
    KB_CHECK_EQ(i.LowPowerAutoWait, DISABLE);
    KB_CHECK_EQ(i.OversamplingMode, DISABLE);
#endif
    KB_REQUIRE(fake::AdcConfs().size() == 16U);
    for (std::size_t r = 0U; r < 16U; ++r) {
      const ADC_ChannelConfTypeDef& c = fake::AdcConfs()[r];
#if defined(KB_FAKE_STM32F4)
      KB_CHECK_EQ(c.Channel, uint32_t{channels[r]});
#else
      KB_CHECK_EQ(c.Channel, __LL_ADC_DECIMAL_NB_TO_CHANNEL(uint32_t{channels[r]}));
      KB_CHECK_EQ(c.SingleDiff, ADC_SINGLE_ENDED);
      KB_CHECK_EQ(c.OffsetNumber, ADC_OFFSET_NONE);
#endif
      KB_CHECK_EQ(c.Rank, ranks[r]);
    }
    KB_CHECK_EQ(sdk::AdcStreamClose(n), stm::hal::kOk);
  }
}

// --- data cache and MPU
// ----------------------------------------------------------------------------

KB_TEST("dma boundary: cache maintenance by 32-byte line, whole range, only with the cache on") {
  for (const bool invalidate : {false, true}) {
    const auto run = [invalidate](std::uintptr_t address, std::size_t bytes) {
      kb_fake_scb.DCCMVAC = {};
      kb_fake_scb.DCIMVAC = {};
      kb_fake_scb.DCCMVAC.count = 0U;
      kb_fake_scb.DCIMVAC.count = 0U;
      if (invalidate) {
        sdk::CacheInvalidate(address, bytes);
        KB_CHECK_EQ(kb_fake_scb.DCCMVAC.count, 0U);
        return kb_fake_scb.DCIMVAC;
      }
      sdk::CacheClean(address, bytes);
      KB_CHECK_EQ(kb_fake_scb.DCIMVAC.count, 0U);
      return kb_fake_scb.DCCMVAC;
    };
    kb_fake_scb.CCR = 0U;
    KB_CHECK_EQ(run(0x24000000U, 64U).count, 0U); // cache off
    kb_fake_scb.CCR = 1U << 16U;
    KB_CHECK_EQ(run(0x24000001U, 0U).count, 0U); // nothing, unaligned too
    KB_CHECK_EQ(run(0x24000000U, 1U).count, 1U);
    KbFakeCacheLog log = run(0x24000000U, 64U);
    KB_CHECK_EQ(log.count, 2U);
    KB_CHECK_EQ(log.line[0], 0x24000000U);
    KB_CHECK_EQ(log.line[1], 0x24000020U);
    log = run(0x2400001FU, 2U); // two bytes over a line boundary: both lines
    KB_CHECK_EQ(log.count, 2U);
    KB_CHECK_EQ(log.line[0], 0x24000000U);
    KB_CHECK_EQ(log.line[1], 0x24000020U);
  }
  KB_CHECK(sdk::DataCacheOn());
  kb_fake_scb.CCR = 0U;
  KB_CHECK(!sdk::DataCacheOn());
}

namespace {
// An MPU region of 2^log2 bytes with the given attributes (ARMv7-M RASR).
void Region(uint32_t n, uint32_t base, uint32_t log2, uint32_t tex, bool c, uint32_t srd = 0U,
            bool enabled = true) {
  kb_fake_mpu.RBAR.region[n] = base | n;
  kb_fake_mpu.RASR.region[n] = ((log2 - 1U) << 1U) | (srd << 8U) | (c ? (1U << 17U) : 0U) |
                               (tex << 19U) | (enabled ? 1U : 0U);
}
void MpuOn(uint32_t regions) {
  for (uint32_t n = 0U; n < 16U; ++n) {
    kb_fake_mpu.RBAR.region[n] = 0U;
    kb_fake_mpu.RASR.region[n] = 0U;
  }
  kb_fake_mpu.TYPE = regions << 8U;
  kb_fake_mpu.CTRL = 1U;
}
} // namespace

KB_TEST("dma boundary: a window is uncached only where the deciding MPU region says so") {
  constexpr uint32_t kBase = 0x30000000U;
  const auto uncached = [](uint32_t base, std::size_t size) {
    return sdk::MpuUncached(base, size);
  };
  MpuOn(8U);
  KB_CHECK(!uncached(kBase, 32U));   // no region: the default map is cached
  Region(0U, kBase, 15U, 1U, false); // 32 KiB, normal non-cacheable
  KB_CHECK(uncached(kBase, 32768U));
  KB_CHECK(uncached(kBase + 32736U, 32U));  // the last line
  KB_CHECK(!uncached(kBase + 32736U, 33U)); // one byte past the region
  KB_CHECK(!uncached(kBase - 32U, 64U));
  kb_fake_mpu.CTRL = 0U;
  KB_CHECK(!uncached(kBase, 32U));
  kb_fake_mpu.CTRL = 1U;
  Region(0U, kBase, 15U, 0U, false); // device or strongly ordered
  KB_CHECK(uncached(kBase, 32U));
  Region(0U, kBase, 15U, 2U, false); // TEX 010: not one of the uncached types
  KB_CHECK(!uncached(kBase, 32U));
  Region(0U, kBase, 15U, 1U, true); // cacheable
  KB_CHECK(!uncached(kBase, 32U));
  Region(0U, kBase, 15U, 0U, true);
  KB_CHECK(!uncached(kBase, 32U));
  Region(0U, kBase, 15U, 1U, false, 1U); // a disabled sub-region: not counted
  KB_CHECK(!uncached(kBase, 32U));
  Region(0U, kBase, 15U, 1U, false, 0U, false); // region off
  KB_CHECK(!uncached(kBase, 32U));
  // The highest-numbered region that covers the window decides.
  Region(0U, kBase, 15U, 1U, false);
  Region(1U, kBase, 15U, 1U, true);
  KB_CHECK(!uncached(kBase, 32U));
  Region(1U, kBase, 15U, 1U, false);
  Region(0U, kBase, 15U, 1U, true);
  KB_CHECK(uncached(kBase, 32U));
  // A later region that does not cover it, or is off, changes nothing.
  Region(2U, kBase + 0x10000U, 15U, 1U, true);
  Region(3U, kBase, 15U, 1U, true, 0U, false);
  KB_CHECK(uncached(kBase, 32U));
  // Only the regions the MPU has are read.
  MpuOn(8U);
  Region(8U, kBase, 15U, 1U, false);
  KB_CHECK(!uncached(kBase, 32U));
  MpuOn(16U);
  Region(15U, kBase, 15U, 1U, false);
  KB_CHECK(uncached(kBase, 32U));
}

KB_TEST("dma boundary: sub-priority 0, no FIFO, and the stop bound above its floor is exact") {
  for (const Stream& s : AllStreams()) {
    Clear();
    sdk::DmaIrqPriority(s.engine, s.stream, 3U);
    KB_CHECK_EQ(fake::IrqSubPriority(kIrqs[s.index]), 0U);
#if defined(KB_FAKE_STM32F4)
    kb_fake_dma_stream[s.index].FCR = 0x21U; // left by a previous owner, FIFO error interrupt on
    const auto dir = d::Direction::FromDevice;
    KB_CHECK_EQ(sdk::DmaConfigure(Program(s, DmaWidth::Byte, dir, d::ChannelMode::Normal,
                                          d::ChannelPriority::Low, 1U)),
                stm::hal::kOk);
    KB_CHECK_EQ(kb_fake_dma_stream[s.index].FCR, 0U);
#endif
  }
  SystemCoreClock = 102500000U; // 10 us is 1025 cycles
  KB_CHECK_EQ(sdk::DmaStopBoundCycles(), 1025U);
}
