// The port's vector table (src/boundary/vectors.cpp): each handler reaches the instance its name
// says (the DMA vectors are in dma_boundary/, over the real boundary). A handler of an instance the
// port does not own switches that instance's NVIC lines off and no other (no interrupt storm),
// which shows the instance it was given; the EXTI handlers call the callbacks of their own lines
// only. Test code. SPDX-License-Identifier: MIT Copyright (c) 2026 Kokeb Labs
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "kb/port/stm32/adc.hpp"
#include "kb/port/stm32/can.hpp"
#include "kb/port/stm32/gpio.hpp"
#include "kb/port/stm32/spi.hpp"
#include "kb/port/stm32/time.hpp"
#include "kb/port/stm32/uart.hpp"
#include "support.hpp"

extern "C" {
void EXTI0_IRQHandler(void);
void EXTI1_IRQHandler(void);
void EXTI2_IRQHandler(void);
void EXTI3_IRQHandler(void);
void EXTI4_IRQHandler(void);
void EXTI9_5_IRQHandler(void);
void EXTI15_10_IRQHandler(void);
#if defined(KB_FAKE_STM32F4)
void ADC_IRQHandler(void);
void CAN1_TX_IRQHandler(void);
void CAN1_RX0_IRQHandler(void);
void CAN1_SCE_IRQHandler(void);
void CAN2_TX_IRQHandler(void);
void CAN2_RX0_IRQHandler(void);
void CAN2_SCE_IRQHandler(void);
void CAN3_TX_IRQHandler(void);
void CAN3_RX0_IRQHandler(void);
void CAN3_SCE_IRQHandler(void);
void SPI5_IRQHandler(void);
void SPI6_IRQHandler(void);
void UART7_IRQHandler(void);
void UART8_IRQHandler(void);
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
void I2C1_EV_IRQHandler(void);
void I2C1_ER_IRQHandler(void);
void I2C2_EV_IRQHandler(void);
void I2C2_ER_IRQHandler(void);
void I2C3_EV_IRQHandler(void);
void I2C3_ER_IRQHandler(void);
void SPI1_IRQHandler(void);
void SPI2_IRQHandler(void);
void SPI3_IRQHandler(void);
void SPI4_IRQHandler(void);
void TIM2_IRQHandler(void);
void TIM5_IRQHandler(void);
void UART4_IRQHandler(void);
void UART5_IRQHandler(void);
void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
void USART3_IRQHandler(void);
void USART6_IRQHandler(void);
#else
void ADC1_2_IRQHandler(void);
void ADC3_IRQHandler(void);
void ADC4_IRQHandler(void);
void ADC5_IRQHandler(void);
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
void FDCAN1_IT0_IRQHandler(void);
void FDCAN2_IT0_IRQHandler(void);
void FDCAN3_IT0_IRQHandler(void);
void I2C1_EV_IRQHandler(void);
void I2C1_ER_IRQHandler(void);
void I2C2_EV_IRQHandler(void);
void I2C2_ER_IRQHandler(void);
void I2C3_EV_IRQHandler(void);
void I2C3_ER_IRQHandler(void);
void I2C4_EV_IRQHandler(void);
void I2C4_ER_IRQHandler(void);
void LPUART1_IRQHandler(void);
void SPI1_IRQHandler(void);
void SPI2_IRQHandler(void);
void SPI3_IRQHandler(void);
void SPI4_IRQHandler(void);
void TIM2_IRQHandler(void);
void TIM5_IRQHandler(void);
void UART4_IRQHandler(void);
void UART5_IRQHandler(void);
void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
void USART3_IRQHandler(void);
#endif
}

namespace {

struct Vector {
  void (*handler)(void);
  std::array<int, 3> lines; // the NVIC lines of its instance; -1 fills the rest
};
#define KB_VECTOR(name, ...)                                                                       \
  Vector {                                                                                         \
    &name##_IRQHandler, Lines(__VA_ARGS__)                                                         \
  }

constexpr std::array<int, 3> Lines(int a, int b = -1, int c = -1) {
  return {a, b, c};
}

constexpr int kNvicLines = 128;

// Every vector of the fake device of this family.
const auto& Vectors() {
#if defined(KB_FAKE_STM32F4)
  static const std::array vectors{KB_VECTOR(ADC, ADC_IRQn),
                                  KB_VECTOR(CAN1_TX, CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn),
                                  KB_VECTOR(CAN1_RX0, CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn),
                                  KB_VECTOR(CAN1_SCE, CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn),
                                  KB_VECTOR(CAN2_TX, CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn),
                                  KB_VECTOR(CAN2_RX0, CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn),
                                  KB_VECTOR(CAN2_SCE, CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn),
                                  KB_VECTOR(I2C1_EV, I2C1_EV_IRQn, I2C1_ER_IRQn),
                                  KB_VECTOR(I2C1_ER, I2C1_EV_IRQn, I2C1_ER_IRQn),
                                  KB_VECTOR(I2C2_EV, I2C2_EV_IRQn, I2C2_ER_IRQn),
                                  KB_VECTOR(I2C2_ER, I2C2_EV_IRQn, I2C2_ER_IRQn),
                                  KB_VECTOR(I2C3_EV, I2C3_EV_IRQn, I2C3_ER_IRQn),
                                  KB_VECTOR(I2C3_ER, I2C3_EV_IRQn, I2C3_ER_IRQn),
                                  KB_VECTOR(SPI1, SPI1_IRQn),
                                  KB_VECTOR(SPI2, SPI2_IRQn),
                                  KB_VECTOR(SPI3, SPI3_IRQn),
                                  KB_VECTOR(SPI4, SPI4_IRQn),
                                  KB_VECTOR(UART4, UART4_IRQn),
                                  KB_VECTOR(UART5, UART5_IRQn),
                                  KB_VECTOR(USART1, USART1_IRQn),
                                  KB_VECTOR(USART2, USART2_IRQn),
                                  KB_VECTOR(USART3, USART3_IRQn),
                                  KB_VECTOR(USART6, USART6_IRQn),
                                  KB_VECTOR(CAN3_TX, CAN3_TX_IRQn, CAN3_RX0_IRQn, CAN3_SCE_IRQn),
                                  KB_VECTOR(CAN3_RX0, CAN3_TX_IRQn, CAN3_RX0_IRQn, CAN3_SCE_IRQn),
                                  KB_VECTOR(CAN3_SCE, CAN3_TX_IRQn, CAN3_RX0_IRQn, CAN3_SCE_IRQn),
                                  KB_VECTOR(SPI5, SPI5_IRQn),
                                  KB_VECTOR(SPI6, SPI6_IRQn),
                                  KB_VECTOR(UART7, UART7_IRQn),
                                  KB_VECTOR(UART8, UART8_IRQn)};
#else
  static const std::array vectors{KB_VECTOR(ADC1_2, ADC1_2_IRQn),
                                  KB_VECTOR(ADC3, ADC3_IRQn),
                                  KB_VECTOR(ADC4, ADC4_IRQn),
                                  KB_VECTOR(ADC5, ADC5_IRQn),
                                  KB_VECTOR(FDCAN1_IT0, FDCAN1_IT0_IRQn),
                                  KB_VECTOR(FDCAN2_IT0, FDCAN2_IT0_IRQn),
                                  KB_VECTOR(FDCAN3_IT0, FDCAN3_IT0_IRQn),
                                  KB_VECTOR(I2C1_EV, I2C1_EV_IRQn, I2C1_ER_IRQn),
                                  KB_VECTOR(I2C1_ER, I2C1_EV_IRQn, I2C1_ER_IRQn),
                                  KB_VECTOR(I2C2_EV, I2C2_EV_IRQn, I2C2_ER_IRQn),
                                  KB_VECTOR(I2C2_ER, I2C2_EV_IRQn, I2C2_ER_IRQn),
                                  KB_VECTOR(I2C3_EV, I2C3_EV_IRQn, I2C3_ER_IRQn),
                                  KB_VECTOR(I2C3_ER, I2C3_EV_IRQn, I2C3_ER_IRQn),
                                  KB_VECTOR(I2C4_EV, I2C4_EV_IRQn, I2C4_ER_IRQn),
                                  KB_VECTOR(I2C4_ER, I2C4_EV_IRQn, I2C4_ER_IRQn),
                                  KB_VECTOR(LPUART1, LPUART1_IRQn),
                                  KB_VECTOR(SPI1, SPI1_IRQn),
                                  KB_VECTOR(SPI2, SPI2_IRQn),
                                  KB_VECTOR(SPI3, SPI3_IRQn),
                                  KB_VECTOR(SPI4, SPI4_IRQn),
                                  KB_VECTOR(UART4, UART4_IRQn),
                                  KB_VECTOR(UART5, UART5_IRQn),
                                  KB_VECTOR(USART1, USART1_IRQn),
                                  KB_VECTOR(USART2, USART2_IRQn),
                                  KB_VECTOR(USART3, USART3_IRQn)};
#endif
  return vectors;
}

void SetBit(void* context) noexcept {
  *static_cast<bool*>(context) = true;
}

} // namespace

KB_TEST("vectors: an unowned instance's handler switches off that instance's lines only") {
  Fresh();
  for (const Vector& v : Vectors()) {
    for (int n = 0; n < kNvicLines; ++n) {
      HAL_NVIC_EnableIRQ(static_cast<IRQn_Type>(n));
    }
    v.handler();
    for (int n = 0; n < kNvicLines; ++n) {
      const bool own = (n == v.lines[0]) || (n == v.lines[1]) || (n == v.lines[2]);
      KB_CHECK_EQ(fake::IrqEnabled(n), !own);
    }
  }
}

KB_TEST("vectors: each EXTI handler serves its own lines") {
  Fresh();
  struct Range {
    void (*handler)(void);
    uint8_t first;
    uint8_t last;
  };
  const std::array<Range, 7> ranges{{{&EXTI0_IRQHandler, 0U, 0U},
                                     {&EXTI1_IRQHandler, 1U, 1U},
                                     {&EXTI2_IRQHandler, 2U, 2U},
                                     {&EXTI3_IRQHandler, 3U, 3U},
                                     {&EXTI4_IRQHandler, 4U, 4U},
                                     {&EXTI9_5_IRQHandler, 5U, 9U},
                                     {&EXTI15_10_IRQHandler, 10U, 15U}}};
  std::array<bool, 16> hit{};
  std::array<stm::InputPin*, 16> pins{};
  alignas(stm::InputPin) static std::array<std::byte, 16U * sizeof(stm::InputPin)> storage{};
  for (uint8_t line = 0U; line < 16U; ++line) {
    stm::InputConfig config{};
    config.pin = PinId{GpioPort::D, line, 0U};
    pins[line] = ::new (&storage[line * sizeof(stm::InputPin)]) stm::InputPin{config};
    KB_REQUIRE(pins[line]->EnsureReady() == Status::Ok);
    KB_REQUIRE(pins[line]->EnableInterrupt(kb::iface::Edge::Rising, SetBit, &hit[line]) ==
               Status::Ok);
  }
  for (const Range& r : ranges) {
    hit.fill(false);
    for (uint8_t line = 0U; line < 16U; ++line) {
      fake::ExtiPending(line);
    }
    r.handler();
    for (uint8_t line = 0U; line < 16U; ++line) {
      KB_CHECK_EQ(hit[line], (line >= r.first) && (line <= r.last));
    }
  }
  for (stm::InputPin* pin : pins) {
    KB_CHECK_EQ(pin->Release(), Status::Ok);
    pin->~InputPin();
  }
}

KB_TEST("vectors: each timer handler counts the wrap of its own timer") {
  Fresh();
  stm::ClockConfig two{};
  two.timer = 2U;
  stm::ClockConfig five{};
  five.timer = 5U;
  stm::Clock clock2{two};
  stm::Clock clock5{five};
  KB_REQUIRE(clock2.Start() == Status::Ok);
  KB_REQUIRE(clock5.Start() == Status::Ok);
  kb_fake_tim[2].SR = TIM_FLAG_UPDATE;
  kb_fake_tim[5].SR = TIM_FLAG_UPDATE;
  TIM2_IRQHandler();
  KB_CHECK_EQ(kb_fake_tim[2].SR, 0U);
  KB_CHECK_EQ(kb_fake_tim[5].SR, TIM_FLAG_UPDATE);
  TIM5_IRQHandler();
  KB_CHECK_EQ(kb_fake_tim[5].SR, 0U);
}

namespace {
struct Served {
  uint8_t instance;
  void (*handler)(void);
};
} // namespace

KB_TEST("vectors: an open SPI instance's handler runs the HAL's SPI handler") {
#if defined(KB_FAKE_STM32F4)
  const std::array<Served, 6> vectors{{{1U, SPI1_IRQHandler},
                                       {2U, SPI2_IRQHandler},
                                       {3U, SPI3_IRQHandler},
                                       {4U, SPI4_IRQHandler},
                                       {5U, SPI5_IRQHandler},
                                       {6U, SPI6_IRQHandler}}};
#else
  const std::array<Served, 4> vectors{
      {{1U, SPI1_IRQHandler}, {2U, SPI2_IRQHandler}, {3U, SPI3_IRQHandler}, {4U, SPI4_IRQHandler}}};
#endif
  for (const Served& v : vectors) {
    Fresh();
    stm::SpiBusConfig c{};
    c.instance = v.instance;
    c.sck = PinId{GpioPort::A, 5U, 5U};
    c.mosi = PinId{GpioPort::A, 7U, 5U};
    stm::SpiBus bus{c};
    KB_REQUIRE(bus.EnsureReady() == Status::Ok);
    v.handler();
    KB_CHECK_EQ(fake::Calls("HAL_SPI_IRQHandler"), 1U);
  }
}

KB_TEST("vectors: an open UART instance's handler takes its byte") {
#if defined(KB_FAKE_STM32F4)
  const std::array<Served, 8> vectors{{{1U, USART1_IRQHandler},
                                       {2U, USART2_IRQHandler},
                                       {3U, USART3_IRQHandler},
                                       {4U, UART4_IRQHandler},
                                       {5U, UART5_IRQHandler},
                                       {6U, USART6_IRQHandler},
                                       {7U, UART7_IRQHandler},
                                       {8U, UART8_IRQHandler}}};
#else
  const std::array<Served, 6> vectors{{{1U, USART1_IRQHandler},
                                       {2U, USART2_IRQHandler},
                                       {3U, USART3_IRQHandler},
                                       {4U, UART4_IRQHandler},
                                       {5U, UART5_IRQHandler},
                                       {stm::kLpuart1, LPUART1_IRQHandler}}};
#endif
  for (const Served& v : vectors) {
    Fresh();
    stm::UartConfig c{};
    c.instance = v.instance;
    c.tx = PinId{GpioPort::A, 2U, 7U};
    c.rx = PinId{GpioPort::A, 3U, 7U};
    stm::Uart uart{c};
    KB_REQUIRE(uart.EnsureReady() == Status::Ok);
    USART_TypeDef& u = kb_fake_usart[(v.instance == stm::kLpuart1) ? 11U : v.instance];
#if defined(KB_FAKE_STM32F4)
    u.SR = USART_SR_RXNE;
    u.DR.rx = 0x5AU;
#else
    u.ISR = USART_ISR_RXNE_RXFNE;
    u.RDR = 0x5AU;
#endif
    v.handler();
#if defined(KB_FAKE_STM32F4)
    u.SR = 0U; // only the handler can have taken the byte
#else
    u.ISR = 0U; // only the handler can have taken the byte
#endif
    std::array<uint8_t, 1> rx{};
    KB_CHECK_EQ(uart.Read(rx, kb::Milliseconds{2U}).ValueOr(0U), 1U);
    KB_CHECK_EQ(rx[0], 0x5AU);
  }
}

KB_TEST("vectors: with every ADC instance open, each ADC handler serves exactly its own") {
  Fresh();
  struct Shared {
    void (*handler)(void);
    uint32_t instances;
  };
#if defined(KB_FAKE_STM32F4)
  constexpr uint8_t kInstances = 3U;
  const std::array<Shared, 1> vectors{{{ADC_IRQHandler, 3U}}};
#else
  constexpr uint8_t kInstances = 5U;
  const std::array<Shared, 4> vectors{{{ADC1_2_IRQHandler, 2U},
                                       {ADC3_IRQHandler, 1U},
                                       {ADC4_IRQHandler, 1U},
                                       {ADC5_IRQHandler, 1U}}};
#endif
  std::array<std::optional<stm::AdcChannel>, 5> channels{};
  for (uint8_t i = 0U; i < kInstances; ++i) {
    stm::AdcConfig c{};
    c.instance = static_cast<uint8_t>(i + 1U);
    c.channel = 1U;
    channels[i].emplace(c);
    KB_REQUIRE(channels[i]->EnsureReady() == Status::Ok);
  }
  for (const Shared& v : vectors) {
    const uint32_t before = fake::Calls("HAL_ADC_IRQHandler");
    v.handler();
    KB_CHECK_EQ(fake::Calls("HAL_ADC_IRQHandler") - before, v.instances);
  }
}

KB_TEST("vectors: every vector of an open CAN controller runs the HAL's CAN handler") {
#if defined(KB_FAKE_STM32F4)
  const std::array<Served, 9> vectors{{{1U, CAN1_TX_IRQHandler},
                                       {1U, CAN1_RX0_IRQHandler},
                                       {1U, CAN1_SCE_IRQHandler},
                                       {2U, CAN2_TX_IRQHandler},
                                       {2U, CAN2_RX0_IRQHandler},
                                       {2U, CAN2_SCE_IRQHandler},
                                       {3U, CAN3_TX_IRQHandler},
                                       {3U, CAN3_RX0_IRQHandler},
                                       {3U, CAN3_SCE_IRQHandler}}};
  const char* const hal = "HAL_CAN_IRQHandler";
#else
  const std::array<Served, 3> vectors{
      {{1U, FDCAN1_IT0_IRQHandler}, {2U, FDCAN2_IT0_IRQHandler}, {3U, FDCAN3_IT0_IRQHandler}}};
  const char* const hal = "HAL_FDCAN_IRQHandler";
#endif
  for (const Served& v : vectors) {
    Fresh();
    stm::CanConfig c{};
    c.controller = v.instance;
    c.tx = PinId{GpioPort::A, 12U, 9U};
    c.rx = PinId{GpioPort::A, 11U, 9U};
    c.bitrate = 500000U;
    stm::CanController can{c};
    KB_REQUIRE(can.EnsureReady() == Status::Ok);
    const uint32_t before = fake::Calls(hal);
    v.handler();
    KB_CHECK_EQ(fake::Calls(hal) - before, 1U);
  }
}
