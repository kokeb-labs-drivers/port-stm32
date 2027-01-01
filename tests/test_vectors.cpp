// The port's vector table (src/boundary/vectors.cpp): each handler reaches the instance its name
// says (the DMA vectors are in dma_boundary/, over the real boundary). A handler of an instance the
// port does not own switches that instance's NVIC lines off and no other (no interrupt storm),
// which shows the instance it was given; the EXTI handlers call the callbacks of their own lines
// only. Test code. SPDX-License-Identifier: MIT Copyright (c) 2026 Kokeb Labs
#include <array>
#include <cstddef>
#include <cstdint>

#include "kb/port/stm32/gpio.hpp"
#include "kb/port/stm32/time.hpp"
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
                                  KB_VECTOR(USART6, USART6_IRQn)};
#else
  static const std::array vectors{KB_VECTOR(ADC1_2, ADC1_2_IRQn),
                                  KB_VECTOR(ADC3, ADC3_IRQn),
                                  KB_VECTOR(ADC4, ADC4_IRQn),
                                  KB_VECTOR(ADC5, ADC5_IRQn),
                                  KB_VECTOR(FDCAN1_IT0, FDCAN1_IT0_IRQn),
                                  KB_VECTOR(FDCAN2_IT0, FDCAN2_IT0_IRQn),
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
