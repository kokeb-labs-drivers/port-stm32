// Which instance each configuration reaches, and every value the boundary hands the HAL: for each
// SPI, I2C, UART, CAN and ADC instance and each timer and GPIO port, its clock, its NVIC lines
// (priority and sub-priority), its pins and its Init fields. Test code.
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Kokeb Labs
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "sdk.hpp"
#include "support.hpp"

namespace sdk = kb::port::stm32::sdk;

extern "C" {
#if defined(KB_FAKE_STM32F4)
void ADC_IRQHandler(void);
#else
void ADC1_2_IRQHandler(void);
void ADC3_IRQHandler(void);
void ADC4_IRQHandler(void);
void ADC5_IRQHandler(void);
#endif
}

namespace {

constexpr uint8_t kPriority = 7U;

// The line is enabled at the asked priority, sub-priority 0.
void CheckIrq(IRQn_Type irq, uint8_t priority = kPriority) {
  KB_CHECK(fake::IrqEnabled(irq));
  KB_CHECK_EQ(fake::IrqPriority(irq), priority);
  KB_CHECK_EQ(fake::IrqSubPriority(irq), 0U);
}

// Of the named clocks only `want` is on.
template <std::size_t N>
void CheckOnlyClock(const std::array<const char*, N>& all, const char* want) {
  for (const char* name : all) {
    KB_CHECK_EQ(fake::ClockEnabled(name), std::string{name} == want);
  }
}

template <std::size_t N>
void CheckOnlyIrqs(const std::array<IRQn_Type, N>& all, IRQn_Type first, IRQn_Type second) {
  for (const IRQn_Type irq : all) {
    KB_CHECK_EQ(fake::IrqEnabled(irq), (irq == first) || (irq == second));
  }
}

struct Numbered {
  uint8_t instance;
  const char* clock;
  IRQn_Type irq;
};

// --- SPI -----------------------------------------------------------------------------------------
#if defined(KB_FAKE_STM32F4)
constexpr std::array<Numbered, 6> kSpis{{{1U, "SPI1", SPI1_IRQn},
                                         {2U, "SPI2", SPI2_IRQn},
                                         {3U, "SPI3", SPI3_IRQn},
                                         {4U, "SPI4", SPI4_IRQn},
                                         {5U, "SPI5", SPI5_IRQn},
                                         {6U, "SPI6", SPI6_IRQn}}};
#else
constexpr std::array<Numbered, 4> kSpis{{{1U, "SPI1", SPI1_IRQn},
                                         {2U, "SPI2", SPI2_IRQn},
                                         {3U, "SPI3", SPI3_IRQn},
                                         {4U, "SPI4", SPI4_IRQn}}};
#endif
constexpr std::array<const char*, 6> kSpiClocks{"SPI1", "SPI2", "SPI3", "SPI4", "SPI5", "SPI6"};

stm::SpiBusConfig SpiConfig(uint8_t instance) {
  stm::SpiBusConfig c{};
  c.instance = instance;
  c.sck = PinId{GpioPort::A, 5U, 5U};
  c.mosi = PinId{GpioPort::A, 7U, 5U};
  c.miso = PinId{GpioPort::A, 6U, 5U};
  c.irq_priority = kPriority;
  return c;
}

void CheckSpiPins() {
  for (const int pin : {5, 6, 7}) {
    KB_CHECK_EQ(fake::ModeOf(0, pin), GPIO_MODE_AF_PP);
    KB_CHECK_EQ(fake::PullOf(0, pin), GPIO_NOPULL);
    KB_CHECK_EQ(fake::AlternateOf(0, pin), 5U);
  }
}

void CheckSpiInit(uint32_t polarity, uint32_t phase, uint32_t prescaler) {
  const SPI_InitTypeDef& i = fake::SpiInit();
  KB_CHECK_EQ(i.Mode, SPI_MODE_MASTER);
  KB_CHECK_EQ(i.Direction, SPI_DIRECTION_2LINES);
  KB_CHECK_EQ(i.DataSize, SPI_DATASIZE_8BIT);
  KB_CHECK_EQ(i.CLKPolarity, polarity);
  KB_CHECK_EQ(i.CLKPhase, phase);
  KB_CHECK_EQ(i.NSS, SPI_NSS_SOFT);
  KB_CHECK_EQ(i.BaudRatePrescaler, prescaler);
  KB_CHECK_EQ(i.FirstBit, SPI_FIRSTBIT_MSB);
  KB_CHECK_EQ(i.TIMode, SPI_TIMODE_DISABLE);
  KB_CHECK_EQ(i.CRCCalculation, SPI_CRCCALCULATION_DISABLE);
  KB_CHECK_EQ(i.CRCPolynomial, 7U); // the reset value of CRCPR
}

// --- I2C -----------------------------------------------------------------------------------------
struct I2cLines {
  uint8_t instance;
  const char* clock;
  IRQn_Type event;
  IRQn_Type error;
};
#if defined(KB_FAKE_STM32F4)
constexpr std::array<I2cLines, 3> kI2cs{{{1U, "I2C1", I2C1_EV_IRQn, I2C1_ER_IRQn},
                                         {2U, "I2C2", I2C2_EV_IRQn, I2C2_ER_IRQn},
                                         {3U, "I2C3", I2C3_EV_IRQn, I2C3_ER_IRQn}}};
#else
constexpr std::array<I2cLines, 4> kI2cs{{{1U, "I2C1", I2C1_EV_IRQn, I2C1_ER_IRQn},
                                         {2U, "I2C2", I2C2_EV_IRQn, I2C2_ER_IRQn},
                                         {3U, "I2C3", I2C3_EV_IRQn, I2C3_ER_IRQn},
                                         {4U, "I2C4", I2C4_EV_IRQn, I2C4_ER_IRQn}}};
#endif
constexpr std::array<const char*, 4> kI2cClocks{"I2C1", "I2C2", "I2C3", "I2C4"};
constexpr std::array<IRQn_Type, 8> kI2cIrqs{I2C1_EV_IRQn, I2C1_ER_IRQn, I2C2_EV_IRQn, I2C2_ER_IRQn,
                                            I2C3_EV_IRQn, I2C3_ER_IRQn, I2C4_EV_IRQn, I2C4_ER_IRQn};

// --- UART ----------------------------------------------------------------------------------------
#if defined(KB_FAKE_STM32F4)
constexpr std::array<Numbered, 8> kUarts{{{1U, "USART1", USART1_IRQn},
                                          {2U, "USART2", USART2_IRQn},
                                          {3U, "USART3", USART3_IRQn},
                                          {4U, "UART4", UART4_IRQn},
                                          {5U, "UART5", UART5_IRQn},
                                          {6U, "USART6", USART6_IRQn},
                                          {7U, "UART7", UART7_IRQn},
                                          {8U, "UART8", UART8_IRQn}}};
#else
constexpr std::array<Numbered, 6> kUarts{{{1U, "USART1", USART1_IRQn},
                                          {2U, "USART2", USART2_IRQn},
                                          {3U, "USART3", USART3_IRQn},
                                          {4U, "UART4", UART4_IRQn},
                                          {5U, "UART5", UART5_IRQn},
                                          {stm::kLpuart1, "LPUART1", LPUART1_IRQn}}};
#endif
constexpr std::array<const char*, 9> kUartClocks{"USART1", "USART2", "USART3", "UART4",  "UART5",
                                                 "USART6", "UART7",  "UART8",  "LPUART1"};

stm::UartConfig UartWiring(uint8_t instance) {
  stm::UartConfig c{};
  c.instance = instance;
  c.tx = PinId{GpioPort::A, 2U, 7U};
  c.rx = PinId{GpioPort::A, 3U, 7U};
  c.irq_priority = kPriority;
  return c;
}

// --- timers --------------------------------------------------------------------------------------
struct Timer {
  uint8_t number;
  const char* clock;
  bool apb2;
};
#if defined(KB_FAKE_STM32F4)
constexpr std::array<Timer, 11> kTimerList{{{1U, "TIM1", true},
                                            {2U, "TIM2", false},
                                            {3U, "TIM3", false},
                                            {4U, "TIM4", false},
                                            {5U, "TIM5", false},
                                            {8U, "TIM8", true},
                                            {9U, "TIM9", true},
                                            {12U, "TIM12", false},
                                            {15U, "TIM15", true},
                                            {16U, "TIM16", true},
                                            {17U, "TIM17", true}}};
#else
constexpr std::array<Timer, 10> kTimerList{{{1U, "TIM1", true},
                                            {2U, "TIM2", false},
                                            {3U, "TIM3", false},
                                            {4U, "TIM4", false},
                                            {5U, "TIM5", false},
                                            {8U, "TIM8", true},
                                            {15U, "TIM15", true},
                                            {16U, "TIM16", true},
                                            {17U, "TIM17", true},
                                            {20U, "TIM20", true}}};
#endif
constexpr std::array<const char*, 12> kTimerClocks{"TIM1",  "TIM2",  "TIM3",  "TIM4",
                                                   "TIM5",  "TIM8",  "TIM9",  "TIM12",
                                                   "TIM15", "TIM16", "TIM17", "TIM20"};

} // namespace

KB_TEST("wiring: each SPI instance gets its clock, vector, pins and master 8-bit MSB Init") {
  for (const Numbered& s : kSpis) {
    Fresh();
    KB_CHECK(sdk::SpiExists(s.instance));
    stm::SpiBus bus{SpiConfig(s.instance)};
    KB_REQUIRE(bus.EnsureReady() == Status::Ok);
    CheckOnlyClock(kSpiClocks, s.clock);
    CheckIrq(s.irq);
    for (const Numbered& other : kSpis) {
      KB_CHECK_EQ(fake::IrqEnabled(other.irq), other.instance == s.instance);
    }
    CheckSpiPins();
    // Opened at the slowest rate and mode 0 until a device selects its own.
    CheckSpiInit(SPI_POLARITY_LOW, SPI_PHASE_1EDGE, SPI_BAUDRATEPRESCALER_256);
    stm::SpiBus second{SpiConfig(s.instance)};
    KB_CHECK_EQ(second.EnsureReady(), Status::Busy);
  }
}

KB_TEST("wiring: SPI2 and SPI3 take their rate from APB1, the others from APB2") {
  Fresh();
  for (uint8_t i = 1U; i <= 6U; ++i) {
    const bool apb1 = (i == 2U) || (i == 3U);
    KB_CHECK_EQ(sdk::SpiKernelClockHz(i), apb1 ? 80000000U : 160000000U);
  }
  KB_CHECK(!sdk::SpiExists(0U));
  KB_CHECK(!sdk::SpiExists(7U));
  KB_CHECK_EQ(sdk::SpiExists(5U), kF4);
}

KB_TEST("wiring: each SPI mode and prescaler reaches the Init fields") {
  Fresh();
  stm::Completion done;
  KB_REQUIRE(done.Create() == Status::Ok);
  KB_REQUIRE(sdk::SpiOpen(SpiConfig(1U), done) == stm::hal::kOk);
  constexpr std::array<uint32_t, 8> kPrescalers{
      SPI_BAUDRATEPRESCALER_2,   SPI_BAUDRATEPRESCALER_4,  SPI_BAUDRATEPRESCALER_8,
      SPI_BAUDRATEPRESCALER_16,  SPI_BAUDRATEPRESCALER_32, SPI_BAUDRATEPRESCALER_64,
      SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256};
  for (uint8_t mode = 0U; mode < 4U; ++mode) {
    for (uint8_t e = 0U; e < 8U; ++e) {
      KB_CHECK_EQ(sdk::SpiConfigure(1U, mode, e), stm::hal::kOk);
      CheckSpiInit(((mode & 2U) != 0U) ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW,
                   ((mode & 1U) != 0U) ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE, kPrescalers[e]);
    }
  }
  KB_CHECK_EQ(sdk::SpiClose(1U), stm::hal::kOk);
  KB_CHECK(!fake::IrqEnabled(SPI1_IRQn));
}

KB_TEST("wiring: the interrupt entry of an instance past the last one touches nothing") {
  Fresh();
  for (const IRQn_Type irq : kI2cIrqs) {
    HAL_NVIC_EnableIRQ(irq);
  }
  stm::HandleSpiIrq(7U);
  stm::HandleI2cIrq(5U, false);
  stm::HandleUartIrq(12U);
  stm::HandleCanIrq(4U);
  for (const IRQn_Type irq : kI2cIrqs) {
    KB_CHECK(fake::IrqEnabled(irq));
  }
  KB_CHECK_EQ(fake::TotalCalls(), 0U);
}

KB_TEST("wiring: each I2C instance gets its clock, both vectors, open-drain pins and 7-bit Init") {
  for (const I2cLines& i : kI2cs) {
    for (const bool pullups : {false, true}) {
      Fresh();
      stm::I2cConfig c{};
      c.instance = i.instance;
      c.scl = PinId{GpioPort::B, 8U, 4U};
      c.sda = PinId{GpioPort::B, 9U, 4U};
      c.internal_pullups = pullups;
      c.irq_priority = kPriority;
      stm::I2cController bus{c};
      KB_REQUIRE(bus.EnsureReady() == Status::Ok);
      CheckOnlyClock(kI2cClocks, i.clock);
      CheckIrq(i.event);
      CheckIrq(i.error);
      CheckOnlyIrqs(kI2cIrqs, i.event, i.error);
      for (const int pin : {8, 9}) {
        KB_CHECK_EQ(fake::ModeOf(1, pin), GPIO_MODE_AF_OD);
        KB_CHECK_EQ(fake::PullOf(1, pin), pullups ? GPIO_PULLUP : GPIO_NOPULL);
        KB_CHECK_EQ(fake::AlternateOf(1, pin), 4U);
      }
      const I2C_InitTypeDef& init = fake::I2cInit();
      KB_CHECK_EQ(init.OwnAddress1, 0U); // a controller only: it answers no address
      KB_CHECK_EQ(init.OwnAddress2, 0U);
      KB_CHECK_EQ(init.AddressingMode, I2C_ADDRESSINGMODE_7BIT);
      KB_CHECK_EQ(init.DualAddressMode, I2C_DUALADDRESS_DISABLE);
      KB_CHECK_EQ(init.GeneralCallMode, I2C_GENERALCALL_DISABLE);
      KB_CHECK_EQ(init.NoStretchMode, I2C_NOSTRETCH_DISABLE);
    }
  }
}

KB_TEST("wiring: the I2C instances the device has") {
  Fresh();
  KB_CHECK(!sdk::I2cExists(0U));
  KB_CHECK(!sdk::I2cExists(5U));
  KB_CHECK_EQ(sdk::I2cExists(4U), !kF4);
  for (uint8_t i = 1U; i <= 3U; ++i) {
    KB_CHECK(sdk::I2cExists(i));
    KB_CHECK_EQ(sdk::I2cKernelClockHz(i), 80000000U); // PCLK1
  }
}

KB_TEST("wiring: each UART instance gets its clock, vector and pins") {
  for (const Numbered& u : kUarts) {
    Fresh();
    KB_CHECK(sdk::UartExists(u.instance));
    stm::Uart uart{UartWiring(u.instance)};
    KB_REQUIRE(uart.EnsureReady() == Status::Ok);
    CheckOnlyClock(kUartClocks, u.clock);
    CheckIrq(u.irq);
    for (const Numbered& other : kUarts) {
      KB_CHECK_EQ(fake::IrqEnabled(other.irq), other.instance == u.instance);
    }
    KB_CHECK_EQ(fake::ModeOf(0, 2), GPIO_MODE_AF_PP);
    KB_CHECK_EQ(fake::PullOf(0, 2), GPIO_NOPULL);
    KB_CHECK_EQ(fake::ModeOf(0, 3), GPIO_MODE_AF_PP);
    KB_CHECK_EQ(fake::PullOf(0, 3), GPIO_PULLUP); // an idle line while nothing drives RX
    KB_CHECK_EQ(fake::UartInit().Mode, UART_MODE_TX_RX);
    KB_CHECK_EQ(uart.Release(), Status::Ok);
    KB_CHECK(!fake::IrqEnabled(u.irq));
  }
  Fresh();
  KB_CHECK(!sdk::UartExists(0U));
  KB_CHECK(!sdk::UartExists(9U));
  KB_CHECK(!sdk::UartExists(12U));
}

KB_TEST("wiring: the data bits and the parity bit pick the UART word length") {
  struct Word {
    uint8_t bits;
    stm::UartParity parity;
    uint32_t length;
  };
  const std::array<Word, 4> words{{{8U, stm::UartParity::None, UART_WORDLENGTH_8B},
                                   {8U, stm::UartParity::Even, UART_WORDLENGTH_9B},
                                   {7U, stm::UartParity::Odd, UART_WORDLENGTH_8B},
                                   {7U, stm::UartParity::Even, UART_WORDLENGTH_8B}}};
  for (const Word& w : words) {
    Fresh();
    stm::UartConfig c = UartWiring(1U);
    c.data_bits = w.bits;
    c.parity = w.parity;
    stm::Uart uart{c};
    KB_REQUIRE(uart.EnsureReady() == Status::Ok);
    KB_CHECK_EQ(fake::UartInit().WordLength, w.length);
    KB_CHECK_EQ(uart.Release(), Status::Ok);
  }
}

KB_TEST("wiring: each timer gets its clock; APB2 timers are read from PCLK2") {
  for (const Timer& t : kTimerList) {
    Fresh();
    KB_CHECK(sdk::TimerExists(t.number));
    KB_CHECK_EQ(sdk::PwmInit(t.number, stm::PwmPeriod{3U, 999U}), stm::hal::kOk);
    CheckOnlyClock(kTimerClocks, t.clock);
    KB_CHECK_EQ(fake::TimInit(t.number).Prescaler, 3U);
    KB_CHECK_EQ(fake::TimInit(t.number).Period, 999U);
    KB_CHECK_EQ(fake::TimInit(t.number).CounterMode, TIM_COUNTERMODE_UP);
    KB_CHECK_EQ(fake::TimInit(t.number).ClockDivision, TIM_CLOCKDIVISION_DIV1);
    KB_CHECK_EQ(fake::TimInit(t.number).RepetitionCounter, 0U);
    KB_CHECK_EQ(fake::TimInit(t.number).AutoReloadPreload, TIM_AUTORELOAD_PRELOAD_ENABLE);
    // PCLK2 is HCLK here (160 MHz); PCLK1 is half, so its timers run at twice it (160 MHz).
    fake::SetHclk(320000000U);
    KB_CHECK_EQ(sdk::TimerClockHz(t.number), t.apb2 ? 320000000U : 160000000U);
  }
  Fresh();
  for (const uint8_t none : {uint8_t{0U}, uint8_t{6U}, uint8_t{7U}, uint8_t{10U}, uint8_t{11U},
                             uint8_t{13U}, uint8_t{18U}, uint8_t{19U}, uint8_t{21U}}) {
    KB_CHECK(!sdk::TimerExists(none));
  }
  fake::SetHclk(0U);
  KB_CHECK_EQ(sdk::TimerClockHz(1U), 0U);
}

KB_TEST("wiring: a PWM channel starts low in mode 1 on the asked channel") {
  constexpr std::array<uint32_t, 4> kChannels{TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
                                              TIM_CHANNEL_4};
  for (uint8_t channel = 1U; channel <= 4U; ++channel) {
    Fresh();
    KB_CHECK_EQ(sdk::PwmInit(3U, stm::PwmPeriod{0U, 99U}), stm::hal::kOk);
    KB_CHECK_EQ(sdk::PwmStart(3U, channel, PinId{GpioPort::B, 4U, 2U}), stm::hal::kOk);
    KB_CHECK_EQ(fake::TimChannel(), kChannels[channel - 1U]);
    const TIM_OC_InitTypeDef& oc = fake::TimOc();
    KB_CHECK_EQ(oc.OCMode, TIM_OCMODE_PWM1);
    KB_CHECK_EQ(oc.Pulse, 0U);
    KB_CHECK_EQ(oc.OCPolarity, TIM_OCPOLARITY_HIGH);
    KB_CHECK_EQ(oc.OCFastMode, TIM_OCFAST_DISABLE);
    KB_CHECK_EQ(oc.OCIdleState, TIM_OCIDLESTATE_RESET);
    KB_CHECK_EQ(oc.OCNIdleState, TIM_OCNIDLESTATE_RESET);
    KB_CHECK_EQ(fake::ModeOf(1, 4), GPIO_MODE_AF_PP);
  }
}

KB_TEST("wiring: the clock's timer counts microseconds at the asked wrap priority") {
  for (const uint8_t timer : {uint8_t{2U}, uint8_t{5U}}) {
    struct Rate {
      uint32_t hz;
      uint32_t prescaler;
    };
    // PSC rounds to the nearest divider of 1 MHz.
    for (const Rate& r : {Rate{84000000U, 83U}, Rate{84499999U, 83U}, Rate{84500000U, 84U}}) {
      Fresh();
      stm::ClockConfig c{};
      c.timer = timer;
      c.irq_priority = kPriority;
      c.timer_clock_hz = r.hz;
      KB_CHECK_EQ(sdk::ClockStart(c), stm::hal::kOk);
      KB_CHECK_EQ(fake::TimInit(timer).Prescaler, r.prescaler);
      KB_CHECK_EQ(fake::TimInit(timer).Period, 0xFFFFFFFFU);
      CheckIrq((timer == 2U) ? TIM2_IRQn : TIM5_IRQn);
      sdk::ClockIrqOff(timer);
      KB_CHECK(!fake::IrqEnabled((timer == 2U) ? TIM2_IRQn : TIM5_IRQn));
    }
  }
  KB_CHECK(!sdk::ClockTimerExists(3U));
  KB_CHECK(sdk::ClockTimerExists(2U));
  KB_CHECK(sdk::ClockTimerExists(5U));
}

#if defined(KB_FAKE_STM32F4)
constexpr std::size_t kPortCount = 10U;
#else
constexpr std::size_t kPortCount = 7U;
#endif

KB_TEST("wiring: each GPIO port takes its own clock; ports the device lacks are refused") {
  const std::array<const char*, 11> clocks{"GPIOA", "GPIOB", "GPIOC", "GPIOD", "GPIOE", "GPIOF",
                                           "GPIOG", "GPIOH", "GPIOI", "GPIOJ", "GPIOK"};
  for (std::size_t p = 0U; p < 11U; ++p) {
    Fresh();
    const auto port = static_cast<GpioPort>(p);
    KB_CHECK_EQ(sdk::PortExists(port), p < kPortCount);
    if (p < kPortCount) {
      KB_CHECK_EQ(sdk::PinAnalog(PinId{port, 1U, 0U}), stm::hal::kOk);
      CheckOnlyClock(clocks, clocks[p]);
    }
  }
  KB_CHECK(!sdk::PortExists(static_cast<GpioPort>(11U)));
}

KB_TEST("wiring: output speed and drive reach the pin") {
  const std::array<uint32_t, 4> speeds{GPIO_SPEED_FREQ_LOW, GPIO_SPEED_FREQ_MEDIUM,
                                       GPIO_SPEED_FREQ_HIGH, GPIO_SPEED_FREQ_VERY_HIGH};
  for (std::size_t s = 0U; s < speeds.size(); ++s) {
    Fresh();
    KB_CHECK_EQ(sdk::PinOutput(PinId{GpioPort::C, 2U, 0U}, false, stm::Pull::None,
                               static_cast<stm::Speed>(s), true),
                stm::hal::kOk);
    KB_CHECK_EQ(fake::GpioSpeed(2), speeds[s]);
    KB_CHECK_EQ(fake::Driven(2, 2), 1);
  }
}

KB_TEST("wiring: each EXTI line has its vector, at the asked priority") {
  constexpr std::array<IRQn_Type, 7> kExti{EXTI0_IRQn, EXTI1_IRQn,   EXTI2_IRQn,    EXTI3_IRQn,
                                           EXTI4_IRQn, EXTI9_5_IRQn, EXTI15_10_IRQn};
  for (uint8_t line = 0U; line < 16U; ++line) {
    Fresh();
    const IRQn_Type want =
        (line <= 4U) ? kExti[line] : ((line <= 9U) ? EXTI9_5_IRQn : EXTI15_10_IRQn);
    KB_CHECK_EQ(sdk::ExtiConfigure(PinId{GpioPort::A, line, 0U}, kb::iface::Edge::Both, kPriority),
                stm::hal::kOk);
    CheckIrq(want);
    for (const IRQn_Type irq : kExti) {
      KB_CHECK_EQ(fake::IrqEnabled(irq), irq == want);
    }
    KB_CHECK(fake::ClockEnabled("SYSCFG"));
  }
}

// --- CAN -----------------------------------------------------------------------------------------
namespace {
struct CanLines {
  uint8_t controller;
  std::array<IRQn_Type, 3> irqs; // FDCAN has one line, repeated
};
#if defined(KB_FAKE_STM32F4)
constexpr std::array<CanLines, 3> kCans{{{1U, {CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn}},
                                         {2U, {CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn}},
                                         {3U, {CAN3_TX_IRQn, CAN3_RX0_IRQn, CAN3_SCE_IRQn}}}};
#else
constexpr std::array<CanLines, 3> kCans{
    {{1U, {FDCAN1_IT0_IRQn, FDCAN1_IT0_IRQn, FDCAN1_IT0_IRQn}},
     {2U, {FDCAN2_IT0_IRQn, FDCAN2_IT0_IRQn, FDCAN2_IT0_IRQn}},
     {3U, {FDCAN3_IT0_IRQn, FDCAN3_IT0_IRQn, FDCAN3_IT0_IRQn}}}};
#endif

stm::CanConfig CanWiring(uint8_t controller) {
  stm::CanConfig c{};
  c.controller = controller;
  c.tx = PinId{GpioPort::A, 12U, 9U};
  c.rx = PinId{GpioPort::A, 11U, 9U};
  c.irq_priority = kPriority;
  return c;
}
} // namespace

KB_TEST("wiring: each CAN controller gets its clock, pins and interrupt lines") {
  for (const CanLines& l : kCans) {
    Fresh();
    KB_CHECK(sdk::CanExists(l.controller));
    stm::CanController can{CanWiring(l.controller)};
    KB_REQUIRE(can.EnsureReady() == Status::Ok);
#if defined(KB_FAKE_STM32F4)
    KB_CHECK(fake::ClockEnabled("CAN1")); // the filter banks are CAN1's
    KB_CHECK_EQ(fake::ClockEnabled("CAN2"), l.controller == 2U);
    KB_CHECK_EQ(fake::ClockEnabled("CAN3"), l.controller == 3U);
#else
    KB_CHECK(fake::ClockEnabled("FDCAN"));
#endif
    for (const IRQn_Type irq : l.irqs) {
      CheckIrq(irq);
    }
    for (const CanLines& other : kCans) {
      for (const IRQn_Type irq : other.irqs) {
        KB_CHECK_EQ(fake::IrqEnabled(irq), other.controller == l.controller);
      }
    }
    KB_CHECK_EQ(fake::PullOf(0, 12), GPIO_NOPULL);
    KB_CHECK_EQ(fake::PullOf(0, 11), GPIO_PULLUP); // recessive while no transceiver drives it
    KB_CHECK_EQ(can.Release(), Status::Ok);
    for (const IRQn_Type irq : l.irqs) {
      KB_CHECK(!fake::IrqEnabled(irq));
    }
  }
  Fresh();
  KB_CHECK(!sdk::CanExists(0U));
  KB_CHECK(!sdk::CanExists(4U));
}

KB_TEST("wiring: the CAN controller is set up for classic frames with automatic retransmission") {
  Fresh();
  stm::CanController can{CanWiring(1U)};
  KB_REQUIRE(can.EnsureReady() == Status::Ok);
  const stm::CanTiming& t = can.Timing();
  const auto& i = fake::CanInit();
#if defined(KB_FAKE_STM32F4)
  KB_CHECK_EQ(i.Prescaler, t.prescaler);
  KB_CHECK_EQ(i.SyncJumpWidth, (t.sjw - 1U) << CAN_BTR_SJW_Pos); // BTR holds value minus one
  KB_CHECK_EQ(i.TimeSeg1, (t.seg1 - 1U) << CAN_BTR_TS1_Pos);
  KB_CHECK_EQ(i.TimeSeg2, (t.seg2 - 1U) << CAN_BTR_TS2_Pos);
  KB_CHECK_EQ(i.AutoBusOff, ENABLE);
  KB_CHECK_EQ(i.AutoRetransmission, ENABLE);
  KB_CHECK_EQ(i.TimeTriggeredMode, DISABLE);
  KB_CHECK_EQ(i.AutoWakeUp, DISABLE);
  KB_CHECK_EQ(i.ReceiveFifoLocked, DISABLE);
  KB_CHECK_EQ(i.TransmitFifoPriority, DISABLE);
  const CAN_FilterTypeDef& f = fake::CanFilter();
  KB_CHECK_EQ(f.FilterBank, 0U);
  KB_CHECK_EQ(f.SlaveStartFilterBank, 14U);
  KB_CHECK_EQ(f.FilterMode, CAN_FILTERMODE_IDMASK);
  KB_CHECK_EQ(f.FilterScale, CAN_FILTERSCALE_32BIT);
  KB_CHECK_EQ(f.FilterActivation, ENABLE);
  KB_CHECK_EQ(f.FilterMaskIdHigh | f.FilterMaskIdLow, 0U); // mask 0 accepts every frame
  KB_CHECK_EQ(fake::CanNotifications(),
              CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_TX_MAILBOX_EMPTY);
  KB_CHECK_EQ(can.Release(), Status::Ok);
  stm::CanController second{CanWiring(2U)};
  KB_REQUIRE(second.EnsureReady() == Status::Ok);
  KB_CHECK_EQ(fake::CanFilter().FilterBank, 14U); // CAN2's banks start after CAN1's
#else
  KB_CHECK_EQ(i.FrameFormat, FDCAN_FRAME_CLASSIC);
  KB_CHECK_EQ(i.AutoRetransmission, ENABLE);
  KB_CHECK_EQ(i.TransmitPause, DISABLE);
  KB_CHECK_EQ(i.ProtocolException, DISABLE);
  KB_CHECK_EQ(i.NominalPrescaler, t.prescaler);
  KB_CHECK_EQ(i.NominalSyncJumpWidth, t.sjw);
  KB_CHECK_EQ(i.NominalTimeSeg1, t.seg1);
  KB_CHECK_EQ(i.NominalTimeSeg2, t.seg2);
  // The data phase is unused (classic CAN); the HAL still requires values of 1 or more.
  KB_CHECK_EQ(i.DataPrescaler, 1U);
  KB_CHECK_EQ(i.DataSyncJumpWidth, 1U);
  KB_CHECK_EQ(i.DataTimeSeg1, 1U);
  KB_CHECK_EQ(i.DataTimeSeg2, 1U);
  KB_CHECK_EQ(i.StdFiltersNbr, 0U); // the global filter accepts every frame
  KB_CHECK_EQ(i.ExtFiltersNbr, 0U);
  KB_CHECK_EQ(i.TxFifoQueueMode, FDCAN_TX_FIFO_OPERATION);
  KB_CHECK_EQ(fake::CanNotifications(), FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                            FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_TX_COMPLETE);
  KB_CHECK_EQ(fake::CanNotifyBuffers(), FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2);
#endif
}

KB_TEST("wiring: a sent frame's header carries the identifier in its own field") {
  Fresh();
  stm::CanController can{CanWiring(1U)};
  KB_REQUIRE(can.EnsureReady() == Status::Ok);
  kb::iface::CanFrame f{};
  f.id = 0x123U;
  f.dlc = 2U;
  KB_CHECK_EQ(can.Send(f, kb::Milliseconds{5U}), Status::Ok);
#if defined(KB_FAKE_STM32F4)
  KB_CHECK_EQ(fake::CanHeader().StdId, 0x123U);
  KB_CHECK_EQ(fake::CanHeader().ExtId, 0U);
  f.id = 0x1ABCDEU;
  f.extended = true;
  KB_CHECK_EQ(can.Send(f, kb::Milliseconds{5U}), Status::Ok);
  KB_CHECK_EQ(fake::CanHeader().StdId, 0U);
  KB_CHECK_EQ(fake::CanHeader().ExtId, 0x1ABCDEU);
  KB_CHECK_EQ(fake::CanHeader().TransmitGlobalTime, DISABLE);
#else
  KB_CHECK_EQ(fake::CanHeader().Identifier, 0x123U);
  KB_CHECK_EQ(fake::CanHeader().ErrorStateIndicator, FDCAN_ESI_ACTIVE);
  KB_CHECK_EQ(fake::CanHeader().BitRateSwitch, FDCAN_BRS_OFF);
  KB_CHECK_EQ(fake::CanHeader().FDFormat, FDCAN_CLASSIC_CAN);
  KB_CHECK_EQ(fake::CanHeader().TxEventFifoControl, FDCAN_NO_TX_EVENTS);
  KB_CHECK_EQ(fake::CanHeader().MessageMarker, 0U);
#endif
}

KB_TEST("wiring: a CAN callback of a handle the port does not own does nothing") {
  Fresh();
  stm::CanController can{CanWiring(1U)};
  KB_REQUIRE(can.EnsureReady() == Status::Ok);
#if defined(KB_FAKE_STM32F4)
  CAN_HandleTypeDef foreign{};
  foreign.ErrorCode = HAL_CAN_ERROR_RX_FOV0;
  HAL_CAN_RxFifo0MsgPendingCallback(&foreign);
  HAL_CAN_ErrorCallback(&foreign);
  HAL_CAN_TxMailbox0CompleteCallback(&foreign);
#else
  FDCAN_HandleTypeDef foreign{};
  HAL_FDCAN_RxFifo0Callback(&foreign, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  HAL_FDCAN_TxBufferCompleteCallback(&foreign, FDCAN_TX_BUFFER0);
#endif
  kb::iface::CanFrame got{};
  KB_CHECK_EQ(can.Receive(got, kb::Milliseconds{2U}), Status::Timeout);
}

KB_TEST("wiring: each CAN vector runs the HAL handler of its own controller") {
  const char* handler = kF4 ? "HAL_CAN_IRQHandler" : "HAL_FDCAN_IRQHandler";
  for (const CanLines& l : kCans) {
    Fresh();
    stm::CanController can{CanWiring(l.controller)};
    KB_REQUIRE(can.EnsureReady() == Status::Ok);
    for (uint8_t n = 1U; n <= 3U; ++n) {
      stm::HandleCanIrq(n);
    }
    KB_CHECK_EQ(fake::Calls(handler), 1U);
  }
}

// --- vectors of open instances -------------------------------------------------------------------
extern "C" {
void I2C1_EV_IRQHandler(void);
void I2C1_ER_IRQHandler(void);
void I2C2_EV_IRQHandler(void);
void I2C2_ER_IRQHandler(void);
void I2C3_EV_IRQHandler(void);
void I2C3_ER_IRQHandler(void);
#if !defined(KB_FAKE_STM32F4)
void I2C4_EV_IRQHandler(void);
void I2C4_ER_IRQHandler(void);
#endif
}

KB_TEST("wiring: an open I2C instance's event and error vectors run the matching HAL handler") {
  struct Vectors {
    uint8_t instance;
    void (*event)(void);
    void (*error)(void);
  };
#if defined(KB_FAKE_STM32F4)
  const std::array<Vectors, 3> vectors{{{1U, I2C1_EV_IRQHandler, I2C1_ER_IRQHandler},
                                        {2U, I2C2_EV_IRQHandler, I2C2_ER_IRQHandler},
                                        {3U, I2C3_EV_IRQHandler, I2C3_ER_IRQHandler}}};
#else
  const std::array<Vectors, 4> vectors{{{1U, I2C1_EV_IRQHandler, I2C1_ER_IRQHandler},
                                        {2U, I2C2_EV_IRQHandler, I2C2_ER_IRQHandler},
                                        {3U, I2C3_EV_IRQHandler, I2C3_ER_IRQHandler},
                                        {4U, I2C4_EV_IRQHandler, I2C4_ER_IRQHandler}}};
#endif
  for (const Vectors& v : vectors) {
    Fresh();
    stm::I2cConfig c{};
    c.instance = v.instance;
    c.scl = PinId{GpioPort::B, 8U, 4U};
    c.sda = PinId{GpioPort::B, 9U, 4U};
    stm::I2cController bus{c};
    KB_REQUIRE(bus.EnsureReady() == Status::Ok);
    v.event();
    KB_CHECK_EQ(fake::Calls("HAL_I2C_EV_IRQHandler"), 1U);
    KB_CHECK_EQ(fake::Calls("HAL_I2C_ER_IRQHandler"), 0U);
    v.error();
    KB_CHECK_EQ(fake::Calls("HAL_I2C_ER_IRQHandler"), 1U);
    KB_CHECK_EQ(fake::Calls("HAL_I2C_EV_IRQHandler"), 1U);
  }
}

// --- ADC -----------------------------------------------------------------------------------------
namespace {
#if defined(KB_FAKE_STM32F4)
constexpr std::array<Numbered, 3> kAdcList{
    {{1U, "ADC1", ADC_IRQn}, {2U, "ADC2", ADC_IRQn}, {3U, "ADC3", ADC_IRQn}}};
#else
constexpr std::array<Numbered, 5> kAdcList{{{1U, "ADC12", ADC1_2_IRQn},
                                            {2U, "ADC12", ADC1_2_IRQn},
                                            {3U, "ADC345", ADC3_IRQn},
                                            {4U, "ADC345", ADC4_IRQn},
                                            {5U, "ADC345", ADC5_IRQn}}};
#endif
constexpr std::array<const char*, 5> kAdcClocks{"ADC1", "ADC2", "ADC3", "ADC12", "ADC345"};

stm::AdcConfig AdcWiring(uint8_t instance, uint8_t channel) {
  stm::AdcConfig c{};
  c.instance = instance;
  c.channel = channel;
  c.irq_priority = kPriority;
  return c;
}

uint32_t ChannelCode(uint8_t channel) {
  return kF4 ? uint32_t{channel} : ((uint32_t{channel} << 26U) | 0x1000U);
}
} // namespace

KB_TEST("wiring: each ADC instance gets its clock and vector, software started single conversion") {
  for (const Numbered& a : kAdcList) {
    Fresh();
    stm::AdcChannel channel{AdcWiring(a.instance, 5U)};
    KB_REQUIRE(channel.EnsureReady() == Status::Ok);
    CheckOnlyClock(kAdcClocks, a.clock);
    CheckIrq(a.irq);
    const ADC_InitTypeDef& i = fake::AdcInit();
    KB_CHECK_EQ(i.ClockPrescaler, ADC_CLOCK_SYNC_PCLK_DIV4);
    KB_CHECK_EQ(i.Resolution, ADC_RESOLUTION_12B);
    KB_CHECK_EQ(i.DataAlign, ADC_DATAALIGN_RIGHT);
    KB_CHECK_EQ(i.ContinuousConvMode, DISABLE);
    KB_CHECK_EQ(i.DiscontinuousConvMode, DISABLE);
    KB_CHECK_EQ(i.ExternalTrigConv, ADC_SOFTWARE_START);
    KB_CHECK_EQ(i.ExternalTrigConvEdge, ADC_EXTERNALTRIGCONVEDGE_NONE);
    KB_CHECK_EQ(i.NbrOfConversion, 1U);
    KB_CHECK_EQ(i.EOCSelection, ADC_EOC_SINGLE_CONV);
    KB_CHECK(channel.ReadRaw().IsOk());
    KB_CHECK_EQ(fake::AdcConf().Channel, ChannelCode(5U));
    KB_CHECK_EQ(fake::AdcConf().Rank, kF4 ? 1U : ADC_REGULAR_RANK_1);
#if !defined(KB_FAKE_STM32F4)
    KB_CHECK_EQ(fake::AdcConf().SingleDiff, ADC_SINGLE_ENDED);
    KB_CHECK_EQ(fake::AdcConf().OffsetNumber, ADC_OFFSET_NONE);
#endif
  }
  Fresh();
  KB_CHECK_EQ(sdk::AdcExists(4U, 1U), !kF4);
  KB_CHECK(!sdk::AdcExists(0U, 1U));
  KB_CHECK(!sdk::AdcExists(6U, 1U));
  KB_CHECK_EQ(sdk::AdcBits(1U), 12U);
}

KB_TEST("wiring: a shared ADC vector runs the HAL handler of each open instance only") {
  for (const Numbered& a : kAdcList) {
    Fresh();
    stm::AdcChannel channel{AdcWiring(a.instance, 5U)};
    KB_REQUIRE(channel.EnsureReady() == Status::Ok);
#if defined(KB_FAKE_STM32F4)
    ADC_IRQHandler();
#else
    const std::array<void (*)(void), 6> vector{nullptr,           ADC1_2_IRQHandler,
                                               ADC1_2_IRQHandler, ADC3_IRQHandler,
                                               ADC4_IRQHandler,   ADC5_IRQHandler};
    vector[a.instance]();
#endif
    KB_CHECK_EQ(fake::Calls("HAL_ADC_IRQHandler"), 1U);
    KB_CHECK(fake::IrqEnabled(a.irq));
  }
}

KB_TEST("wiring: the ADC sync clock is a quarter of its bus clock; a stopped bus has no clock") {
  Fresh();
  KB_CHECK_EQ(sdk::AdcClockCheck(), stm::hal::kOk);
  fake::SetHclk(3U); // 3 / 4 rounds to 0
  KB_CHECK_EQ(sdk::AdcClockCheck(), stm::port_code::kNoClock);
  fake::SetHclk(4U);
  KB_CHECK_EQ(sdk::AdcClockCheck(), stm::hal::kOk);
}
