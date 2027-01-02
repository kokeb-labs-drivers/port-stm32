// The test control of the STM32 HAL fake (fake_stm32_hal.cpp): error injection per HAL function,
// call counts and a small model of each peripheral, so the tests drive every branch of the port.
// Test code. SPDX-License-Identifier: MIT
// Copyright (c) 2026 Kokeb Labs
#ifndef KB_FAKE_STM32_CONTROL_HPP
#define KB_FAKE_STM32_CONTROL_HPP

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "stm32_hal_fake.h"

namespace fake {

/** @brief Everything back to power-on: no injection, pins low, time at 0. */
void Reset();
/** @brief The next `count` calls of `function` return `status` with handle ErrorCode `error_code`.
 */
void Fail(const char* function, HAL_StatusTypeDef status, uint32_t error_code = 0U,
          uint32_t count = 1U);
/** @brief Calls `fn(context)` once at the start of the next call of `function` (re-entrancy tests).
 * Besides the HAL functions: "time_read" (a DWT or timer counter read, as every wait makes) and
 * "UART_TDR" (a byte written to the transmit data register by the interrupt). */
void Hook(const char* function, void (*fn)(void*), void* context);
/**
 * @brief Holds (`on`) the completion interrupts of an area: "I2C", "SPI", "ADC", "UART" (transmit),
 * "CAN" (receive): the interrupt APIs start and return HAL_OK, but no callback runs.
 */
void Stall(const char* area, bool on);
/** @brief Calls of every function (and every counted register access) since Reset(). */
[[nodiscard]] uint32_t TotalCalls();
/** @brief Calls of `function` since Reset(). */
[[nodiscard]] uint32_t Calls(const char* function);
[[nodiscard]] bool ClockEnabled(const char* name);

// --- time ---------------------------------------------------------------------------------------
void SetTickStep(uint32_t step);
/** @brief The HAL tick advances by its step once every `calls` reads (a slow time base). */
void SetTickEvery(uint32_t calls);
/** @brief What HAL_GetTickFreq() returns (the milliseconds per HAL tick). */
void SetTickFreq(HAL_TickFreqTypeDef freq);
/** @brief Microseconds a timer counter advances per read (default 1). */
void SetCounterStep(uint32_t step);
void SetCycleStep(uint32_t step);
/** @brief What HAL_RCC_GetHCLKFreq and HAL_RCC_GetPCLK2Freq return (0: a stopped clock). */
void SetHclk(uint32_t hz);
[[nodiscard]] uint32_t Ticks();
[[nodiscard]] uint64_t CyclesRead();

// --- GPIO (port 0 is A)
// -----------------------------------------------------------------------------
/** @brief The level an input or output pin reads: -1 follows the model, 0 or 1 forces it. */
void ForceLevel(int port, int pin, int level);
/** @brief As ForceLevel(), for the next `reads` reads only; then the model's level again. */
void ForceLevelFor(int port, int pin, int level, uint32_t reads);
[[nodiscard]] int Driven(int port, int pin);
[[nodiscard]] uint32_t ModeOf(int port, int pin);
[[nodiscard]] uint32_t AlternateOf(int port, int pin);
[[nodiscard]] uint32_t PullOf(int port, int pin);
[[nodiscard]] uint32_t Toggles();
[[nodiscard]] bool IrqEnabled(int irq);
[[nodiscard]] uint32_t IrqPriority(int irq);
/** @brief Marks EXTI line `line` pending. */
void ExtiPending(int line);

// --- I2C ----------------------------------------------------------------------------------------
void I2cPresent(uint8_t address, bool present);
void I2cDataNack(bool on);
void I2cReply(std::span<const uint8_t> bytes);
[[nodiscard]] const std::vector<uint8_t>& I2cWritten();
/** @brief The transfer options of the last sequential call, and the frames sent since Reset(). */
[[nodiscard]] uint32_t I2cLastOptions();
[[nodiscard]] uint32_t I2cFrames();
/** @brief The BUSY flag of every I2C instance; `sticky`: a re-initialisation does not clear it. */
void I2cBusyFlag(bool on, bool sticky = false);
[[nodiscard]] const I2C_TypeDef& I2cRegs(int instance);
[[nodiscard]] const I2C_InitTypeDef& I2cInit();

// --- SPI ----------------------------------------------------------------------------------------
void SpiReply(std::span<const uint8_t> bytes);
[[nodiscard]] const std::vector<uint8_t>& SpiSent();
[[nodiscard]] uint32_t SpiTransfers();
[[nodiscard]] const SPI_InitTypeDef& SpiInit();

// --- UART ---------------------------------------------------------------------------------------
[[nodiscard]] const std::vector<uint8_t>& UartSent();
[[nodiscard]] const UART_InitTypeDef& UartInit();
/** @brief The interrupts enabled on the UART handle of register block `index`. */
[[nodiscard]] uint32_t UartInterrupts(int index);

// --- ADC, timers --------------------------------------------------------------------------------
void AdcRaw(uint32_t raw);
[[nodiscard]] uint32_t AdcLastChannel();
[[nodiscard]] uint32_t AdcLastSampling();
[[nodiscard]] const TIM_Base_InitTypeDef& TimInit(int timer);
/** @brief The sub-priority of the last HAL_NVIC_SetPriority of `irq`. */
[[nodiscard]] uint32_t IrqSubPriority(int irq);
/** @brief The speed of the last HAL_GPIO_Init on the port. */
[[nodiscard]] uint32_t GpioSpeed(int port);
/** @brief The channel configuration and channel of the last HAL_TIM_PWM_ConfigChannel. */
[[nodiscard]] const TIM_OC_InitTypeDef& TimOc();
[[nodiscard]] uint32_t TimChannel();
/** @brief The Init of the last HAL_ADC_Init and the channel configurations since. */
[[nodiscard]] const ADC_InitTypeDef& AdcInit();
[[nodiscard]] const ADC_ChannelConfTypeDef& AdcConf();
[[nodiscard]] const std::vector<ADC_ChannelConfTypeDef>& AdcConfs();

// --- watchdog, reset flags, debug freeze ---------------------------------------------------------
/** @brief IWDG_SR reads busy (PVU and RVU) for this many reads after an unlocked register write. */
void IwdgBusyReads(uint32_t reads);
/** @brief Every value written to IWDG_KR since Reset(), in order. */
[[nodiscard]] const std::vector<uint32_t>& IwdgKeys();
/** @brief The reset flags of the RCC (RCC_FLAG_*); the port clears them once it has read them. */
void ResetFlags(uint32_t flags);
/** @brief The DBGMCU bit that stops the IWDG while the core is halted. */
void DebugFreezeIwdg(bool frozen);

// --- CAN ----------------------------------------------------------------------------------------
struct Frame {
  uint32_t id{0U};
  bool extended{false};
  bool remote{false};
  uint32_t dlc{0U};
  uint8_t data[8]{};
};
void CanTxFree(uint32_t free);
/** @brief A received frame: into the 3-deep RX FIFO, then the receive interrupt (unless held). */
void CanFeed(const Frame& frame);
/** @brief Holds the receive interrupt (`on` false); true lets it run, with what queued meanwhile.
 */
void CanRxInterrupt(bool on);
[[nodiscard]] const std::vector<Frame>& CanSent();
/** @brief Bus-off on (and, for FDCAN, how many status reads after a restart it lasts). */
void CanBusOff(bool on, uint32_t reads_after_restart = 1U);
void CanCounters(uint32_t tec, uint32_t rec);
[[nodiscard]] uint32_t CanPrescaler();
[[nodiscard]] uint32_t CanMode();
/** @brief Every HAL_GPIO_WritePin since Reset(), in order. */
struct GpioWrite {
  int port;
  int pin;
  bool high;
  [[nodiscard]] bool operator==(const GpioWrite&) const = default;
};
[[nodiscard]] const std::vector<GpioWrite>& GpioWrites();
/** @brief The notifications, TX buffers and global filter arguments of the last open. */
[[nodiscard]] uint32_t CanNotifications();
[[nodiscard]] uint32_t CanNotifyBuffers();
[[nodiscard]] const std::array<uint32_t, 4>& CanGlobalFilter();
/** @brief The Init of the last CAN open and the header of the last frame sent. */
#if defined(KB_FAKE_STM32F4)
[[nodiscard]] const CAN_InitTypeDef& CanInit();
[[nodiscard]] const CAN_FilterTypeDef& CanFilter();
[[nodiscard]] const CAN_TxHeaderTypeDef& CanHeader();
#else
[[nodiscard]] const FDCAN_InitTypeDef& CanInit();
[[nodiscard]] const FDCAN_TxHeaderTypeDef& CanHeader();
#endif

} // namespace fake

#endif // KB_FAKE_STM32_CONTROL_HPP
