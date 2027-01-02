// The DMA registers and the HAL calls that only the real DMA boundary makes (the host tests of the
// port link dma_model/ in its place, so the shared fake does not define them). Test code.
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Kokeb Labs
#include "fake_stm32_hal.hpp"

DMA_TypeDef kb_fake_dma[3]{};
SCB_Type kb_fake_scb{};
MPU_Type kb_fake_mpu{.TYPE = 0U,
                     .CTRL = 0U,
                     .RNR = 0U,
                     .RBAR = {{}, &kb_fake_mpu.RNR},
                     .RASR = {{}, &kb_fake_mpu.RNR}};
#if defined(KB_FAKE_STM32F4)
DMA_Stream_TypeDef kb_fake_dma_stream[16]{};
#else
DMA_Channel_TypeDef kb_fake_dma_channel[16]{};
DMAMUX_Channel_TypeDef kb_fake_dmamux[16]{};
#endif

void HAL_NVIC_GetPriority(IRQn_Type irq, uint32_t, uint32_t* preempt, uint32_t* sub) {
  *preempt = fake::IrqPriority(static_cast<int>(irq));
  *sub = 0U;
}
uint32_t HAL_NVIC_GetPriorityGrouping(void) {
  return 0U;
}
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef*) {
  return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef*) {
  return HAL_OK;
}
