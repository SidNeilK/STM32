#include "main.h"
#include "delay.h"
#include "tim.h"

void delay_init(void)
{
  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
}

void delay_us(uint32_t microseconds)
{
  uint32_t start = __HAL_TIM_GET_COUNTER(&htim2);

  while ((uint32_t)(__HAL_TIM_GET_COUNTER(&htim2) - start) < microseconds)
  {
  }
}

void delay_ms(uint16_t milliseconds)
{
  HAL_Delay(milliseconds);
}
