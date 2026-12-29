/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef TEST_CAN_H
#define TEST_CAN_H
#include "stm32f4xx_hal.h"
extern CAN_HandleTypeDef hcan1;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_RxHeaderTypeDef;
#define GPIOB ((void *)2)
#define GPIO_PIN_2 4U
uint32_t HAL_GPIO_ReadPin(void *, uint16_t);
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t, CAN_RxHeaderTypeDef *, uint8_t *);
#endif
