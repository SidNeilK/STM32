#ifndef RTOS_SYNC_H
#define RTOS_SYNC_H

#include "cmsis_os.h"
#include <stdint.h>

extern osMutexId_t I2C1MutexHandle;
extern osMutexId_t SPI1MutexHandle;
extern osMutexId_t UsbTxMutexHandle;
extern osMutexId_t CAN1MutexHandle;
extern osSemaphoreId_t UsbCmdSemHandle;
extern osSemaphoreId_t SnapSemHandle;
extern osSemaphoreId_t SpiDmaDoneSemHandle;
extern osSemaphoreId_t UartTxDoneSemHandle;
extern osMessageQueueId_t UsbRxQueueHandle;

uint8_t I2C1_LockIfRunning(void);
void I2C1_UnlockIfRunning(uint8_t locked);
uint8_t SPI1_LockIfRunning(void);
void SPI1_UnlockIfRunning(uint8_t locked);
uint8_t CAN1_LockIfRunning(void);
void CAN1_UnlockIfRunning(uint8_t locked);

#endif
