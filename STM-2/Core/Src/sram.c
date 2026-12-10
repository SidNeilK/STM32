#include "sram.h"
#include "main.h"
#include "spi.h"

#include <string.h>

#define SRAM_CAPACITY_BYTES (256UL * 1024UL)
#define SRAM_MODE_SEQUENTIAL 0x40U
#define SRAM_CMD_READ       0x03U
#define SRAM_CMD_WRITE      0x02U
#define SRAM_CMD_READ_MODE  0x05U
#define SRAM_CMD_WRITE_MODE 0x01U
#define SRAM_CMD_RESET_SPI  0xFFU
#define SRAM_TEST_CHUNK     256U

/* Fixed-size work buffers keep the full-device test off the task stack. */
static uint8_t sramTestTx[SRAM_TEST_CHUNK];
static uint8_t sramTestRx[SRAM_TEST_CHUNK];

static void SRAM_Select(void)
{
  HAL_GPIO_WritePin(SRAM_CS_GPIO_Port, SRAM_CS_Pin, GPIO_PIN_RESET);
}

static void SRAM_Deselect(void)
{
  HAL_GPIO_WritePin(SRAM_CS_GPIO_Port, SRAM_CS_Pin, GPIO_PIN_SET);
}

static uint8_t SRAM_TestPattern(uint32_t address, uint8_t invert)
{
  return (uint8_t)((address ^ (address >> 8) ^ (address >> 16)) ^ invert);
}

static HAL_StatusTypeDef SRAM_ValidateAddress(uint32_t address)
{
  return address < SRAM_CAPACITY_BYTES ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef SRAM_TransferAddress(uint8_t command,
                                              uint32_t address)
{
  uint8_t prefix[4] = {
    command,
    (uint8_t)(address >> 16),
    (uint8_t)(address >> 8),
    (uint8_t)address
  };

  return HAL_SPI_Transmit(&hspi2, prefix, sizeof(prefix), 100U);
}

HAL_StatusTypeDef SRAM_Init(void)
{
  uint8_t resetCommand = SRAM_CMD_RESET_SPI;
  uint8_t mode = 0U;
  uint8_t receivedMode = 0xFFU;
  HAL_StatusTypeDef status;

  /* Return the part to ordinary SPI mode before touching its mode register. */
  SRAM_Deselect();
  SRAM_Select();
  status = HAL_SPI_Transmit(&hspi2, &resetCommand, 1U, 100U);
  SRAM_Deselect();
  if (status != HAL_OK)
  {
    return status;
  }

  /* Check the mode register in both byte and sequential mode. This also
   * catches a disconnected or stuck MISO line before the memory test starts. */
  SRAM_Select();
  status = HAL_SPI_Transmit(&hspi2,
                            (uint8_t[]){SRAM_CMD_WRITE_MODE, 0x00U},
                            2U, 100U);
  SRAM_Deselect();
  if (status != HAL_OK)
  {
    return status;
  }

  SRAM_Select();
  status = HAL_SPI_Transmit(&hspi2, (uint8_t[]){SRAM_CMD_READ_MODE},
                            1U, 100U);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(&hspi2, &receivedMode, 1U, 100U);
  }
  SRAM_Deselect();
  if (status != HAL_OK)
  {
    return status;
  }
  if (receivedMode != 0x00U)
  {
    return HAL_ERROR;
  }

  mode = SRAM_MODE_SEQUENTIAL;
  SRAM_Select();
  status = HAL_SPI_Transmit(&hspi2,
                            (uint8_t[]){SRAM_CMD_WRITE_MODE, mode},
                            2U, 100U);
  SRAM_Deselect();
  if (status != HAL_OK)
  {
    return status;
  }

  SRAM_Select();
  status = HAL_SPI_Transmit(&hspi2, (uint8_t[]){SRAM_CMD_READ_MODE},
                            1U, 100U);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(&hspi2, &receivedMode, 1U, 100U);
  }
  SRAM_Deselect();
  if (status != HAL_OK)
  {
    return status;
  }
  return receivedMode == SRAM_MODE_SEQUENTIAL ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef SRAM_ReadByte(uint32_t address, uint8_t *value)
{
  uint8_t dummy = 0xFFU;
  HAL_StatusTypeDef status;

  if (value == NULL || SRAM_ValidateAddress(address) != HAL_OK)
  {
    return HAL_ERROR;
  }

  SRAM_Select();
  status = SRAM_TransferAddress(SRAM_CMD_READ, address);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Transmit(&hspi2, &dummy, 1U, 100U);
  }
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(&hspi2, value, 1U, 100U);
  }
  SRAM_Deselect();
  return status;
}

HAL_StatusTypeDef SRAM_WriteByte(uint32_t address, uint8_t value)
{
  HAL_StatusTypeDef status;

  if (SRAM_ValidateAddress(address) != HAL_OK)
  {
    return HAL_ERROR;
  }

  SRAM_Select();
  status = SRAM_TransferAddress(SRAM_CMD_WRITE, address);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Transmit(&hspi2, &value, 1U, 100U);
  }
  SRAM_Deselect();
  return status;
}

static HAL_StatusTypeDef SRAM_WritePattern(uint8_t invert)
{
  uint32_t address;
  uint16_t i;
  HAL_StatusTypeDef status;

  for (address = 0U; address < SRAM_CAPACITY_BYTES;
       address += SRAM_TEST_CHUNK)
  {
    for (i = 0U; i < SRAM_TEST_CHUNK; ++i)
    {
      sramTestTx[i] = SRAM_TestPattern(address + i, invert);
    }

    SRAM_Select();
    status = SRAM_TransferAddress(SRAM_CMD_WRITE, address);
    if (status == HAL_OK)
    {
      status = HAL_SPI_Transmit(&hspi2, sramTestTx,
                                SRAM_TEST_CHUNK, 100U);
    }
    SRAM_Deselect();
    if (status != HAL_OK)
    {
      return status;
    }
  }
  return HAL_OK;
}

static HAL_StatusTypeDef SRAM_VerifyPattern(uint8_t invert)
{
  uint32_t address;
  uint16_t i;
  uint8_t dummy = 0x00U;
  HAL_StatusTypeDef status;

  memset(sramTestTx, 0xFFU, sizeof(sramTestTx));
  for (address = 0U; address < SRAM_CAPACITY_BYTES;
       address += SRAM_TEST_CHUNK)
  {
    SRAM_Select();
    status = SRAM_TransferAddress(SRAM_CMD_READ, address);
    if (status == HAL_OK)
    {
      status = HAL_SPI_Transmit(&hspi2, &dummy, 1U, 100U);
    }
    if (status == HAL_OK)
    {
      status = HAL_SPI_Receive(&hspi2, sramTestRx,
                               SRAM_TEST_CHUNK, 100U);
    }
    SRAM_Deselect();
    if (status != HAL_OK)
    {
      return status;
    }

    for (i = 0U; i < SRAM_TEST_CHUNK; ++i)
    {
      if (sramTestRx[i] != SRAM_TestPattern(address + i, invert))
      {
        return HAL_ERROR;
      }
    }
  }

  return HAL_OK;
}

bool SRAM_SelfTest(void)
{
  HAL_StatusTypeDef status;

  if (SRAM_Init() != HAL_OK)
  {
    return false;
  }

  /* Sweep the full external SRAM with an address-dependent pattern and its
   * inverse. This follows the 8051 write/verify/invert/verify check while
   * using sequential SPI transfers for the STM32's 256 KiB device. */
  status = SRAM_WritePattern(0x00U);
  if (status == HAL_OK)
  {
    status = SRAM_VerifyPattern(0x00U);
  }
  if (status == HAL_OK)
  {
    status = SRAM_WritePattern(0xFFU);
  }
  if (status == HAL_OK)
  {
    status = SRAM_VerifyPattern(0xFFU);
  }
  return status == HAL_OK;
}
