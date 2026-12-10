/**
  * @file    ArduCAM.c
  * @author  Arducam 
  * @version V0.1
  * @date    2018.06.18
  * @brief   Arducam mainly driver
  */

#include "main.h"
#include "ArduCAM.h"
#include "i2c.h"
#include "spi.h"
#include "ov2640_regs.h"
#include "ov5642_regs.h"
#include "ov5640_regs.h"
#include "rtos_sync.h"

byte sensor_model = 0;
byte sensor_addr = 0;
byte m_fmt = JPEG;
uint32_t length = 0;
uint8_t is_header= false ;
static uint8_t arducamSpiError = 0U;

void ArduCAM_Init(byte model) 
{
  sensor_model = model;
  sensor_addr = (model == OV2640 || model == OV9650 || model == OV9655)
              ? 0x30U : 0x3CU;

	switch (model)
  {
    case OV2640:
    case OV9650:
    case OV9655:
		{		
		  wrSensorReg8_8(0xff, 0x01);
      wrSensorReg8_8(0x12, 0x80);
      if(m_fmt == JPEG)
      {
				wrSensorRegs8_8(OV2640_JPEG_INIT);
				wrSensorRegs8_8(OV2640_YUV422);
				wrSensorRegs8_8(OV2640_JPEG);
				wrSensorReg8_8(0xff, 0x01);
				wrSensorReg8_8(0x15, 0x00);
				wrSensorRegs8_8(OV2640_320x240_JPEG);
      }
      else
      {
        wrSensorRegs8_8(OV2640_QVGA);
      }
      break;
		}
		case OV5640:
		{
			if (m_fmt == JPEG)
			{
				wrSensorReg16_8(0x3103, 0x11);
				wrSensorReg16_8(0x3008, 0x82);
				wrSensorRegs16_8(OV5640YUV_Sensor_Dvp_Init);	
				wrSensorRegs16_8(OV5640_JPEG_QSXGA);
				wrSensorRegs16_8(OV5640_QSXGA2QVGA);
			  wrSensorReg16_8(0x4407, 0x04);

			}
			else
			{
				wrSensorReg16_8(0x3103, 0x11);
				wrSensorReg16_8(0x3008, 0x82);
				wrSensorRegs16_8(OV5640YUV_Sensor_Dvp_Init);
				wrSensorRegs16_8(OV5640_RGB_QVGA);
			} 
			write_reg(ARDUCHIP_TIM, VSYNC_LEVEL_MASK);   //VSYNC is active HIGH
			 break;
		}
		case OV5642:
      {
        wrSensorReg16_8(0x3008, 0x80);
        wrSensorRegs16_8(OV5642_QVGA_Preview);
      
        if (m_fmt == JPEG)
        {
          wrSensorRegs16_8(OV5642_JPEG_Capture_QSXGA);
          wrSensorRegs16_8(ov5642_320x240);
          wrSensorReg16_8(0x3818, 0xa8);
          wrSensorReg16_8(0x3621, 0x10);
          wrSensorReg16_8(0x3801, 0xb0);
          wrSensorReg16_8(0x4407, 0x04);
        }
        else
        {
        	byte reg_val;
          wrSensorReg16_8(0x4740, 0x21);
          wrSensorReg16_8(0x501e, 0x2a);
          wrSensorReg16_8(0x5002, 0xf8);
          wrSensorReg16_8(0x501f, 0x01);
          wrSensorReg16_8(0x4300, 0x61);
          rdSensorReg16_8(0x3818, &reg_val);
          wrSensorReg16_8(0x3818, (reg_val | 0x60) & 0xff);
          rdSensorReg16_8(0x3621, &reg_val);
          wrSensorReg16_8(0x3621, reg_val & 0xdf);
        }
		write_reg(ARDUCHIP_TIM, VSYNC_LEVEL_MASK);   //VSYNC is active HIGH					
				
			  break;
      }
     default:
     break;
  }
}
//CS init
void ArduCAM_CS_init(void)
{
  CS_HIGH();
}

//LED init
void ArduCAM_LED_init(void)
{
}

//Control the CS pin
void CS_HIGH(void)
{
  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
}

void CS_LOW(void)
{
  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
}

void set_format(byte fmt)
{
  if (fmt == BMP)
    m_fmt = BMP;
  else
    m_fmt = JPEG;
}

uint8_t bus_read(int address)
{
  uint8_t value = 0U;
  uint8_t discarded;

  CS_LOW();
  if (SPI1_TransferByte((uint8_t)address, &discarded) != HAL_OK ||
      SPI1_TransferByte(0x00U, &value) != HAL_OK)
  {
    arducamSpiError = 1U;
  }
  CS_HIGH();
  return value;
}

uint8_t bus_write(int address,int value)
{
  uint8_t discarded;
  uint8_t transferError = 0U;

  CS_LOW();
  delay_us(10);
  if (SPI1_TransferByte((uint8_t)address, &discarded) != HAL_OK ||
      SPI1_TransferByte((uint8_t)value, &discarded) != HAL_OK)
  {
    arducamSpiError = 1U;
    transferError = 1U;
  }
  delay_us(10);
  CS_HIGH();
  return transferError == 0U ? 1U : 0U;
}

void ArduCAM_ClearSPIError(void)
{
  arducamSpiError = 0U;
}

uint8_t ArduCAM_HasSPIError(void)
{
  return arducamSpiError;
}

uint8_t read_reg(uint8_t addr)
{
	uint8_t data;
	data = bus_read(addr & 0x7F);
	return data;
}
void write_reg(uint8_t addr, uint8_t data)
{
	 bus_write(addr | 0x80, data); 
}

uint8_t read_fifo(void)
{
	uint8_t data;
	data = bus_read(SINGLE_FIFO_READ);
	return data;
}
void set_fifo_burst()
{
  uint8_t discarded;

  if (SPI1_TransferByte(BURST_FIFO_READ, &discarded) != HAL_OK)
  {
    arducamSpiError = 1U;
  }
}


void flush_fifo(void)
{
	write_reg(ARDUCHIP_FIFO, FIFO_CLEAR_MASK);
}

void start_capture(void)
{
	write_reg(ARDUCHIP_FIFO, FIFO_START_MASK);
}

void clear_fifo_flag(void )
{
	write_reg(ARDUCHIP_FIFO, FIFO_CLEAR_MASK);
}

uint32_t read_fifo_length(void)
{
  uint8_t sizeLow = read_reg(FIFO_SIZE1);
  uint8_t sizeMid = read_reg(FIFO_SIZE2);
  uint8_t sizeHigh = (uint8_t)(read_reg(FIFO_SIZE3) & 0x7FU);

  return ((uint32_t)sizeHigh << 16) |
         ((uint32_t)sizeMid << 8) |
         (uint32_t)sizeLow;
}

//Set corresponding bit  
void set_bit(uint8_t addr, uint8_t bit)
{
	uint8_t temp;
	temp = read_reg(addr);
	write_reg(addr, temp | bit);
}
//Clear corresponding bit 
void clear_bit(uint8_t addr, uint8_t bit)
{
	uint8_t temp;
	temp = read_reg(addr);
	write_reg(addr, temp & (~bit));
}

//Get corresponding bit status
uint8_t get_bit(uint8_t addr, uint8_t bit)
{
  uint8_t temp;
  temp = read_reg(addr);
  temp = temp & bit;
  return temp;
}

//Set ArduCAM working mode
//MCU2LCD_MODE: MCU writes the LCD screen GRAM
//CAM2LCD_MODE: Camera takes control of the LCD screen
//LCD2MCU_MODE: MCU read the LCD screen GRAM
void set_mode(uint8_t mode)
{
  switch (mode)
  {
    case MCU2LCD_MODE:
      write_reg(ARDUCHIP_MODE, MCU2LCD_MODE);
      break;
    case CAM2LCD_MODE:
      write_reg(ARDUCHIP_MODE, CAM2LCD_MODE);
      break;
    case LCD2MCU_MODE:
      write_reg(ARDUCHIP_MODE, LCD2MCU_MODE);
      break;
    default:
      write_reg(ARDUCHIP_MODE, MCU2LCD_MODE);
      break;
  }
}


void OV2640_set_JPEG_size(uint8_t size)
{
	switch(size)
	{
		case OV2640_160x120:
			wrSensorRegs8_8(OV2640_160x120_JPEG);
			break;
		case OV2640_176x144:
			wrSensorRegs8_8(OV2640_176x144_JPEG);
			break;
		case OV2640_320x240:
			wrSensorRegs8_8(OV2640_320x240_JPEG);
			break;
		case OV2640_352x288:
	  	wrSensorRegs8_8(OV2640_352x288_JPEG);
			break;
		case OV2640_640x480:
			wrSensorRegs8_8(OV2640_640x480_JPEG);
			break;
		case OV2640_800x600:
			wrSensorRegs8_8(OV2640_800x600_JPEG);
			break;
		case OV2640_1024x768:
			wrSensorRegs8_8(OV2640_1024x768_JPEG);
			break;
		case OV2640_1280x1024:
			wrSensorRegs8_8(OV2640_1280x1024_JPEG);
			break;
		case OV2640_1600x1200:
			wrSensorRegs8_8(OV2640_1600x1200_JPEG);
			break;
		default:
			wrSensorRegs8_8(OV2640_320x240_JPEG);
			break;
	}
}

void OV5640_set_JPEG_size(uint8_t size)
{
  switch (size)
  {
    case OV5640_320x240:
      wrSensorRegs16_8(OV5640_QSXGA2QVGA);
      break;
    case OV5640_352x288:
      wrSensorRegs16_8(OV5640_QSXGA2CIF);
      break;
    case OV5640_640x480:
      wrSensorRegs16_8(OV5640_QSXGA2VGA);
      break;
    case OV5640_800x480:
      wrSensorRegs16_8(OV5640_QSXGA2WVGA);
      break;
    case OV5640_1024x768:
      wrSensorRegs16_8(OV5640_QSXGA2XGA);
      break;
    case OV5640_1280x960:
      wrSensorRegs16_8(OV5640_QSXGA2SXGA);
      break;
    case OV5640_1600x1200:
      wrSensorRegs16_8(OV5640_QSXGA2UXGA);
      break;
    case OV5640_2048x1536:
      wrSensorRegs16_8(OV5640_QSXGA2QXGA);
      break;
    case OV5640_2592x1944:
      wrSensorRegs16_8(OV5640_JPEG_QSXGA);
      break;
    default:
      //320x240
      wrSensorRegs16_8(OV5640_QSXGA2QVGA);
      break;
  }
}

void OV5642_set_JPEG_size(uint8_t size)
{ 
  switch (size)
  {
    case OV5642_320x240:
      wrSensorRegs16_8(ov5642_320x240);
      break;
    case OV5642_640x480:
      wrSensorRegs16_8(ov5642_640x480);
      break;
    case OV5642_1024x768:
      wrSensorRegs16_8(ov5642_1024x768);
      break;
    case OV5642_1280x960:
      wrSensorRegs16_8(ov5642_1280x960);
      break;
    case OV5642_1600x1200:
      wrSensorRegs16_8(ov5642_1600x1200);
      break;
    case OV5642_2048x1536:
      wrSensorRegs16_8(ov5642_2048x1536);
      break;
    case OV5642_2592x1944:
      wrSensorRegs16_8(ov5642_2592x1944);
      break;
    default:
      wrSensorRegs16_8(ov5642_320x240);
      break;
  }
}


byte wrSensorReg8_8(int regID, int regDat)
{
  uint8_t value = (uint8_t)regDat;
  uint8_t locked = I2C1_LockIfRunning();
  HAL_StatusTypeDef status =
    HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(sensor_addr << 1),
                      (uint16_t)regID, I2C_MEMADD_SIZE_8BIT,
                      &value, 1U, 100U);
  I2C1_UnlockIfRunning(locked);
  return status == HAL_OK ? 0U : 1U;
}


byte rdSensorReg8_8(uint8_t regID, uint8_t* regDat)
{
  if (regDat == NULL)
  {
    return 1U;
  }

  uint8_t locked = I2C1_LockIfRunning();
  HAL_StatusTypeDef status =
    HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(sensor_addr << 1),
                     regID, I2C_MEMADD_SIZE_8BIT, regDat, 1U, 100U);
  I2C1_UnlockIfRunning(locked);
  return status == HAL_OK ? 0U : 1U;
}

//I2C Array Write 8bit address, 8bit data
int wrSensorRegs8_8(const struct sensor_reg reglist[])
{
  int err = 0;
  byte writeStatus;
  uint16_t reg_addr = 0;
  uint16_t reg_val = 0;
  const struct sensor_reg *next = reglist;

  if (reglist == NULL)
  {
    return 1;
  }

  while ((reg_addr != SENSOR_REG_TERM_8BIT) ||
         (reg_val != SENSOR_VAL_TERM_8BIT))
  {
    reg_addr = next->reg;
    reg_val = next->val;
    writeStatus = wrSensorReg8_8(reg_addr, reg_val);
    if (writeStatus != 0U)
    {
      err = 1;
    }
    next++;
  }

  return err;
}

byte wrSensorReg16_8(int regID, int regDat)
{
  uint8_t value = (uint8_t)regDat;
  uint8_t locked = I2C1_LockIfRunning();
  HAL_StatusTypeDef status =
    HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(sensor_addr << 1),
                      (uint16_t)regID, I2C_MEMADD_SIZE_16BIT,
                      &value, 1U, 100U);
  I2C1_UnlockIfRunning(locked);
  return status == HAL_OK ? 0U : 1U;
}

int wrSensorRegs16_8(const struct sensor_reg reglist[])
{
  int err = 0;
  byte writeStatus;
  unsigned int reg_addr = 0U;
  unsigned char reg_val = 0U;
  const struct sensor_reg *next = reglist;

  if (reglist == NULL)
  {
    return 1;
  }

  while ((reg_addr != SENSOR_REG_TERM_16BIT) ||
         (reg_val != SENSOR_VAL_TERM_8BIT))
  {
    reg_addr = next->reg;
    reg_val = next->val;
    writeStatus = wrSensorReg16_8((int)reg_addr, (int)reg_val);
    if (writeStatus != 0U)
    {
      err = 1;
    }
    delay_us(600);
    next++;
  }
  return err;
}


byte rdSensorReg16_8(uint16_t regID, uint8_t* regDat)
{
  if (regDat == NULL)
  {
    return 1U;
  }

  uint8_t locked = I2C1_LockIfRunning();
  HAL_StatusTypeDef status =
    HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(sensor_addr << 1),
                     regID, I2C_MEMADD_SIZE_16BIT, regDat, 1U, 100U);
  I2C1_UnlockIfRunning(locked);
  return status == HAL_OK ? 0U : 1U;
}
