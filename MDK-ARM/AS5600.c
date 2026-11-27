#include "AS5600.h"
#include "gpio.h"

#define abs(x) ((x)>0?(x):-(x))
#define _2PI 6.28318530718f

// PB6 SCL, PB7 SDA，CubeMX已经配置为推挽输出
#define SCL_PIN    GPIO_PIN_6
#define SCL_PORT   GPIOB
#define SDA_PIN    GPIO_PIN_7
#define SDA_PORT   GPIOB

static void scl_high(void)    { HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_SET);   }
static void scl_low(void)     { HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_RESET); }
static void sda_high(void)    { HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_SET);   }
static void sda_low(void)     { HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_RESET); }
static uint8_t sda_read(void) { return HAL_GPIO_ReadPin(SDA_PORT, SDA_PIN); }

static void delay_us(void)
{
    uint32_t t = 2;
    while(t--);
}

static void i2c_start(void)
{
    sda_high(); scl_high(); delay_us();
    sda_low(); delay_us();
    scl_low();
}
static void i2c_stop(void)
{
    sda_low(); scl_high(); delay_us();
    sda_high(); delay_us();
}
static uint8_t i2c_write_byte(uint8_t dat)
{
    uint8_t ack;
    for(int i = 0; i < 8; i++)
    {
        if(dat & 0x80)
            sda_high();
        else
            sda_low();
        dat <<= 1;
        delay_us();
        scl_high(); delay_us();
        scl_low();
    }
    sda_high(); delay_us();
    scl_high(); delay_us();
    ack = sda_read();
    scl_low();
    return ack;
}
static uint8_t i2c_read_byte(uint8_t ack_en)
{
    uint8_t dat = 0;
    sda_high();
    for(int i = 0; i < 8; i++)
    {
        scl_high(); delay_us();
        dat <<= 1;
        if(sda_read())
            dat |= 0x01;
        scl_low(); delay_us();
    }
    if(ack_en)
        sda_low();
    else
        sda_high();
    delay_us();
    scl_high(); delay_us();
    scl_low();
    return dat;
}

static int i2cWrite(uint8_t dev_addr, uint8_t *pData, uint32_t count) {
  i2c_start();
  if(i2c_write_byte(dev_addr << 1))
  {
      i2c_stop();
      return -1;
  }
  for(uint32_t i = 0; i < count; i++)
  {
      if(i2c_write_byte(pData[i]))
      {
          i2c_stop();
          return -1;
      }
  }
  i2c_stop();
  return 0;
}

static int i2cRead(uint8_t dev_addr, uint8_t *pData, uint32_t count) {
  i2c_start();
  if(i2c_write_byte( (dev_addr << 1) | 0x01 ))
  {
      i2c_stop();
      return -1;
  }
  for(uint32_t i = 0; i < count; i++)
  {
      if(i == count - 1)
          pData[i] = i2c_read_byte(0);
      else
          pData[i] = i2c_read_byte(1);
  }
  i2c_stop();
  return 0;
}

// 寄存器读：带 Repeated Start，专门给AS5600使用
static int i2c_mem_read(uint8_t dev_addr, uint8_t reg, uint8_t *pData, uint32_t count)
{
    i2c_start();
    if(i2c_write_byte(dev_addr << 1))
    {
        i2c_stop();
        return -1;
    }
    if(i2c_write_byte(reg))
    {
        i2c_stop();
        return -1;
    }
    i2c_start(); // 重复起始，不发STOP
    if(i2c_write_byte( (dev_addr << 1) | 0x01 ))
    {
        i2c_stop();
        return -1;
    }
    for(uint32_t i = 0; i < count; i++)
    {
        if(i == count - 1)
            pData[i] = i2c_read_byte(0);
        else
            pData[i] = i2c_read_byte(1);
    }
    i2c_stop();
    return 0;
}

static float angle_data_prev;
static float full_rotation_offset;

void bsp_as5600Init(void) {
  full_rotation_offset = 0;
  angle_data_prev = bsp_as5600GetRawAngle();
}

uint16_t bsp_as5600GetRawAngle(void) {
  uint16_t raw_angle;
  uint8_t buffer[2] = {0};

  if(i2c_mem_read(AS5600_ADDR, AS5600_RAW_ANGLE_REGISTER, buffer, 2) != 0)
  {
      return 0xFFFF; // 读取失败标记
  }
  raw_angle = ((uint16_t)buffer[0] << 8) | (uint16_t)buffer[1];
  return raw_angle;
}

float bsp_as5600GetAngle(void) {
  float angle_data = bsp_as5600GetRawAngle();
  // 读失败直接返回上一次的值，防止角度跳飞
  if(angle_data == 0xFFFF)
  {
      return full_rotation_offset + (angle_data_prev / (float)AS5600_RESOLUTION)*_2PI;
  }

  float d_angle = angle_data - angle_data_prev;
  if(abs(d_angle) > (0.8f * AS5600_RESOLUTION)) {
    full_rotation_offset += (d_angle > 0 ? -_2PI : _2PI);
  }
  angle_data_prev = angle_data;

  return (full_rotation_offset + (angle_data / (float)AS5600_RESOLUTION)*_2PI);
}