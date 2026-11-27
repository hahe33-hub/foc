#ifndef __AS5600_H
#define __AS5600_H

#include "main.h"

#define AS5600_ADDR                0x36
#define AS5600_RAW_ANGLE_REGISTER  0x0C
#define AS5600_RESOLUTION          4096

void bsp_as5600Init(void);
uint16_t bsp_as5600GetRawAngle(void);
float bsp_as5600GetAngle(void);

#endif
