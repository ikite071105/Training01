#ifndef _MAX6675_H
#define _MAX6675_H

#include "main.h"
#include "stdbool.h"

typedef struct {
    SPI_HandleTypeDef *hspi;    // SPI句柄
    GPIO_TypeDef* cs_port;       // 片选端口
    uint16_t cs_pin;             // 片选引脚
    float temperature;           // 温度值(℃)
    bool connected;              // 热电偶是否连接
} MAX6675_Handle;

void MAX6675_Init(MAX6675_Handle *dev, SPI_HandleTypeDef *hspi, 
                  GPIO_TypeDef* cs_port, uint16_t cs_pin);
uint16_t MAX6675_ReadRaw(MAX6675_Handle *dev);
float MAX6675_ReadTemp(MAX6675_Handle *dev);
float Filter_Temp(float new_value);

#endif
