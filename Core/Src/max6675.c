#include "max6675.h"

void MAX6675_Init(MAX6675_Handle *dev, SPI_HandleTypeDef *hspi, 
                  GPIO_TypeDef* cs_port, uint16_t cs_pin) {
    dev->hspi = hspi;
    dev->cs_port = cs_port;
    dev->cs_pin = cs_pin;
    dev->temperature = 0;
    dev->connected = false;
    
    // 初始拉高片选
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
}

// MAX6675读取原始数据
uint16_t MAX6675_ReadRaw(MAX6675_Handle *dev)
{
    uint8_t rxbuf[2];
    uint8_t txbuf[2] = {0xFF, 0xFF};

    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(dev->hspi, txbuf, rxbuf, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);

    return (rxbuf[0] << 8) | rxbuf[1];
}

// 读取温度
float MAX6675_ReadTemp(MAX6675_Handle *dev)
{
    uint16_t raw = MAX6675_ReadRaw(dev);

    if (raw & 0x04) {
        dev->connected = false;
        return -1000; // 热电偶断开
    }

    dev->connected = true;

    raw >>= 3;  // 去掉低3位
    float temp = raw * 0.25f;

    return temp;
}

// 一阶滤波，alpha可调
float Filter_Temp(float new_value)
{
    static float filtered = -1000;
    const float alpha = 0.15f;  // 参考你以前的值

    if(filtered < -500) filtered = new_value;  // 初次初始化
    filtered = filtered * (1.0f - alpha) + new_value * alpha;

    // 保留两位小数
    filtered = ((int)(filtered * 100 + 0.5f)) / 100.0f;
    return filtered;
}