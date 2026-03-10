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

uint16_t MAX6675_ReadRaw(MAX6675_Handle *dev) {
    uint16_t data = 0;
    uint8_t rx_data[2] = {0, 0};
    
    // 拉低片选，开始通信
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    HAL_Delay(1);  // 稍微延时确保稳定
    
    // 接收2个字节（发送0xFF产生时钟）
    uint8_t tx_dummy = 0xFF;
    HAL_SPI_TransmitReceive(dev->hspi, &tx_dummy, &rx_data[0], 1, 100);
    HAL_SPI_TransmitReceive(dev->hspi, &tx_dummy, &rx_data[1], 1, 100);
    
    // 拉高片选，结束通信
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
    
    // 组合成16位数据（高位在前）
    data = (rx_data[0] << 8) | rx_data[1];
    
    return data;
}

float MAX6675_ReadTemp(MAX6675_Handle *dev) {
    uint16_t raw = MAX6675_ReadRaw(dev);
    
    // 检查热电偶是否断开（bit D2）
    if (raw & 0x04) {
        dev->connected = false;
        return -1000.0f;  // 返回错误值
    }
    
    dev->connected = true;
    
    // 温度数据在bit D14-D3，右移3位，每LSB=0.25℃
    uint16_t temp_data = raw >> 3;
    float temperature = temp_data * 0.25f;
    
    dev->temperature = temperature;
    return temperature;
}
