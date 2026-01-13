/**
 * @file    data_reporter.h
 * @brief   数据上报器 - 将传感器数据以JSON格式上报给树莓派
 */

#ifndef DATA_REPORTER_H
#define DATA_REPORTER_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <bme68xLibrary.h>

class DataReporter {
public:
    DataReporter();
    
    void begin(Stream& serial);
    
    /**
     * @brief 上报单个传感器数据点
     * @param sensorIdx 传感器索引 (0-7)
     * @param sensorId 传感器唯一ID
     * @param data BME68x 数据指针
     */
    void report(uint8_t sensorIdx, uint32_t sensorId, const bme68x_data* data);
    
    /**
     * @brief 发送就绪消息
     * @param version 固件版本
     * @param sensorCount 传感器数量
     */
    void sendReady(const char* version, uint8_t sensorCount);
    
private:
    Stream* _serial;
};

#endif
