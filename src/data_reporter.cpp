/**
 * @file    data_reporter.cpp
 * @brief   数据上报器实现
 */

#include "data_reporter.h"

DataReporter::DataReporter() : _serial(nullptr) {}

void DataReporter::begin(Stream& serial) {
    _serial = &serial;
}

void DataReporter::report(uint8_t sensorIdx, uint32_t sensorId, const bme68x_data* data) {
    if (!_serial || !data) return;
    
    StaticJsonDocument<256> doc;
    doc["type"] = "data";
    doc["tick"] = (uint32_t)millis();
    doc["s"] = sensorIdx;
    doc["id"] = sensorId;
    doc["T"] = serialized(String(data->temperature, 2));
    doc["P"] = serialized(String(data->pressure * 0.01f, 2));
    doc["H"] = serialized(String(data->humidity, 2));
    doc["R"] = serialized(String(data->gas_resistance, 1));
    doc["gi"] = data->gas_index;
    
    serializeJson(doc, *_serial);
    _serial->println();
}

void DataReporter::sendReady(const char* version, uint8_t sensorCount) {
    if (!_serial) return;
    
    StaticJsonDocument<128> doc;
    doc["type"] = "ready";
    doc["version"] = version;
    doc["sensors"] = sensorCount;
    
    serializeJson(doc, *_serial);
    _serial->println();
}
