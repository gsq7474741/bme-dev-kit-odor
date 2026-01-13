/**
 * BME688 Sensor Driver for Raspberry Pi Host
 * 
 * 功能: 作为树莓派的传感器从设备，通过串口接收命令并上报数据
 * 
 * 通信协议:
 *   上位机 -> ESP32: JSON 命令 (sync, init, start, stop, status, reset)
 *   ESP32 -> 上位机: JSON 响应/数据流
 */

#include <Arduino.h>
#include "sensor_manager.h"
#include "cmd_handler.h"
#include "data_reporter.h"
#include "led_controller.h"
#include "commMux.h"
#include "utils.h"

#define FIRMWARE_VERSION "2.0.0"

// 全局对象
sensorManager sensorMgr;
CmdHandler cmdHandler;
DataReporter reporter;
ledController ledCtlr;

// 运行状态
bool isRunning = false;
demoRetCode lastRetCode = EDK_OK;
std::vector<uint8_t> activeSensors;

// 硬编码的默认传感器配置
void configureDefaultHeaterProfile(uint8_t sensorIdx);

void setup() {
    Serial.begin(115200);
    while (!Serial) { 
        delay(10); 
    }
    
    // 初始化工具模块
    utils::begin();
    
    // 初始化 LED
    ledCtlr.begin();
    
    // 初始化命令处理器
    cmdHandler.begin(Serial);
    
    // 设置命令回调
    cmdHandler.setInitCallback([](const String& configFile) -> demoRetCode {
        // 初始化所有传感器 (使用硬编码配置)
        lastRetCode = sensorMgr.initializeAllSensors();
        if (lastRetCode >= EDK_OK) {
            // 配置默认加热器配置
            for (uint8_t i = 0; i < 8; i++) {
                configureDefaultHeaterProfile(i);
            }
        }
        return lastRetCode;
    });
    
    cmdHandler.setStartCallback([](const std::vector<uint8_t>& sensors) {
        activeSensors = sensors;
        isRunning = true;
    });
    
    cmdHandler.setStopCallback([]() {
        isRunning = false;
        activeSensors.clear();
    });
    
    // 初始化数据上报器
    reporter.begin(Serial);
    
    // 发送就绪信号
    reporter.sendReady(FIRMWARE_VERSION, 8);
}

void loop() {
    // 更新 LED 状态
    ledCtlr.update(lastRetCode);
    
    // 处理上位机命令
    cmdHandler.process();
    
    // 采集并上报数据
    if (isRunning && lastRetCode >= EDK_OK) {
        uint8_t sensorIdx;
        
        while (sensorManager::scheduleSensor(sensorIdx)) {
            // 检查传感器是否在活跃列表中
            bool isActive = activeSensors.empty(); // 如果为空则全部活跃
            for (uint8_t idx : activeSensors) {
                if (idx == sensorIdx) {
                    isActive = true;
                    break;
                }
            }
            
            if (!isActive) continue;
            
            bme68x_data* sensorData[3];
            bme68xSensor* sensor = sensorManager::getSensor(sensorIdx);
            
            if (sensor == nullptr) continue;
            
            lastRetCode = sensorMgr.collectData(sensorIdx, sensorData);
            
            if (lastRetCode >= EDK_OK) {
                for (const auto data : sensorData) {
                    if (data != nullptr) {
                        reporter.report(sensorIdx, sensor->id, data);
                    }
                }
            }
        }
    }
}

/**
 * @brief 配置默认加热器配置 (硬编码)
 * 
 * 配置来自: 2024_06_26_20_11_BoardConfiguration.bmeconfig
 * - 10步温度扫描: [320,100,100,100,200,200,200,320,320,320]°C
 * - 时长因子: [5,2,10,30,5,5,5,5,5,5] × 140ms
 * - 占空比: 5次扫描 + 10周期休眠
 */
void configureDefaultHeaterProfile(uint8_t sensorIdx) {
    bme68xSensor* sensor = sensorManager::getSensor(sensorIdx);
    if (sensor == nullptr || !sensor->isConfigured) return;
    
    // 默认加热器配置
    sensor->heaterProfile.length = 10;
    sensor->heaterProfile.temperature[0] = 320;
    sensor->heaterProfile.temperature[1] = 100;
    sensor->heaterProfile.temperature[2] = 100;
    sensor->heaterProfile.temperature[3] = 100;
    sensor->heaterProfile.temperature[4] = 200;
    sensor->heaterProfile.temperature[5] = 200;
    sensor->heaterProfile.temperature[6] = 200;
    sensor->heaterProfile.temperature[7] = 320;
    sensor->heaterProfile.temperature[8] = 320;
    sensor->heaterProfile.temperature[9] = 320;
    
    sensor->heaterProfile.duration[0] = 5;
    sensor->heaterProfile.duration[1] = 2;
    sensor->heaterProfile.duration[2] = 10;
    sensor->heaterProfile.duration[3] = 30;
    sensor->heaterProfile.duration[4] = 5;
    sensor->heaterProfile.duration[5] = 5;
    sensor->heaterProfile.duration[6] = 5;
    sensor->heaterProfile.duration[7] = 5;
    sensor->heaterProfile.duration[8] = 5;
    sensor->heaterProfile.duration[9] = 5;
    
    sensor->heaterProfile.nbRepetitions = 5;
    
    // 计算休眠时长
    uint64_t scanDuration = 0;
    for (int i = 0; i < 10; i++) {
        scanDuration += sensor->heaterProfile.duration[i] * 140; // timeBase = 140ms
    }
    sensor->heaterProfile.sleepDuration = 10 * scanDuration; // 10个休眠周期
}
