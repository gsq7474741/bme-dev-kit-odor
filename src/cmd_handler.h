/**
 * @file    cmd_handler.h
 * @brief   串口命令处理器 - 处理来自树莓派上位机的命令
 */

#ifndef CMD_HANDLER_H
#define CMD_HANDLER_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <functional>
#include <vector>
#include "demo_app.h"

class CmdHandler {
public:
    using StartCallback = std::function<void(const std::vector<uint8_t>&)>;
    using StopCallback = std::function<void()>;
    using InitCallback = std::function<demoRetCode(const String&)>;

    CmdHandler();
    
    void begin(Stream& serial);
    
    void setStartCallback(StartCallback cb) { _onStart = cb; }
    void setStopCallback(StopCallback cb) { _onStop = cb; }
    void setInitCallback(InitCallback cb) { _onInit = cb; }
    
    /**
     * @brief 处理串口输入，应在 loop() 中调用
     * @return true 如果有命令被处理
     */
    bool process();
    
    /**
     * @brief 发送确认响应
     */
    void sendAck(int id, bool ok);
    
    /**
     * @brief 发送带额外数据的确认响应
     */
    template<typename T>
    void sendAckWith(int id, bool ok, const char* key, T value);
    
    /**
     * @brief 发送错误响应
     */
    void sendError(int id, int code, const char* msg);
    
private:
    Stream* _serial;
    String _buffer;
    
    StartCallback _onStart;
    StopCallback _onStop;
    InitCallback _onInit;
    
    bool _isRunning;
    
    void handleCommand(const JsonDocument& doc);
    void cmdSync(int id);
    void cmdInit(int id, const JsonDocument& doc);
    void cmdStart(int id, const JsonDocument& doc);
    void cmdStop(int id);
    void cmdStatus(int id);
    void cmdReset(int id);
};

template<typename T>
void CmdHandler::sendAckWith(int id, bool ok, const char* key, T value) {
    StaticJsonDocument<256> doc;
    doc["type"] = "ack";
    doc["id"] = id;
    doc["ok"] = ok;
    doc[key] = value;
    serializeJson(doc, *_serial);
    _serial->println();
}

#endif
