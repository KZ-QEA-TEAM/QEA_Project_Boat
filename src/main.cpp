#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

#include "RemotePacket.h"

void sendString(const String& value) {
  Serial.println(value);
}
//最新一帧数据 回调里写 主循环读
remote::Packet latestPacket;
bool packetReady = false;
//掉线判断用的时间和状态
bool everReceived = false;
uint32_t lastReceivedAt = 0;

//收到数据包 只做校验和保存 不打印
void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
  if (len != sizeof(remote::Packet)) {
    return;
  }

  remote::Packet packet;
  memcpy(&packet, data, sizeof(packet));

  if (packet.magic != remote::kPacketMagic) {
    return;
  }
  if (packet.version != remote::kProtocolVersion) {
    return;
  }

  latestPacket = packet;
  packetReady = true;
  everReceived = true;
  lastReceivedAt = millis();
}
//启动无线 失败也不影响本地使用
bool startRadio() {
  if (!WiFi.mode(WIFI_STA)) {
    sendString("ERROR: Wi-Fi STA start failed");
    return false;
  }

  sendString("Boat MAC: " + WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    sendString("ERROR: ESP-NOW init failed");
    return false;
  }

  // 必须在 esp_now_init() 之后再设信道
  if (esp_wifi_set_channel(remote::kChannel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    sendString("ERROR: set Wi-Fi channel failed");
    return false;
  }

  if (esp_now_register_recv_cb(onReceive) != ESP_OK) {
    sendString("ERROR: register receive callback failed");
    return false;
  }

  sendString("ESP-NOW receiver ready, channel " + String(remote::kChannel));
  return true;
}
//取一帧新数据 没有就返回 false
bool takePacket(remote::Packet& packet) {
  if (!packetReady) {
    return false;
  }

  packet = latestPacket;
  packetReady = false;
  return true;
}
//多久没收到有效包就算掉线
bool linkLost() {
  return everReceived && (millis() - lastReceivedAt >= 500);
}

void setup() {
  Serial.begin(115200);
  startRadio();
}
//是否为自动模式 从遥控端收到的
bool AutoMode = false;

void loop() {

  remote::Packet packet;

  if (takePacket(packet))
  {
    AutoMode = packet.autoMode ? true : false;

    //调试性代码 用于串口查看数据
    {
      String _Seq = "seq: " + String(packet.sequence);
      String _Xvalue = "Joystick X: " + String(packet.x);
      String _Yvalue = "Joystick Y: " + String(packet.y);
      sendString(_Seq + ", " + _Xvalue + ", " + _Yvalue);
    }
  }

  static bool lostReported = false;
  if (linkLost())
  {
    if (!lostReported)
    {
      lostReported = true;
      sendString("LINK LOST: no valid packet for 500 ms");
    }
  }
  else
  {
    lostReported = false;
  }

  delay(20);
}