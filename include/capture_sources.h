#pragma once
#include <cstdint>
namespace tunnel {
// What a Wardriver session records. Two named selections, so a long static log
// does not require changing the driving setup.
constexpr std::uint8_t SOURCE_WIFI=1, SOURCE_BLE=2, SOURCE_LORA=4, SOURCE_ALL=7;
constexpr unsigned CAPTURE_DRIVE=0, CAPTURE_STATIC=1, CAPTURE_MODES=2;
constexpr const char* captureModeNames[]={"Drive","Static"};
constexpr const char* captureModeKeys[]={"drive","static"};
constexpr const char* sourceNames[]={"Wi-Fi","BLE","LoRa"};
constexpr const char* sourceKeys[]={"wifi","ble","lora"};
struct CaptureSetup {
  std::uint8_t mode=CAPTURE_DRIVE;
  std::uint8_t sources[CAPTURE_MODES]={SOURCE_ALL,SOURCE_LORA};
  std::uint8_t active() const { return sources[mode]; }
  bool valid() const {
    return mode<CAPTURE_MODES && sources[0] && sources[0]<=SOURCE_ALL && sources[1] && sources[1]<=SOURCE_ALL;
  }
  bool operator==(const CaptureSetup& other) const {
    return mode==other.mode && sources[0]==other.sources[0] && sources[1]==other.sources[1];
  }
};
// One integer for the bounded UI action queue.
inline int packCapture(const CaptureSetup& s) { return s.mode|s.sources[0]<<4|s.sources[1]<<8; }
inline CaptureSetup unpackCapture(int value) {
  CaptureSetup s;
  s.mode=std::uint8_t(value&15);s.sources[0]=std::uint8_t(value>>4&15);s.sources[1]=std::uint8_t(value>>8&15);
  return s;
}
}
