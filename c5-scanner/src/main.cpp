// Passive 5 GHz access-point receiver. It only listens for beacons: there is no
// active scan, connection, raw transmit or Bluetooth code in this firmware.
#include <Arduino.h>
#include <esp_event.h>
#include <esp_wifi.h>
#include <nvs_flash.h>
#include "c5_link.h"
using namespace tunnel;

namespace {
constexpr char VERSION[]="1.0.0";
constexpr int LINK_RX=12, LINK_TX=11; // XIAO D7, D6
constexpr int LED=27;                 // Active low
constexpr uint32_t DWELL_MS=120;      // Longer than the usual 102.4 ms beacon interval.
HardwareSerial cardputer(1);
c5::LineReader linkReader;
char usbLine[16]{};
size_t usbUsed=0;
bool wifiReady=false,linkScan=false,usbScan=false;
uint32_t keepaliveAt=0,cycle=0,cycleAt=0,networks=0,failed=0;
size_t channelIndex=0;

void send(const char* line,size_t length) {
  if(!length) return;
  cardputer.write(reinterpret_cast<const uint8_t*>(line),length);
  if(Serial) Serial.write(reinterpret_cast<const uint8_t*>(line),length);
}
bool beginWifi() {
  if(nvs_flash_init()!=ESP_OK && (nvs_flash_erase()!=ESP_OK || nvs_flash_init()!=ESP_OK)) return false;
  const esp_err_t loop=esp_event_loop_create_default();
  if(loop!=ESP_OK && loop!=ESP_ERR_INVALID_STATE) return false;
  wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();
  if(esp_wifi_init(&init)!=ESP_OK || esp_wifi_set_storage(WIFI_STORAGE_RAM)!=ESP_OK || esp_wifi_set_mode(WIFI_MODE_STA)!=ESP_OK) return false;
  // Listening needs no transmit permission, so allow every channel we visit.
  wifi_country_t country{};
  memcpy(country.cc,"CZ",3);
  country.schan=1;country.nchan=13;country.policy=WIFI_COUNTRY_POLICY_MANUAL;
  country.wifi_5g_channel_mask=0;
  for(size_t i=0;i<sizeof(c5::CHANNELS);++i) country.wifi_5g_channel_mask|=1UL<<(i+1); // Bit 1 is channel 36.
  if(esp_wifi_start()!=ESP_OK || esp_wifi_set_country(&country)!=ESP_OK) return false;
  return esp_wifi_set_band_mode(WIFI_BAND_MODE_5G_ONLY)==ESP_OK;
}
void commands() {
  c5::Message message;
  while(cardputer.available()) if(linkReader.push(char(cardputer.read()),message)==c5::LineReader::Result::Message && message.type=='S') {
    linkScan=message.scan;keepaliveAt=millis();
    char line[c5::LINE_BYTES];send(line,c5::formatHello(line,sizeof(line),VERSION));
  }
  if(linkScan && millis()-keepaliveAt>c5::LOST_MS) linkScan=false;
  // Bench use from a computer: type "scan" or "stop".
  while(Serial.available()) {
    const char c=char(Serial.read());
    if(c=='\r' || c=='\n') {
      usbLine[usbUsed]=0;
      if(!strcmp(usbLine,"scan")) usbScan=true;
      else if(!strcmp(usbLine,"stop")) usbScan=false;
      else if(usbUsed) Serial.printf("LORA Tunnel C5 scanner %s | wifi=%s | type scan or stop\n",VERSION,wifiReady?"OK":"FAILED");
      usbUsed=0;
    } else if(usbUsed<sizeof(usbLine)-1) usbLine[usbUsed++]=c;
  }
}
void scanChannel(uint8_t channel) {
  wifi_scan_config_t config{};
  config.channel=channel;config.show_hidden=true;
  config.scan_type=WIFI_SCAN_TYPE_PASSIVE;config.scan_time.passive=DWELL_MS;
  if(esp_wifi_scan_start(&config,true)!=ESP_OK) { ++failed;delay(5);return; }
  wifi_ap_record_t record{};
  while(esp_wifi_scan_get_ap_record(&record)==ESP_OK) {
    if(!c5::validChannel(record.primary)) continue;
    c5::Ap ap;
    memcpy(ap.bssid,record.bssid,6);
    ap.channel=record.primary;ap.rssi=record.rssi;ap.auth=uint8_t(record.authmode);
    ap.ssid_length=uint8_t(strnlen(reinterpret_cast<const char*>(record.ssid),32));
    memcpy(ap.ssid,record.ssid,ap.ssid_length);
    char line[c5::LINE_BYTES];send(line,c5::formatAp(line,sizeof(line),ap));
    ++networks;
  }
  esp_wifi_clear_ap_list();
}
}
void setup() {
  pinMode(LED,OUTPUT);digitalWrite(LED,HIGH);
  Serial.setTxTimeoutMs(0); // Never wait for a computer that is not there.
  Serial.begin(115200);
  cardputer.setRxBufferSize(256);cardputer.setTxBufferSize(4096);
  cardputer.begin(c5::BAUD,SERIAL_8N1,LINK_RX,LINK_TX);
  wifiReady=beginWifi();
}
void loop() {
  commands();
  const bool active=wifiReady && (linkScan || usbScan);
  digitalWrite(LED,active && (channelIndex&1)?LOW:HIGH);
  if(!active) { channelIndex=0;networks=failed=0;delay(5);return; }
  if(!channelIndex) cycleAt=millis();
  scanChannel(c5::CHANNELS[channelIndex]);
  if(++channelIndex<sizeof(c5::CHANNELS)) return;
  channelIndex=0;
  char line[c5::LINE_BYTES];send(line,c5::formatEnd(line,sizeof(line),++cycle,networks,millis()-cycleAt,failed));
  networks=failed=0;
}
