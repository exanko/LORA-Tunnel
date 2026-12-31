// Passive 5 GHz access-point receiver. It only listens for beacons: there is no
// active scan, connection, raw transmit or Bluetooth code in this firmware.
#include <Arduino.h>
#include <esp_event.h>
#include <esp_wifi.h>
#include <nvs_flash.h>
#include "beacon.h"
#include "plan.h"
using namespace tunnel;
static_assert(c5::AUTH_OPEN==WIFI_AUTH_OPEN && c5::AUTH_WEP==WIFI_AUTH_WEP && c5::AUTH_WPA==WIFI_AUTH_WPA_PSK &&
  c5::AUTH_WPA2==WIFI_AUTH_WPA2_PSK && c5::AUTH_WPA_WPA2==WIFI_AUTH_WPA_WPA2_PSK && c5::AUTH_EAP==WIFI_AUTH_WPA2_ENTERPRISE &&
  c5::AUTH_WPA3==WIFI_AUTH_WPA3_PSK && c5::AUTH_WPA2_WPA3==WIFI_AUTH_WPA2_WPA3_PSK && c5::AUTH_OWE==WIFI_AUTH_OWE,"auth modes changed");

namespace {
constexpr char VERSION[]="1.1.0";
constexpr int LINK_RX=12, LINK_TX=11; // XIAO D7, D6
constexpr int LED=27;                 // Active low
constexpr uint32_t DWELL_MS=120;      // Longer than the usual 102.4 ms beacon interval.
HardwareSerial cardputer(1);
c5::LineReader linkReader;
char usbLine[16]{};
size_t usbUsed=0;
bool wifiReady=false,linkScan=false,usbScan=false;
uint32_t keepaliveAt=0,cycle=0,cycleAt=0,networks=0,failed=0;
// Continuous reception: a scan request per channel costs about 80 ms extra.
constexpr unsigned HEARD=48, PROOF_PASSES=2;
using Heard=c5::Heard<HEARD>;
Heard heardTables[2];
Heard* filling=&heardTables[0];      // Written by the Wi-Fi task under the lock.
portMUX_TYPE heardLock=portMUX_INITIALIZER_UNLOCKED;
uint8_t tuned=0;                     // 0 while changing channel: frames are ignored.
enum class Method : uint8_t { Continuous, Scans } method=Method::Continuous;
bool continuousProven=false,receiving=false;
unsigned silentPasses=0;
uint32_t frames=0,passMs=0;
c5::Plan plan;
bool active=false;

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
      else if(usbUsed) Serial.printf("LORA Tunnel C5 scanner %s | wifi=%s | %s | last pass %lu ms | type scan or stop\n",VERSION,wifiReady?"OK":"FAILED",
          method==Method::Continuous?"continuous":"scans",(unsigned long)passMs);
      usbUsed=0;
    } else if(usbUsed<sizeof(usbLine)-1) usbLine[usbUsed++]=c;
  }
}
void report(const c5::Ap& ap) {
  char line[c5::LINE_BYTES];send(line,c5::formatAp(line,sizeof(line),ap));
  ++networks;
}
void onFrame(void* buffer,wifi_promiscuous_pkt_type_t type) {
  if(type!=WIFI_PKT_MGMT) return;
  const auto* packet=static_cast<const wifi_promiscuous_pkt_t*>(buffer);
  if(packet->rx_ctrl.rx_state || packet->rx_ctrl.sig_len<4) return;
  portENTER_CRITICAL(&heardLock);const uint8_t channel=tuned;portEXIT_CRITICAL(&heardLock);
  c5::Ap ap;
  if(!channel || !c5::parseBeacon(packet->payload,packet->rx_ctrl.sig_len-4,channel,int8_t(packet->rx_ctrl.rssi),ap)) return;
  portENTER_CRITICAL(&heardLock);
  if(tuned==channel) { filling->add(ap);++frames; } // Not a frame of the previous channel.
  portEXIT_CRITICAL(&heardLock);
}
bool receive(bool on) {
  if(receiving==on) return true;
  if(on) {
    wifi_promiscuous_filter_t filter{};filter.filter_mask=WIFI_PROMIS_FILTER_MASK_MGMT;
    if(esp_wifi_set_promiscuous_filter(&filter)!=ESP_OK || esp_wifi_set_promiscuous_rx_cb(onFrame)!=ESP_OK) return false;
  }
  if(esp_wifi_set_promiscuous(on)!=ESP_OK) return false;
  receiving=on;
  return true;
}
// The method of version 1.0, kept for a channel or a board the faster one fails on.
bool scanOnce(uint8_t channel,unsigned& found) {
  wifi_scan_config_t config{};
  config.channel=channel;config.show_hidden=true;
  config.scan_type=WIFI_SCAN_TYPE_PASSIVE;config.scan_time.passive=DWELL_MS;
  if(esp_wifi_scan_start(&config,true)!=ESP_OK) return false;
  wifi_ap_record_t record{};
  while(esp_wifi_scan_get_ap_record(&record)==ESP_OK) {
    if(!c5::validChannel(record.primary)) continue;
    c5::Ap ap;
    memcpy(ap.bssid,record.bssid,6);
    ap.channel=record.primary;ap.rssi=record.rssi;ap.auth=uint8_t(record.authmode);
    ap.ssid_length=uint8_t(strnlen(reinterpret_cast<const char*>(record.ssid),32));
    memcpy(ap.ssid,record.ssid,ap.ssid_length);
    report(ap);++found;
  }
  esp_wifi_clear_ap_list();
  return true;
}
unsigned hearChannel(uint8_t channel) {
  unsigned found=0;
  if(method==Method::Continuous && receive(true) && esp_wifi_set_channel(channel,WIFI_SECOND_CHAN_NONE)==ESP_OK) {
    portENTER_CRITICAL(&heardLock);filling->count=0;tuned=channel;portEXIT_CRITICAL(&heardLock);
    const uint32_t from=millis();
    while(millis()-from<DWELL_MS) { commands();delay(1); }
    portENTER_CRITICAL(&heardLock);
    tuned=0;
    Heard* done=filling;filling=done==&heardTables[0]?&heardTables[1]:&heardTables[0];
    portEXIT_CRITICAL(&heardLock);
    for(unsigned i=0;i<done->count;++i) report(done->list[i]);
    return done->count;
  }
  receive(false);
  if(!scanOnce(channel,found)) { ++failed;delay(5); }
  return found;
}
// Nothing heard at all may mean an empty place or a method that does not work
// here. One pass of ordinary scans decides; if those hear something, keep them.
void judgeMethod() {
  if(method==Method::Continuous) {
    if(frames) { continuousProven=true;silentPasses=0; }
    else if(!continuousProven && ++silentPasses>=PROOF_PASSES) { method=Method::Scans;silentPasses=0; }
  } else if(!networks) method=Method::Continuous;
  frames=0;
}
}
void setup() {
  pinMode(LED,OUTPUT);digitalWrite(LED,HIGH);
  Serial.setTxTimeoutMs(0); // Never wait for a computer that is not there.
  Serial.begin(115200);
  cardputer.setRxBufferSize(256);cardputer.setTxBufferSize(4096);
  cardputer.begin(c5::BAUD,SERIAL_8N1,LINK_RX,LINK_TX);
  wifiReady=beginWifi();
  if(wifiReady) {
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_bandwidth(WIFI_IF_STA,WIFI_BW_HT20); // Beacons are sent 20 MHz wide.
  }
}
void loop() {
  commands();
  const bool wanted=wifiReady && (linkScan || usbScan);
  if(!wanted) {
    if(active) { active=false;receive(false);digitalWrite(LED,HIGH); }
    delay(5);return;
  }
  if(!active) { active=true;plan.start();networks=failed=0;frames=0;cycleAt=millis(); }
  const unsigned index=plan.next(millis());
  const bool last=plan.lastOfPass();
  digitalWrite(LED,index&1?LOW:HIGH);
  const unsigned found=hearChannel(c5::CHANNELS[index]);
  plan.heard(index,millis(),found);
  if(!last) return;
  passMs=millis()-cycleAt;cycleAt=millis();
  char line[c5::LINE_BYTES];send(line,c5::formatEnd(line,sizeof(line),++cycle,networks,passMs,failed));
  judgeMethod();
  networks=failed=0;
}
