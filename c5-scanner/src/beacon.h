#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "c5_link.h"

// Reads an access point from one received beacon or probe response. Frames come
// from strangers: every length is checked and nothing outside the frame is read.
namespace tunnel { namespace c5 {
// ESP-IDF wifi_auth_mode_t values, checked against the SDK in main.cpp.
enum Auth : std::uint8_t { AUTH_OPEN=0, AUTH_WEP=1, AUTH_WPA=2, AUTH_WPA2=3, AUTH_WPA_WPA2=4, AUTH_EAP=5,
                           AUTH_WPA3=6, AUTH_WPA2_WPA3=7, AUTH_OWE=9 };
namespace detail {
enum Key : unsigned { KEY_PSK=1, KEY_SAE=2, KEY_EAP=4, KEY_OWE=8 };
inline unsigned le16(const std::uint8_t* p) { return p[0]|unsigned(p[1])<<8; }
// Key management list of an RSN element (after its header).
inline unsigned rsnKeys(const std::uint8_t* p,std::size_t n) {
  if(n<8)return KEY_EAP;                       // Omitted fields default to 802.1X.
  std::size_t at=6;
  const std::size_t ciphers=le16(p+at);at+=2;
  if(ciphers>(n-at)/4)return 0;
  at+=4*ciphers;
  if(n-at<2)return KEY_EAP;
  std::size_t count=le16(p+at);at+=2;
  unsigned keys=0;
  for(;count && n-at>=4;--count,at+=4) {
    if(p[at]!=0 || p[at+1]!=0x0f || p[at+2]!=0xac)continue;
    switch(p[at+3]) {
      case 2: case 4: case 6: case 19: case 20: keys|=KEY_PSK;break;
      case 8: case 9: case 24: case 25: keys|=KEY_SAE;break;
      case 18: keys|=KEY_OWE;break;
      case 1: case 3: case 5: case 11: case 12: case 13: case 22: case 23: keys|=KEY_EAP;break;
    }
  }
  return keys;
}
}
// data has no frame check sequence. tuned is the channel being listened to.
inline bool parseBeacon(const std::uint8_t* data,std::size_t length,std::uint8_t tuned,std::int8_t rssi,Ap& out) {
  if(!data || length<36 || (data[0]!=0x80 && data[0]!=0x50) || data[16]&1)return false;
  out=Ap{};
  std::memcpy(out.bssid,data+16,6);out.rssi=rssi;out.channel=tuned;
  const bool privacy=data[34]&0x10;
  bool named=false,rsn=false,wpa=false,wpaEap=false;
  unsigned keys=0;
  for(std::size_t at=36;length-at>=2;) {
    const std::uint8_t id=data[at];const std::size_t n=data[at+1];const std::uint8_t* p=data+at+2;
    if(n>length-at-2)break;                    // Truncated: keep what was complete.
    if(id==0 && !named) {
      if(n>32)return false;
      named=true;
      bool blank=true;
      for(std::size_t i=0;i<n;++i)if(p[i])blank=false;
      if(!blank) { std::memcpy(out.ssid,p,n);out.ssid_length=std::uint8_t(n); }
    } else if(id==61 && n>=1 && validChannel(p[0])) out.channel=p[0]; // The access point's own primary channel.
    else if(id==48 && n>=2) { rsn=true;keys|=detail::rsnKeys(p,n); }
    else if(id==221 && n>=4 && p[0]==0 && p[1]==0x50 && p[2]==0xf2 && p[3]==1) {
      wpa=true;
      if(n>=12) {
        const std::size_t ciphers=detail::le16(p+10);
        if(ciphers<=(n-12)/4 && n-12-4*ciphers>=6 && p[14+4*ciphers+3]==1)wpaEap=true;
      }
    }
    at+=2+n;
  }
  if(!named)return false;
  if(rsn) {
    const bool sae=keys&detail::KEY_SAE,psk=keys&detail::KEY_PSK;
    out.auth=keys&detail::KEY_EAP?AUTH_EAP:sae?(psk?AUTH_WPA2_WPA3:AUTH_WPA3):keys&detail::KEY_OWE?AUTH_OWE:wpa?AUTH_WPA_WPA2:AUTH_WPA2;
  } else out.auth=wpa?(wpaEap?AUTH_EAP:AUTH_WPA):privacy?AUTH_WEP:AUTH_OPEN;
  return true;
}
// Access points heard during one stay on a channel, one entry each.
template<unsigned SIZE> struct Heard {
  Ap list[SIZE];
  unsigned count=0;
  void add(const Ap& ap) {
    for(unsigned i=0;i<count;++i)if(!std::memcmp(list[i].bssid,ap.bssid,6)) {
      if(ap.rssi>list[i].rssi)list[i].rssi=ap.rssi;
      if(!list[i].ssid_length && ap.ssid_length) { list[i].ssid_length=ap.ssid_length;std::memcpy(list[i].ssid,ap.ssid,32); }
      return;
    }
    if(count<SIZE)list[count++]=ap;
  }
};
} }
