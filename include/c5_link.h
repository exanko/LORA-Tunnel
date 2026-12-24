#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>

// Text link between the Cardputer and the ESP32-C5 5 GHz receiver, 115200 8N1.
// Every line is payload*CRC16\n; a damaged line is dropped, never guessed.
//   Cardputer -> C5: S1 scan, S0 idle. Repeated as a keepalive.
//   C5 -> Cardputer: H,<protocol>,<version>                        answer to S
//                    A,<bssid>,<channel>,<rssi>,<authmode>,<ssid hex>
//                    E,<cycle>,<networks>,<milliseconds>,<failed channels>
// authmode is ESP-IDF wifi_auth_mode_t; both firmwares pin the same ESP-IDF.
namespace tunnel { namespace c5 {
constexpr unsigned PROTOCOL=1, BAUD=115200;
constexpr std::uint32_t KEEPALIVE_MS=2000, LOST_MS=10000;
constexpr std::size_t LINE_BYTES=112;
constexpr std::uint8_t CHANNELS[]={36,40,44,48,52,56,60,64,100,104,108,112,116,120,124,128,132,136,140,144,149,153,157,161,165};
inline bool validChannel(unsigned channel) {
  for(auto c:CHANNELS)if(c==channel)return true;
  return false;
}
struct Ap { std::uint8_t bssid[6]{}, channel=0, auth=0, ssid_length=0, ssid[32]{}; std::int8_t rssi=0; };
struct Message {
  char type=0; // S, H, A or E
  bool scan=false;
  unsigned protocol=0;
  char version[16]{};
  Ap ap;
  std::uint32_t cycle=0, networks=0, elapsed_ms=0, failed=0;
};
inline std::uint16_t crc16(const char* data,std::size_t length) { // CCITT-FALSE
  std::uint16_t crc=0xffff;
  for(std::size_t i=0;i<length;++i) {
    crc=std::uint16_t(crc^std::uint16_t(std::uint8_t(data[i])<<8));
    for(int bit=0;bit<8;++bit)crc=std::uint16_t(crc&0x8000?crc<<1^0x1021:crc<<1);
  }
  return crc;
}
// Appends *CRC and a newline to a payload already in out. Returns the length.
inline std::size_t finish(char* out,std::size_t size,int length) {
  if(length<=0 || std::size_t(length)+7>size)return 0;
  std::snprintf(out+length,size-std::size_t(length),"*%04X\n",unsigned(crc16(out,std::size_t(length))));
  return std::size_t(length)+6;
}
inline std::size_t formatScan(char* out,std::size_t size,bool scan) { return finish(out,size,std::snprintf(out,size,"S%u",unsigned(scan))); }
inline std::size_t formatHello(char* out,std::size_t size,const char* version) { return finish(out,size,std::snprintf(out,size,"H,%u,%.15s",PROTOCOL,version)); }
inline std::size_t formatEnd(char* out,std::size_t size,std::uint32_t cycle,std::uint32_t networks,std::uint32_t ms,std::uint32_t failed) {
  return finish(out,size,std::snprintf(out,size,"E,%lu,%lu,%lu,%lu",(unsigned long)cycle,(unsigned long)networks,(unsigned long)ms,(unsigned long)failed));
}
inline std::size_t formatAp(char* out,std::size_t size,const Ap& ap) {
  int n=std::snprintf(out,size,"A,%02x%02x%02x%02x%02x%02x,%u,%d,%u,",ap.bssid[0],ap.bssid[1],ap.bssid[2],ap.bssid[3],ap.bssid[4],ap.bssid[5],
      unsigned(ap.channel),int(ap.rssi),unsigned(ap.auth));
  if(n<=0 || ap.ssid_length>32 || std::size_t(n)+2U*ap.ssid_length+7>size)return 0;
  for(unsigned i=0;i<ap.ssid_length;++i)n+=std::snprintf(out+n,size-std::size_t(n),"%02x",ap.ssid[i]);
  return finish(out,size,n);
}
inline int hexValue(char c) { return c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:c>='A'&&c<='F'?c-'A'+10:-1; }
// Reads one decimal field and its separator; false on anything unexpected.
inline bool number(const char*& p,char separator,long low,long high,long& value) {
  const bool negative=*p=='-';
  if(negative)++p;
  if(*p<'0'||*p>'9')return false;
  unsigned long long parsed=0;
  while(*p>='0'&&*p<='9') { parsed=parsed*10+unsigned(*p++-'0'); if(parsed>4294967295ULL)return false; }
  const long long signedValue=negative?-static_cast<long long>(parsed):static_cast<long long>(parsed);
  if(signedValue<low || signedValue>high || *p!=separator)return false;
  if(separator)++p;
  value=static_cast<long>(signedValue);
  return true;
}
// line has no newline and is modified: the checksum is cut off.
inline bool parse(char* line,Message& out) {
  out=Message{};
  char* star=std::strrchr(line,'*');
  if(!star || star==line || std::strlen(star)!=5)return false;
  unsigned expected=0;
  for(int i=1;i<5;++i) { const int digit=hexValue(star[i]); if(digit<0)return false; expected=expected<<4|unsigned(digit); }
  if(crc16(line,std::size_t(star-line))!=expected)return false;
  *star=0;
  const char* p=line+1;
  long value=0;
  constexpr long COUNT=2147483647L;
  out.type=line[0];
  if(out.type=='S') { if((*p!='0'&&*p!='1')||p[1])return false; out.scan=*p=='1'; return true; }
  if(*p++!=',')return false;
  if(out.type=='H') {
    if(!number(p,',',1,255,value) || std::strlen(p)>=sizeof(out.version))return false;
    out.protocol=unsigned(value);std::strcpy(out.version,p);return true;
  }
  if(out.type=='E') {
    std::uint32_t* fields[]={&out.cycle,&out.networks,&out.elapsed_ms,&out.failed};
    for(int i=0;i<4;++i) { if(!number(p,i<3?',':0,0,COUNT,value))return false; *fields[i]=std::uint32_t(value); }
    return true;
  }
  if(out.type!='A')return false;
  for(auto& byte:out.ap.bssid) {
    const int high=hexValue(p[0]),low=high<0?-1:hexValue(p[1]);
    if(low<0)return false;
    byte=std::uint8_t(high<<4|low);p+=2;
  }
  if(*p++!=',')return false;
  if(!number(p,',',1,255,value) || !validChannel(unsigned(value)))return false;
  out.ap.channel=std::uint8_t(value);
  if(!number(p,',',-127,20,value))return false;
  out.ap.rssi=std::int8_t(value);
  if(!number(p,',',0,255,value))return false;
  out.ap.auth=std::uint8_t(value);
  const std::size_t digits=std::strlen(p);
  if(digits>64 || digits%2)return false;
  for(std::size_t i=0;i<digits;i+=2) {
    const int high=hexValue(p[i]),low=hexValue(p[i+1]);
    if(high<0||low<0)return false;
    out.ap.ssid[i/2]=std::uint8_t(high<<4|low);
  }
  out.ap.ssid_length=std::uint8_t(digits/2);
  return true;
}
// Collects bytes into lines. An overlong line is discarded up to its newline.
class LineReader {
public:
  enum class Result { None, Message, Bad };
  Result push(char c,Message& out) {
    if(c=='\r')return Result::None;
    if(c!='\n') {
      if(used_<LINE_BYTES-1)line_[used_++]=c; else overflow_=true;
      return Result::None;
    }
    const bool empty=!used_,bad=overflow_;
    line_[used_]=0;used_=0;overflow_=false;
    if(empty)return Result::None;
    return !bad && parse(line_,out)?Result::Message:Result::Bad;
  }
  const char* text() const { return line_; }
private:
  char line_[LINE_BYTES]{};
  std::size_t used_=0;
  bool overflow_=false;
};
} }
