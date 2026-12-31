#include <cstdio>
#include <cstdlib>
#include <vector>
#include "beacon.h"
#include "plan.h"
using namespace tunnel::c5;
unsigned checks=0;
void expect(bool ok,const char* why){++checks;if(!ok){std::fprintf(stderr,"FAIL: %s\n",why);std::exit(1);}}
using Bytes=std::vector<std::uint8_t>;
Bytes frame(const char* ssid,bool privacy,std::uint8_t type=0x80){
  Bytes f(36,0);f[0]=type;for(int i=0;i<6;++i)f[16+i]=std::uint8_t(0x10+2*i);f[34]=privacy?0x11:1;
  f.push_back(0);f.push_back(std::uint8_t(std::strlen(ssid)));f.insert(f.end(),ssid,ssid+std::strlen(ssid));return f;}
void add(Bytes& f,std::uint8_t id,const Bytes& body){f.push_back(id);f.push_back(std::uint8_t(body.size()));f.insert(f.end(),body.begin(),body.end());}
Bytes rsn(const Bytes& akms){Bytes b={1,0,0,0x0f,0xac,4,1,0,0,0x0f,0xac,4,std::uint8_t(akms.size()),0};for(auto a:akms){b.insert(b.end(),{0,0x0f,0xac,a});}b.push_back(0);b.push_back(0);return b;}
const Bytes WPA={0,0x50,0xf2,1,1,0,0,0x50,0xf2,2,1,0,0,0x50,0xf2,2,1,0,0,0x50,0xf2,2};
Ap read(const Bytes& f,std::uint8_t tuned=36){Ap a;expect(parseBeacon(f.data(),f.size(),tuned,-60,a),"valid beacon");return a;}
int main(){
  auto f=frame("Doma",false);auto a=read(f,44);
  expect(a.channel==44&&a.rssi==-60&&a.ssid_length==4&&!std::memcmp(a.ssid,"Doma",4)&&a.bssid[5]==0x1a&&a.auth==AUTH_OPEN,"open network");
  expect(read(frame("x",true)).auth==AUTH_WEP,"WEP");
  struct {Bytes akm;unsigned auth;} cases[]={{{2},AUTH_WPA2},{{6},AUTH_WPA2},{{8},AUTH_WPA3},{{2,8},AUTH_WPA2_WPA3},{{24},AUTH_WPA3},{{18},AUTH_OWE},{{1},AUTH_EAP},{{5},AUTH_EAP},{{12},AUTH_EAP}};
  for(auto& c:cases){f=frame("x",true);add(f,48,rsn(c.akm));expect(read(f).auth==c.auth,"RSN key management");}
  f=frame("x",true);add(f,221,WPA);expect(read(f).auth==AUTH_WPA,"WPA");add(f,48,rsn({2}));expect(read(f).auth==AUTH_WPA_WPA2,"WPA + WPA2");
  auto eap=WPA;eap.back()=1;f=frame("x",true);add(f,221,eap);expect(read(f).auth==AUTH_EAP,"WPA enterprise");
  f=frame("x",false);add(f,61,{56,0,0});expect(read(f,52).channel==56,"own primary channel wins");
  f=frame("x",false);add(f,61,{7,0,0});expect(read(f,52).channel==52,"impossible channel ignored");
  expect(read(frame("",true)).ssid_length==0,"hidden name");
  f=frame("abc",false);f[38]=f[39]=f[40]=0;expect(read(f).ssid_length==0,"zero-filled hidden name");
  Ap b;f=frame("x",false,0x40);expect(!parseBeacon(f.data(),f.size(),36,-60,b),"probe request is not an access point");
  f=frame("x",false,0x50);expect(parseBeacon(f.data(),f.size(),36,-60,b),"probe response");
  f=frame("x",false);f[16]|=1;expect(!parseBeacon(f.data(),f.size(),36,-60,b),"group address rejected");
  f=Bytes(36,0);f[0]=0x80;f.push_back(0);f.push_back(33);f.resize(80);expect(!parseBeacon(f.data(),f.size(),36,-60,b),"overlong name rejected");
  // Every truncation and many damaged frames; exact heap blocks let ASan see any overread.
  f=frame("Network",true);add(f,221,WPA);add(f,48,rsn({2,8}));add(f,61,{149,0,0});
  for(std::size_t n=0;n<=f.size();++n){Bytes cut(f.begin(),f.begin()+long(n));cut.shrink_to_fit();parseBeacon(cut.data(),cut.size(),36,-60,b);++checks;}
  std::srand(5);
  for(int i=0;i<200000;++i){Bytes d(f.begin(),f.begin()+36+std::rand()%long(f.size()-35));d.shrink_to_fit();for(int k=0;k<3&&d.size()>36;++k)d[36+std::size_t(std::rand())%(d.size()-36)]=std::uint8_t(std::rand());
    if(parseBeacon(d.data(),d.size(),36,-60,b)){char line[LINE_BYTES];const auto n=formatAp(line,sizeof(line),b);if(!n||b.ssid_length>32||!validChannel(b.channel))expect(false,"damaged frame still gives a valid line");}}
  ++checks;
  Heard<2> h;Ap p;p.bssid[0]=2;p.rssi=-80;h.add(p);p.rssi=-70;p.ssid_length=1;p.ssid[0]='a';h.add(p);p.rssi=-90;h.add(p);
  expect(h.count==1&&h.list[0].rssi==-70&&h.list[0].ssid_length==1,"one entry, strongest signal, learned name");
  p.bssid[0]=4;h.add(p);p.bssid[0]=6;h.add(p);expect(h.count==2,"full table is bounded");

  // Channel plan with 125 ms a visit.
  for(int busy:{0,1,3,8,25}){
    Plan plan;plan.start();std::uint32_t now=1000;std::uint32_t last[25]{};unsigned visits[25]{};std::uint32_t worst[25]{};unsigned passes=0;
    for(auto& x:last)x=now;
    const auto begin=now;
    while(passes<40){const unsigned i=plan.next(now);expect(i<25,"known channel");const bool end=plan.lastOfPass();now+=125;
      const auto gap=now-last[i];if(passes>3&&gap>worst[i])worst[i]=gap;last[i]=now;++visits[i];plan.heard(i,now,int((i*7)%25)<busy);if(end)++passes;}
    std::uint32_t empty=0,active=0;for(int i=0;i<25;++i){auto& w=int((i*7)%25)<busy?active:empty;if(worst[i]>w)w=worst[i];}
    std::printf("busy channels %2d: pass %u ms, longest gap busy %u ms, empty %u ms\n",busy,(now-begin)/40,active,empty);
    expect(empty<=4300&&active<=4300,"no channel is neglected");
    if(!busy)expect((now-begin)/40==25*125,"an empty place gets plain passes");
    if(busy==1||busy==3)expect(active<2600,"busy channels come round sooner");
  }
  std::printf("%u ESP32-C5 receiver checks passed; no radio involved.\n",checks);
}
