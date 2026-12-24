#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include "app_types.h"
#include "repeat_filter.h"
#include "c5_link.h"
#include "wifi_channel.h"
#include <string>
using namespace tunnel;
namespace tunnel { QueueHandle_t captureQueue=nullptr; }
namespace {
constexpr unsigned capacity=12;
struct BoundedQueue {
  uint32_t before=0x7a129c45;
  std::array<unsigned char,capacity*sizeof(CaptureObservation)> storage{};
  uint32_t after=0x235db897;
  unsigned head=0,count=0;
} queue;
unsigned checks=0,consumed=0;
void expect(bool ok,const char* message){++checks;if(!ok){std::fprintf(stderr,"FAIL: %s\n",message);std::exit(1);}}
constexpr int pdTRUE=1;
int xQueueSend(QueueHandle_t handle,const CaptureObservation* event,int){
  auto& q=*static_cast<BoundedQueue*>(handle);
  if(q.count==capacity)return 0;
  const auto next=(q.head+q.count)%capacity;
  std::memcpy(q.storage.data()+next*sizeof(CaptureObservation),event,sizeof(CaptureObservation));++q.count;return pdTRUE;
}
int xQueueReceive(QueueHandle_t handle,void* event,int){
  auto& q=*static_cast<BoundedQueue*>(handle);if(!q.count)return 0;
  std::memcpy(event,q.storage.data()+q.head*sizeof(CaptureObservation),sizeof(CaptureObservation));q.head=(q.head+1)%capacity;--q.count;return pdTRUE;
}
bool writerRoom=true;
bool loggerHasRoom(){return writerRoom;}
unsigned uxQueueMessagesWaiting(QueueHandle_t handle){return static_cast<BoundedQueue*>(handle)->count;}
void consume(Observation& event){
  expect(event.session==consumed+1,"ordered session/sequence survives queue copy");
  expect(event.length==RAW_MAX && event.original_length==RAW_MAX,"full raw bounds survive");
  bool raw=true;for(unsigned i=0;i<RAW_MAX;++i)raw&=event.raw[i]==static_cast<uint8_t>(i+event.session);
  expect(raw,"every raw byte survives queue copy");
  expect(event.gps.valid && event.gps.lat==12.25 && event.gps.lon==-45.5,"GPS fields survive");
  expect(event.ssid_length==32 && event.ssid_raw[31]==0xfe,"SSID bytes survive");
  expect(event.radio.frequency_mhz==(event.session%2?906.875f:910.525f) &&
      event.radio.bandwidth_khz==(event.session%2?250.0f:62.5f) &&
      event.radio.protocol==(event.session%2?1:2) &&
      event.radio.sync_word==(event.session%2?0x2b:0x12),"captured RF metadata survives profile changes");
  expect(!std::strcmp(event.radio.name,event.session%2?"US LongFast":"US-NARROW"),"captured profile label survives later producer mutations");
  expect(event.detection.category==recon::Category::None && !event.detection.remote_id.decoded && !event.detection.beacon.valid && event.detection.evidence[0]==0,"classification is reset before each actual consume");
  if(event.kind==Kind::Lora) {
    new (&event.mesh_data) mesh::Result{};
    event.mesh_data.protocol=mesh::Protocol::MeshCore;event.mesh_data.status=mesh::Status::Decoded;
    event.mesh_data.has_node=event.mesh_data.has_position=true;
    event.mesh_data.latitude_i=-900000000;event.mesh_data.longitude_i=1800000000;
    std::memset(event.mesh_data.public_key,0xad,32);std::strcpy(event.mesh_data.name,"synthetic mesh observation");
    const Observation writer(event);
    expect(writer.mesh_data.public_key[31]==0xad && writer.mesh_data.has_position &&
        writer.mesh_data.latitude_i==-900000000 && writer.mesh_data.longitude_i==1800000000 &&
        !std::strcmp(writer.mesh_data.name,"synthetic mesh observation"),"complete mesh evidence survives writer record copy");
    expect(writer.raw[RAW_MAX-1]==event.raw[RAW_MAX-1] && writer.radio.frequency_mhz==event.radio.frequency_mhz,
        "writer retains the raw packet and its capture profile with decoded evidence");
  } else {
    event.detection.category=recon::Category::Drone;event.detection.remote_id.decoded=true;event.detection.beacon.valid=true;std::strcpy(event.detection.evidence,"previous record must not leak");
  }
  ++consumed;
}
#include "drain_actual.inc"
void enqueue(unsigned sequence){
  CaptureObservation event{};event.session=sequence;event.mode=sequence%2?CaptureMode::Recon:CaptureMode::Wardriver;
  event.kind=sequence%3==0?Kind::Lora:sequence%3==1?Kind::Wifi:Kind::Ble;event.length=event.original_length=RAW_MAX;
  if(event.kind==Kind::Lora)event.mode=CaptureMode::Wardriver;
  event.gps.valid=true;event.gps.lat=12.25;event.gps.lon=-45.5;event.ssid_length=32;event.ssid_raw[31]=0xfe;
  for(unsigned i=0;i<RAW_MAX;++i)event.raw[i]=static_cast<uint8_t>(i+sequence);
  event.radio.frequency_mhz=sequence%2?906.875f:910.525f;
  event.radio.bandwidth_khz=sequence%2?250.0f:62.5f;
  event.radio.protocol=sequence%2?1:2;event.radio.sync_word=sequence%2?0x2b:0x12;
  std::strcpy(event.radio.name,sequence%2?"US LongFast":"US-NARROW");
  expect(xQueueSend(captureQueue,&event,0)==pdTRUE,"all twelve advertised ingress slots remain usable");
  event.radio=lora_scan::Snapshot{}; // Changing the producer cannot relabel queued frames.
}
}
int main(){
 captureQueue=&queue;
 expect(sizeof(lora_scan::Snapshot)==48,"each capture retains a bounded 48-byte radio snapshot");
 expect(sizeof(CaptureObservation)==1328,"ingress size is exactly 1328 bytes including RF snapshot");
 expect(sizeof(Observation)==1648,"complete writer evidence fits 1648 bytes with the shared result union");
 expect(sizeof(mesh::Result)<=sizeof(recon::Result),"mesh decoding does not enlarge the classified writer payload");
 expect((sizeof(Observation)-sizeof(CaptureObservation))*(12+2)==4480,"queue plus scratch saving is 4480 bytes");
 for(unsigned i=1;i<=12;++i)enqueue(i);
 CaptureObservation overflow{};expect(xQueueSend(captureQueue,&overflow,0)==0 && queue.count==12,"full queue refuses extra records without overwrite");
 drain(5);expect(consumed==5 && queue.count==7,"actual drain respects its bounded work budget");
 writerRoom=false;drain();expect(consumed==5 && queue.count==7,"a full writer queue leaves records waiting instead of dropping them");writerRoom=true;
 for(unsigned i=13;i<=17;++i)enqueue(i);
 drain();expect(consumed==17 && queue.count==0,"wrapped queue drains in order");
 drain();expect(consumed==17,"empty queue does not consume stale data");
 expect(queue.before==0x7a129c45 && queue.after==0x235db897,"queue sentinels remain intact");
 {
  auto& s=diagnostics::stats();char line[448];diagnostics::Context c;c.mono_ms=~0ULL;c.utc="2026-12-23T14:45:29Z";c.fix=true;
  c.satellites=c.errors=c.heap_free=c.heap_min=c.heap_block=~0U;
  diagnostics::row(line,sizeof(line),c);
  s.written[1]=7;diagnostics::dropped(2);diagnostics::dropped(9);diagnostics::noise(-101);diagnostics::noise(-88);diagnostics::noise(0);s.ble_repeats=3;s.c5_cycles=4;s.c5_bad=2;
  diagnostics::loraFailure(-7,true);diagnostics::loraFailure(-5,false);s.radio_ok=true;
  c=diagnostics::Context{};c.mono_ms=1000;c.utc="2026-12-23T14:45:29Z";c.fix=true;c.satellites=9;
  expect(diagnostics::row(line,sizeof(line),c)>0 && !std::strcmp(line,"1000,2026-12-23T14:45:29Z,0,7,0,0,0,1,0,0,0,0,0,0,0,1,1,-5,-101,-88,1,1,9,0,0,0,0,3,0,4,0,2\n"),"diagnostic row reports the interval");
  unsigned commas=0,columns=0;for(const char* p=line;*p;++p)commas+=*p==',';for(const char* p=diagnostics::COLUMNS;*p;++p)columns+=*p==',';
  expect(commas==columns,"every value has a column");
  diagnostics::row(line,sizeof(line),c);expect(std::strstr(line,"Z,0,0,0,0,0,0,")&&std::strstr(line,",0,0,0,1,1,9,"),"a row consumes its interval but keeps the radio state");
  for(auto& v:s.written)v=~0U;for(auto& v:s.dropped)v=~0U;
  for(auto* v:{&s.ingress_peak,&s.writer_peak,&s.loop_max_ms,&s.flushes,&s.flush_ms,&s.flush_max_ms,&s.lora_ok,&s.lora_crc,&s.lora_failed,&s.ble_repeats,&s.c5_networks,&s.c5_cycles,&s.c5_failed,&s.c5_bad})*v=~0U;
  s.lora_error=s.rssi_min=s.rssi_max=INT32_MIN;c.mono_ms=~0ULL;c.satellites=c.errors=c.heap_free=c.heap_min=c.heap_block=~0U;
  expect(diagnostics::row(line,sizeof(line),c)>0,"the longest possible row fits the writer buffer");
  expect(diagnostics::row(line,20,c)==0,"a row that does not fit is never written in part");
 }
 {
  RepeatFilter<2> f;const double lat=50,lon=14,step=0.0003; // about 33 m north
  expect(f.admit(1,1000,true,lat,lon),"a new device is always recorded");
  expect(!f.admit(1,1500,true,lat+step,lon),"a burst is one record even while moving");
  expect(!f.admit(1,9000,true,lat+0.0001,lon),"nearby repeats are skipped");
  expect(f.admit(1,9100,true,lat+step,lon),"another place is recorded");
  expect(!f.admit(1,69000,true,lat+step,lon)&&f.admit(1,69100,true,lat+step,lon),"a standing device is confirmed once a minute");
  expect(!f.admit(1,75000,false,0,0),"a lost fix does not count as movement");
  expect(f.admit(2,80000,false,0,0)&&!f.admit(2,83000,false,0,0)&&f.admit(2,83100,true,lat,lon),"the first fix gives an unplaced device a position");
  expect(f.admit(3,84000,true,lat,lon)&&!f.admit(2,84500,true,lat,lon)&&f.admit(1,85000,true,lat+step,lon),"a full table forgets the longest unseen device");
  f.reset();expect(f.admit(2,85100,true,lat,lon),"a new session starts empty");
  RepeatFilter<2> wrap;expect(wrap.admit(1,UINT32_MAX-500,true,lat,lon)&&!wrap.admit(1,500,true,lat+step,lon)&&wrap.admit(1,2000,true,lat+step,lon),"millis wrap is harmless");
  DistinctCounter<16384> d;for(unsigned pass=0;pass<2;++pass)for(uint32_t i=0;i<1000;++i)d.add(fnv1a(&i,4));
  expect(d.count()<=1000&&d.count()>=980,"distinct count is close and ignores repeats");d.reset();expect(!d.count(),"count resets");
 }
 {
  using R=c5::LineReader::Result;
  c5::LineReader reader;c5::Message m;char line[c5::LINE_BYTES];
  const auto feed=[&](const std::string& bytes){R last=R::None;for(char c:bytes){const auto r=reader.push(c,m);if(r!=R::None)last=r;}return last;};
  c5::Ap ap;for(int i=0;i<6;++i)ap.bssid[i]=uint8_t(0xa0+i);ap.channel=165;ap.rssi=-127;ap.auth=255;ap.ssid_length=32;for(int i=0;i<32;++i)ap.ssid[i]=uint8_t(i*8);
  const auto longest=c5::formatAp(line,sizeof(line),ap);const std::string good(line,longest);
  expect(longest>0&&longest<c5::LINE_BYTES,"the longest network fits one line");
  expect(feed(good)==R::Message&&m.type=='A'&&m.ap.channel==165&&m.ap.rssi==-127&&m.ap.auth==255&&m.ap.ssid_length==32&&!std::memcmp(m.ap.ssid,ap.ssid,32)&&!std::memcmp(m.ap.bssid,ap.bssid,6),"a network survives the link exactly");
  unsigned accepted=0;for(size_t i=0;i+1<good.size();++i)for(int bit=0;bit<8;++bit){auto bad=good;bad[i]=char(bad[i]^(1<<bit));if(bad[i]=='\n'||bad[i]=='\r')continue;accepted+=feed(bad)==R::Message;}
  expect(!accepted,"no single-bit error is accepted");
  expect(feed(good.substr(20))==R::Bad&&feed(good)==R::Message,"a partial first line does not spoil the next");
  expect(feed(std::string(500,'x')+"\n")==R::Bad&&feed(good)==R::Message,"an endless line is discarded");
  ap.ssid_length=0;expect(feed(std::string(line,c5::formatAp(line,sizeof(line),ap)))==R::Message&&!m.ap.ssid_length,"a hidden network is kept");
  ap.channel=6;expect(feed(std::string(line,c5::formatAp(line,sizeof(line),ap)))==R::Bad,"a 2.4 GHz channel is refused");
  expect(feed(std::string(line,c5::formatScan(line,sizeof(line),true)))==R::Message&&m.scan&&feed(std::string(line,c5::formatScan(line,sizeof(line),false)))==R::Message&&!m.scan,"scan command");
  expect(feed(std::string(line,c5::formatHello(line,sizeof(line),"1.0.0")))==R::Message&&m.protocol==c5::PROTOCOL&&!std::strcmp(m.version,"1.0.0"),"hello");
  expect(feed(std::string(line,c5::formatEnd(line,sizeof(line),7,60,3050,1)))==R::Message&&m.cycle==7&&m.networks==60&&m.elapsed_ms==3050&&m.failed==1,"cycle summary");
  for(auto c:c5::CHANNELS)expect(wifiFrequency(c)==5000+5*c,"every scanned channel has a frequency");
  expect(wifiFrequency(1)==2412&&wifiFrequency(13)==2472&&wifiFrequency(14)==2484&&!wifiFrequency(0)&&!wifiFrequency(15)&&!wifiFrequency(37)&&!wifiFrequency(68)&&!wifiFrequency(148)&&!wifiFrequency(178),"channel frequencies");
 }
 std::printf("%u capture queue checks passed; ingress=%zu writer=%zu saving=4480 bytes; 12 ingress slots preserved\n",checks,sizeof(CaptureObservation),sizeof(Observation));
}
