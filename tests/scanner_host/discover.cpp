#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "app_types.h"
#include "capture_sources.h"
#include "messaging_airtime.h"

constexpr unsigned RADIOLIB_SX126X_IRQ_TX_DONE=1,RADIOLIB_SX126X_IRQ_RX_DONE=2,RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED=4;
constexpr unsigned RADIOLIB_SX126X_IRQ_HEADER_VALID=16,RADIOLIB_SX126X_IRQ_CAD_DONE=128;
constexpr unsigned RADIOLIB_SX126X_RX_TIMEOUT_INF=0xffffff,RADIOLIB_IRQ_PREAMBLE_DETECTED=2;
constexpr unsigned RADIOLIB_IRQ_RX_DEFAULT_FLAGS=2|16|32|64|512,RADIOLIB_IRQ_RX_DEFAULT_MASK=2;
constexpr int RADIOLIB_ERR_NONE=0,pdTRUE=1,RADIOLIB_ERR_CRC_MISMATCH=-7,RADIOLIB_CHANNEL_FREE=-15;
using TickType_t=unsigned;
#define pdMS_TO_TICKS(x) (x)
unsigned nowMs=1000;
unsigned millis(){return nowMs;}
long long esp_timer_get_time(){return nowMs*1000LL;}
unsigned esp_random(){return 0x12345678;}
bool busAvailable=true,busHeld=false;
int xSemaphoreTake(SemaphoreHandle_t,unsigned){if(!busAvailable || busHeld)return 0;busHeld=true;return pdTRUE;}
void xSemaphoreGive(SemaphoreHandle_t){busHeld=false;}
namespace board {constexpr bool LORA_SHARED_WITH_SD=true;}
namespace hw {bool frontend=true;void setLoRaFrontend(bool v,bool=false){frontend=v;}bool loraFrontendPresent(){return true;}}
struct FakeRadio {
  unsigned flags=0;int cad=RADIOLIB_CHANNEL_FREE,power=0,failStart=0,failArm=0;float limit=60;
  unsigned cads=0,reads=0;std::vector<std::vector<std::uint8_t>> sent;
  int standby(){return 0;}
  int startReceive(unsigned,unsigned,unsigned){flags=0;return failArm;}
  unsigned getIrqFlags(){return flags;}
  std::size_t getPacketLength(){return 20;}
  int readData(std::uint8_t*,std::size_t){++reads;flags=0;return 0;}
  float getRSSI(){return -73;}float getSNR(){return 6.5;}
  int startChannelScan(){++cads;flags=0;return 0;}int getChannelScanResult(){return cad;}
  unsigned long long getTimeOnAir(std::size_t){return 131000;}
  int setCurrentLimit(float v){limit=v;return 0;}int setOutputPower(int v){power=v;return 0;}
  int startTransmit(const std::uint8_t* d,std::size_t n){if(failStart)return failStart;sent.emplace_back(d,d+n);flags=0;return 0;}
  int finishTransmit(){flags=0;return 0;}
};
namespace tunnel {
Counters counters;SemaphoreHandle_t busMutex=nullptr;
std::atomic<bool> capturing{true};std::atomic<CaptureMode> captureMode{CaptureMode::Wardriver};
std::vector<CaptureObservation> received;
void submit(CaptureObservation& e){received.push_back(e);}
Fix currentFix(){Fix f;f.valid=true;f.lat=50;return f;}
struct DiscoverStatus {discover::State state;bool available=false;std::uint32_t remaining_ms=0,pause_ms=0;Fix gps{};discover::Report report{};};
namespace {
FakeRadio radio;
struct {bool lna=false;std::uint32_t lora_dwell_ms=30000;char region[12]="EU_868";} config;
std::atomic<bool> radioIRQ{false};
bool radioOK=true,radioListening=true,sourceOn=true;
bool sourceActive(std::uint8_t){return sourceOn;}
std::uint32_t radioListenAt=0,maximumPacketMs=3700;std::uint8_t radioSlot=1;
constexpr std::size_t LORA_CAPTURE_MAX=255;
lora_scan::Snapshot radioProfiles[2];lora_scan::Status radioStatus;lora_scan::Dwell radioDwell;
enum class RadioTransition {None,Receive,Standby};RadioTransition radioPending=RadioTransition::None;
bool chatBudgetArmed=false;std::uint32_t chatBudgetAt=0,chatBudgetDuration=0;
discover::State discoverState=discover::State::Idle;discover::Report discoverReport{};Fix discoverFix;
std::uint32_t discoverAskedAt=0,discoverRetryAt=0,discoverActivityAt=0,discoverDeadline=0,discoverSentAt=0;bool discoverSentOnce=false;
// SCANNER_IMPLEMENTATION
}
}
unsigned checks=0;
void expect(bool ok,const char* why){++checks;if(!ok){std::fprintf(stderr,"FAIL: %s\n",why);std::exit(1);}}
using namespace tunnel;using S=discover::State;
void tick(unsigned ms=5){nowMs+=ms;serviceDiscover();
  if(discoverState!=S::Checking && discoverState!=S::Sending)serviceLoRa();
  expect(!busHeld,"bus released");}
void reset(){
  radio=FakeRadio{};radioIRQ=false;radioOK=radioListening=sourceOn=capturing=true;hw::frontend=busAvailable=true;received.clear();
  radioPending=RadioTransition::None;chatBudgetArmed=false;discoverState=S::Idle;discoverSentOnce=false;nowMs+=100000;std::strcpy(config.region,"EU_868");
  radioStatus.active=lora_scan::snapshot(*lora_scan::meshCoreProfile("EU_868","EU_868-CZECH"));radioProfiles[1]=radioStatus.active;
}
void send(){expect(scannersDiscover(),"search accepted");tick();expect(discoverState==S::Checking,"channel is checked before sending");
  radioIRQ=true;radio.flags=RADIOLIB_SX126X_IRQ_CAD_DONE;tick();expect(discoverState==S::Sending && !radio.reads,"free channel starts the request");}
int main(){
  std::uint8_t frame[discover::FRAME_BYTES];discover::request(0x04030201,frame);
  const std::uint8_t wanted[]={0x2e,0,0x80,4,1,2,3,4,0,0,0,0};expect(!std::memcmp(frame,wanted,12),"request bytes match MeshCore");
  discover::Reply r;expect(discover::parse(frame,12,r)&&!r.response&&r.filter==4&&r.tag==0x04030201,"request is recognised");
  std::uint8_t a[40]={0x2e,0,0x92,0xf1,1,2,3,4,0xaa};expect(discover::parse(a,40,r)&&r.response&&r.role==2&&r.snr_x4==-15&&r.key_length==32&&r.key[0]==0xaa,"full answer");
  expect(discover::parse(a,16,r)&&r.key_length==8,"short answer");expect(!discover::parse(a,39,r)&&!discover::parse(a,5,r)&&!discover::parse(nullptr,40,r),"damaged answers rejected");
  a[1]=1;expect(!discover::parse(a,40,r),"forwarded packet is not a neighbour answer");
  for(const char* name:{"EU_868-CZECH","EU_868-NARROW","EU_868-SF7"}){const auto* p=lora_scan::meshCoreProfile("EU_868",name);expect(discover::powerDbm("EU_868",float(p->frequency_mhz),float(p->bandwidth_khz))==22,"allowed sub-band");}
  expect(!discover::powerDbm("EU_868",868.1f,125)&&!discover::powerDbm("EU_868",869.65f,62.5f)&&!discover::powerDbm("US",869.5f,62.5f),"no transmission elsewhere");

  reset();send();expect(radio.sent.size()==1&&radio.sent[0].size()==12&&radio.power==22&&radio.limit==140,"one request at fixed power");
  expect(chatBudgetArmed&&chatBudgetDuration==1310,"airtime is charged to the 10 % duty budget");
  radioIRQ=true;radio.flags=RADIOLIB_SX126X_IRQ_TX_DONE;tick(131);
  expect(discoverState==S::Listening&&radioListening&&hw::frontend&&!radio.reads,"receiver returns immediately after sending");
  expect(scannersDiscoverStatus().gps.lat==50,"position is taken when sending");
  nowMs+=900;radioIRQ=true;radio.flags=2;tick();expect(received.size()==1,"answers use the ordinary receive path");
  nowMs+=8000;tick();expect(discoverState==S::Listening,"listens for the full ten seconds");
  nowMs+=1200;tick();expect(discoverState==S::Done&&discoverReport.listen_ms>=10000,"search finishes");
  expect(!scannersDiscover()&&scannersDiscoverStatus().pause_ms>0,"next request must wait");
  chatBudgetArmed=false;nowMs+=21000;expect(scannersDiscover(),"allowed again after the pause");expect(radio.sent.size()==1,"nothing is sent without another key press");

  reset();scannersDiscover();radio.flags=4;tick();expect(discoverState==S::Waiting&&!radio.cads,"an incoming packet is not interrupted");
  radio.flags=2;radioIRQ=true;tick();expect(received.size()==1&&discoverState==S::Waiting,"it is recorded first");tick();expect(discoverState==S::Checking,"then the search continues");
  reset();scannersDiscover();radio.flags=4;tick();nowMs+=900;tick();expect(discoverState==S::Checking,"a false preamble does not block the search");

  reset();scannersDiscover();tick();radio.cad=0;radio.flags=RADIOLIB_SX126X_IRQ_CAD_DONE;tick();
  expect(discoverState==S::Waiting&&radio.sent.empty()&&radioListening,"busy channel: receive and retry later");
  for(unsigned i=0;i<3000&&discoverState!=S::Failed;++i){if(discoverState==S::Checking)radio.flags=RADIOLIB_SX126X_IRQ_CAD_DONE;tick();}
  expect(discoverState==S::Failed&&radio.sent.empty()&&radioListening,"gives up on a busy channel, still receiving");
  expect(scannersDiscoverStatus().pause_ms==0,"an unsent request needs no pause");

  reset();scannersDiscover();tick();radio.failStart=-1;radio.flags=RADIOLIB_SX126X_IRQ_CAD_DONE;tick();expect(discoverState==S::Failed&&radioListening&&radioOK,"failed send restores reception");
  reset();send();tick(1500);expect(discoverState==S::Failed&&radioListening,"missing end of transmission restores reception");
  reset();send();radio.failArm=-1;radio.flags=1;tick();expect(discoverState==S::Failed&&!radioOK&&!radioListening,"a dead receiver is reported");
  reset();scannersDiscover();busAvailable=false;tick();expect(discoverState==S::Waiting,"SD card activity only delays the search");

  reset();send();radio.flags=1;tick();nowMs+=3000;abortDiscover();expect(discoverState==S::Done&&discoverReport.listen_ms==3000,"stopping keeps a partial search");
  reset();send();abortDiscover();expect(discoverState==S::Failed,"stopping while sending ends the request");
  for(int why=0;why<4;++why){reset();if(why==0)capturing=false;if(why==1)sourceOn=false;if(why==2)std::strcpy(config.region,"US");if(why==3)radioStatus.active.protocol=1;
    expect(!scannersDiscover()&&discoverState==S::Idle,"no search outside a MeshCore capture in the allowed band");}
  std::printf("%u neighbour search checks passed; synthetic driver only.\n",checks);
}
