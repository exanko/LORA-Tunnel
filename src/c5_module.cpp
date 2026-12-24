#include "c5_module.h"
#if defined(LORA_TUNNEL_CARDPUTER_ADV)
#include "app_types.h"
#include "board_config.h"
#include "c5_link.h"
#include "config.h"
#include "scanners.h"
namespace tunnel {
namespace {
HardwareSerial port(2);
c5::LineReader reader;
bool open=false,heard=false,compatible=false;
uint32_t heardAt=0,sentAt=0;
bool scanning=false;
char version[16]{};
}
void c5Tick() {
  const bool wanted=config.capture.active()&SOURCE_WIFI5;
  if(!wanted) {
    if(open) { port.end();open=heard=scanning=false; } // Without a keepalive the C5 stops by itself.
    return;
  }
  const uint32_t now=millis();
  if(!open) {
    port.setRxBufferSize(2048); // About 0.18 s at full rate; covers a slow SD write.
    port.begin(c5::BAUD,SERIAL_8N1,board::C5_RX,board::C5_TX);
    open=true;heard=false;sentAt=now-c5::KEEPALIVE_MS;
  }
  if(heard && now-heardAt>c5::LOST_MS) heard=false;
  const bool scan=capturing.load() && captureMode.load()==CaptureMode::Wardriver;
  if(scan!=scanning || now-sentAt>=c5::KEEPALIVE_MS) {
    char line[16];
    const size_t length=c5::formatScan(line,sizeof(line),scan);
    port.write(reinterpret_cast<const uint8_t*>(line),length);
    scanning=scan;sentAt=now;
  }
  // Networks wait in the UART buffer while an SD write holds the queues.
  c5::Message message;
  unsigned budget=512,networks=4;
  while(budget-- && networks && port.available() && scannersWifiRoom()) {
    const auto result=reader.push(char(port.read()),message);
    if(result==c5::LineReader::Result::Bad) { ++diagnostics::stats().c5_bad;continue; }
    if(result!=c5::LineReader::Result::Message) continue;
    heard=true;heardAt=now;
    if(message.type=='H') {
      compatible=message.protocol==c5::PROTOCOL;
      strlcpy(version,message.version,sizeof(version));
    } else if(message.type=='A' && compatible && scan) {
      scannersSubmitExternal(message.ap);
      ++diagnostics::stats().c5_networks;--networks;
    } else if(message.type=='E') {
      ++diagnostics::stats().c5_cycles;
      diagnostics::stats().c5_failed.fetch_add(message.failed);
    }
  }
}
C5State c5State() { return !open?C5State::Off:!heard?C5State::Missing:compatible?C5State::Ready:C5State::Incompatible; }
const char* c5Version() { return version; }
}
#else
namespace tunnel { void c5Tick() {} C5State c5State() { return C5State::Off; } const char* c5Version() { return ""; } }
#endif
