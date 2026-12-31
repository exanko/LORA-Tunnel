#include <Arduino.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include "app_types.h"
#include "board_config.h"
#include "hardware.h"
#include "config.h"
#include "scanners.h"
#include "logger.h"
#include "mesh_header.h"
#include <TunnelMeshDecode.h>
#include <new>
#include "ui.h"
#include "battery_level.h"
#include "version.h"
#include "shutdown_guard.h"
#include "resource_memory.h"
#include "uploader.h"
#include "alert_tones.h"
#include "messaging.h"
#include "messaging_airtime.h"
#include "utc_seconds.h"
#include "local_clock.h"
#include "repeat_filter.h"
#include "c5_module.h"

using namespace tunnel;
namespace {
ui::Model model;
DRAM_ATTR std::atomic<uint32_t> heapAllocationFailureSeen{0};
bool allocationHookReady=false;
void IRAM_ATTR allocationFailed(size_t,uint32_t,const char*) {
  // A latch needs only one aligned store, avoiding Xtensa atomic RMW helpers.
  heapAllocationFailureSeen.store(1,std::memory_order_relaxed);
}
bool ready=false,stopping=false,hardwareReady=false;
bool captureStorageFailed=false;
bool startAfterUpload=false;
bool autostartPending=false; // One attempt per boot, armed only by setup().
enum class MessageOwner { Off, Pausing, Active, Restoring, Fault };
MessageOwner messageOwner=MessageOwner::Off;
mesh::Protocol requestedMessageProtocol=mesh::Protocol::Meshtastic;
std::atomic<unsigned> messageMaintenanceResult{0};
bool cancelMessageStart=false,shutdownAfterMessages=false;
bool initWriter=false,initScanner=false,initMemory=false;
uint32_t heapAfterHardware=0,heapAfterUi=0,heapAfterConfig=0,heapBeforeScanners=0;
bool shutdownPending=false,shutdownHadSession=false;
bool configScratchStartup=false;
uint32_t shutdownAt=0,shutdownErrors=0,shutdownDrops=0;
esp_timer_handle_t shutdownTimer=nullptr;
bool quietActive=false,quietRadios=false,quietDisplay=false;
esp_timer_handle_t quietTimer=nullptr;
uint32_t totals[3]{},lastAlert=0,reconTotal=0;
uint32_t meshDecoded=0,meshUnknown=0;
uint32_t dropsBase=0,errorsBase=0; // Totals when the shown session started.
uint32_t sessionAt=0; // Counts for the Wardriver status line, current session only.
DistinctCounter<16384> sessionNetworks;
DistinctCounter<4096> sessionNodes;
struct Answer { uint8_t key[8]; int16_t rssi; int8_t snr_x4; }; // Neighbour search, strongest first.
Answer answers[16];
unsigned answerCount=0;
uint32_t discoverLoggedTag=0;
alerts::Scheduler alertPlayer(hw::alertTone);
bool previewingTone=false;
alerts::AlertHistory alertHistory;
bool alertHistoryNotice=false;
StaticQueue_t captureQueueControl;
uint8_t* captureQueueStorage=nullptr;
struct Action { ui::Action action; int field; char value[128]{}; uint8_t contact_key[32]{}; };
QueueHandle_t actions=nullptr;
struct ChatActionDiagnostics {
  uint32_t accepted=0,dropped=0,dequeued=0,ignored_shutdown=0;
  uint32_t last_action=UINT32_MAX;
  int32_t last_field=0;
  unsigned owner_before=0,owner_after=0;
} chatActions;
struct Summary {
  bool used=false;
  Kind kind=Kind::Wifi;
  uint8_t addressType=255;
  uint8_t meshProtocol=0;
  char id[24]{},name[40]{},label[32]{},evidence[board::SUMMARY_EVIDENCE_BYTES]{};
  recon::Category category=recon::Category::None;
  recon::Confidence confidence=recon::Confidence::None;
  int rssi=0;
  uint32_t seen=0;
  uint64_t last=0;
};
Summary summaries[board::SUMMARY_RECORDS];

bool configScratchAllowed() {
  // Configuration shares display scratch only while this main task owns an
  // idle device. Startup is a distinct phase before writer/scanner tasks exist.
  return !shutdownPending && !quietActive && !capturing.load() && !stopping &&
      !uploaderBusy() && (configScratchStartup || loggerIdle());
}

void callback(ui::Action action,int field,const char* value) {
  Action request{}; request.action=action; request.field=field;
  strlcpy(request.value,value,sizeof(request.value));
  if(action==ui::Action::SendMessage&&field>=0&&field<model.messages.contact_count&&model.messages.contacts)
    memcpy(request.contact_key,model.messages.contacts[field].public_key,32);
  if(xQueueSend(actions,&request,0)==pdTRUE)++chatActions.accepted;
  else {++chatActions.dropped;strlcpy(model.notice,"Busy: please try again",sizeof(model.notice));}
  memset(request.value,0,sizeof(request.value));
}
const char* publicChatPreset="";
messaging::Settings activeChatSettings() {
  auto settings=config.messages;
  if(publicChatPreset[0]) {
    settings.meshtastic_channel[0]=0;
    memset(settings.meshtastic_key,0,sizeof(settings.meshtastic_key));settings.meshtastic_key_length=0;
  }
  return settings;
}
const char* defaultMessageChannel() {
  const auto* preset=lora_profiles::findModemPreset(publicChatPreset[0]?publicChatPreset:config.meshtastic_preset);
  return preset?preset->name:"LongFast";
}
uint32_t messageUtc(){const auto clock=currentFix();return clock.utc_age_ms<=1500?utcSeconds(clock.utc):0;}
void messageMaintenanceDone() { messageMaintenanceResult.fetch_or(4); }
void pauseMessageBle(void*) {
  const bool ok=scannersPauseBleForUpload();
  if(ok)vTaskDelay(pdMS_TO_TICKS(30)); // allow the deleted NimBLE task to be reclaimed
  messageMaintenanceResult.store(ok?1:2);
}
void restoreMessageBle(void*) {messageMaintenanceResult.store(scannersRestoreBleAfterUpload()?1:2);}
bool restoreAfterMessages() {
  if(!board::HAS_KEYBOARD){messageOwner=MessageOwner::Off;return true;}
  messageMaintenanceResult=0;messageOwner=MessageOwner::Restoring;
  if(loggerRequestMaintenance(restoreMessageBle,nullptr,messageMaintenanceDone))return true;
  messageOwner=MessageOwner::Fault;shutdownAfterMessages=false;strlcpy(model.notice,"BLE restore unavailable; restart",sizeof(model.notice));return false;
}
bool stopMessages() {
  if(messageOwner==MessageOwner::Off)return true;
  if(messageOwner==MessageOwner::Pausing){cancelMessageStart=true;return false;}
  if(messageOwner==MessageOwner::Restoring)return false;
  if(!scannersMessagesEnd()){strlcpy(model.notice,"Radio stop failed; retry leaving",sizeof(model.notice));return false;}
  messaging::end();
  model.messages=messaging::View{};
  return restoreAfterMessages()&&messageOwner==MessageOwner::Off;
}
void finishMessageStart() {
  if(!messaging::begin(requestedMessageProtocol,activeChatSettings(),defaultMessageChannel(),messaging::platformStorage())||
      !scannersMessagesBegin(requestedMessageProtocol,publicChatPreset)){
    messaging::end();scannersConfigureLoRa();restoreAfterMessages();
    strlcpy(model.notice,"No Messages: check radio / identity",sizeof(model.notice));return;
  }
  messageOwner=MessageOwner::Active;model.notice[0]=0;
}
void startMessages(int protocol,const char* preset="") {
  if(protocol!=1&&protocol!=2){strlcpy(model.notice,"Choose Meshtastic or MeshCore",sizeof(model.notice));return;}
  if(messageOwner!=MessageOwner::Off){strlcpy(model.notice,"Stop current Messages mode first",sizeof(model.notice));return;}
  if(capturing||stopping||!loggerIdle()||uploaderBusy()||!ready||shutdownPending||quietActive){
    strlcpy(model.notice,"Stop capture/upload before Messages",sizeof(model.notice));return;
  }
  if(!config.lora_enabled||!regionHardwareCompatible()||!loraReady()){
    strlcpy(model.notice,"Set LoRa region and connect radio",sizeof(model.notice));return;
  }
  if(preset[0] && (protocol!=1 || (strcmp(preset,"LONG_FAST") && strcmp(preset,"LONG_TURBO")))) {
    strlcpy(model.notice,"Unknown public preset",sizeof(model.notice));return;
  }
  if(preset[0]) {
    lora_profiles::Profile profile;
    if(!lora_profiles::makeProfile(config.region,preset,0,profile) || !lora_profiles::selectable(profile)) {
      strlcpy(model.notice,"Preset unavailable in this region",sizeof(model.notice));return;
    }
  }
  publicChatPreset=!preset[0]?"":!strcmp(preset,"LONG_FAST")?"LONG_FAST":"LONG_TURBO";
  requestedMessageProtocol=static_cast<mesh::Protocol>(protocol);cancelMessageStart=false;
  if(!board::HAS_KEYBOARD){finishMessageStart();return;}
  messageMaintenanceResult=0;messageOwner=MessageOwner::Pausing;
  if(!loggerRequestMaintenance(pauseMessageBle,nullptr,messageMaintenanceDone)){
    messageOwner=MessageOwner::Off;strlcpy(model.notice,"Writer busy; retry Messages",sizeof(model.notice));
  }else strlcpy(model.notice,"Preparing messaging memory...",sizeof(model.notice));
}
void serviceMessageOwner() {
  const unsigned result=messageMaintenanceResult.load();
  if(!(result&4))return;
  messageMaintenanceResult=0;
  if(messageOwner==MessageOwner::Pausing){
    if(!(result&1)||cancelMessageStart){restoreAfterMessages();return;}
    finishMessageStart();
  }else if(messageOwner==MessageOwner::Restoring){
    messageOwner=(result&1)?MessageOwner::Off:MessageOwner::Fault;
    if(!(result&1))shutdownAfterMessages=false;
    strlcpy(model.notice,(result&1)?"Messages stopped; capture ready":"BLE restore failed; restart device",sizeof(model.notice));
  }
}
void emitDetectionAlert(const Observation& event,bool allowed,uint32_t now) {
  // Drain/Stop can still consume queued evidence; that must never start audio.
  if(!capturing.load() || captureMode.load()!=CaptureMode::Recon || !model.recon ||
     shutdownPending || quietActive || !config.buzzer || !hw::alertAudioReady() ||
     event.mode!=CaptureMode::Recon || !allowed ||
     unsigned(event.detection.confidence)<config.recon_alert_min)return;
  const auto seen=alertHistory.check(uint8_t(event.kind),event.address_type,event.address);
  if(seen==alerts::HistoryStatus::Full && !alertHistoryNotice) {
    strlcpy(model.notice,"Alert history full; capture continues",sizeof(model.notice));
    alertHistoryNotice=true;
  }
  const auto cue=alerts::patternFor(event.detection);
  if(seen!=alerts::HistoryStatus::Unseen || (cue!=alerts::PatternId::Axon && lastAlert && now-lastAlert<1000))return;
  if(alertPlayer.request(cue,now)) {
    previewingTone=false;
    alertHistory.remember(uint8_t(event.kind),event.address_type,event.address);
    lastAlert=now;
  }
}
void previewTone(int index) {
  if(shutdownPending || quietActive || !hw::alertAudioReady() || index<0 || unsigned(index)>=alerts::galleryCount)return;
  alertPlayer.cancel();
  alertPlayer.setEnabled(true);
  previewingTone=alertPlayer.request(alerts::galleryPattern(unsigned(index)),millis());
}
void serviceAlerts() {
  previewingTone=previewingTone && alertPlayer.active();
  const bool reconSound=capturing.load() && captureMode.load()==CaptureMode::Recon && model.recon && config.buzzer;
  alertPlayer.setEnabled((previewingTone || reconSound) && hw::alertAudioReady() && !shutdownPending && !quietActive);
  alertPlayer.tick(millis());
}
void collectAnswer(const Observation& event) {
  discover::Reply reply;
  if(event.radio.protocol!=2 || !discover::parse(event.raw,event.length,reply) || !reply.response || reply.role!=discover::ROLE_REPEATER)return;
  const auto search=scannersDiscoverStatus();
  if((search.state!=discover::State::Listening && search.state!=discover::State::Done) || reply.tag!=search.report.tag)return;
  for(unsigned i=0;i<answerCount;++i)if(!memcmp(answers[i].key,reply.key,8))return;
  if(answerCount==sizeof(answers)/sizeof(answers[0]))return;
  unsigned at=answerCount++;
  for(;at && answers[at-1].rssi<event.rssi;--at)answers[at]=answers[at-1];
  memcpy(answers[at].key,reply.key,8);answers[at].rssi=event.rssi;answers[at].snr_x4=reply.snr_x4;
}
void consume(Observation& event) {
  if(event.session!=sessionId.load()) return;
  const unsigned type=unsigned(event.kind);
  if(type>2) return;
  ++totals[type];
  if(event.kind==Kind::Wifi && !event.wifi_frame)sessionNetworks.add(fnv1a(event.address,strlen(event.address)));
  bool alertAllowed=true;
  if(event.kind==Kind::Lora) {
    new (&event.mesh_data) mesh::Result{};
    if(event.radio.protocol==1)
      mesh::decodeMeshtastic(event.raw,event.length,mesh::platformCrypto(),config.mesh_keys,
                            config.mesh_key_count,config.decode_public,event.mesh_data);
    else if(event.radio.protocol==2)
      mesh::decodeMeshCore(event.raw,event.length,mesh::platformCrypto(),event.mesh_data,
                           config.meshcore_keys,config.meshcore_key_count,config.decode_public);
    collectAnswer(event);
    if(event.mesh_data.status==mesh::Status::Decoded && event.mesh_data.authentication!=mesh::Authentication::Failed)++meshDecoded; else ++meshUnknown;
    if(event.mesh_data.protocol==mesh::Protocol::MeshCore && event.mesh_data.has_node && event.mesh_data.authentication!=mesh::Authentication::Failed)
      sessionNodes.add(fnv1a(event.mesh_data.public_key,32));
    strlcpy(event.name,event.mesh_data.name[0]?event.mesh_data.name:event.mesh_data.short_name,sizeof(event.name));
  }
  if(event.mode==CaptureMode::Recon) {
    const bool complete=!event.truncated;
    if(event.kind==Kind::Wifi) {
      event.detection=recon::classifyWifi(event.address,complete?event.name:"",
          complete && event.wifi_frame?event.raw:nullptr,complete && event.wifi_frame?event.length:0);
      if(!complete) event.detection.payload_valid=false; // Address-only evidence.
    } else if(event.kind==Kind::Ble) {
      if(complete) event.detection=recon::classifyBle(event.address,event.address_type,event.raw,event.length,event.ble_adv_length);
    }
    else return;
    // Probe requests name a desired network, not their transmitter. Only a
    // complete validated beacon/probe response supplies a Wi-Fi name rule.
    const bool transmitterName=event.kind==Kind::Ble || !event.wifi_frame ||
        (event.length>=36 && (event.raw[0]==0x80 || event.raw[0]==0x50));
    const bool payloadValid=complete && event.detection.payload_valid;
    const bool blePayload=event.kind==Kind::Ble && payloadValid;
    const auto rule=applyReconRules(event.detection,event.kind==Kind::Ble,event.address,event.address_type,
        payloadValid && transmitterName?event.name:"",blePayload?event.raw:nullptr,
        blePayload?event.length:0,blePayload?event.ble_adv_length:0);
    alertAllowed=rule.alert;
    const unsigned category=unsigned(event.detection.category);
    if(!event.detection.matched() || category>14 || !(config.recon_categories&(1u<<category))) return;
    ++reconTotal;
  }
  logObservation(event);
  // Keep failed signatures as evidence in the log, but do not let a forged
  // advert replace the cached name/position for a legitimate public key.
  if(event.kind==Kind::Lora && event.mesh_data.authentication==mesh::Authentication::Failed)return;
  // Preserve every enabled match in the log and bounded summary cache; display
  // and buzzer thresholds remain independent when building the view/alert.
  char identity[24]; strlcpy(identity,event.address,sizeof(identity));
  if(event.kind==Kind::Lora) {
    lt::MeshHeader header;
    if(event.mesh_data.protocol==mesh::Protocol::MeshCore && event.mesh_data.has_node) {
      snprintf(identity,sizeof(identity),"MC:%02x%02x%02x%02x",event.mesh_data.public_key[0],event.mesh_data.public_key[1],event.mesh_data.public_key[2],event.mesh_data.public_key[3]);
    } else if(event.radio.protocol==1 && lt::parseMeshHeader(event.raw,event.length,header)) snprintf(identity,sizeof(identity),"MT:%08lx",(unsigned long)header.from);
    else {
      // Packet fingerprint only, never a claimed LoRa device identity.
      uint32_t hash=2166136261u;
      for(unsigned i=0;i<event.length;i++) hash=(hash^event.raw[i])*16777619u;
      snprintf(identity,sizeof(identity),"raw:%08lx",(unsigned long)hash);
    }
  }
  Summary* selected=nullptr;
  Summary* oldest=&summaries[0];
  for(auto& summary:summaries) {
    const bool sameMeshKey=event.kind!=Kind::Lora || !event.mesh_data.has_node ||
        event.mesh_data.protocol!=mesh::Protocol::MeshCore || !memcmp(summary.evidence,event.mesh_data.public_key,32);
    if(summary.used && summary.kind==event.kind && summary.addressType==event.address_type && !strcmp(summary.id,identity) && sameMeshKey) { selected=&summary; break; }
    if(!summary.used) oldest=&summary;
    else if(oldest->used && summary.last<oldest->last) oldest=&summary;
  }
  if(!selected) { selected=oldest; *selected=Summary{}; selected->used=true; selected->kind=event.kind; selected->addressType=event.address_type; strlcpy(selected->id,identity,sizeof(selected->id)); }
  selected->last=event.mono_ms; selected->rssi=event.rssi; ++selected->seen;
  if(event.kind==Kind::Lora)selected->meshProtocol=uint8_t(event.mesh_data.protocol);
  // A later position/telemetry packet must not erase an earlier node name.
  if(event.name[0] || event.kind!=Kind::Lora)strlcpy(selected->name,event.name,sizeof(selected->name));
  if(event.kind==Kind::Lora) {
    const auto& decoded=event.mesh_data;
    if(decoded.protocol==mesh::Protocol::MeshCore && decoded.has_node)
      memcpy(selected->evidence,decoded.public_key,32); // Full key for dedup; short UI ID is display-only.
    if(event.mode==CaptureMode::Wardriver && decoded.has_text && decoded.status==mesh::Status::Decoded) {
      lt::MeshHeader header;
      const bool mt=decoded.protocol==mesh::Protocol::Meshtastic &&
          lt::parseMeshHeader(event.raw,event.length,header) && header.to==UINT32_MAX;
      if(mt || (decoded.protocol==mesh::Protocol::MeshCore && decoded.channel_mac_valid))
        snprintf(model.last_channel_text,sizeof(model.last_channel_text),"%s: %.57s",mt?"MT":"MC",decoded.text);
    }
    if(decoded.has_position)snprintf(selected->label,sizeof(selected->label),"Node %.5f %.5f",decoded.latitude_i*1e-7,decoded.longitude_i*1e-7);
    else if(decoded.has_text)snprintf(selected->label,sizeof(selected->label),"Text: %.24s",decoded.text);
    else if(!selected->label[0])snprintf(selected->label,sizeof(selected->label),"%s / %s",mesh::statusName(decoded.status),mesh::authenticationName(decoded.authentication));
  }
  if(event.mode==CaptureMode::Recon) {
    selected->category=event.detection.category;
    selected->confidence=event.detection.confidence;
    strlcpy(selected->label,event.detection.label,sizeof(selected->label));
    strlcpy(selected->evidence,event.detection.evidence,sizeof(selected->evidence));
    emitDetectionAlert(event,alertAllowed,millis());
  }
}
void drain(unsigned limit=48) {
  Observation event;
  if(captureQueue) diagnostics::peak(diagnostics::stats().ingress_peak,uint32_t(uxQueueMessagesWaiting(captureQueue)));
  // A busy SD card leaves records in the ingress queue instead of dropping them.
  while(limit-- && loggerHasRoom() && xQueueReceive(captureQueue,static_cast<CaptureObservation*>(&event),0)==pdTRUE) {
    // The ingress copy intentionally excludes classification. A reused record
    // must never carry a previous Recon result into Wardriver or truncated BLE.
    new (&event.detection) recon::Result{};
    consume(event);
  }
}
// Keep the complete marker off the caller's frame while it drains Recon.
// The writer copies it synchronously into its queue; no pointer escapes.
__attribute__((noinline)) bool logSessionMarker(Kind kind,CaptureMode mode,uint32_t id) {
  Observation marker;
  marker.kind=kind; marker.mode=mode; marker.session=id;
  marker.gps=currentFix(); marker.mono_ms=esp_timer_get_time()/1000;
  if(kind==Kind::Stop)new (&marker.radio_coverage) lora_scan::Status(loraScanStatus());
  return logObservation(marker);
}
// One line per search, after its answers. A search nobody answered is recorded too.
__attribute__((noinline)) void serviceDiscoverReport() {
  const auto search=scannersDiscoverStatus();
  if(search.state!=discover::State::Done || search.report.tag==discoverLoggedTag)return;
  if(uxQueueMessagesWaiting(captureQueue) || !loggerHasRoom())return;
  Observation line;
  line.kind=Kind::Discover;line.mode=CaptureMode::Wardriver;line.session=sessionId.load();
  line.gps=scannersDiscoverFix();line.mono_ms=esp_timer_get_time()/1000;
  new (&line.discovery) discover::Report(search.report);
  line.discovery.answers=uint8_t(answerCount);
  logObservation(line);
  discoverLoggedTag=search.report.tag;
}
bool discoverReportPending() {
  const auto search=scannersDiscoverStatus();
  return search.state==discover::State::Done && search.report.tag!=discoverLoggedTag;
}
uint32_t totalDrops() { return counters.ingress_drops.load()+counters.log_drops.load(); }
uint32_t totalErrors() { return counters.storage_errors.load()+counters.radio_errors.load()+counters.malformed.load(); }
void requestSession() {
  if(messageOwner!=MessageOwner::Off){strlcpy(model.notice,"Close Messages before starting capture",sizeof(model.notice));return;}
  if(shutdownPending) { strlcpy(model.notice,"Shutdown in progress",sizeof(model.notice)); return; }
  if(quietActive) { strlcpy(model.notice,"GNSS quiet test; restart to capture",sizeof(model.notice)); return; }
  if(capturing.load()) {
    alertPlayer.setEnabled(false);
    endCapture();
    scannersStop();
    drain();
    stopping=true;
    strlcpy(model.notice,"Finishing SD writes...",sizeof(model.notice));
    return;
  }
  if(uploaderBusy()) {
    uploaderCancel(); startAfterUpload=true;
    strlcpy(model.notice,"Cancelling upload before capture",sizeof(model.notice)); return;
  }
  if(!ready || stopping || !loggerIdle()) { strlcpy(model.notice,"Not ready; check diagnostics",sizeof(model.notice)); return; }
  if(!scannersCaptureReady()) { strlcpy(model.notice,"BLE unavailable; restart device",sizeof(model.notice)); return; }
  if(gnssControlPending()) { strlcpy(model.notice,"GPS restarting; try again shortly",sizeof(model.notice)); return; }
  // Missing card is recoverable: require mount before recording a session.
  if(!storageReady()) { strlcpy(model.notice,"Insert SD, then Setup > Retry SD",sizeof(model.notice)); return; }
  if(!model.recon && config.capture.active()==SOURCE_LORA && !loraReady()) {
    strlcpy(model.notice,"LoRa only, but LoRa is not ready",sizeof(model.notice)); return;
  }
  uint32_t id=esp_random(); if(!id) id=1;
  sessionId=id;
  const CaptureMode mode=model.recon?CaptureMode::Recon:CaptureMode::Wardriver;
  if(!logSessionMarker(Kind::Start,mode,id)) return;
  captureStorageFailed=false;
  memset(totals,0,sizeof(totals));
  meshDecoded=meshUnknown=0;
  dropsBase=totalDrops();errorsBase=totalErrors();
  sessionAt=millis();sessionNetworks.reset();sessionNodes.reset();
  reconTotal=0;
  model.last_channel_text[0]=0;
  for(auto& summary:summaries) summary=Summary{};
  if(mode==CaptureMode::Recon) {alertHistory.reset();alertHistoryNotice=false;lastAlert=0;}
  startCapture(id,mode);
  serviceAlerts();
  scannersStart(); model.notice[0]=0;
}
void serviceAutostart() {
  if(!autostartPending)return;
  // Any earlier user choice wins. requestSession() toggles, so it must never
  // run here while a capture is already active.
  if(capturing.load() || stopping || startAfterUpload || model.recon || shutdownPending || quietActive ||
     messageOwner!=MessageOwner::Off) {autostartPending=false;return;}
  // Leave the startup diagnostic visible instead of replacing it.
  if(!ready || !storageReady() || !regionSelectionMade()) {autostartPending=false;return;}
  if(gnssControlPending() || !loggerIdle())return; // Transient at boot; retry next loop.
  autostartPending=false;
  requestSession();
}
void serviceCaptureStorage() {
  if(storageReady()||(!capturing.load()&&!stopping))return;
  const bool firstFailure=!captureStorageFailed;
  captureStorageFailed=true;
  const bool wasCapturing=capturing.load();
  // The main task owns producer stop/drain and the retried Stop marker. The
  // writer only marks storage unavailable; never run this lifecycle there.
  if(wasCapturing)requestSession();
  if(firstFailure||wasCapturing)
    strlcpy(model.notice,"SD failed; capture stops, log cut",sizeof(model.notice));
}
void selectMode(bool recon) {
  if(model.recon==recon) return;
  alertPlayer.setEnabled(false);
  // A mode switch closes the previous session before a new Start is accepted.
  // Its stop marker still uses captureMode, not the newly displayed selection.
  if(capturing.load()) requestSession();
  model.recon=recon;
  memset(totals,0,sizeof(totals)); reconTotal=0;
  model.last_channel_text[0]=0;
  for(auto& summary:summaries) summary=Summary{};
  strlcpy(model.notice,stopping?"Saving old session; please wait":board::HAS_KEYBOARD?"":"Mode selected. Press Start.",sizeof(model.notice));
}
void performActions() {
  Action action;
  if(xQueueReceive(actions,&action,0)!=pdTRUE) return;
  ++chatActions.dequeued;chatActions.last_action=unsigned(action.action);chatActions.last_field=action.field;
  chatActions.owner_before=chatActions.owner_after=unsigned(messageOwner);
  if(shutdownPending && action.action!=ui::Action::Shutdown) {
    ++chatActions.ignored_shutdown;
    volatile char* secret=action.value;
    for(size_t i=0;i<sizeof(action.value);++i) secret[i]=0;
    return;
  }
  switch(action.action) {
    case ui::Action::StartMessages:case ui::Action::StopMessages:case ui::Action::ToggleMessageTx:
    case ui::Action::SendMessage:case ui::Action::AnnounceIdentity:case ui::Action::TrustContact:
    case ui::Action::ForgetContact:case ui::Action::SaveMessagingSetting:
      // Old settings notices must not mask this command's live engine result.
      model.notice[0]=0;break;
    default:break;
  }
  const auto messageFailure=[](const char* fallback) {
    messaging::View result;messaging::view(result);
    // The engine owns its changing status; copying it into persistent notice
    // would hide a later receive/transmit result after a rejected command.
    if(!result.active||!result.status[0])strlcpy(model.notice,fallback,sizeof(model.notice));
  };
  switch(action.action) {
    case ui::Action::StartMessages: startMessages(action.field,action.value);break;
    case ui::Action::StopMessages:
      if(stopMessages())strlcpy(model.notice,"Messages stopped; capture ready",sizeof(model.notice));
      else if(!model.notice[0])strlcpy(model.notice,"Stopping Messages; please wait",sizeof(model.notice));
      break;
    case ui::Action::ToggleMessageTx:
      if(action.field!=0&&action.field!=1)strlcpy(model.notice,"Invalid transmission selection",sizeof(model.notice));
      else if(action.field&&(!messaging::dutyPercent(config.region)))strlcpy(model.notice,"Region is receive-only for messages",sizeof(model.notice));
      else if(!action.field&&!scannersMessagesCancelTx())strlcpy(model.notice,"TX stop failed; retry Stop Messages",sizeof(model.notice));
      else if(!messaging::setTransmit(action.field!=0))messageFailure("Open Messages before changing TX");
      break;
    case ui::Action::SendMessage:
      if(!messaging::send(action.field,action.contact_key,action.value,millis(),messageUtc()))messageFailure("Open Messages before sending");break;
    case ui::Action::AnnounceIdentity:
      if(!messaging::announce(millis(),messageUtc()))messageFailure("Open Messages before announcing");break;
    case ui::Action::TrustContact:
    case ui::Action::ForgetContact: {
      uint8_t key[32]{},length=0;
      const bool valid=messaging::readHex(action.value,key,length)&&length==32&&action.field>=0;
      const bool ok=valid&&(action.action==ui::Action::TrustContact?messaging::trustContact(unsigned(action.field),key):messaging::forgetContact(unsigned(action.field),key));
      if(!ok)strlcpy(model.notice,"Contact changed or busy; reopen it",sizeof(model.notice));
      break;
    }
    case ui::Action::SaveMessagingSetting:
      if(messaging::active() && publicChatPreset[0] && (action.field==1 || action.field==2)) {
        strlcpy(model.notice,"Choose saved channel to edit its key",sizeof(model.notice));break;
      }
      if(capturing||stopping||!loggerIdle()||uploaderBusy()||messaging::busy())strlcpy(model.notice,"Wait for capture/upload to finish",sizeof(model.notice));
      else if(!storageReady())strlcpy(model.notice,"Insert SD to save messaging settings",sizeof(model.notice));
      else {
        messaging::View before;messaging::view(before);
        if(before.active&&!scannersMessagesEnd()){strlcpy(model.notice,"Radio busy; setting was not changed",sizeof(model.notice));break;}
        if(before.active)messaging::setTransmit(false);
        xSemaphoreTake(busMutex,portMAX_DELAY);
        const bool saved=saveMessagingSetting(action.field,action.value);xSemaphoreGive(busMutex);
        const bool applied=saved&&messaging::updateSettings(activeChatSettings(),defaultMessageChannel());
        const bool restored=!before.active||scannersMessagesBegin(before.protocol,publicChatPreset);
        if(restored&&before.active&&before.tx_enabled)messaging::setTransmit(true);
        if(!restored)messaging::radioFailure("Radio restart failed; stop Messages");
        strlcpy(model.notice,!restored?"Radio restart failed; stop Messages":applied?"Messaging settings saved":"Invalid setting or save failed",sizeof(model.notice));
      }
      break;
    case ui::Action::ToggleAutoUpload:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy()) strlcpy(model.notice,"Stop capture/Messages before changing",sizeof(model.notice));
      else if(!storageReady()) strlcpy(model.notice,"No SD: upload setting not saved",sizeof(model.notice));
      else {
        xSemaphoreTake(busMutex,portMAX_DELAY);
        const bool ok=saveAutoUpload(action.field,!strcmp(action.value,"1"));
        xSemaphoreGive(busMutex);
        if(ok) uploaderConfigChanged();
        strlcpy(model.notice,ok?"Upload preference saved":"Upload preference save failed",sizeof(model.notice));
      }
      break;
    case ui::Action::UploadNow:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || !ready) strlcpy(model.notice,"Stop capture/Messages before upload",sizeof(model.notice));
      else if(!uploaderRequest(action.field)) strlcpy(model.notice,"Upload unavailable; check settings",sizeof(model.notice));
      break;
    case ui::Action::CancelUpload: uploaderCancel(); startAfterUpload=false; break;
    case ui::Action::StopCapture: if(capturing.load())requestSession();break;
    case ui::Action::ToggleSession: requestSession(); break;
    case ui::Action::ToggleMode: selectMode(action.field==1); break;
    case ui::Action::PreviewTone: previewTone(action.field);break;
    case ui::Action::ToggleAlerts:
      config.buzzer=action.field==1;
      if(!config.buzzer)alertPlayer.setEnabled(false);
      break;
    case ui::Action::DiscoverNodes:
      if(discoverReportPending()) break; // The previous search is still being written.
      if(scannersDiscover()) {answerCount=0;model.notice[0]=0;}
      else if(!scannersDiscoverStatus().available) strlcpy(model.notice,"Search needs MeshCore recording",sizeof(model.notice));
      break;
    case ui::Action::SaveCapture:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy()) strlcpy(model.notice,"Stop capture/Messages before change",sizeof(model.notice));
      else if(!unpackCapture(action.field).valid()) strlcpy(model.notice,"Keep at least one source on",sizeof(model.notice));
      else if(!storageReady()) strlcpy(model.notice,"No SD: capture mode not saved",sizeof(model.notice));
      else {
        const CaptureSetup setup=unpackCapture(action.field);
        xSemaphoreTake(busMutex,portMAX_DELAY);
        const bool ok=saveCaptureSetup(setup);
        xSemaphoreGive(busMutex);
        if(ok) model.notice[0]=0;
        else strlcpy(model.notice,"Capture mode save failed",sizeof(model.notice));
      }
      break;
    case ui::Action::SaveAutostart:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy()) strlcpy(model.notice,"Stop capture/Messages before changing",sizeof(model.notice));
      else if(!storageReady()) strlcpy(model.notice,"No SD: autostart setting not saved",sizeof(model.notice));
      else {
        const bool enabled=action.field==1;
        xSemaphoreTake(busMutex,portMAX_DELAY);
        const bool ok=saveAutostart(enabled);
        xSemaphoreGive(busMutex);
        strlcpy(model.notice,!ok?"Autostart setting save failed":enabled?"Autostart ON from next start":"Autostart OFF",sizeof(model.notice));
      }
      break;
    case ui::Action::SaveLoRaMode:
    case ui::Action::SaveMeshtasticPreset:
    case ui::Action::SaveMeshtasticSlot:
    case ui::Action::SaveMeshCoreProfile:
    case ui::Action::SaveLoRaDwell:
    case ui::Action::SavePublicDecode:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy())strlcpy(model.notice,"Stop capture/Messages before change",sizeof(model.notice));
      else if(!storageReady())strlcpy(model.notice,"Insert SD to save mesh settings",sizeof(model.notice));
      else {
        xSemaphoreTake(busMutex,portMAX_DELAY);
        bool saved=false;
        if(action.action==ui::Action::SaveLoRaMode && action.field>=0 && action.field<=2)saved=saveLoRaMode(uint8_t(action.field));
        else if(action.action==ui::Action::SaveMeshtasticPreset)saved=saveMeshtasticPreset(action.value);
        else if(action.action==ui::Action::SaveMeshtasticSlot && action.field>=0 && action.field<=65535)saved=saveMeshtasticSlot(uint16_t(action.field));
        else if(action.action==ui::Action::SaveMeshCoreProfile)saved=saveMeshCoreProfile(action.value);
        else if(action.action==ui::Action::SaveLoRaDwell && action.field>=0)saved=saveLoRaDwell(uint32_t(action.field));
        else if(action.action==ui::Action::SavePublicDecode && (action.field==0 || action.field==1))saved=savePublicDecode(action.field!=0);
        xSemaphoreGive(busMutex);
        if(!saved)strlcpy(model.notice,"Profile unavailable or save failed",sizeof(model.notice));
        else if(!scannersConfigureLoRa())strlcpy(model.notice,"Saved; radio initialization failed",sizeof(model.notice));
        else if(!regionHardwareCompatible())strlcpy(model.notice,"Saved; profile outside radio band",sizeof(model.notice));
        else if(!config.lora_enabled)strlcpy(model.notice,"Saved; LoRa remains disabled",sizeof(model.notice));
        else strlcpy(model.notice,"Mesh settings saved to SD",sizeof(model.notice));
      }
      break;
    case ui::Action::SaveRegion:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy()) strlcpy(model.notice,"Stop capture/Messages before change",sizeof(model.notice));
      else if(xSemaphoreTake(busMutex,pdMS_TO_TICKS(300))!=pdTRUE)
        strlcpy(model.notice,"Storage busy; region was not changed",sizeof(model.notice));
      else {
        const auto saved=saveLoRaRegion(action.value,storageReady());
        xSemaphoreGive(busMutex);
        if(!saved.applied) strlcpy(model.notice,"Region save failed; previous kept",sizeof(model.notice));
        else if(!scannersConfigureLoRa()) strlcpy(model.notice,"Region saved; LoRa init failed",sizeof(model.notice));
        else if(!config.lora_enabled) strlcpy(model.notice,"LoRa disabled; Wi-Fi/BLE available",sizeof(model.notice));
        else strlcpy(model.notice,saved.sd_saved?(saved.nvs_saved?"Region saved to device and SD":"Region saved to SD"):
            "Region saved to device",sizeof(model.notice));
      }
      break;
    case ui::Action::Shutdown:
      if(messageOwner!=MessageOwner::Off){
        shutdownAfterMessages=true;stopMessages();
        if(messageOwner==MessageOwner::Active||messageOwner==MessageOwner::Fault)shutdownAfterMessages=false;
        break;
      }
      alertPlayer.setEnabled(false);
      if(!shutdownPending) {
        uploaderCancel(); startAfterUpload=false;
        shutdownHadSession=capturing.load() || stopping || !loggerIdle();
        shutdownErrors=counters.storage_errors.load(); shutdownDrops=counters.log_drops.load();
        model.shutdown_error[0]=0;
        if(capturing.load()) requestSession();
        shutdownPending=true; shutdownAt=millis();
      }
      break;
    case ui::Action::RetryStorage:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy()) strlcpy(model.notice,"Stop capture/Messages before SD retry",sizeof(model.notice));
      else {
        xSemaphoreTake(busMutex,portMAX_DELAY);
        bool ok=mountStorage(); xSemaphoreGive(busMutex);
        strlcpy(model.notice,ok?"SD ready. Reboot to reload config.":"SD unavailable; check FAT32 card",sizeof(model.notice));
      }
      break;
    case ui::Action::SaveCredential:
      if(messageOwner!=MessageOwner::Off || capturing || stopping || !loggerIdle() || uploaderBusy()) strlcpy(model.notice,"Stop capture/Messages before saving",sizeof(model.notice));
      else if(!storageReady()) strlcpy(model.notice,"No SD: key was not saved",sizeof(model.notice));
      else {
        xSemaphoreTake(busMutex,portMAX_DELAY);
        bool ok=saveCredential(action.field,action.value); xSemaphoreGive(busMutex);
        if(ok) uploaderConfigChanged();
        strlcpy(model.notice,ok?"Credential saved; see Uploads settings":"Save failed; previous config retained",sizeof(model.notice));
      }
      break;
  }
  chatActions.owner_after=unsigned(messageOwner);
  volatile char* secret=action.value;
  for(size_t i=0;i<sizeof(action.value);++i) secret[i]=0;
}
uint32_t storageTrouble() { return counters.storage_errors.load()+counters.log_drops.load(); }
// Files on the card get real dates once the receiver knows the time.
void serviceClock() {
  static uint32_t checkedAt=0;
  if(checkedAt && millis()-checkedAt<1000)return;
  checkedAt=millis()|1U;
  const uint32_t now=messageUtc();
  if(!clockNeedsUpdate(now,time(nullptr)))return;
  const timeval value{time_t(now),0};
  settimeofday(&value,nullptr);
}
void refreshModel() {
  messaging::view(model.messages);
  model.messages_transitioning=messageOwner==MessageOwner::Pausing||messageOwner==MessageOwner::Restoring;
  model.saving=stopping;model.running=capturing; model.sd=storageReady(); model.lora_ready=loraReady();
  model.wifi=totals[0]; model.ble=totals[1]; model.lora=totals[2];
  model.drops=totalDrops()-dropsBase;
  model.errors=totalErrors()-errorsBase;
  model.nmea_chars=gnssCharacters();
  model.capture=config.capture;model.wifi5=c5State();strlcpy(model.wifi5_version,c5Version(),sizeof(model.wifi5_version));
  if(capturing.load())model.elapsed_s=(millis()-sessionAt)/1000;
  const auto search=scannersDiscoverStatus();
  model.discover_state=search.state;
  model.discover_available=search.available || discover::active(search.state);
  model.discover_left_s=uint16_t((search.remaining_ms+999)/1000);model.discover_pause_s=uint16_t((search.pause_ms+999)/1000);
  model.discover_count=uint8_t(answerCount);
  model.discover_shown=uint8_t(answerCount<discover::MAX_SHOWN?answerCount:discover::MAX_SHOWN);
  for(unsigned i=0;i<model.discover_shown;++i) {
    const auto& answer=answers[i];auto& out=model.neighbours[i];
    out.rssi=answer.rssi;out.snr_x4=answer.snr_x4;
    snprintf(out.name,sizeof(out.name),"%02x%02x%02x%02x",answer.key[0],answer.key[1],answer.key[2],answer.key[3]);
    // An answer carries only the key; the name comes from an advert heard this session.
    for(const auto& summary:summaries)
      if(summary.used && summary.kind==Kind::Lora && summary.name[0] && !memcmp(summary.evidence,answer.key,8))
        strlcpy(out.name,summary.name,sizeof(out.name));
  }
  model.networks=sessionNetworks.count();model.nodes=sessionNodes.count();
  model.autostart=config.autostart_wardriving;
  model.buttons_enabled=config.buttons_enabled; model.recon_alerts=config.buzzer;
  model.auto_wigle=config.auto_wigle; model.auto_wardrift=config.auto_wardrift; model.auto_wdgwars=config.auto_wdgwars;
  model.upload_busy=uploaderBusy(); uploaderStatus(model.upload_status,sizeof(model.upload_status));
  model.region_configured=regionConfigured(); model.region_selection_made=regionSelectionMade();
  strlcpy(model.region,config.region,sizeof(model.region)); model.shutting_down=shutdownPending;
  model.recon_total=reconTotal;
  const auto fix=currentFix(); model.gps=fix.valid; strlcpy(model.utc,fix.utc,sizeof(model.utc));
  const auto gps=gnssDiagnostics();
  model.gps_data=gps.bytes && gps.last_sentence_age_ms<=3000;
  // Judge the card by the current session; earlier failures were already reported.
  static uint32_t troubleSession=0,troubleBase=0;
  if(!capturing.load()) troubleBase=storageTrouble();
  else if(troubleSession!=sessionId.load()) { troubleSession=sessionId.load(); troubleBase=storageTrouble(); }
  model.storage_trouble=storageTrouble()!=troubleBase;
  if(!gps.bytes) strlcpy(model.gps_detail,"GNSS: waiting for serial data",sizeof(model.gps_detail));
  else if(gps.last_sentence_age_ms>3000) strlcpy(model.gps_detail,"GNSS: no fresh valid sentences",sizeof(model.gps_detail));
  else if(fix.valid) snprintf(model.gps_detail,sizeof(model.gps_detail),"GPS FIX / %u satellites used",fix.satellites);
  else if(gps.antenna_open_age_ms<=3000) strlcpy(model.gps_detail,"NO FIX / receiver: ANTENNA OPEN",sizeof(model.gps_detail));
  else if(gps.gsv_age_ms<=10000 && gps.satellites_visible>=0)
    snprintf(model.gps_detail,sizeof(model.gps_detail),"NO FIX / GSV %d visible / %u used",gps.satellites_visible,fix.satellites);
  else strlcpy(model.gps_detail,"GNSS data OK / acquiring fix",sizeof(model.gps_detail));
  strlcpy(model.phase,stopping?"Saving":scanPhase(),sizeof(model.phase));
  const auto radioStatus=loraScanStatus();
  model.lora_mode=config.lora_mode;model.mesh_decoded=meshDecoded;model.mesh_unknown=meshUnknown;
  strlcpy(model.meshtastic_preset,config.meshtastic_preset,sizeof(model.meshtastic_preset));
  model.meshtastic_slot=config.meshtastic_slot;
  const auto* modem=lora_profiles::findModemPreset(config.meshtastic_preset);
  const auto* region=lora_profiles::find(config.region);
  model.meshtastic_slots=modem&&region?lora_profiles::slotCount(*region,*modem):0;
  strlcpy(model.meshcore_profile,config.meshcore_profile,sizeof(model.meshcore_profile));
  model.lora_dwell_ms=config.lora_dwell_ms;model.decode_public=config.decode_public;
  strlcpy(model.profile,config.lora_enabled?radioStatus.active.name:"OFF: Settings > LoRa region",sizeof(model.profile));
  if(model.messages.active)snprintf(model.profile,sizeof(model.profile),"%s %.3fMHz / %.1fk SF%u 4/%u",
      model.messages.protocol==mesh::Protocol::Meshtastic?"MT":"MC",radioStatus.active.frequency_mhz,
      radioStatus.active.bandwidth_khz,unsigned(radioStatus.active.sf),unsigned(radioStatus.active.cr));
  if(radioStatus.combined)snprintf(model.lora_detail,sizeof(model.lora_detail),"Both / next %lus / decoded %lu",(unsigned long)((radioStatus.remaining_ms+999)/1000),(unsigned long)meshDecoded);
  else snprintf(model.lora_detail,sizeof(model.lora_detail),"Locked / decoded %lu / other %lu",(unsigned long)meshDecoded,(unsigned long)meshUnknown);
  memset(model.recent,0,sizeof(model.recent));
  memset(model.mesh_recent_detail,0,sizeof(model.mesh_recent_detail));
  for(unsigned type=0;type<3;type++) {
    bool chosen[board::SUMMARY_RECORDS]{};
    for(unsigned line=0;line<4;line++) {
      int pick=-1;
      for(unsigned i=0;i<board::SUMMARY_RECORDS;i++) if(summaries[i].used && unsigned(summaries[i].kind)==type && !chosen[i] && (pick<0 || summaries[i].last>summaries[pick].last)) pick=i;
      if(pick<0) break;
      chosen[pick]=true;
      const Summary& summary=summaries[pick];
      const char* title=summary.name[0]?summary.name:summary.id;
      if(type==2) {
        const char* badge=summary.meshProtocol==uint8_t(mesh::Protocol::Meshtastic)?"MT":
            summary.meshProtocol==uint8_t(mesh::Protocol::MeshCore)?"MC":"?";
        snprintf(model.recent[type][line],48,"[%s] %.21s %ddBm x%lu",badge,title,summary.rssi,(unsigned long)summary.seen);
        strlcpy(model.mesh_recent_detail[line],summary.label,sizeof(model.mesh_recent_detail[line]));
      } else snprintf(model.recent[type][line],48,"%.25s %ddBm x%lu",title,summary.rssi,(unsigned long)summary.seen);
    }
  }
  memset(model.recon_recent,0,sizeof(model.recon_recent));
  memset(model.recon_evidence,0,sizeof(model.recon_evidence));
  memset(model.recon_categories,0,sizeof(model.recon_categories));
  memset(model.recon_confidence,0,sizeof(model.recon_confidence));
  bool chosen[board::SUMMARY_RECORDS]{};
  for(unsigned line=0;line<8;++line) {
    int pick=-1;
    for(unsigned i=0;i<board::SUMMARY_RECORDS;++i) if(summaries[i].used && summaries[i].category!=recon::Category::None &&
       unsigned(summaries[i].confidence)>=config.recon_display_min && !chosen[i] &&
       (pick<0 || summaries[i].last>summaries[pick].last)) pick=i;
    if(pick<0) break;
    chosen[pick]=true; const auto& summary=summaries[pick];
    snprintf(model.recon_recent[line],48,"%.28s %ddBm x%lu",summary.label,summary.rssi,(unsigned long)summary.seen);
    strlcpy(model.recon_evidence[line],summary.evidence,sizeof(model.recon_evidence[line]));
    model.recon_categories[line]=uint8_t(summary.category);
    model.recon_confidence[line]=uint8_t(summary.confidence);
  }
}
void serialStatus() {
  const auto fix=currentFix();
  const auto uploadMetrics=uploaderMetrics();
  const auto radioMetrics=loraScanStatus();
  messaging::View chat;messaging::view(chat);
  Serial.printf("LT STATUS version=%s target=%s uptime_ms=%lu ready=%d running=%d saving=%d sd=%d touch=%d lora=%d gps_chars=%lu gps_fix=%d sats=%u wifi=%lu ble=%lu lora_rx=%lu drops=%lu errors=%lu free_heap=%u mode=%s matches=%lu free_psram=%u quiet=%d min_internal=%u largest_internal=%u loop_stack=%u writer_stack=%lu ui_p95_ms=%lu ui_max_ms=%lu ui_samples=%lu upload=%d input_ok=%d cap_ok=%d init_writer=%d init_scanner=%d init_memory=%d scanner_stage=%s heap_hw=%lu heap_ui=%lu heap_config=%lu heap_before_scan=%lu audio_ok=%d tone_active=%d alerted=%u alert_full=%d alloc_hook=%d alloc_fail=%lu upload_runs=%lu upload_min_free=%lu upload_largest=%lu upload_stack=%lu upload_check=%lu upload_ready_free=%lu upload_ready_block=%lu\n",
    TUNNEL_VERSION,board::TARGET_ID,(unsigned long)millis(),ready,capturing.load(),stopping,storageReady(),hw::touchPresent(),loraReady(),gnssCharacters(),fix.valid,fix.satellites,
    (unsigned long)totals[0],(unsigned long)totals[1],(unsigned long)totals[2],
    (unsigned long)(counters.ingress_drops.load()+counters.log_drops.load()),
    (unsigned long)(counters.storage_errors.load()+counters.radio_errors.load()+counters.malformed.load()),ESP.getFreeHeap(),
    model.recon?"recon":"wardriver",(unsigned long)reconTotal,ESP.getFreePsram(),quietActive,
    heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT),
    heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT),
    unsigned(uxTaskGetStackHighWaterMark(nullptr)),(unsigned long)loggerStackMargin(),
    (unsigned long)ui::inputLatencyP95Ms(),(unsigned long)ui::inputLatencyMaxMs(),(unsigned long)ui::inputLatencySamples(),uploaderBusy(),hw::inputReady(),hw::loraFrontendPresent(),initWriter,initScanner,initMemory,scannersInitStage(),
    (unsigned long)heapAfterHardware,(unsigned long)heapAfterUi,(unsigned long)heapAfterConfig,(unsigned long)heapBeforeScanners,hw::alertAudioReady(),alertPlayer.active(),unsigned(alertHistory.size()),alertHistory.full(),allocationHookReady,(unsigned long)heapAllocationFailureSeen.load(std::memory_order_relaxed),
    (unsigned long)uploadMetrics.runs,(unsigned long)uploadMetrics.min_free,(unsigned long)uploadMetrics.smallest_block,
    (unsigned long)uploadMetrics.stack_margin,(unsigned long)uploadMetrics.self_check,
    (unsigned long)uploadMetrics.ready_free,(unsigned long)uploadMetrics.ready_block);
  Serial.printf("LT BATTERY mv=%ld estimated_percent=%d\n",std::isfinite(model.battery)?long(model.battery*1000+0.5f):-1L,ui::estimatedBatteryPercent(model.battery));
  // Only receiver settings and counters: never packet contents, keys or locations.
  Serial.printf("LT CHAT owner=%u active=%u tx=%u identity_ready=%u contacts=%u inbox=%u pending=%u workspace=%u\n",
      unsigned(messageOwner),chat.active,chat.tx_enabled,chat.identity_ready,unsigned(chat.contact_count),unsigned(chat.history_count),messaging::busy(),unsigned(messaging::workspaceBytes()));
  Serial.printf("LT CHAT_ACTION accepted=%lu dropped=%lu dequeued=%lu ignored_shutdown=%lu last_action=%lu last_field=%ld owner_before=%u owner_after=%u\n",
      (unsigned long)chatActions.accepted,(unsigned long)chatActions.dropped,(unsigned long)chatActions.dequeued,
      (unsigned long)chatActions.ignored_shutdown,(unsigned long)chatActions.last_action,(long)chatActions.last_field,
      chatActions.owner_before,chatActions.owner_after);
  const auto chatEngine=messaging::diagnostics();
  Serial.printf("LT CHAT_ENGINE starts=%lu stops=%lu tx_enable_requests=%lu tx_enabled=%lu tx_disable_requests=%lu send_requests=%lu send_queued=%lu announce_requests=%lu announce_queued=%lu rx_frames=%lu rx_text=%lu rx_nodes=%lu rx_receipts=%lu tx_ok=%lu tx_fail=%lu radio_failures=%lu\n",
      (unsigned long)chatEngine.starts,(unsigned long)chatEngine.stops,(unsigned long)chatEngine.tx_enable_requests,
      (unsigned long)chatEngine.tx_enabled,(unsigned long)chatEngine.tx_disable_requests,(unsigned long)chatEngine.send_requests,
      (unsigned long)chatEngine.send_queued,(unsigned long)chatEngine.announce_requests,(unsigned long)chatEngine.announce_queued,
      (unsigned long)chatEngine.rx_frames,(unsigned long)chatEngine.rx_text,(unsigned long)chatEngine.rx_nodes,
      (unsigned long)chatEngine.rx_receipts,(unsigned long)chatEngine.tx_ok,(unsigned long)chatEngine.tx_fail,(unsigned long)chatEngine.radio_failures);
  const auto storage=loggerDiagnostics();
  Serial.printf("LT STORAGE failures=%lu reason=%lu operation=%lu error=%ld capture_failed=%u\n",
      (unsigned long)storage.failures,(unsigned long)storage.reason,(unsigned long)storage.operation,
      (long)storage.error,unsigned(captureStorageFailed));
  Serial.printf("LT RADIO mode=%u protocol=%u frequency_khz=%lu bandwidth_hz=%lu sf=%u cr=%u sync=%u remaining_ms=%lu switches=%lu deferrals=%lu timeouts=%lu interruptions=%lu mt_listen_ms=%lu mc_listen_ms=%lu mt_rx=%lu mc_rx=%lu decoded=%lu other=%lu\n",
    unsigned(config.lora_mode),unsigned(radioMetrics.active.protocol),
    (unsigned long)(radioMetrics.active.frequency_mhz*1000.0f+0.5f),
    (unsigned long)(radioMetrics.active.bandwidth_khz*1000.0f+0.5f),
    unsigned(radioMetrics.active.sf),unsigned(radioMetrics.active.cr),unsigned(radioMetrics.active.sync_word),
    (unsigned long)radioMetrics.remaining_ms,(unsigned long)radioMetrics.switches,
    (unsigned long)radioMetrics.hop_deferrals,(unsigned long)radioMetrics.hop_timeouts,
    (unsigned long)radioMetrics.hop_interruptions,(unsigned long)radioMetrics.listen_ms[0],
    (unsigned long)radioMetrics.listen_ms[1],(unsigned long)radioMetrics.received[0],
    (unsigned long)radioMetrics.received[1],(unsigned long)meshDecoded,(unsigned long)meshUnknown);
}
void shutdownCancelled(const char* reason) {
  shutdownPending=false; model.shutting_down=false;
  strlcpy(model.shutdown_error,reason,sizeof(model.shutdown_error));
  if(shutdownTimer) esp_timer_stop(shutdownTimer);
}
void serviceShutdown() {
  if(!shutdownPending) return;
  if(uploaderBusy()) {
    uploaderCancel();
    if(millis()-shutdownAt>30000) shutdownCancelled("Upload still cancelling; stay awake");
    return;
  }
  const auto decision=shutdownDecision(capturing.load(),stopping,loggerIdle(),shutdownHadSession,
      storageReady(),shutdownErrors,counters.storage_errors.load(),shutdownDrops,counters.log_drops.load(),millis()-shutdownAt);
  if(decision==ShutdownDecision::Wait) return;
  if(decision==ShutdownDecision::StorageError) { shutdownCancelled("SD save failed; device kept awake"); return; }
  if(decision==ShutdownDecision::Timeout) { shutdownCancelled("Save timed out; shutdown cancelled"); return; }
  // Saving is complete. An independent timer recovers a blocked upstream radio
  // teardown by rebooting into an idle session, never by cutting an open SD log.
  if(!shutdownTimer) {
    esp_timer_create_args_t args{};
    args.callback=[](void*) { esp_restart(); }; args.name="shutdown-recovery";
    if(esp_timer_create(&args,&shutdownTimer)!=ESP_OK) { shutdownCancelled("Shutdown timer unavailable"); return; }
  }
  if(esp_timer_start_once(shutdownTimer,15000000)!=ESP_OK) { shutdownCancelled("Shutdown timer unavailable"); return; }
  if(!scannersEnterQuiet()) { ready=false; shutdownCancelled("Radio stop failed; restart device"); return; }
  // Radio shutdown latches capture off until reboot. Failure stays awake.
  ready=false;
  if(xSemaphoreTake(busMutex,pdMS_TO_TICKS(500))!=pdTRUE) { shutdownCancelled("Bus busy; restart device"); return; }
  if(!hw::prepareSleepHardware()) {
    xSemaphoreGive(busMutex); shutdownCancelled("Release USER; retry Power or restart"); return;
  }
  if(!unmountStorageForSleep()) {
    hw::cancelSleepPreparation();
    xSemaphoreGive(busMutex); shutdownCancelled("Storage busy; restart device"); return;
  }
  gnssEnd();
  Serial.println("LT POWER confirmed=1 session_closed=1 sleeping=1 wake=user");
  hw::enterDeepSleep();
}
void enterQuietTest(unsigned seconds=90) {
  if(messageOwner!=MessageOwner::Off || quietActive || capturing.load() || stopping || !loggerIdle() || uploaderBusy()) {
    Serial.println("LT QUIET refused=1 reason=stop_and_save_first"); return;
  }
  // This independent timer also restores normal firmware if an upstream radio
  // shutdown blocks. No GNSS power, baud, constellation or reset is changed.
  if(!quietTimer) {
    esp_timer_create_args_t args{};
    args.callback=[](void*) { esp_restart(); }; args.name="gnss-quiet-limit";
    if(esp_timer_create(&args,&quietTimer)!=ESP_OK) {
      Serial.println("LT QUIET refused=1 reason=timer_unavailable"); return;
    }
  }
  if(esp_timer_start_once(quietTimer,uint64_t(seconds)*1000000)!=ESP_OK) {
    Serial.println("LT QUIET refused=1 reason=timer_unavailable"); return;
  }
  alertPlayer.setEnabled(false);
  quietActive=true;
  Serial.printf("LT QUIET active=1 seconds=%u shutting_down=1\n",seconds);
  quietRadios=scannersEnterQuiet();
  if(xSemaphoreTake(busMutex,pdMS_TO_TICKS(200))==pdTRUE) {
    hw::display().setBrightness(0);
    hw::display().sleep();
    quietDisplay=true;
    xSemaphoreGive(busMutex);
  }
  Serial.printf("LT QUIET active=1 radio_shutdown=%d display_shutdown=%d seconds=%u\n",quietRadios,quietDisplay,seconds);
}
void serialCommands() {
  // Optional bench control; standalone operation never depends on USB.
  static char command[64]{};
  static size_t length=0;
  static bool overflow=false;
  unsigned budget=64;
  while(budget-- && Serial.available()) {
    const char ch=Serial.read();
    if(ch=='\r') continue;
    if(ch=='\n') {
      command[length]=0;
      if(!overflow) {
        if(shutdownPending && strcmp(command,"tunnel status") && strcmp(command,"tunnel gps"))
          Serial.println("LT POWER refused=1 reason=shutdown_pending");
        else if(quietActive && strcmp(command,"tunnel status") && strcmp(command,"tunnel gps") && strcmp(command,"tunnel resume"))
          Serial.println("LT QUIET refused=1 reason=test_active");
        else if(!strcmp(command,"tunnel quiet")) enterQuietTest();
        else if(!strcmp(command,"tunnel quiet-long")) enterQuietTest(300);
        else if(!strcmp(command,"tunnel resume")) { if(quietActive) ESP.restart(); }
        else if(!strcmp(command,"tunnel start")) { if(!capturing.load()) requestSession(); serialStatus(); }
        else if(!strcmp(command,"tunnel stop")) { if(capturing.load()) requestSession(); serialStatus(); }
        else if(!strcmp(command,"tunnel status")) serialStatus();
        else if(!strcmp(command,"tunnel test-siren")) {previewTone(0);Serial.printf("LT PREVIEW started=%d\n",previewingTone);}
        else if(!strcmp(command,"tunnel chat-mt")) {startMessages(1);serialStatus();}
        else if(!strcmp(command,"tunnel chat-mc")) {startMessages(2);serialStatus();}
        else if(!strcmp(command,"tunnel chat-stop")) {stopMessages();serialStatus();}
        else if(!strncmp(command,"tunnel preset ",14))callback(ui::Action::SaveMeshtasticPreset,0,command+14);
        else if(!strcmp(command,"tunnel mesh-mt"))callback(ui::Action::SaveLoRaMode,0,"");
        else if(!strcmp(command,"tunnel mesh-mc"))callback(ui::Action::SaveLoRaMode,1,"");
        else if(!strcmp(command,"tunnel mesh-both"))callback(ui::Action::SaveLoRaMode,2,"");
        else if(!strcmp(command,"tunnel upload-check")) {
          const bool allowed=ready && !capturing.load() && !stopping && !gnssControlPending() && !uploaderBusy() && loggerIdle();
          Serial.printf("LT UPLOAD_CHECK accepted=%d offline=1\n",allowed&&uploaderSelfCheck());
          serialStatus();
        }
        else if(!strcmp(command,"tunnel upload-cancel")) {uploaderCancel();serialStatus();}
        else if(!strcmp(command,"tunnel heap")) {
          if(capturing.load() || stopping || uploaderBusy()) Serial.println("LT HEAP refused=1 reason=stop_and_save_first");
          else { Serial.println("LT HEAP per_region=1"); heap_caps_print_heap_info(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT); }
        }
        else if(!strcmp(command,"tunnel recon")) { selectMode(true); serialStatus(); }
        else if(!strcmp(command,"tunnel drive")) { selectMode(false); serialStatus(); }
        else if(!strcmp(command,"tunnel gps-warm") || !strcmp(command,"tunnel gps-cold") ||
                !strcmp(command,"tunnel gps-init") || !strcmp(command,"tunnel gps-version")) {
          const auto operation=!strcmp(command,"tunnel gps-warm")?GnssControl::Warm:
              !strcmp(command,"tunnel gps-cold")?GnssControl::Cold:
              !strcmp(command,"tunnel gps-init")?GnssControl::Constellations:GnssControl::Version;
          if(capturing.load() || stopping || !loggerIdle())
            Serial.println("LT GNSS_CONTROL sent=0 reason=stop_and_save_first");
          else Serial.printf("LT GNSS_CONTROL operation=%u sent=%d acknowledged=0\n",
              unsigned(operation),gnssControl(operation));
        }
        else if(!strcmp(command,"tunnel gps")) {
          const auto d=gnssDiagnostics();
          Serial.printf("LT GPS baud=%lu bytes=%lu checksum_ok=%lu checksum_failed=%lu sentences_with_fix=%lu gga=%lu rmc=%lu gsa=%lu gsv=%lu other=%lu fix_quality=%d rmc_status=%c fix_type=%d satellites_visible=%d sentence_age_ms=%lu location_age_ms=%lu parser_location_valid=%d date_valid=%d time_valid=%d gsv_age_ms=%lu txt=%lu antenna_open_reports=%lu antenna_open_age_ms=%lu output_config_attempted=%d output_config_sent=%d antenna_status=%d antenna_ok_reports=%lu antenna_status_age_ms=%lu\n",
            (unsigned long)d.baud,(unsigned long)d.bytes,(unsigned long)d.checksum_ok,(unsigned long)d.checksum_failed,(unsigned long)d.sentences_with_fix,
            (unsigned long)d.gga,(unsigned long)d.rmc,(unsigned long)d.gsa,(unsigned long)d.gsv,(unsigned long)d.other,d.fix_quality,d.rmc_status,d.fix_type,d.satellites_visible,
            (unsigned long)d.last_sentence_age_ms,(unsigned long)d.location_age_ms,d.parser_location_valid,d.date_valid,d.time_valid,
            (unsigned long)d.gsv_age_ms,(unsigned long)d.txt,(unsigned long)d.antenna_open_reports,(unsigned long)d.antenna_open_age_ms,d.output_config_attempted,d.output_config_sent,
            d.antenna_status,(unsigned long)d.antenna_ok_reports,(unsigned long)d.antenna_status_age_ms);
          for(const auto& sky:d.sky) if(sky.sentences)
            Serial.printf("LT SKY talker=%s sentences=%lu complete_groups=%lu age_ms=%lu visible=%d max_cn0=%d cn0_count=%u positive_cn0_count=%u signal_id=%u\n",
                sky.talker,(unsigned long)sky.sentences,(unsigned long)sky.complete_groups,(unsigned long)sky.age_ms,
                sky.visible,sky.max_cn0,sky.cn0_count,sky.positive_cn0_count,sky.signal_id);
          if(gnssSoftwareVersion()[0]) Serial.printf("LT GNSS_VERSION software=%s\n",gnssSoftwareVersion());
        }
      }
      length=0; overflow=false;
    } else if(length<sizeof(command)-1) command[length++]=ch;
    else overflow=true;
  }
}
}

void setup() {
  applyTimeZone();
  allocationHookReady=heap_caps_register_failed_alloc_callback(allocationFailed)==ESP_OK;
  Serial.begin(115200); // No wait for USB: standalone boot is mandatory.
  busMutex=xSemaphoreCreateMutex(); actions=xQueueCreate(4,sizeof(Action));
  captureQueueStorage=static_cast<uint8_t*>(allocatePayload(board::CAPTURE_RECORDS*sizeof(CaptureObservation)));
  if(captureQueueStorage) captureQueue=xQueueCreateStatic(board::CAPTURE_RECORDS,sizeof(CaptureObservation),captureQueueStorage,&captureQueueControl);
  if(!busMutex || !actions || !captureQueue) { Serial.println("Allocation failure; halted"); while(true) delay(1000); }
  const bool displayOK=hw::begin(); hardwareReady=displayOK;
  heapAfterHardware=ESP.getFreeHeap();
  if(displayOK) {
    ui::begin(callback);
    configScratchStartup=true;
    ui::setConfigScratchGuard(configScratchAllowed);
    gnssBegin();
  }
  heapAfterUi=ESP.getFreeHeap();
  const bool memoryOK=ESP.getFlashChipSize()==board::FLASH_BYTES && ESP.getPsramSize()==board::PSRAM_BYTES;
  if(displayOK && mountStorage()) {
    if(!loadConfig() && configLoadState==ConfigLoadState::Invalid)
      strlcpy(model.notice,"Config invalid; choose a LoRa region",sizeof(model.notice));
  } else {
    loadRegionPreference();
    strlcpy(model.notice,"No SD. Setup > Retry SD",sizeof(model.notice));
  }
  configScratchStartup=false;
  heapAfterConfig=ESP.getFreeHeap();
  const bool writerOK=displayOK && loggerBegin();
  heapBeforeScanners=ESP.getFreeHeap();
  const bool scannerOK=writerOK && scannersBegin();
  initWriter=writerOK; initScanner=scannerOK; initMemory=memoryOK;
  uploaderBegin();
  ready=writerOK && scannerOK && memoryOK && displayOK && hw::inputReady();
  if(!writerOK) strlcpy(model.notice,"Writer allocation failed",sizeof(model.notice));
  else if(!scannerOK) strlcpy(model.notice,"Scanner initialization failed",sizeof(model.notice));
  else if(!displayOK) strlcpy(model.notice,"Hardware/display initialization failed",sizeof(model.notice));
  if(!memoryOK) strlcpy(model.notice,"Memory mismatch: verify target",sizeof(model.notice));
  if(!hw::inputReady()) strlcpy(model.notice,"Input hardware unavailable",sizeof(model.notice));
  else if(config.buzzer&&!hw::alertAudioReady())strlcpy(model.notice,"Audio unavailable; capture works",sizeof(model.notice));
  if(configAllocationFailed) strlcpy(model.notice,"Config memory unavailable; check SD",sizeof(model.notice));
  else if(rulesLoadFailed) strlcpy(model.notice,"Custom rules failed; check SD file",sizeof(model.notice));
  if(!regionHardwareCompatible()) strlcpy(model.notice,"Region outside cap band; LoRa off",sizeof(model.notice));
  else if(config.lora_enabled && !hw::loraFrontendPresent()) strlcpy(model.notice,"U214 cap RF switch unavailable",sizeof(model.notice));
  if(config.autostart_wardriving) {
    // Do not re-enter a capture that may have just crashed the device.
    const auto reason=esp_reset_reason();
    if(reason==ESP_RST_PANIC || reason==ESP_RST_INT_WDT || reason==ESP_RST_TASK_WDT || reason==ESP_RST_WDT)
      strlcpy(model.notice,"Autostart skipped after a crash",sizeof(model.notice));
    else {
      autostartPending=true;
      config.capture.mode=CAPTURE_DRIVE; // This start only; the saved mode is unchanged.
    }
  }
  Serial.printf("LORA Tunnel %s | flash %u | PSRAM %u | touch %s | SD %s\n",TUNNEL_VERSION,ESP.getFlashChipSize(),ESP.getPsramSize(),hw::touchPresent()?"OK":"missing",storageReady()?"OK":"missing");
  Serial.printf("Init display=%d writer=%d scanner=%d ready=%d free_heap=%u\n",displayOK,writerOK,scannerOK,ready,ESP.getFreeHeap());
  serialStatus();
  // Diagnostics intentionally never print configuration contents or credentials.
}
void loop() {
  if(!hardwareReady) { serialCommands(); delay(10); return; }
  if(quietActive) { gnssTick(); serialCommands(); delay(5); return; }
  static uint32_t loopAt=0;
  const uint32_t loopNow=millis();
  if(loopAt && capturing.load()) diagnostics::peak(diagnostics::stats().loop_max_ms,loopNow-loopAt);
  loopAt=loopNow;
  serviceAlerts();
  gnssTick(); serviceClock(); serviceAutostart(); serviceCaptureStorage(); scannersTick(); c5Tick(); drain(8); serviceDiscoverReport(); performActions(); serialCommands();serviceMessageOwner();
  serviceCaptureStorage();
  if(shutdownAfterMessages&&messageOwner==MessageOwner::Off){shutdownAfterMessages=false;callback(ui::Action::Shutdown,0,"");}
  serviceAlerts();
  if(quietActive) { delay(5); return; }
  // Always drain the debounce state, even when navigation is disabled in config.
  ui::navigation(hw::navigationButtons(),model);
  if(board::HAS_KEYBOARD) {
    input::KeyEvent key;
    for(unsigned count=0;count<8 && hw::pollKeyboard(key);++count) ui::keyboard(key,model);
  }
  if(stopping) {
    // Producer callbacks have stopped. Retry the stop marker until queue space exists.
    static bool endQueued=false;
    if(!endQueued) {
      drain();
      serviceDiscoverReport();
      const CaptureMode mode=captureMode.load();
      const uint32_t id=sessionId.load();
      // Records still waiting for the writer belong before the marker.
      endQueued=uxQueueMessagesWaiting(captureQueue)==0 && !discoverReportPending() && logSessionMarker(Kind::Stop,mode,id);
    }
    if(endQueued && loggerIdle()) {
      stopping=false; endQueued=false;
      if(!storageReady())captureStorageFailed=true;
      strlcpy(model.notice,captureStorageFailed?"Capture stopped: SD failed, log cut":"Session saved. Uploads run while idle.",sizeof(model.notice));
    }
  }
  static uint32_t lastBattery=0;
  if(!lastBattery || millis()-lastBattery>=5000) { model.battery=hw::batteryVolts(); lastBattery=millis(); }
  if(startAfterUpload && !uploaderBusy()) { startAfterUpload=false; requestSession(); }
  uploaderTick(messageOwner==MessageOwner::Off && ready && !capturing.load() && !stopping && loggerIdle() && !shutdownPending && !startAfterUpload,ui::allowsBackgroundUpload(),ui::allowsUploadJobPolling());
  refreshModel();
  if(!board::DISPLAY_SHARED_WITH_SD) ui::tick(model);
  else if(xSemaphoreTake(busMutex,0)==pdTRUE) { ui::tick(model); xSemaphoreGive(busMutex); }
  else ++counters.ui_skips;
  serviceShutdown();
  delay(5);
}
