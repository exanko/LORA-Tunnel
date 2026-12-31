#if defined(LORA_TUNNEL_CARDPUTER_ADV)
#include "ui.h"
#include "hardware.h"
#include "lora_profiles.h"
#include "ui_mesh_settings.h"
#include "ui_messages.h"
#include "battery_level.h"
#include "alert_catalog.h"
#include "version.h"
#include "credential_validation.h"
#include "cardputer_logo_pixels.h"
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
constexpr int WIDTH=240, HEIGHT=135;
constexpr uint16_t BG=0x0021, PANEL=0x2128, GREEN=0x77e0, CYAN=0x07ff;
constexpr uint16_t WHITE=0xef7d, MUTED=0x94b2, AMBER=0xfd20, RED=0xf9aa;
// One grid for every screen. Nothing else may draw on NOTICE_Y or the footer.
//   0-17 title, status icons, battery | 21 one context line | 32-107 content
//   110 notice, error or hint         | 121-134 keys
constexpr int INFO_Y=21, LIST_Y=32, ROW_STEP=15, ROW_HEIGHT=14, DETAIL_Y=97, NOTICE_Y=110;
constexpr size_t LINE=38; // Font0 characters between the margins
// Key glyphs drawn as pixels, so they do not depend on font control codes.
#define KEY_LEFT_RIGHT "\x11\x10"
#define KEY_UP_DOWN "\x1e\x1f"
#define KEY_SPACE "\x1c"
constexpr const char* fields[]={"WiGLE API name","WiGLE API token","WDGWars token",
  "Home Wi-Fi SSID","Home Wi-Fi password","Wardrift API token"};
constexpr const char* categories[]={"ALL","ALPR","FLOCK","BODYCAM","IBEACON","RING",
  "CAMERAS","DRONES","FIND MY","TRACKERS","GLASSES","ACOUSTIC","SERIAL","RADIO TOOLS","CUSTOM"};
enum class Page { Home, Drive, Recon, Detail, Settings, Credentials, Edit, Regions, Power, Uploads, MeshSettings, MeshChoice, Messages, AlertSounds, Capture, Neighbours };
ui::messages::State messageState;
bool messageEditor=false;
Page page=Page::Home, settingsParent=Page::Home;
ui::Handler handler=nullptr;
lgfx::LGFX_Sprite canvas;
void* pixels=nullptr;
ui::ConfigScratchGuard configScratchGuard=nullptr;
TaskHandle_t uiTask=nullptr;
void* scratchMemory=nullptr;
size_t scratchBytes=0;
bool buffered=false, dirty=true, splashShown=false, onboarded=false;
bool regionOnboarding=false;
uint32_t splashAt=0, paintedAt=0;
uint32_t inputAt=0, inputMaximum=0, latencySamples[64]{};
uint32_t latencyTotal=0;
unsigned latencyCount=0, latencyNext=0;
bool inputPending=false;
unsigned focus=0, tab=0, filter=0, selectedMatch=0, editField=0;
unsigned meshField=0, meshChoice=0;
int regionIndex=0;
char inputValue[128]{};
char editError[64]{};
size_t inputLength=0;
struct Detail { char title[48]{}, evidence[64]{}; uint8_t category=0, confidence=0; } detail;

lgfx::LovyanGFX& gfx() { return buffered?static_cast<lgfx::LovyanGFX&>(canvas):hw::display(); }
void emit(ui::Action action,int field=0,const char* value="") { if(handler) handler(action,field,value); }
void eraseInput() { volatile char* p=inputValue; for(size_t i=0;i<sizeof(inputValue);++i)p[i]=0; inputLength=0; }
void show(Page next) { page=next; focus=0; dirty=true; }
#if defined(LORA_TUNNEL_HOST_UI)
std::vector<std::string> hostTruncated; // Host checks reject cut-off fixed texts.
#endif
void label(const char* value,int x,int y,uint16_t color=WHITE,size_t limit=LINE,int scale=1) {
  char text[80]{};
  limit=std::min(limit,sizeof(text)-1);
  snprintf(text,sizeof(text),"%.*s",int(limit),value);
  if(limit>4 && strnlen(value,limit+1)>limit) { // Visible cut instead of a silent one.
    text[limit-1]=text[limit-2]='.';
#if defined(LORA_TUNNEL_HOST_UI)
    hostTruncated.push_back(value);
#endif
  }
  gfx().setTextSize(scale); gfx().setTextColor(color);
  gfx().setTextDatum(lgfx::textdatum_t::top_left); gfx().drawString(text,x,y);
}
void labelRight(const char* value,int right,int y,uint16_t color,size_t limit) {
  const int length=int(std::min(strnlen(value,limit+1),limit));
  label(value,right-length*6,y,color,limit);
}
// "name -53dBm x12": keep the signal and count in one right-hand column and
// shorten only the name. Other texts are drawn as they are.
void observation(const char* value,int x,int y,size_t limit,uint16_t ink,uint16_t valueInk) {
  const char* last=strrchr(value,' ');const char* split=last;
  while(split && split>value && *(split-1)!=' ')--split;
  if(!last || split<=value+1 || !strstr(split,"dBm")) {label(value,x,y,ink,limit);return;}
  const size_t tail=strlen(split), name=size_t(split-value-1);
  if(tail+4>limit) {label(value,x,y,ink,limit);return;}
  char text[48];snprintf(text,sizeof(text),"%.*s",int(std::min(name,sizeof(text)-1)),value);
  label(text,x,y,ink,limit-tail-1);
  labelRight(split,x+int(limit)*6,y,valueInk,tail);
}
void rowBox(int y,bool selected) {
  gfx().fillRoundRect(3,y,231,ROW_HEIGHT,2,selected?GREEN:PANEL);
  if(selected)label(">",6,y+3,BG,1);
}
void row(int y,const char* text,bool selected,uint16_t ink=WHITE) {
  rowBox(y,selected);label(text,16,y+3,selected?BG:ink,36);
}
// Position in a list longer than the screen.
void scrollbar(unsigned start,unsigned visible,unsigned count) {
  if(count<=visible)return;
  const int height=int(visible)*ROW_STEP-1;
  const int size=std::max(6,int(height*visible/count));
  const int top=int((height-size)*start/std::max(1U,((count-1)/visible)*visible));
  gfx().fillRect(236,LIST_Y,2,height,PANEL);
  gfx().fillRect(236,LIST_Y+top,2,size,CYAN);
}
void bitmap(int x,int y,const uint16_t* rows,unsigned height,unsigned width,uint16_t color) {
  for(unsigned line=0;line<height;++line)for(unsigned start=0;start<width;) {
    unsigned end=start;
    while(end<width && (rows[line]&(1U<<(width-1-end))))++end;
    if(end>start)gfx().fillRect(x+int(start),y+int(line),int(end-start),1,color);
    start=end+1;
  }
}
int keyGlyph(char code,int x,int y,uint16_t color) {
  static constexpr uint16_t left[]={0x02,0x06,0x0e,0x1e,0x0e,0x06,0x02};
  static constexpr uint16_t right[]={0x10,0x18,0x1c,0x1e,0x1c,0x18,0x10};
  static constexpr uint16_t up[]={0x00,0x04,0x04,0x0e,0x0e,0x1f,0x00};
  static constexpr uint16_t down[]={0x00,0x1f,0x0e,0x0e,0x04,0x04,0x00};
  static constexpr uint16_t space[]={0x00,0x00,0x00,0x81,0x81,0xff,0x00};
  if(code==0x1c) {bitmap(x,y,space,7,8,color);return x+9;}
  bitmap(x,y,code==0x11?left:code==0x10?right:code==0x1e?up:down,7,5,color);
  return x+6;
}
// Keys separated by two spaces; the first word of each is the key itself.
void footer(const char* keys) {
  gfx().fillRect(0,121,WIDTH,14,PANEL);
  int x=3;const char* p=keys;
  while(*p) {
    const char* end=strstr(p,"  ");if(!end)end=p+strlen(p);
    const char* space=p;while(space<end && *space!=' ')++space;
    if(uint8_t(*p)<32)for(;p<space;++p)x=keyGlyph(*p,x,124,CYAN);
    else {
      char name[12];snprintf(name,sizeof(name),"%.*s",int(space-p),p);
      label(name,x,124,CYAN);x+=int(space-p)*6;
    }
    if(space<end) {
      char action[24];snprintf(action,sizeof(action),"%.*s",int(end-space-1),space+1);
      label(action,x+6,124,WHITE,sizeof(action)-1);x+=int(end-space)*6;
    }
    p=end;while(*p==' ') {++p;x+=6;}
  }
}
// The only text allowed on NOTICE_Y: a notice first, otherwise a quiet hint.
void noticeLine(const char* notice,const char* hint="",uint16_t hintInk=MUTED) {
  if(notice[0])label(notice,4,NOTICE_Y,AMBER,39);
  else if(hint[0])label(hint,4,NOTICE_Y,hintInk,39);
}
// Draw flash pixels in same-color horizontal runs. The canvas stays 32400
// bytes; no decompressor, image sprite, or temporary image allocation is used.
void logo(int x,int y,unsigned width,unsigned height,const uint16_t* data) {
  for(unsigned row=0;row<height;++row) {
    for(unsigned start=0;start<width;) {
      const uint16_t color=data[row*width+start];
      unsigned end=start+1;
      while(end<width && data[row*width+end]==color)++end;
      gfx().drawFastHLine(x+int(start),y+int(row),int(end-start),color);
      start=end;
    }
  }
}
void batteryIndicator(int percent) {
  ui::drawBatteryIndicator(gfx(),WIDTH-4,4,percent,BG,MUTED,CYAN,AMBER);
}
void header(const char* title) {
  gfx().fillScreen(BG);
  label("LORA TUNNEL",4,5,GREEN,11);
  label(title,76,5,CYAN,11);
  gfx().drawFastHLine(3,17,234,GREEN);
}
// Green = working, yellow = in between, red = not working. The recording icon
// also changes shape, so it does not rely on color alone.
enum class Light : uint8_t { Bad, Between, Good };
struct Lights { Light sd, gps, recording; };
Lights lights(const ui::Model& m) {
  return {!m.sd?Light::Bad:m.storage_trouble?Light::Between:Light::Good,
          m.gps?Light::Good:m.gps_data?Light::Between:Light::Bad,
          m.saving?Light::Between:m.running?Light::Good:Light::Bad};
}
void statusIcons(const Lights& state) {
  static constexpr uint16_t card[]={0x0fc,0x1fe,0x356,0x356,0x3fe,0x3fe,0x3fe,0x3fe,0x3fe,0x3fe};
  static constexpr uint16_t pin[]={0x078,0x0fc,0x1ce,0x186,0x186,0x1ce,0x0fc,0x078,0x030,0x030};
  static constexpr uint16_t play[]={0x0c0,0x0f0,0x0fc,0x0ff,0x0ff,0x0fc,0x0f0,0x0c0,0x000,0x000};
  static constexpr uint16_t pause[]={0x1ce,0x1ce,0x1ce,0x1ce,0x1ce,0x1ce,0x1ce,0x1ce,0x000,0x000};
  static constexpr uint16_t stop[]={0x1fe,0x1fe,0x1fe,0x1fe,0x1fe,0x1fe,0x1fe,0x1fe,0x000,0x000};
  const auto ink=[](Light light) {return light==Light::Good?GREEN:light==Light::Between?AMBER:RED;};
  gfx().fillRect(143,3,38,12,BG);
  bitmap(143,4,card,10,10,ink(state.sd));
  bitmap(155,4,pin,10,10,ink(state.gps));
  bitmap(168,5,state.recording==Light::Good?play:state.recording==Light::Between?pause:stop,10,10,ink(state.recording));
}
unsigned matches(const ui::Model& m,uint8_t indices[8]) {
  unsigned count=0;
  for(uint8_t i=0;i<8;++i) if(m.recon_recent[i][0] && m.recon_categories[i]>0 &&
      m.recon_categories[i]<15 && (!filter || filter==m.recon_categories[i])) indices[count++]=i;
  return count;
}
void openMode(bool recon,const ui::Model& m) {
  if(m.recon!=recon) emit(ui::Action::ToggleMode,recon?1:0);
  show(recon?Page::Recon:Page::Drive);
}
void openSettings() { settingsParent=page; show(Page::Settings); }
void openRegions(const ui::Model& m,bool first) {
  regionOnboarding=first; regionIndex=0;
  for(size_t i=0;i<tunnel::lora_profiles::profileCount;++i)
    if(!strcmp(m.region,tunnel::lora_profiles::profiles[i].code)) regionIndex=int(i);
  show(Page::Regions);
}
void back(const ui::Model& m) {
  if(page==Page::Messages) {if(ui::messages::back(messageState,handler)==ui::messages::Result::Exit)show(Page::Home);else show(Page::Messages);return;}
  if(page==Page::MeshChoice) { show(Page::MeshSettings);focus=meshField;return; }
  if(page==Page::MeshSettings) { show(Page::Settings);focus=6;return; }
  if(page==Page::AlertSounds) { show(Page::Settings);focus=7;return; }
  if(page==Page::Capture) { show(Page::Settings);focus=9;return; }
  if(page==Page::Power) { show(Page::Settings); return; }
  if(page==Page::Edit) { eraseInput(); show(messageEditor?Page::Messages:Page::Credentials);messageEditor=false;return; }
  if(page==Page::Credentials || page==Page::Uploads) { show(Page::Settings); return; }
  if(page==Page::Regions) {
    if(regionOnboarding && !m.running) emit(ui::Action::SaveRegion,0,"UNSET");
    show(regionOnboarding?Page::Home:Page::Settings); return;
  }
  if(page==Page::Settings) { show(settingsParent); return; }
  if(page==Page::Detail) { show(Page::Recon); return; }
  if(page==Page::Neighbours) { show(Page::Drive); return; }
  show(Page::Home);
}
unsigned menuCount(const ui::Model& m) {
  if(page==Page::Messages)return ui::messages::count(messageState,m)+(ui::messages::feed(messageState.screen)?3:0);
  if(page==Page::Home)return 4;
  if(page==Page::Settings)return 10;
  if(page==Page::Capture)return 1+tunnel::SOURCE_COUNT*tunnel::CAPTURE_MODES;
  if(page==Page::AlertSounds)return tunnel::alerts::galleryCount;
  if(page==Page::MeshSettings)return ui::mesh_settings::FieldCount;
  if(page==Page::Credentials)return sizeof(fields)/sizeof(fields[0]);
  if(page==Page::Uploads)return 7;
  if(page==Page::Power)return 2;
  return 0;
}
void switchCaptureMode(const ui::Model& m) {
  auto setup=m.capture;setup.mode=std::uint8_t((setup.mode+1)%tunnel::CAPTURE_MODES);
  while(!setup.records(tab))tab=(tab+1)%3; // Open a tab the new mode records.
  emit(ui::Action::SaveCapture,tunnel::packCapture(setup));
}
void select(const ui::Model& m) {
  if(page==Page::Home) {
    if(focus<2)openMode(focus==1,m);else if(focus==2)openSettings();else {ui::messages::open(messageState,m);show(Page::Messages);}
  } else if(page==Page::Messages) {
    const bool feed=ui::messages::feed(messageState.screen);
    const auto result=feed && focus<3?ui::messages::feedAction(messageState,focus,m):
        ui::messages::choose(messageState,feed?focus-3:focus,m,handler);
    if(result==ui::messages::Result::Exit)show(Page::Home);
    else if(result==ui::messages::Result::Edit) {messageEditor=true;eraseInput();editError[0]=0;show(Page::Edit);}
    else show(Page::Messages);
  } else if(page==Page::Settings) {
    if(focus==0)openRegions(m,false);
    else if(focus==1)show(Page::Credentials);
    else if(focus==2)show(Page::Uploads);
    else if(focus==3)emit(ui::Action::ToggleAlerts,m.recon_alerts?0:1);
    else if(focus==4)emit(ui::Action::RetryStorage);
    else if(focus==5)show(Page::Power);
    else if(focus==6)show(Page::MeshSettings);
    else if(focus==7)show(Page::AlertSounds);
    else if(focus==8)emit(ui::Action::SaveAutostart,m.autostart?0:1);
    else show(Page::Capture);
  } else if(page==Page::Capture) {
    if(!focus)switchCaptureMode(m);
    else {
      auto setup=m.capture;setup.sources[(focus-1)/int(tunnel::SOURCE_COUNT)]^=std::uint8_t(1U<<((focus-1)%int(tunnel::SOURCE_COUNT)));
      emit(ui::Action::SaveCapture,tunnel::packCapture(setup));
    }
  } else if(page==Page::AlertSounds) {
    emit(ui::Action::PreviewTone,int(focus));
  } else if(page==Page::MeshSettings) {
    meshField=focus;meshChoice=ui::mesh_settings::selected(meshField,m);show(Page::MeshChoice);
  } else if(page==Page::MeshChoice) {
    if(ui::mesh_settings::save(meshField,meshChoice,m,handler)) {show(Page::MeshSettings);focus=meshField;}
  } else if(page==Page::Credentials) {
    messageEditor=false;editField=focus; eraseInput(); editError[0]=0; show(Page::Edit);
  } else if(page==Page::Edit) {
    if(messageEditor) {
      if(ui::messages::submit(messageState,inputValue,m,handler)) {eraseInput();messageEditor=false;show(Page::Messages);}
      return;
    }
    if(!tunnel::validCredential(int(editField),inputValue)) {
      const char* error=editField==3?"SSID: at most 32 bytes":editField==4?"Password: 8-63 chars, 64 hex, or blank":editField==0?"API name: no colon or control chars":"Use printable text, at most 127 bytes";
      snprintf(editError,sizeof(editError),"%s",error);return;
    }
    emit(ui::Action::SaveCredential,int(editField),inputValue); eraseInput(); show(Page::Credentials);
  } else if(page==Page::Regions) {
    const auto& profile=tunnel::lora_profiles::profiles[regionIndex];
    if(!m.running && tunnel::lora_profiles::selectable(profile)) {
      emit(ui::Action::SaveRegion,0,profile.code); show(regionOnboarding?Page::Home:Page::Settings);
    }
  } else if(page==Page::Power) {
    if(focus==0)show(Page::Settings); else emit(ui::Action::Shutdown);
  } else if(page==Page::Uploads) {
    const bool enabled[]={m.auto_wigle,m.auto_wardrift,m.auto_wdgwars};
    if(focus<3)emit(ui::Action::ToggleAutoUpload,int(focus),enabled[focus]?"0":"1");
    else if(focus==6)emit(ui::Action::CancelUpload);
    else if(!m.running && !m.upload_busy)emit(ui::Action::UploadNow,int(focus-3));
  } else if(page==Page::Drive) {
    if(!m.recon)emit(ui::Action::ToggleSession);
  } else if(page==Page::Recon) {
    uint8_t indices[8]; const unsigned count=matches(m,indices);
    if(count) {
      selectedMatch=std::min(selectedMatch,count-1); const uint8_t i=indices[selectedMatch];
      memcpy(detail.title,m.recon_recent[i],sizeof(detail.title)); detail.title[sizeof(detail.title)-1]=0;
      memcpy(detail.evidence,m.recon_evidence[i],sizeof(detail.evidence)); detail.evidence[sizeof(detail.evidence)-1]=0;
      detail.category=m.recon_categories[i]; detail.confidence=m.recon_confidence[i]; show(Page::Detail);
    }
  } else if(page==Page::Detail)show(Page::Recon);
}
void move(int delta,const ui::Model& m) {
  if(page==Page::MeshChoice) {
    const int count=int(ui::mesh_settings::count(meshField,m));
    if(count)meshChoice=meshField==ui::mesh_settings::Slot?
      unsigned(std::max(0,std::min(count-1,int(meshChoice)+delta))):
      unsigned((int(meshChoice)+count+delta)%count);
  } else if(page==Page::Regions) {
    const int count=int(tunnel::lora_profiles::profileCount);
    regionIndex=(regionIndex+delta+count)%count;
  } else if(page==Page::Recon) {
    uint8_t indices[8]; const unsigned count=matches(m,indices);
    if(count)selectedMatch=(selectedMatch+count+delta)%count;
  } else if(page==Page::Drive) {
    tab=(tab+3+(delta<0?2:1))%3;
  } else {
    const unsigned count=menuCount(m); if(count)focus=(focus+count+delta)%count;
  }
}
void drawMenu(const char* const* names,unsigned count,unsigned visible=5) {
  const unsigned start=(focus/visible)*visible;
  scrollbar(start,visible,count);
  for(unsigned i=0;i<visible && start+i<count;++i)row(LIST_Y+int(i)*ROW_STEP,names[start+i],focus==start+i);
}
void wrapped(const char* text,int y,size_t capacity,uint16_t color) {
  const size_t length=strnlen(text,capacity);
  for(size_t offset=0;offset<length;offset+=LINE) {
    char part[LINE+1];snprintf(part,sizeof(part),"%.*s",int(std::min(LINE,length-offset)),text+offset);
    label(part,5,y+int(offset/LINE)*10,color);
  }
}
const char* messageTitle(ui::messages::Screen screen) { // At most 11 characters fit.
  using ui::messages::Screen;
  switch(screen) {
    case Screen::Chat:return "CHANNEL";
    case Screen::Directs:return "DIRECT MSG";
    case Screen::Thread:return "PRIVATE";
    case Screen::Menu:return "OPTIONS";
    default:return ui::messages::title(messageState);
  }
}
void drawMessages(const ui::Model& m) {
  using ui::messages::Screen;
  auto& s=messageState;ui::messages::refreshRecord(s,m);
  header(messageTitle(s.screen));
  char text[80];
  const char* problem=s.error[0]?s.error:m.notice;
  if(ui::messages::feed(s.screen)) {
    const unsigned count=ui::messages::count(s,m);
    focus=std::min(focus,count+2);
    snprintf(text,sizeof(text),"%s / %.19s",ui::messages::protocolName(m.messages.protocol),
             s.screen==Screen::Thread?s.record.name:m.messages.channel);
    label(text,4,INFO_Y,CYAN);
    const unsigned start=focus<3?0:(focus-3)/3*3;
    scrollbar(start,3,count);
    for(unsigned i=0;i<3 && start+i<count;++i) {
      ui::messages::row(s,start+i,m,text,sizeof(text));row(LIST_Y+int(i)*ROW_STEP,text,focus==3+start+i);
    }
    if(!count)label(s.screen==Screen::Directs?"No DMs yet. Choose New DM.":"Listening for messages...",4,LIST_Y+4,MUTED);
    snprintf(text,sizeof(text),"DMs (%u)",ui::messages::dmCount(m));
    const char* actions[]={s.screen==Screen::Thread?"Reply":s.screen==Screen::Directs?"New DM":"Write",s.screen==Screen::Chat?text:"Channel","Options"};
    for(unsigned i=0;i<3;++i) {
      const int x=3+int(i)*79;
      gfx().fillRoundRect(x,79,73,ROW_HEIGHT,3,focus==i?GREEN:PANEL);
      label(actions[i],x+4,82,focus==i?BG:WHITE,11);
    }
    label(m.profile,4,DETAIL_Y,MUTED);
    noticeLine(problem,m.messages.status);
    footer(s.screen==Screen::Chat?"W Write  D DMs  O Options  Esc Home":
           s.screen==Screen::Directs?"W New DM  D Channel  O Options":"W Reply  D Channel  O Options");return;
  }
  if(s.screen==Screen::Identity) {
    label(m.messages.name,4,INFO_Y,GREEN);label(m.messages.channel,4,LIST_Y+2,CYAN);
    label(m.profile,4,LIST_Y+13,WHITE);
    wrapped(m.messages.identity,LIST_Y+28,sizeof(m.messages.identity),MUTED);
    noticeLine(m.messages.identity_ready?"":"Identity unavailable / TX disabled","Compare identity before private chat",GREEN);
    footer("Esc Back");return;
  }
  if(s.screen==Screen::Detail) {
    snprintf(text,sizeof(text),"%s / %s",s.record.name[0]?s.record.name:"Channel",s.record.direct?"PRIVATE":"CHANNEL");
    label(text,4,INFO_Y,CYAN);
    label(tunnel::messaging::deliveryName(s.record.delivery),4,LIST_Y+1,s.record.delivery==tunnel::messaging::Delivery::Delivered?GREEN:AMBER);
    wrapped(s.record.text,LIST_Y+16,sizeof(s.record.text),WHITE);
    label(s.record.authenticated?"Authenticated message":"Sender identity not authenticated",4,DETAIL_Y,s.record.authenticated?GREEN:AMBER);
    noticeLine(s.error);
    footer("Enter Reply  Esc Back");return;
  }
  if(s.screen==Screen::Contact || s.screen==Screen::Trust) {
    snprintf(text,sizeof(text),"%.26s !%08lX",s.contact.name,(unsigned long)s.contact.node);
    label(text,4,INFO_Y,CYAN);
    char key[65],half[33];ui::messages::fingerprint(s.contact,key);
    snprintf(half,sizeof(half),"%.32s",key);label(half,4,LIST_Y+1,MUTED);label(key+std::min(strlen(key),size_t{32}),4,LIST_Y+11,MUTED);
    const unsigned count=ui::messages::count(s,m);focus=std::min(focus,count-1);
    for(unsigned i=0;i<count;++i) {ui::messages::row(s,i,m,text,sizeof(text));row(LIST_Y+25+int(i)*ROW_STEP,text,focus==i);}
    noticeLine(s.error[0]?s.error:s.contact.key_changed?"KEY CHANGED - verify again":"",
               s.contact.trusted?"Trusted public key":"Compare key with owner before trust",GREEN);
    footer(KEY_UP_DOWN " Choose  Enter Confirm  Esc Back");
    return;
  }
  if(s.screen==Screen::TxConfirm) {
    label("Send only on the selected mesh.",4,INFO_Y,WHITE);
    label("TX starts OFF for each session.",4,LIST_Y+1,MUTED);
    label(m.profile,4,LIST_Y+12,CYAN);
    for(unsigned i=0;i<2;++i) {ui::messages::row(s,i,m,text,sizeof(text));row(LIST_Y+2*ROW_STEP+int(i)*ROW_STEP,text,focus==i,i?AMBER:WHITE);}
    noticeLine(problem);
    footer(KEY_UP_DOWN " Choose  Enter Apply  Esc Back");return;
  }
  if(s.screen==Screen::Mode)label(m.running?"Stop + save capture before messaging":"One radio / choose one protocol",4,INFO_Y,m.running?AMBER:MUTED);
  else {snprintf(text,sizeof(text),"%s / %s / TX %s",ui::messages::protocolName(m.messages.protocol),m.messages.active?"ACTIVE":"STOPPED",m.messages.tx_enabled?"ON":"OFF");label(text,4,INFO_Y,m.messages.tx_enabled?AMBER:CYAN);}
  const unsigned count=ui::messages::count(s,m);if(count)focus=std::min(focus,count-1);
  const unsigned start=focus/4*4;
  scrollbar(start,4,count);
  for(unsigned i=0;i<4 && start+i<count;++i) {ui::messages::row(s,start+i,m,text,sizeof(text));row(LIST_Y+int(i)*ROW_STEP,text,focus==start+i);}
  if(!count)label(s.screen==Screen::Mode?"Saving capture...":s.screen==Screen::Contacts?"No contacts / wait for announcements":"No messages yet",4,LIST_Y+4,MUTED);
  if(s.screen==Screen::Settings)label("Keys: blank resets to public default",4,DETAIL_Y,MUTED);
  else if(s.screen==Screen::Menu)label(m.profile,4,DETAIL_Y,MUTED);
  else label(m.messages.status,4,DETAIL_Y,MUTED);
  noticeLine(problem,s.screen==Screen::Settings||s.screen==Screen::Menu?m.messages.status:"");
  footer(s.screen==Screen::Mode?KEY_UP_DOWN " Choose  Enter Open  Esc Stop/Home":KEY_UP_DOWN " Choose  Enter Open  Esc Back");
}
void drawTabs(const ui::Model& m) {
  const uint32_t totals[]={m.wifi,m.ble,m.lora};
  for(unsigned i=0;i<3;++i) {
    const bool on=m.capture.records(i);
    char text[20];
    if(on)snprintf(text,sizeof(text),"%s %lu",tunnel::sourceNames[i],(unsigned long)totals[i]);
    else snprintf(text,sizeof(text),"%s off",tunnel::sourceNames[i]);
    const int x=3+int(i)*79;
    gfx().fillRoundRect(x,20,76,13,2,tab==i?CYAN:PANEL);
    label(text,x+4,23,tab==i?BG:on?WHITE:MUTED,12);
  }
}
void drawDrive(const ui::Model& m) {
  char text[80];
  const bool still=m.capture.mode==tunnel::CAPTURE_STATIC, on=m.capture.records(tab);
  header(still?"STATIC":"DRIVE"); drawTabs(m);
  if(on)for(int i=0;i<4;++i)observation(m.recent[tab][i],4,37+i*10,LINE,WHITE,CYAN);
  if(!on || !m.recent[tab][0][0])label(!on?"Not recorded in this mode (S Setup)":tab==2&&!m.lora_ready?"LoRa off: check region / Cap":"No observations yet",4,47,MUTED);
  gfx().drawFastHLine(3,78,234,PANEL);
  // Mesh nodes on the LoRa tab or without Wi-Fi, otherwise distinct networks.
  const bool nodes=tab==2 || !m.capture.records(0);
  if(m.saving || m.messages.active)snprintf(text,sizeof(text),"%s",m.phase);
  else snprintf(text,sizeof(text),"%lu:%02lu  %s %lu",(unsigned long)(m.elapsed_s/3600),(unsigned long)(m.elapsed_s/60%60),
                nodes?"nodes":"nets",(unsigned long)(nodes?m.nodes:m.networks));
  label(text,4,82,GREEN,18);
  // Shown only once this session actually lost something or saw an error.
  text[0]=0;
  if(m.drops)snprintf(text,sizeof(text),"Drop %lu%s",(unsigned long)m.drops,m.errors?"  ":"");
  if(m.errors)snprintf(text+strlen(text),sizeof(text)-strlen(text),"Err %lu",(unsigned long)m.errors);
  if(text[0])labelRight(text,234,82,AMBER,20);
  if(tab==2) {
    label(m.profile[0]?m.profile:"Choose LoRa region",4,91,MUTED);
    const auto* latest=ui::messages::latestChannel(m);
    if(latest)snprintf(text,sizeof(text),"%.12s: %.24s",latest->outgoing?"You":latest->name,latest->text);
    else snprintf(text,sizeof(text),"%s",m.messages.active?"Chat listening / waiting for text":m.last_channel_text[0]?m.last_channel_text:m.lora_detail);
    label(text,4,100,CYAN);
  } else {
    label(m.gps_detail,4,91,MUTED);
    snprintf(text,sizeof(text),"UTC %.10s %.8s",m.utc,m.utc[0]?m.utc+11:"");
    label(m.utc[0]?text:"Waiting for GNSS time",4,100,MUTED);
  }
  const bool noReceiver=(m.capture.active()&tunnel::SOURCE_WIFI5) && m.wifi5!=tunnel::C5State::Ready && !m.messages.active && !m.saving;
  if(noReceiver && !m.notice[0]) noticeLine(m.running?"Recording; no 5 GHz receiver":"No 5 GHz receiver on Grove");
  else noticeLine(m.notice,m.messages.active?"Chat is running; Space stops it":m.saving?"Saving session to SD":
             m.running?still?"Recording to SD / Static mode":"Recording to SD":
             still?"Not recording; P switches to Drive":"Not recording; P switches to Static",m.running?GREEN:MUTED);
  footer(m.running&&m.discover_available&&!m.messages.active?KEY_SPACE " Stop  " KEY_LEFT_RIGHT " Tabs  N Neighbors  S Setup":
         m.messages.active||m.running?KEY_SPACE " Stop  " KEY_LEFT_RIGHT " Tabs  C Chat  S Setup":
                                      KEY_SPACE " Start  " KEY_LEFT_RIGHT " Tabs  P Mode  S Setup");
}
void drawNeighbours(const ui::Model& m) {
  using tunnel::discover::State;
  const State state=m.discover_state;
  char text[80];
  header("NEIGHBORS");
  const bool done=state==State::Done;
  if(state==State::Waiting || state==State::Checking)snprintf(text,sizeof(text),"Waiting for a quiet channel...");
  else if(state==State::Sending)snprintf(text,sizeof(text),"Asking repeaters in range...");
  else if(state==State::Listening)snprintf(text,sizeof(text),"Listening %u s / %u answered",m.discover_left_s,m.discover_count);
  else if(done && m.discover_count)snprintf(text,sizeof(text),"Finished / %u answered",m.discover_count);
  else snprintf(text,sizeof(text),"%s",done?"No repeater answered":state==State::Failed?"Not sent, channel busy or stopped":"Not started");
  label(text,4,INFO_Y,state==State::Failed||(done&&!m.discover_count)?AMBER:CYAN);
  for(unsigned i=0;i<m.discover_shown;++i) {
    const auto& node=m.neighbours[i];const int y=LIST_Y+1+int(i)*10;
    label(node.name,4,y,WHITE,20);
    snprintf(text,sizeof(text),"%ddBm",int(node.rssi));labelRight(text,172,y,CYAN,8);
    snprintf(text,sizeof(text),"%.1fdB",node.snr_x4/4.0);labelRight(text,234,y,GREEN,8);
  }
  if(m.discover_shown) {labelRight("I hear",172,102,MUTED,8);labelRight("Hears me",234,102,MUTED,8);}
  else if(done)label("Silence does not prove no coverage.",4,LIST_Y+4,MUTED);
  if(m.discover_pause_s && !tunnel::discover::active(state))snprintf(text,sizeof(text),"Next search in %u s",m.discover_pause_s);
  else snprintf(text,sizeof(text),"%s",tunnel::discover::active(state)?"Recording continues":m.discover_available?"N searches again":"Start recording to search");
  noticeLine(m.notice,text);
  footer("N Search  Esc Back");
}
void drawRecon(const ui::Model& m) {
  char text[80];
  header("RECON");
  int x=keyGlyph(0x11,4,INFO_Y,CYAN);
  label(categories[filter],x+3,INFO_Y,CYAN,11);x+=6+int(strlen(categories[filter]))*6;
  keyGlyph(0x10,x,INFO_Y,CYAN);
  snprintf(text,sizeof(text),"%lu matches",(unsigned long)m.recon_total);label(text,x+14,INFO_Y,WHITE,16);
  labelRight(m.recon_alerts?"SOUND ON":"MUTED",236,INFO_Y,m.recon_alerts?GREEN:MUTED,8);
  uint8_t indices[8]; const unsigned count=matches(m,indices);
  if(count) {
    selectedMatch=std::min(selectedMatch,count-1); const unsigned start=selectedMatch/5*5;
    scrollbar(start,5,count);
    for(unsigned i=0;i<5 && start+i<count;++i) {
      const bool selected=selectedMatch==start+i;const int y=LIST_Y+int(i)*ROW_STEP;
      rowBox(y,selected);observation(m.recon_recent[indices[start+i]],16,y+3,36,selected?BG:WHITE,selected?BG:CYAN);
    }
  } else {label("No matches in recent window",4,47,MUTED); label("A match is evidence, not identity.",4,59,MUTED);}
  noticeLine(m.notice,count?"Enter shows the evidence":m.saving?"Saving session to SD":
             m.running?"Recording to SD":"Not recording; Space starts",m.running&&!count?GREEN:MUTED);
  footer(m.messages.active||m.running?KEY_SPACE " Stop  " KEY_LEFT_RIGHT " Filter  M Mute  S Setup":
                                      KEY_SPACE " Start  " KEY_LEFT_RIGHT " Filter  M Mute  S Setup");
}
void render(const ui::Model& m) {
  char text[80];
  if(page==Page::Messages) {drawMessages(m);return;}
  if(m.shutting_down || page==Page::Power) {
    header("POWER");
    label(m.shutting_down?"Saving session before sleep...":"Stop capture, save, then sleep?",4,INFO_Y,AMBER);
    if(m.shutting_down)label("Please wait for SD writes.",4,LIST_Y+4,WHITE);
    else { row(LIST_Y,"CANCEL",focus==0); row(LIST_Y+ROW_STEP,"SAVE + SLEEP",focus==1,AMBER); }
    label("G0 wakes. Save before using switch.",4,DETAIL_Y,MUTED);
    noticeLine(m.shutdown_error);
    footer(m.shutting_down?"Saving...":KEY_UP_DOWN " Choose  Enter OK  Esc Cancel"); return;
  }
  if(page==Page::Home) {
    header("HOME"); label(m.gps_detail,4,INFO_Y,MUTED);
    const char* names[]={"WARDRIVER / Wi-Fi + BLE + LoRa","RECON / indicators + evidence","SETTINGS / device + uploads","MESSAGES / Meshtastic + MeshCore"};
    drawMenu(names,4);
    noticeLine(m.notice);
    footer("W Drive  R Recon  S Setup  C Chat");
  } else if(page==Page::Drive) {
    drawDrive(m);
  } else if(page==Page::Neighbours) {
    drawNeighbours(m);
  } else if(page==Page::Recon) {
    drawRecon(m);
  } else if(page==Page::Detail) {
    header("EVIDENCE");
    snprintf(text,sizeof(text),"%s / %s",categories[std::min(unsigned(detail.category),14U)],detail.confidence>=3?"STRONG SIGNATURE":detail.confidence==2?"MEDIUM EVIDENCE":"WEAK INDICATOR");
    label(text,4,INFO_Y,CYAN); wrapped(detail.title,LIST_Y+4,sizeof(detail.title),WHITE);
    wrapped(detail.evidence[0]?detail.evidence:"No further evidence reported",LIST_Y+30,sizeof(detail.evidence),WHITE);
    noticeLine("","Evidence does not confirm identity."); footer("Enter Matches  Esc Back");
  } else if(page==Page::Settings) {
    header("SETTINGS");
    if(std::isfinite(m.battery) && m.battery>0)snprintf(text,sizeof(text),"Version %s / battery %.2f V",TUNNEL_VERSION,m.battery);
    else snprintf(text,sizeof(text),"Version %s / battery unknown",TUNNEL_VERSION);
    label(text,4,INFO_Y,MUTED);
    char alert[40];snprintf(alert,sizeof(alert),"Alert sound: %s",m.recon_alerts?"ON":"OFF");
    char autostart[40];snprintf(autostart,sizeof(autostart),"Autostart wardriving: %s",m.autostart?"ON":"OFF");
    const char* names[]={"LoRa region","Connection keys", "Automatic uploads",alert,"Retry SD card","Power / save + sleep","Mesh radio / decode settings","Alert sounds",autostart,"Capture modes / what to record"};
    drawMenu(names,10); noticeLine(m.notice); footer(KEY_UP_DOWN " Choose  Enter Open  Esc Back");
  } else if(page==Page::Capture) {
    header("CAPTURE");
    char status[40];
    if(!(m.capture.active()&tunnel::SOURCE_WIFI5))snprintf(status,sizeof(status),"What each mode records");
    else if(m.wifi5==tunnel::C5State::Ready)snprintf(status,sizeof(status),"5 GHz receiver OK / v%s",m.wifi5_version);
    else snprintf(status,sizeof(status),"%s",m.wifi5==tunnel::C5State::Incompatible?"5 GHz receiver: update its firmware":"5 GHz receiver not found (Grove)");
    label(status,4,INFO_Y,m.capture.active()&tunnel::SOURCE_WIFI5&&m.wifi5!=tunnel::C5State::Ready?AMBER:CYAN);
    char lines[1+tunnel::SOURCE_COUNT*tunnel::CAPTURE_MODES][32];const char* names[1+tunnel::SOURCE_COUNT*tunnel::CAPTURE_MODES];
    snprintf(lines[0],sizeof(lines[0]),"Active mode: %s",tunnel::captureModeNames[m.capture.mode]);names[0]=lines[0];
    for(unsigned i=0;i<tunnel::SOURCE_COUNT*tunnel::CAPTURE_MODES;++i) {
      snprintf(lines[i+1],sizeof(lines[0]),"%s / %s: %s",tunnel::captureModeNames[i/tunnel::SOURCE_COUNT],tunnel::sourceNames[i%tunnel::SOURCE_COUNT],
               m.capture.sources[i/tunnel::SOURCE_COUNT]&(1U<<(i%tunnel::SOURCE_COUNT))?"ON":"OFF");names[i+1]=lines[i+1];
    }
    drawMenu(names,1+tunnel::SOURCE_COUNT*tunnel::CAPTURE_MODES);
    noticeLine(m.notice,"Autostart always uses Drive");
    footer(KEY_UP_DOWN " Choose  Enter Change  Esc Back");
  } else if(page==Page::AlertSounds) {
    header("SOUNDS");label("Choose a sound to preview",4,INFO_Y,CYAN);
    drawMenu(tunnel::alerts::galleryNames,tunnel::alerts::galleryCount);
    noticeLine(m.notice);
    footer(KEY_UP_DOWN " Choose  Enter Play  Esc Back");
  } else if(page==Page::MeshSettings) {
    header("MESH RADIO");
    label(m.profile[0]?m.profile:"Choose a region in Settings",4,INFO_Y,CYAN);
    char names[ui::mesh_settings::FieldCount][48];const char* rows[ui::mesh_settings::FieldCount];
    for(unsigned i=0;i<ui::mesh_settings::FieldCount;++i) {ui::mesh_settings::summary(i,m,names[i],sizeof(names[i]));rows[i]=names[i];}
    drawMenu(rows,ui::mesh_settings::FieldCount,4);
    label(m.lora_mode==2?"One radio alternates; packets may miss":"Match the local mesh preset and slot",4,DETAIL_Y,MUTED);
    const char* blocked=ui::mesh_settings::blockedReason(m);
    noticeLine(blocked[0]?blocked:m.notice,"Advanced channel keys: SD config.json");
    footer(KEY_UP_DOWN " Choose  Enter Edit  Esc Back");
  } else if(page==Page::MeshChoice) {
    header("MESH EDIT");label(ui::mesh_settings::fieldTitles[meshField],4,INFO_Y,CYAN,30);
    const auto choice=ui::mesh_settings::option(meshField,meshChoice,m);
    const bool slot=meshField==ui::mesh_settings::Slot;
    if(slot) {
      row(LIST_Y,choice.label,true,choice.available?WHITE:MUTED);
      snprintf(text,sizeof(text),"AUTO or 1-%u; occupied band checked",unsigned(m.meshtastic_slots));
      label(m.meshtastic_slots?text:"Custom SD preset: choose named preset",4,LIST_Y+20,MUTED);
    } else {
      const unsigned start=meshChoice/4*4,count=ui::mesh_settings::count(meshField,m);
      snprintf(text,sizeof(text),"%u/%u",meshChoice+1,count);labelRight(text,234,INFO_Y,MUTED,7);
      scrollbar(start,4,count);
      for(unsigned i=0;i<4 && start+i<count;++i) {
        const auto candidate=ui::mesh_settings::option(meshField,start+i,m);
        snprintf(text,sizeof(text),"%s%s",candidate.available?"":"[X] ",candidate.label);
        row(LIST_Y+int(i)*ROW_STEP,text,meshChoice==start+i,candidate.available?WHITE:MUTED);
      }
    }
    label(choice.detail,4,DETAIL_Y,choice.available?GREEN:AMBER);
    const char* blocked=ui::mesh_settings::blockedReason(m);
    noticeLine(blocked[0]?blocked:!choice.available?"Unavailable: adjust slot / preset":"","Enter saves once; Escape cancels");
    footer(slot?KEY_LEFT_RIGHT " 1  " KEY_UP_DOWN " 10  Enter Save  Esc Back":KEY_UP_DOWN " Choose  Enter Save  Esc Back");
  } else if(page==Page::Credentials) {
    header("KEYS"); label("Enter a replacement; saved on SD.",4,INFO_Y,MUTED);
    drawMenu(fields,sizeof(fields)/sizeof(fields[0])); noticeLine(m.notice); footer(KEY_UP_DOWN " Choose  Enter Edit  Esc Back");
  } else if(page==Page::Edit) {
    const bool composing=messageEditor&&messageState.composing;
    header(composing?"COMPOSE":"EDIT"); label(messageEditor?ui::messages::editTitle(messageState):fields[editField],4,INFO_Y,GREEN);
    const char* problem=messageEditor&&messageState.error[0]?messageState.error:editError;
    if(composing) {
      gfx().fillRoundRect(3,LIST_Y,234,46,3,PANEL);
      wrapped(inputLength?inputValue:"Type on the keyboard...",LIST_Y+4,sizeof(inputValue),inputLength?WHITE:MUTED);
      snprintf(text,sizeof(text),"%u / 120  TX %s",unsigned(inputLength),m.messages.tx_enabled?"ON":"OFF");label(text,4,DETAIL_Y,MUTED);
      noticeLine(problem);
      footer("Enter Send once  Esc Discard");return;
    }
    gfx().fillRoundRect(3,LIST_Y,234,25,3,PANEL);
    char view[38]{}; const size_t visible=std::min(inputLength,size_t{37});
    const bool secret=messageEditor?ui::messages::secret(messageState):editField==1 || editField==2 || editField==4 || editField==5;
    if(secret)memset(view,'*',visible); else memcpy(view,inputValue+inputLength-visible,visible);
    label(inputLength?view:"Type on the keyboard...",8,LIST_Y+9,inputLength?WHITE:MUTED,37);
    snprintf(text,sizeof(text),"%u / %u characters",unsigned(inputLength),unsigned(messageEditor?ui::messages::editLimit(messageState):127));label(text,4,LIST_Y+32,MUTED);
    label(messageEditor&&ui::messages::secret(messageState)?"Blank resets key to public default":messageEditor&&messageState.setting==1?"Blank = AUTO / current preset name":"Shift / Fn symbols; Backspace deletes",4,DETAIL_Y,MUTED);
    noticeLine(problem[0]?problem:m.notice);
    footer("Enter Save to SD  Esc Cancel");
  } else if(page==Page::Regions) {
    header("REGION");label("U214: 868-923 MHz LoRa receive",4,INFO_Y,CYAN);
    const unsigned start=unsigned(regionIndex)/4*4;
    scrollbar(start,4,unsigned(tunnel::lora_profiles::profileCount));
    for(unsigned i=0;i<4 && start+i<tunnel::lora_profiles::profileCount;++i) {
      const auto& p=tunnel::lora_profiles::profiles[start+i];const bool available=tunnel::lora_profiles::selectable(p);
      snprintf(text,sizeof(text),"%s%s",available?"":"[X] ",p.label);row(LIST_Y+int(i)*ROW_STEP,text,int(start+i)==regionIndex,available?WHITE:MUTED);
    }
    const auto& p=tunnel::lora_profiles::profiles[regionIndex];
    if(m.running)snprintf(text,sizeof(text),"Stop capture before changing region");
    else if(tunnel::lora_profiles::selectable(p))snprintf(text,sizeof(text),"LongFast %.3f MHz - Enter saves",p.frequency_mhz);
    else snprintf(text,sizeof(text),"Outside U214 supported radio band");
    label(text,4,DETAIL_Y,!m.running&&tunnel::lora_profiles::selectable(p)?GREEN:AMBER);
    noticeLine(m.notice);
    footer(regionOnboarding?KEY_UP_DOWN " Choose  Enter Save  Esc Skip":KEY_UP_DOWN " Choose  Enter Save  Esc Back");
  } else if(page==Page::Uploads) {
    header("UPLOADS");label(m.running?"Stop and save before upload":m.upload_busy?"Uploading completed sessions...":"Home Wi-Fi / completed sessions only",4,INFO_Y,m.running||m.upload_busy?AMBER:MUTED);
    char wigle[40],wardrift[40],wdgwars[40];
    snprintf(wigle,sizeof(wigle),"WiGLE automatic: %s",m.auto_wigle?"ON":"OFF");
    snprintf(wardrift,sizeof(wardrift),"Wardrift automatic: %s",m.auto_wardrift?"ON":"OFF");
    snprintf(wdgwars,sizeof(wdgwars),"WDGWars automatic: %s",m.auto_wdgwars?"ON":"OFF");
    const char* names[]={wigle,wardrift,wdgwars,"Upload now: WiGLE","Upload now: Wardrift","Upload now: WDGWars","Cancel upload"};drawMenu(names,7,4);
    if(m.upload_status[0])label(m.upload_status,4,DETAIL_Y,CYAN);
    noticeLine(m.notice);
    footer(KEY_UP_DOWN " Choose  Enter Apply  Esc Back");
  }
}
void splash() {
  header("ADV + U214");
  logo(83,25,cardputer_assets::radioWidth,cardputer_assets::radioHeight,cardputer_assets::radioPixels);
  label("WIFI + BLE + LORA",25,103,GREEN,20,2);
  label(TUNNEL_VERSION,4,125,MUTED,38);
}
void present() {
  if(scratchMemory)return;
  if(buffered)canvas.pushSprite(&hw::display(),0,0);
  if(inputPending) {
    const uint32_t elapsed=millis()-inputAt;
    inputMaximum=std::max(inputMaximum,elapsed);
    latencySamples[latencyNext]=elapsed;latencyNext=(latencyNext+1)%64;
    latencyCount=std::min(latencyCount+1,64U);inputPending=false;
    ++latencyTotal;
  }
}
}

namespace ui {
void begin(Handler onAction) {
  if(scratchMemory)return;
  uiTask=xTaskGetCurrentTaskHandle();
  handler=onAction;page=settingsParent=Page::Home;focus=tab=filter=selectedMatch=editField=0;
  meshField=meshChoice=0;
  messageState=ui::messages::State{};messageEditor=false;
  dirty=true;splashShown=onboarded=false;regionOnboarding=false;eraseInput();
  inputPending=false;inputMaximum=latencyCount=latencyNext=latencyTotal=0;
  if(!pixels)pixels=heap_caps_malloc(WIDTH*HEIGHT,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
  buffered=pixels!=nullptr;
  if(buffered) {canvas.setColorDepth(8);canvas.setBuffer(pixels,WIDTH,HEIGHT,8);}
  gfx().setFont(&lgfx::fonts::Font0);gfx().setTextWrap(false,false);

}
void setConfigScratchGuard(ConfigScratchGuard guard) {
  if(!scratchMemory && uiTask && xTaskGetCurrentTaskHandle()==uiTask)configScratchGuard=guard;
}
void* acquireConfigScratch(size_t bytes) {
  if(!bytes || scratchMemory || !buffered || !pixels || !uiTask ||
      xTaskGetCurrentTaskHandle()!=uiTask || !configScratchGuard || !configScratchGuard())return nullptr;
  constexpr size_t alignment=alignof(std::max_align_t);
  const uintptr_t first=reinterpret_cast<uintptr_t>(pixels);
  const uintptr_t aligned=(first+alignment-1)&~uintptr_t(alignment-1);
  const size_t padding=size_t(aligned-first);
  if(bytes>size_t(WIDTH*HEIGHT)-padding)return nullptr;
  // Wait on the real panel, not the sprite (whose waitDMA is a no-op).
  hw::display().waitDMA();
  hw::display().waitDisplay();
  scratchMemory=reinterpret_cast<void*>(aligned);scratchBytes=bytes;
  return scratchMemory;
}
void releaseConfigScratch(void* memory) {
  if(!memory || memory!=scratchMemory || xTaskGetCurrentTaskHandle()!=uiTask)return;
  volatile uint8_t* bytes=static_cast<volatile uint8_t*>(scratchMemory);
  for(size_t i=0;i<scratchBytes;++i)bytes[i]=0;
  scratchMemory=nullptr;scratchBytes=0;dirty=true;
}
void navigation(uint8_t,const Model&) {} // Cardputer keyboard is the primary input.
void keyboard(const input::KeyEvent& event,const Model& model) {
  if(scratchMemory || model.shutting_down || !splashShown || millis()-splashAt<1000)return;
  if(event.code==input::KeyCode::None)return;
  if(!inputPending) {inputPending=true;inputAt=millis();}
  dirty=true;
  using input::KeyCode;KeyCode code=event.code;const char c=event.character;
  if(page==Page::Edit && code==KeyCode::Text) {
    const size_t limit=messageEditor?ui::messages::editLimit(messageState):sizeof(inputValue)-1;
    if(c>=32 && c<=126 && inputLength<limit) {inputValue[inputLength++]=c;inputValue[inputLength]=0;dirty=true;}
    return;
  }
  if(code==KeyCode::Text) {
    if(c==';')code=KeyCode::Up;else if(c=='.')code=KeyCode::Down;
    else if(c==','||c=='<')code=KeyCode::Left;else if(c=='/'||c=='>'||c=='?')code=KeyCode::Right;
    else if(c=='`')code=KeyCode::Back;
    else if(page==Page::Home && (c=='w'||c=='W')) {openMode(false,model);return;}
    else if(page==Page::Home && (c=='r'||c=='R')) {openMode(true,model);return;}
    else if(page==Page::Messages && ui::messages::feed(messageState.screen) &&
            (c=='w'||c=='W'||c=='d'||c=='D'||c=='o'||c=='O')) {
      focus=(c=='w'||c=='W')?0:(c=='d'||c=='D')?1:2;select(model);return;
    }
    else if((page==Page::Home || page==Page::Drive) && (c=='c'||c=='C')) {ui::messages::open(messageState,model);show(Page::Messages);return;}
    else if((page==Page::Home || page==Page::Drive || page==Page::Recon) && (c=='s'||c=='S')) {openSettings();return;}
    else if(page==Page::Drive && !model.running && !model.messages.active && (c=='p'||c=='P')) {switchCaptureMode(model);dirty=true;return;}
    else if((page==Page::Drive || page==Page::Neighbours) && model.running && model.discover_available && (c=='n'||c=='N')) {
      // During the pause this only shows the previous answers again.
      if(!model.discover_pause_s && !tunnel::discover::active(model.discover_state))emit(Action::DiscoverNodes);
      show(Page::Neighbours);return;
    }
    else if((page==Page::Drive || page==Page::Recon) && c==' ') {
      if(model.recon==(page==Page::Recon))emit(model.messages.active?Action::StopMessages:Action::ToggleSession);dirty=true;return;
    } else if(page==Page::Recon && (c=='m'||c=='M')) {emit(Action::ToggleAlerts,model.recon_alerts?0:1);dirty=true;return;}
    else return;
  }
  if(code==KeyCode::Back)back(model);
  else if(code==KeyCode::Select)select(model);
  else if(code==KeyCode::Backspace && page==Page::Edit) {if(inputLength)inputValue[--inputLength]=0;}
  else if(code==KeyCode::Up || code==KeyCode::Down) {
    const int step=page==Page::MeshChoice && meshField==mesh_settings::Slot?10:1;
    move(code==KeyCode::Up?-step:step,model);
  }
  else if(code==KeyCode::Left || code==KeyCode::Right) {
    const int delta=code==KeyCode::Left?-1:1;
    if(page==Page::Recon) {filter=(filter+15+delta)%15;selectedMatch=0;}
    else move(delta,model);
  }
  dirty=true;
}
uint32_t inputLatencyP95Ms() {
  if(!latencyCount)return 0;
  uint32_t sorted[64];std::copy(latencySamples,latencySamples+latencyCount,sorted);
  std::sort(sorted,sorted+latencyCount);
  return sorted[(latencyCount*95+99)/100-1];
}
uint32_t inputLatencyMaxMs() {return inputMaximum;}
uint32_t inputLatencySamples() {return latencyTotal;}
bool allowsBackgroundUpload() {return !scratchMemory && page!=Page::Messages && page!=Page::Edit && page!=Page::Credentials && page!=Page::Uploads && page!=Page::Power && page!=Page::MeshSettings && page!=Page::MeshChoice;}
bool allowsUploadJobPolling() {return !scratchMemory && page!=Page::Messages && page!=Page::Edit && page!=Page::Credentials && page!=Page::Power && page!=Page::MeshSettings && page!=Page::MeshChoice;}
void tick(const Model& model) {
  if(scratchMemory)return;
  if(!splashShown) {splash();batteryIndicator(estimatedBatteryPercent(model.battery));present();splashShown=true;splashAt=millis();return;}
  const uint32_t now=millis();if(now-splashAt<1000)return;
  if(!onboarded) {onboarded=true;if(!model.region_selection_made)openRegions(model,true);else if(model.autostart && model.running && !model.recon)show(Page::Drive);}
  static int paintedBattery=-2;
  const int battery=estimatedBatteryPercent(model.battery);
  if(battery!=paintedBattery){dirty=true;paintedBattery=battery;}
  static unsigned paintedLights=~0U;
  const Lights state=lights(model);
  const unsigned packed=unsigned(state.sd)|unsigned(state.gps)<<4|unsigned(state.recording)<<8;
  if(packed!=paintedLights){dirty=true;paintedLights=packed;}
  if(!dirty && now-paintedAt<500)return;
  if(!dirty && (page==Page::Edit || page==Page::Detail))return;
  render(model);
  statusIcons(state);
  batteryIndicator(battery);
  present();dirty=false;paintedAt=now;
}
}
#endif // LORA_TUNNEL_CARDPUTER_ADV
