#include "app_types.h"
#include "board_config.h"
#include "checked_sd_file.h"
#include "config.h"
#include "version.h"
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_timer.h>

namespace tunnel { namespace diagnostics {
namespace {
storage::CheckedFile file;
uint32_t sampledAt=0;
char line[384]; // Static: the writer task keeps its measured stack margin.
void write(const char* text,size_t length) {
  if(!file || !length) return;
  xSemaphoreTake(busMutex,portMAX_DELAY);
  if(file.write(reinterpret_cast<const uint8_t*>(text),length)!=length || !file.flush()) file.close();
  xSemaphoreGive(busMutex);
}
}
void closeLocked() { if(file) file.close(); }
void sample() {
  if(!file) return;
  sampledAt=millis();
  const Fix gps=currentFix();
  constexpr uint32_t internal=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
  Context context;
  context.mono_ms=esp_timer_get_time()/1000;
  context.utc=gps.utc;context.fix=gps.valid;context.satellites=unsigned(gps.satellites);
  context.errors=counters.storage_errors+counters.radio_errors+counters.malformed;
  context.heap_free=heap_caps_get_free_size(internal);
  context.heap_min=heap_caps_get_minimum_free_size(internal);
  context.heap_block=heap_caps_get_largest_free_block(internal);
  write(line,row(line,sizeof(line),context));
}
void service() { if(file && millis()-sampledAt>=INTERVAL_MS) sample(); }
void open(uint32_t session) {
  xSemaphoreTake(busMutex,portMAX_DELAY);
  closeLocked();
  if(storage::mkdir("/diag")) {
    snprintf(line,sizeof(line),"/diag/LT-%08lx.csv",(unsigned long)session);
    file.open(line,storage::OpenMode::Exclusive);
  }
  xSemaphoreGive(busMutex);
  if(!file) return;
  row(line,sizeof(line),Context{}); // Discard counts from before this session.
  sampledAt=millis();
  const int length=snprintf(line,sizeof(line),"# firmware=%s board=%s reset_reason=%d wifi_dwell_ms=%lu ble_window_ms=%lu mode=%s sources=%u\n",
    TUNNEL_VERSION,board::NAME,int(esp_reset_reason()),(unsigned long)config.wifi_dwell_ms,(unsigned long)config.ble_window_ms,
    captureModeKeys[config.capture.mode],unsigned(config.capture.active()));
  if(length>0 && size_t(length)<sizeof(line)) write(line,size_t(length));
  write(COLUMNS,sizeof(COLUMNS)-1);
}
} }
