#pragma once
#include <atomic>
#include <cstdint>
#include <cstddef>
#include <cstdio>

// Low-rate health samples for one capture, written beside the session log as
// /diag/LT-xxxxxxxx.csv. Numbers only: no coordinates, addresses, names,
// packet contents or keys, so a file can be shared for debugging.
namespace tunnel { namespace diagnostics {
constexpr std::uint32_t INTERVAL_MS=10000;
constexpr int NO_RSSI=0; // Instantaneous RSSI is always negative.
struct Stats { // Every field covers the time since the previous row.
  std::atomic<std::uint32_t> written[3]{}, dropped[3]{}; // Wi-Fi, BLE, LoRa
  std::atomic<std::uint32_t> ingress_peak{0}, writer_peak{0}, loop_max_ms{0};
  std::atomic<std::uint32_t> flushes{0}, flush_ms{0}, flush_max_ms{0};
  std::atomic<std::uint32_t> lora_ok{0}, lora_crc{0}, lora_failed{0};
  std::atomic<std::uint32_t> ble_repeats{0}; // Seen again nearby, deliberately not recorded.
  std::atomic<std::uint32_t> c5_networks{0}, c5_cycles{0}, c5_failed{0}, c5_bad{0}; // 5 GHz receiver
  std::atomic<std::int32_t> lora_error{0}, rssi_min{NO_RSSI}, rssi_max{NO_RSSI};
  std::atomic<bool> radio_ok{false}; // Current state, not reset by a row.
};
inline Stats& stats() { static Stats value; return value; }
template<class T> void peak(std::atomic<T>& target,T value) {
  T seen=target.load(std::memory_order_relaxed);
  while(value>seen && !target.compare_exchange_weak(seen,value,std::memory_order_relaxed)) {}
}
inline void dropped(unsigned kind,std::uint32_t count=1) { if(kind<3)stats().dropped[kind].fetch_add(count); }
// Noise floor while listening. A living receiver moves; a dead one does not.
inline void noise(int rssi) {
  if(rssi>=0)return;
  auto& s=stats();
  if(s.rssi_min==NO_RSSI || rssi<s.rssi_min)s.rssi_min=rssi;
  if(s.rssi_max==NO_RSSI || rssi>s.rssi_max)s.rssi_max=rssi;
}
inline void loraFailure(int code,bool crc) { ++(crc?stats().lora_crc:stats().lora_failed); if(!crc)stats().lora_error=code; }
struct Context {
  std::uint64_t mono_ms=0; const char* utc=""; bool fix=false; unsigned satellites=0;
  std::uint32_t errors=0, heap_free=0, heap_min=0, heap_block=0;
};
constexpr char COLUMNS[]="monotonic_ms,utc,wifi,ble,lora,drop_wifi,drop_ble,drop_lora,ingress_peak,writer_peak,"
  "flushes,flush_ms,flush_max_ms,loop_max_ms,lora_ok,lora_crc,lora_failed,lora_error,rssi_min,rssi_max,radio_ok,"
  "gps_fix,sats,errors_total,heap_free,heap_min,heap_block,ble_repeats,c5_networks,c5_cycles,c5_failed,c5_bad\n";
// Returns the row length, or 0 if it does not fit. Consumes the interval.
inline std::size_t row(char* out,std::size_t size,const Context& c) {
  auto& s=stats();
  const auto take=[](std::atomic<std::uint32_t>& value) {return static_cast<unsigned long>(value.exchange(0));};
  unsigned long w[3],d[3];
  for(unsigned i=0;i<3;++i) {w[i]=take(s.written[i]);d[i]=take(s.dropped[i]);}
  const unsigned long in=take(s.ingress_peak),queue=take(s.writer_peak),flushes=take(s.flushes),total=take(s.flush_ms),
    longest=take(s.flush_max_ms),loop=take(s.loop_max_ms),ok=take(s.lora_ok),crc=take(s.lora_crc),failed=take(s.lora_failed),repeats=take(s.ble_repeats),
    c5n=take(s.c5_networks),c5c=take(s.c5_cycles),c5f=take(s.c5_failed),c5b=take(s.c5_bad);
  const int error=int(s.lora_error.exchange(0)),low=int(s.rssi_min.exchange(NO_RSSI)),high=int(s.rssi_max.exchange(NO_RSSI));
  const int length=std::snprintf(out,size,"%llu,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%d,%d,%d,%d,%d,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
    static_cast<unsigned long long>(c.mono_ms),c.utc,w[0],w[1],w[2],d[0],d[1],d[2],in,queue,flushes,total,longest,loop,
    ok,crc,failed,error,low,high,int(s.radio_ok.load()),int(c.fix),c.satellites,static_cast<unsigned long>(c.errors),
    static_cast<unsigned long>(c.heap_free),static_cast<unsigned long>(c.heap_min),static_cast<unsigned long>(c.heap_block),repeats,c5n,c5c,c5f,c5b);
  return length>0 && std::size_t(length)<size?std::size_t(length):0;
}
// File side, writer task only. Failures close only the diagnostics file; they
// never stop a capture. The caller of closeLocked() already owns busMutex.
void open(std::uint32_t session);
void service();
void sample();
void closeLocked();
} }
