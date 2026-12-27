#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

// MeshCore neighbour search: one zero-hop request, answered directly by the
// repeaters that heard it and never forwarded. Layout and limits checked against
// meshcore-dev/MeshCore 0ec9083: docs/payloads.md, examples/simple_repeater.
namespace tunnel { namespace discover {
constexpr std::uint8_t PACKET_TYPE=0x0b, REQUEST=0x80, RESPONSE=0x90, ROLE_REPEATER=2;
constexpr std::uint32_t LISTEN_MS=10000;   // Answers follow within about two seconds.
constexpr std::uint32_t PAUSE_MS=30000;    // Repeaters answer four requests in two minutes, from everyone.
constexpr std::uint32_t WAIT_LIMIT_MS=10000;
constexpr std::size_t FRAME_BYTES=12, MAX_SHOWN=7;
// Waiting for a quiet channel, checking it, sending, collecting answers.
enum class State : std::uint8_t { Idle, Waiting, Checking, Sending, Listening, Done, Failed };
inline bool busy(State s) { return s==State::Waiting || s==State::Checking || s==State::Sending; }
inline bool active(State s) { return busy(s) || s==State::Listening; }
// One finished search. Trivially copyable: it travels through the writer queue.
struct Report {
  std::uint32_t tag, listen_ms;
  std::uint64_t sent_mono_ms;
  float frequency_mhz;
  std::int8_t power_dbm;
  std::uint8_t answers;
};
struct Reply {
  bool response=false;
  std::uint8_t role=0, filter=0, key_length=0;
  std::int8_t snr_x4=0;            // How well the answering node heard the request.
  std::uint32_t tag=0;
  const std::uint8_t* key=nullptr; // Inside the parsed frame. Not signed, only claimed.
};
// Fixed transmit power, so searches from different places can be compared.
// Only 869.4-869.65 MHz: 10 % duty cycle and 500 mW e.r.p. Zero means no search.
inline int powerDbm(const char* region,float frequencyMhz,float bandwidthKhz) {
  const float half=bandwidthKhz/2000;
  return region && !std::strcmp(region,"EU_868") && frequencyMhz-half>=869.4f && frequencyMhz+half<=869.65f?22:0;
}
inline void put32(std::uint8_t* out,std::uint32_t value) { for(unsigned i=0;i<4;++i)out[i]=std::uint8_t(value>>(8*i)); }
inline std::uint32_t get32(const std::uint8_t* in) { return in[0]|std::uint32_t(in[1])<<8|std::uint32_t(in[2])<<16|std::uint32_t(in[3])<<24; }
inline void request(std::uint32_t tag,std::uint8_t out[FRAME_BYTES]) {
  out[0]=PACKET_TYPE<<2|2;         // Direct route...
  out[1]=0;                        // ...with an empty path: heard by neighbours only.
  out[2]=REQUEST;                  // Answer with the full public key.
  out[3]=1U<<ROLE_REPEATER;
  put32(out+4,tag);put32(out+8,0);
}
// Requests and answers of any node, including ones we did not ask for.
inline bool parse(const std::uint8_t* data,std::size_t length,Reply& out) {
  out=Reply{};
  if(!data || length<2 || data[0]>>6 || (data[0]>>2&15)!=PACKET_TYPE)return false;
  const unsigned route=data[0]&3;
  const std::size_t path=route==0||route==3?5:1;
  if(length<=path || (data[path]&63))return false;
  const std::uint8_t* p=data+path+1;const std::size_t size=length-path-1;
  if(size<6)return false;
  if((p[0]&0xf0)==REQUEST) {out.filter=p[1];out.tag=get32(p+2);return true;}
  if((p[0]&0xf0)!=RESPONSE || (size!=14 && size!=38))return false;
  out.response=true;out.role=p[0]&15;out.snr_x4=std::int8_t(p[1]);out.tag=get32(p+2);
  out.key=p+6;out.key_length=std::uint8_t(size-6);
  return true;
}
} }
