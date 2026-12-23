#pragma once
#include <array>
#include <cmath>
#include <cstdint>

// One BLE device advertises many times a second. Another record of it helps
// only from another place, or as an occasional sign that it is still there.
namespace tunnel {
constexpr std::uint32_t REPEAT_MIN_MS=2000, REPEAT_MAX_MS=60000;
constexpr float REPEAT_DISTANCE_M=25.0f;
constexpr std::uint32_t FNV_SEED=2166136261U;
inline std::uint32_t fnv1a(const void* data,std::size_t length,std::uint32_t hash=FNV_SEED) {
  const auto* bytes=static_cast<const std::uint8_t*>(data);
  for(std::size_t i=0;i<length;++i)hash=(hash^bytes[i])*16777619U;
  return hash;
}
// Fixed memory, no allocation. When full, the longest unseen device is
// forgotten, which can only cause an extra record, never a missing device.
template<std::size_t N> class RepeatFilter {
public:
  void reset() { used_=0; }
  bool admit(std::uint32_t key,std::uint32_t now,bool fix,double lat,double lon) {
    Entry* entry=nullptr;
    Entry* oldest=&entries_[0];
    for(std::size_t i=0;i<used_;++i) {
      if(entries_[i].key==key) {entry=&entries_[i];break;}
      if(now-entries_[i].seen>now-oldest->seen)oldest=&entries_[i];
    }
    if(entry) {
      entry->seen=now;
      const std::uint32_t elapsed=now-entry->written;
      if(elapsed<REPEAT_MIN_MS)return false;
      if(elapsed<REPEAT_MAX_MS && !(fix && (!entry->fix || moved(*entry,lat,lon))))return false;
    } else entry=used_<N?&entries_[used_++]:oldest;
    *entry=Entry{key,now,now,float(lat),float(lon),fix};
    return true;
  }
private:
  struct Entry { std::uint32_t key,seen,written; float lat,lon; bool fix; };
  static bool moved(const Entry& entry,double lat,double lon) {
    const float north=(float(lat)-entry.lat)*111195.0f;
    const float east=(float(lon)-entry.lon)*111195.0f*std::cos(entry.lat*0.01745329f);
    return north*north+east*east>=REPEAT_DISTANCE_M*REPEAT_DISTANCE_M;
  }
  std::array<Entry,N> entries_{};
  std::size_t used_=0;
};
// Approximate count of distinct identities in fixed memory. It can miss a few
// when nearly full and never counts one identity twice.
template<std::size_t BITS> class DistinctCounter {
public:
  void reset() { bits_.fill(0);count_=0; }
  void add(std::uint32_t hash) {
    const std::uint32_t second=(hash>>16|hash<<16)*2654435761U;
    if(mark(hash%BITS) | mark(second%BITS))++count_;
  }
  std::uint32_t count() const { return count_; }
private:
  bool mark(std::uint32_t bit) {
    auto& word=bits_[bit/32];const std::uint32_t mask=1U<<(bit%32);
    const bool fresh=!(word&mask);word|=mask;return fresh;
  }
  std::array<std::uint32_t,BITS/32> bits_{};
  std::uint32_t count_=0;
};
}
