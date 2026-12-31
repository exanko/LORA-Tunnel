#pragma once
#include <cstdint>
#include "c5_link.h"

// Channel order. Every pass visits all channels once. After each third channel
// one extra visit goes to a channel where access points were heard recently, so
// busy channels come round about twice as often and empty ones are never dropped.
namespace tunnel { namespace c5 {
class Plan {
public:
  static constexpr unsigned COUNT=sizeof(CHANNELS), EVERY=3, FRESH_VISITS=3;
  static constexpr std::uint32_t REST_MS=1000;
  void start() { *this=Plan{}; }
  // Index of the next channel to hear. lastOfPass() is then valid for it.
  unsigned next(std::uint32_t now) {
    if(sinceExtra_>=EVERY) {
      sinceExtra_=0;
      const int extra=pick(now);
      if(extra>=0) { last_=false;return unsigned(extra); }
    }
    ++sinceExtra_;
    const unsigned index=base_;
    base_=(base_+1)%COUNT;
    last_=!base_;
    return index;
  }
  bool lastOfPass() const { return last_; }
  void heard(unsigned index,std::uint32_t now,unsigned networks) {
    if(index>=COUNT)return;
    at_[index]=now;
    if(networks)active_[index]=FRESH_VISITS;
    else if(active_[index])--active_[index];
  }
private:
  // The longest unheard active channel that the pass will not reach soon anyway.
  int pick(std::uint32_t now) const {
    int best=-1;std::uint32_t age=REST_MS-1;
    for(unsigned i=0;i<COUNT;++i) {
      if(!active_[i] || (i+COUNT-base_)%COUNT<EVERY*2)continue;
      if(now-at_[i]>age) { age=now-at_[i];best=int(i); }
    }
    return best;
  }
  std::uint32_t at_[COUNT]{};
  std::uint8_t active_[COUNT]{};
  unsigned base_=0,sinceExtra_=0;
  bool last_=false;
};
} }
