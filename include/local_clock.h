#pragma once
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <sys/time.h>

namespace tunnel {
// FAT directory entries store local time. Records in the logs stay in UTC.
inline void applyTimeZone() {
  setenv("TZ","CET-1CEST,M3.5.0,M10.5.0/3",1); // Central Europe with summer time
  tzset();
}
// A receiver without a fix can report a stale date; a later sentence corrects it.
inline bool clockNeedsUpdate(std::uint32_t gnss,std::int64_t system) {
  if(gnss<1735689600U)return false; // 2025-01-01, same floor as the uploader
  const std::int64_t difference=std::int64_t(gnss)-system;
  return difference>2 || difference<-2;
}
}
