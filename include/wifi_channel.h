#pragma once
namespace tunnel {
// Centre frequency in MHz, 0 for a channel this project does not record.
constexpr int wifiFrequency(int channel) {
  return channel==14?2484:channel>=1&&channel<=13?2407+5*channel:
         (channel>=36&&channel<=64&&channel%4==0)||(channel>=100&&channel<=144&&channel%4==0)||
         (channel>=149&&channel<=177&&channel%4==1)?5000+5*channel:0;
}
}
