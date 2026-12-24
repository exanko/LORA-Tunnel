#pragma once
#include <cstdint>
namespace tunnel {
// Optional ESP32-C5 receiver on the Cardputer Grove port (G1 RX, G2 TX).
enum class C5State : std::uint8_t { Off, Missing, Incompatible, Ready };
void c5Tick();
C5State c5State();
const char* c5Version();
}
