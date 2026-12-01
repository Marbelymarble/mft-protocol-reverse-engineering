#pragma once

#include <cstddef>
#include <cstdint>

namespace mft {

constexpr std::size_t burstCapacity = 64;

void begin();
bool awake();
bool bodyAck();
bool clockHigh();
void lensAck(bool high);
void release();

bool waitBody(bool high);
bool waitClockIdle();
bool waitWake(uint32_t bodyRiseUs);
bool pulseWake();

// A group receives its additive checksum after Body ACK drops.
bool readWithChecksum(uint8_t* bytes, std::size_t count, bool initializing = false);
bool readByte(uint8_t& value);
bool writeByte(uint8_t value, bool pulseAck = true);
bool writeBurst(const uint8_t* bytes, std::size_t count);

} // namespace mft
