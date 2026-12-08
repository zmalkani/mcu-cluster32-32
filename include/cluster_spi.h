#pragma once

#include <stdint.h>
#include <string.h>

namespace Cluster {
constexpr uint8_t MaxPixels = 64;
constexpr uint8_t ReplyMarker = 0xA1; // Includes the protocol version.
constexpr uint8_t StatusBytes = 7;
constexpr uint8_t ResultOverhead = 12; // Header, count, runtime, and CRC.
constexpr uint8_t StartBytes = 20;

enum Command : uint8_t { Ping = 1, StartJob, GetStatus, ReadResult };
enum State : uint8_t { Idle = 0, Busy, Done, Error };

inline uint8_t requestSize(uint8_t command) {
    switch (command) {
        case Ping:
        case GetStatus: return 2;
        case StartJob: return StartBytes;
        case ReadResult: return 7;
        default: return 0;
    }
}

inline void put32(uint8_t* bytes, uint32_t value) {
    for (uint8_t i = 0; i < 4; ++i) {
        bytes[i] = static_cast<uint8_t>(value >> (8 * i));
    }
}

inline uint32_t get32(const uint8_t* bytes) {
    uint32_t value = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        value |= static_cast<uint32_t>(bytes[i]) << (8 * i);
    }
    return value;
}

static_assert(sizeof(float) == 4, "Expected binary32 float");

inline void putFloat(uint8_t* bytes, float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put32(bytes, bits);
}

inline float getFloat(const uint8_t* bytes) {
    const uint32_t bits = get32(bytes);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

// CRC-8, polynomial 0x07, initial value zero.
inline uint8_t crcByte(uint8_t crc, uint8_t byte) {
    crc ^= byte;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1;
    }
    return crc;
}

inline uint8_t crc8(const uint8_t* bytes, uint8_t length) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < length; ++i) {
        crc = crcByte(crc, bytes[i]);
    }
    return crc;
}
}  // namespace Cluster
