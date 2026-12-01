#include <Arduino.h>
#include <cmath>
#include <cstring>

#include "g1_profile.h"
#include "lens_settings.h"
#include "mft_bus.h"

namespace {

constexpr uint32_t initializeCommand = 0xb0f20000;
constexpr uint32_t G1_F4_COMMAND = 0xc0f40000;
constexpr uint32_t G1_E3_COMMAND = 0x81e30003;
constexpr uint32_t G1_E3_POLL_COMMAND = 0x81e30403;
constexpr uint32_t G6_PROFILE_QUERY = 0x8110187e;
constexpr uint32_t ENABLE_POLLING_COMMAND = 0xb1880302;
constexpr uint32_t G6_EXPOSURE_COMMAND = 0xb189;
constexpr uint32_t G6_APERTURE_D504_COMMAND = 0xb1d2d504;
bool g6Session;
bool g6CaptureStatus;
uint8_t g6StoppedPolls;

static_assert(lens::focalLengthMm > 0, "Focal length must be positive");
static_assert(lens::widestAperture >= 0.5f && lens::narrowestAperture <= 64.0f &&
              lens::widestAperture <= lens::initialAperture &&
              lens::initialAperture <= lens::narrowestAperture,
              "Use an ordered aperture range between f/0.5 and f/64");

uint16_t currentApertureAv;
bool reportCustomAperture;
constexpr bool sendCustomG1Profile = lens::useCustomMetadata && lens::useCustomStartupProfile;
uint8_t customG1Profile[sizeof(g1::replyC3F02000)];

// Payloads exclude the leading byte count and trailing additive checksum.
// Identity and status include opaque fields from the reference lens.
constexpr uint8_t lensInfo[] = {
    0x00, 0x00, 0x00, 0x01, 0x10, 0x00, 0x00, 0x41,
    0x41, 0x42, 0x32, 0x32, 0x33, 0x34, 0x36, 0x35,
    0x00, 0x00, 0x00, 0x01, 0x11,
};
constexpr uint8_t g1LensInfo[] = {
    0x00, 0x02, 0x00, 0x18, 0x10, 0x00, 0x10, 0x32,
    0x33, 0x48, 0x45, 0x41, 0x30, 0x32, 0x30, 0x38,
    0x36, 0x36, 0x31, 0x00, 0x10,
};
constexpr uint16_t capturedOlympusAv = 0x03b1;
uint8_t status[] = {
    0x00, 0xc2, 0xe1, 0x00, 0x00, 0x00, 0x0c, 0x42,
    0x00, uint8_t(capturedOlympusAv), uint8_t(capturedOlympusAv >> 8), 0x00, 0x0c, 0x0c, 0x00, 0xd2,
    0x00, 0x2f, 0x01, 0x8c, 0x01, 0xea, 0x01, 0x47,
    0x02, 0xa4, 0x5c, 0x03, 0x4e, 0x02, 0x00,
};

uint16_t encodeAperture(float fNumber) {
    // Signed little-endian APEX Av with 256 units per stop.
    return uint16_t(std::lround(512.0 * std::log2(fNumber)));
}

void writeWord(uint8_t* bytes, uint16_t value) {
    bytes[0] = uint8_t(value);
    bytes[1] = uint8_t(value >> 8);
}

uint8_t sumBytes(const uint8_t* bytes, size_t count) {
    uint8_t sum = 0;
    for (size_t i = 0; i < count; ++i) sum += bytes[i];
    return sum;
}

bool setLensAperture(float fNumber) {
    if (!lens::useCustomMetadata || !(fNumber >= lens::widestAperture && fNumber <= lens::narrowestAperture)) {
        return false;
    }
    currentApertureAv = encodeAperture(fNumber);
    reportCustomAperture = true;
    writeWord(status + 9, currentApertureAv);
    return true;
}

void prepareG1Profile() {
    // NewFile6: two focal-length bounds, followed by three 32-word tables.
    // The stock focal table begins at 14 mm. The aperture tables span
    // roughly f/3.5–5.6 and f/22 respectively, matching the donor lens.
    constexpr size_t focalLengthBounds = 48;
    constexpr size_t focalLengthTable = 66;
    constexpr size_t widestApertureTable = 130;
    constexpr size_t narrowestApertureTable = 194;
    constexpr size_t zoomPositions = 32;
    const uint16_t widest = encodeAperture(lens::widestAperture);
    const uint16_t narrowest = encodeAperture(lens::narrowestAperture);

    std::memcpy(customG1Profile, g1::replyC3F02000, sizeof(customG1Profile));
    writeWord(customG1Profile + focalLengthBounds, lens::focalLengthMm);
    writeWord(customG1Profile + focalLengthBounds + 2, lens::focalLengthMm);
    for (size_t i = 0; i < zoomPositions * 2; i += 2) {
        writeWord(customG1Profile + focalLengthTable + i, lens::focalLengthMm);
        writeWord(customG1Profile + widestApertureTable + i, widest);
        writeWord(customG1Profile + narrowestApertureTable + i, narrowest);
    }
    constexpr size_t checksum = sizeof(customG1Profile) - 1;
    customG1Profile[checksum] = sumBytes(customG1Profile, checksum);
}

// Lens replies with byte count, payload, sum(payload). Count is not summed.
template <size_t N>
bool sendPacket(const uint8_t (&bytes)[N]) {
    static_assert(N <= 255, "Packet too long");
    if (!mft::writeByte(N)) return false;
    for (const uint8_t value : bytes) {
        if (!mft::waitBody(false) || !mft::writeByte(value)) return false;
    }
    return mft::waitBody(false) && mft::writeByte(sumBytes(bytes, N));
}

bool writeTimedByte(uint8_t value, uint8_t ackHighUs, uint16_t ackLowUs) {
    delayMicroseconds(ackHighUs);
    mft::lensAck(false);
    delayMicroseconds(ackLowUs);
    return mft::awake() && mft::writeByte(value, false);
}

template <size_t N>
bool sendG1StartupPacket(const uint8_t (&bytes)[N], uint8_t lengthAckLowUs) {
    static_assert(N >= 3 && N <= 255, "G1 startup timing requires at least three payload bytes");
    // Measured on the G1 and H-FS1442A at 500 kHz. Lens ACK is still high
    // from the command checksum when the body releases its ACK.
    if (!writeTimedByte(uint8_t(N), 7, lengthAckLowUs)) return false;

    uint8_t sum = 0;
    for (size_t i = 0; i < N; ++i) {
        constexpr uint8_t highUs[] = {1, 6, 21, 19};
        constexpr uint8_t lowUs[] = {2, 62, 27, 27};
        const size_t timing = i < 3 ? i : 3;
        if (!mft::waitBody(false) || !writeTimedByte(bytes[i], highUs[timing], lowUs[timing])) return false;
        sum += bytes[i];
    }

    if (!mft::waitBody(false) || !writeTimedByte(sum, 19, 27) || !mft::waitBody(false)) return false;
    delayMicroseconds(42);
    return mft::awake();
}

bool sendG1F4() {
    // Length, payload and checksum from the G1 / H-FS1442A capture.
    constexpr uint8_t reply[] = {0x05, 0x00, 0x40, 0x00, 0x02, 0x00, 0x42};
    struct AckTiming { uint8_t highUs; uint8_t lowUs; };
    // Hold Lens ACK high after Body ACK drops, then leave it low before each byte.
    constexpr AckTiming timing[] = {{9, 38}, {4, 2}, {9, 62}, {19, 26}, {28, 27}, {28, 26}, {28, 27}};
    static_assert(sizeof(reply) == sizeof(timing) / sizeof(timing[0]), "Missing F4 ACK timing");

    for (size_t i = 0; i < sizeof(reply); ++i) {
        if (i != 0 && !mft::waitBody(false)) return false;
        if (!writeTimedByte(reply[i], timing[i].highUs, timing[i].lowUs)) return false;
    }
    if (!mft::waitBody(false)) return false;
    delayMicroseconds(51);
    return mft::awake();
}

struct ProfileReply {
    uint32_t command;
    const uint8_t* bytes;
    uint16_t size;
    uint16_t lengthAckLowUs;
    uint8_t burstAckLowUs;
};

constexpr ProfileReply G1_PROFILE_REPLIES[] = {
    {0xc3f02000, sendCustomG1Profile ? customG1Profile : g1::replyC3F02000,
        sizeof(g1::replyC3F02000), 39, 104},
    {0x81100a00, g1::reply81100A00, sizeof(g1::reply81100A00), 43, 62},
    {0xc1fe0000, g1::replyC1FE0000, sizeof(g1::replyC1FE0000), 38, 100},
    {0x81e00000, g1::reply81E00000, sizeof(g1::reply81E00000), 38, 100},
    {0x81e10000, g1::reply81E10000, sizeof(g1::reply81E10000), 38, 100},
    {0x81e20000, g1::reply81E20000, sizeof(g1::reply81E20000), 50, 100},
};

// G6-1442A-startup-late.wfm contains the same seven-byte reply as the
// G1 request, with slightly different ACK delays.
constexpr ProfileReply G6_PROFILE_REPLY = {
    G6_PROFILE_QUERY, g1::reply81100A00, sizeof(g1::reply81100A00), 43, 49,
};

constexpr uint8_t G6_CAPTURE_TABLE[] = {
    0x0c, 0x20, 0x17, 0x20, 0x25, 0x20, 0x69, 0x20,
    0xbd, 0x20, 0x4d, 0x21, 0xf7, 0x21, 0xd3, 0x22,
    0xcf, 0x23, 0x1b, 0x25, 0xa9, 0x26, 0x0b, 0x2a,
    0xce, 0x30, 0xd3, 0x3b, 0xca, 0x4e, 0x01, 0x7f,
    0x63,
};
constexpr ProfileReply G6_CAPTURE_TABLE_REPLY = {
    0xc1fa9d03, G6_CAPTURE_TABLE, sizeof(G6_CAPTURE_TABLE), 608, 79,
};
constexpr uint8_t G6_CAPTURE_TABLE_D504[] = {
    0x0c, 0x20, 0x14, 0x20, 0x1a, 0x20, 0x38, 0x20,
    0x57, 0x20, 0xa0, 0x20, 0xdf, 0x20, 0x1e, 0x21,
    0x70, 0x21, 0x01, 0x22, 0xea, 0x22, 0x43, 0x24,
    0x10, 0x28, 0x4e, 0x2f, 0x61, 0x3b, 0xd2, 0x55,
    0x06,
};
constexpr ProfileReply G6_CAPTURE_TABLE_D504_REPLY = {
    0xc1fad504, G6_CAPTURE_TABLE_D504, sizeof(G6_CAPTURE_TABLE_D504), 721, 79,
};

constexpr uint32_t G6_STOP_DOWN_COMMAND = 0xb1d20007;
constexpr uint8_t G6_CAPTURE_TABLE_0700[] = {
    0x0c, 0x20, 0x13, 0x20, 0x16, 0x20, 0x36, 0x20,
    0x53, 0x20, 0x99, 0x20, 0xd7, 0x20, 0x17, 0x21,
    0x6b, 0x21, 0xd3, 0x21, 0x39, 0x22, 0xb4, 0x22,
    0x40, 0x23, 0x14, 0x24, 0x3d, 0x26, 0x7e, 0x34,
    0xa7,
};
constexpr ProfileReply G6_CAPTURE_TABLE_0700_REPLY = {
    0xc1fa0007, G6_CAPTURE_TABLE_0700, sizeof(G6_CAPTURE_TABLE_0700), 733, 79,
};

bool beginBurstReply(uint16_t size, uint16_t lengthAckLowUs, uint8_t burstAckLowUs) {
    // Both length bytes have individual ACK cycles. The length includes the checksum.
    if (!writeTimedByte(uint8_t(size), 10, lengthAckLowUs)) return false;
    if (!mft::waitBody(false) || !writeTimedByte(uint8_t(size >> 8), 4, 2)) return false;
    if (!mft::waitBody(false)) return false;
    delayMicroseconds(9);
    mft::lensAck(false);
    delayMicroseconds(burstAckLowUs);
    return mft::awake();
}

bool sendProfile(const ProfileReply& reply) {
    if (!beginBurstReply(reply.size, reply.lengthAckLowUs, reply.burstAckLowUs)) return false;
    // Body ACK stays high through the stream. Each burst has its own Lens ACK.
    for (size_t offset = 0; offset < reply.size;) {
        const size_t remaining = reply.size - offset;
        const size_t count = remaining < mft::burstCapacity ? remaining : mft::burstCapacity;
        if (!mft::awake() || !mft::writeBurst(reply.bytes + offset, count)) return false;
        offset += count;
        if (offset == reply.size) break;

        delayMicroseconds(6);
        mft::lensAck(false);
        delayMicroseconds(70);
        if (!mft::bodyAck()) return false;
    }

    if (!mft::waitBody(false)) return false;
    delayMicroseconds(4);
    return mft::awake();
}

bool receivePayload(uint8_t expected = 0) {
    if (!mft::waitBody(true)) return false;
    uint8_t count;
    if (!mft::readByte(count)) return false;
    if (expected && count != expected) {
        return false;
    }
    // Acknowledge known control packets without simulating motors or decoding
    // undocumented fields. The advertised status stays at the configured values.
    return mft::readWithChecksum(nullptr, count);
}

template <size_t N>
bool sendE3Reply(const uint8_t (&reply)[N], uint8_t lengthAckLowUs,
                 uint8_t burstAckLowUs) {
    // Both Panasonic bodies report the little-endian Av at this offset.
    constexpr size_t effectiveApertureOffset = 8;
    uint8_t customReply[N];
    const uint8_t* bytes = reply;
    if (reportCustomAperture) {
        std::memcpy(customReply, reply, N);
        writeWord(customReply + effectiveApertureOffset, currentApertureAv);
        customReply[N - 1] = sumBytes(customReply, N - 1);
        bytes = customReply;
    }
    return beginBurstReply(N, lengthAckLowUs, burstAckLowUs) && mft::writeBurst(bytes, N);
}

bool sendG6ApertureReply(bool open, uint16_t capturedAv, uint16_t ackHighUs, bool stopDown) {
    // Both observed commands use an ACK-only exchange, a one-byte
    // count, then a contiguous two-byte aperture reply.
    delayMicroseconds(10);
    mft::lensAck(false);
    if (!mft::waitBody(true)) return false;
    delayMicroseconds(stopDown ? 126 : (open ? 80 : 117));
    if (!mft::awake()) return false;
    mft::lensAck(true);
    delayMicroseconds(ackHighUs);
    mft::lensAck(false);
    if (!mft::waitBody(false)) return false;
    delayMicroseconds(stopDown ? 94 : (open ? 52 : 85));
    if (!mft::awake() || !mft::writeByte(2, false) || !mft::waitBody(false)) return false;

    // The body waits for a new Lens ACK pulse after the length byte.
    delayMicroseconds(stopDown ? 42 : 10);
    mft::lensAck(false);
    delayMicroseconds(57);
    uint8_t aperture[2];
    writeWord(aperture, reportCustomAperture ? currentApertureAv : capturedAv);
    return mft::awake() && mft::writeBurst(aperture, sizeof(aperture));
}

bool sendG6ZeroReply(uint16_t ackHighUs) {
    delayMicroseconds(10);
    mft::lensAck(false);
    if (!mft::waitBody(true)) return false;
    delayMicroseconds(38);
    if (!mft::awake()) return false;
    mft::lensAck(true);
    delayMicroseconds(ackHighUs);
    mft::lensAck(false);
    if (!mft::waitBody(false)) return false;
    delayMicroseconds(43);
    return mft::awake() && mft::writeByte(0x00, false);
}

// The G6 holds Body ACK high through the initialization pause.
bool initializeLens() {
    g6Session = false;
    g6CaptureStatus = false;
    delayMicroseconds(27);
    mft::lensAck(false);
    if (!mft::waitBody(true)) return false;
    delayMicroseconds(12);
    if (!mft::awake()) return false;
    mft::lensAck(true);
    const uint32_t started = micros();
    constexpr uint32_t initializationHoldUs = 198498;
    while (uint32_t(micros() - started) + 2000 < initializationHoldUs) {
        if (!mft::awake()) return false;
        delay(1);
    }
    while (uint32_t(micros() - started) < initializationHoldUs) {
        if (!mft::awake()) return false;
    }
    mft::lensAck(false);
    if (!mft::waitBody(false)) return false;
    delayMicroseconds(43);
    return mft::awake() && mft::writeByte(0x00, false);
}

bool dispatch(uint32_t command) {
    if (command == G6_PROFILE_REPLY.command) {
        g6Session = true;
        g6CaptureStatus = false;
        return sendProfile(G6_PROFILE_REPLY);
    }
    if (g6Session && command == G6_CAPTURE_TABLE_0700_REPLY.command) {
        return sendProfile(G6_CAPTURE_TABLE_0700_REPLY);
    }
    if (g6Session && command == G6_CAPTURE_TABLE_REPLY.command) {
        return sendProfile(G6_CAPTURE_TABLE_REPLY);
    }
    if (g6Session && command == G6_CAPTURE_TABLE_D504_REPLY.command) {
        return sendProfile(G6_CAPTURE_TABLE_D504_REPLY);
    }
    if (g6Session && (command == 0xb1d70000 || command == 0xb1d29d03 ||
                      command == G6_APERTURE_D504_COMMAND || command == G6_STOP_DOWN_COMMAND)) {
        const bool open = command == 0xb1d70000;
        const bool d504 = command == G6_APERTURE_D504_COMMAND;
        const bool stopDown = command == G6_STOP_DOWN_COMMAND;
        const uint16_t aperture = stopDown ? 0x06f3 : (d504 ? 0x04e0 : 0x03ba);
        const uint16_t holdUs = stopDown ? 22839 : (d504 ? 185 : (open ? 184 : 221));
        if (!sendG6ApertureReply(open, aperture, holdUs, stopDown)) return false;
        g6StoppedPolls = stopDown ? 6 : 0;
        g6CaptureStatus = true;
        return true;
    }
    if (g6Session && (command >> 16) == G6_EXPOSURE_COMMAND) {
        // The photo trace shows a 234 us Body ACK phase before the final
        // zero. Use the same response framing as B1 88.
        return sendG6ZeroReply(196);
    }
    if (g6Session && command == ENABLE_POLLING_COMMAND) {
        return sendG6ZeroReply(246);
    }
    for (const auto& reply : G1_PROFILE_REPLIES) {
        if (reply.command == command) return sendProfile(reply);
    }
    // Timed G1 replies and profile transfers own the checksum-to-reply ACK turnaround.
    const bool timedReply = command == initializeCommand ||
        command == G1_F4_COMMAND || command == G1_E3_COMMAND ||
        command == G1_E3_POLL_COMMAND ||
        command == 0xc0f60000 || command == 0xc0f90000;
    if (!timedReply) mft::lensAck(false);
    // The final two bytes vary during operation. Treat them as arguments
    // to the same counted-payload command.
    if ((command >> 16) == 0x6010) return receivePayload();

    switch (command) { // Byte order below matches a wire hex dump, left to right.
    case initializeCommand:
        return initializeLens();
    case 0xc0f60000: {
        constexpr uint8_t reply[] = {0x00, 0x0a, 0x11, 0xc4, 0x09};
        return sendG1StartupPacket(reply, 38);
    }
    case G1_F4_COMMAND:
        return sendG1F4();
    case 0xa0f50100:
        return mft::waitClockIdle();
    case 0xc0f90000:
        return sendG1StartupPacket(g1LensInfo, 44);
    case 0xc1f90000:
        return sendPacket(lensInfo);
    case 0xa042ffff: // The G1 clocks a checksum, then pauses CLK before the next command.
        return true;
    case 0xc1800106: // E-PL1 observed poll
    case 0xc1800102: // E-P1 observed poll
        return sendPacket(status);
    case 0x60f00000:
        return receivePayload(5);
    case 0x608006fe:
    case 0x6080fe02:
        return receivePayload(10);
    case G1_E3_COMMAND: {
        if (g6Session && g6CaptureStatus && g6StoppedPolls) {
            uint8_t stoppedStatus[] = {
                0xc0, 0xe0, 0x00, 0x00, 0x0a, 0x01, 0xff, 0xff,
                0xed, 0x06, 0x55, 0x00, 0x00, 0x80, 0xc9, 0x01,
                0x9f, 0x02, 0x39, 0x03, 0xe3, 0x03, 0x9e, 0x04,
                0x6d, 0x05, 0xe1, 0x05, 0xc3, 0x06, 0x00, 0x80,
                0x0d, 0x00, 0x00,
            };
            const bool first = g6StoppedPolls == 6;
            if (first) {
                stoppedStatus[30] = 0x9f;
                stoppedStatus[31] = 0x02;
            }
            if (g6StoppedPolls == 3 || g6StoppedPolls == 2) stoppedStatus[33] = 1;
            stoppedStatus[34] = sumBytes(stoppedStatus, 34);
            if (!sendE3Reply(stoppedStatus, first ? 263 : 235, 79)) return false;
            --g6StoppedPolls;
            return true;
        }
        // The G6 also requests this short status during capture, after
        // B1 D7 / B1 D2. The six replies in the burst trace match.
        static constexpr uint8_t g6ShortStatus[] = {
            0xa0, 0xe0, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff,
            0xba, 0x03, 0x03, 0x00, 0x00, 0x80, 0xf2, 0x02,
            0x6b, 0x03, 0xb1, 0x03, 0xff, 0x03, 0x55, 0x04,
            0xb5, 0x04, 0x01, 0x06, 0xf6, 0x06, 0x00, 0x80,
            0x0d, 0x00, 0x78,
        };
        if (g6Session && g6CaptureStatus) return sendE3Reply(g6ShortStatus, 232, 80);
        // G6-1442A-startup-late.wfm. Last byte is the additive checksum.
        static constexpr uint8_t g6StartupStatus[] = {
            0x00, 0xe0, 0x00, 0x00, 0x01, 0x01, 0xff, 0xff,
            0xc2, 0x03, 0x0b, 0x00, 0x00, 0x80, 0xd7, 0x02,
            0x5c, 0x03, 0xaa, 0x03, 0xfe, 0x03, 0x5c, 0x04,
            0xc5, 0x04, 0x2e, 0x06, 0x31, 0x07, 0x00, 0x80,
            0x0d, 0x00, 0x38,
        };
        if (g6Session) return sendE3Reply(g6StartupStatus, 251, 67);
        // The G1 startup status includes 34 data bytes and a checksum.
        static constexpr uint8_t tail[] = {
            0x00, 0xe0, 0x00, 0x00, 0x14, 0x01, 0xff, 0xff,
            0xee, 0x04, 0xa1, 0x00, 0x00, 0x80, 0x0a, 0x01,
            0xc6, 0x01, 0xba, 0x02, 0xca, 0x03, 0xf9, 0x04,
            0x4e, 0x06, 0x0b, 0x07, 0xd6, 0x07, 0x00, 0x80,
            0x0d, 0x00, 0x2e,
        };
        return sendE3Reply(tail, 240, 80);
    }
    case G1_E3_POLL_COMMAND: {
        g6CaptureStatus = false;
        // G6 live view, fullpayloadnormal.wfm and fullpayloadoff.wfm.
        static constexpr uint8_t g6LiveStatus[] = {
            0xa0, 0xe0, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff,
            0xba, 0x03, 0x03, 0x00, 0x00, 0x80, 0xf2, 0x02,
            0x6b, 0x03, 0xb1, 0x03, 0xff, 0x03, 0x55, 0x04,
            0xb5, 0x04, 0x02, 0x06, 0xf7, 0x06, 0x6b, 0x03,
            0x6b, 0x03, 0x6b, 0x03, 0x6b, 0x03, 0x1d, 0x00,
            0xc2,
        };
        if (g6Session) return sendE3Reply(g6LiveStatus, 216, 85);
        // Static poll response recovered from repeated G1 / H-FS1442A
        // exchanges in NewFile1.wfm. The final byte is the captured checksum.
        static constexpr uint8_t poll[] = {
            0x00, 0xe0, 0x00, 0x00, 0x14, 0x01, 0xff, 0xff,
            0xee, 0x04, 0xa1, 0x00, 0x00, 0x80, 0x0a, 0x01,
            0xc6, 0x01, 0xba, 0x02, 0xca, 0x03, 0xf9, 0x04,
            0x4e, 0x06, 0x0b, 0x07, 0xd5, 0x07, 0xc6, 0x01,
            0xc6, 0x01, 0xc6, 0x01, 0xc6, 0x01, 0x0d, 0x00,
            0xc9,
        };
        return sendE3Reply(poll, 240, 85);
    }
    case ENABLE_POLLING_COMMAND:
        if (!mft::waitBody(true)) return false;
        mft::lensAck(true);
        delayMicroseconds(2);
        mft::lensAck(false);
        return mft::waitBody(false) && mft::writeByte(0x00);
    default:
        return true; // The command checksum is the only supported reply.
    }
}

enum class Session { AwaitingWake, AwaitingInitialization, Running };

Session session = Session::AwaitingWake;
bool waitForBodyLow;
uint32_t lastExchangeUs;

// After a quiet interval, CLK staying low marks a new wake handshake.
bool isRestart(uint32_t bodyRiseUs) {
    constexpr uint32_t qualifyUs = 32;
    do {
        if (mft::clockHigh() || !mft::bodyAck() || !mft::awake()) return false;
    } while (uint32_t(micros() - bodyRiseUs) < qualifyUs);
    return true;
}

bool exchangeCommand(bool initializing, uint32_t bodyRiseUs) {
    if (initializing) {
        constexpr uint32_t firstByteReadyUs = 36;
        constexpr uint32_t clockIdleTimeoutUs = 1000;
        for (;;) {
            if (!mft::bodyAck() || !mft::awake()) return false;
            const uint32_t elapsed = micros() - bodyRiseUs;
            if (mft::clockHigh() && elapsed >= firstByteReadyUs) break;
            if (elapsed >= clockIdleTimeoutUs) return false;
        }
    }

    uint8_t bytes[4];
    if (!mft::readWithChecksum(bytes, sizeof(bytes), initializing) || !mft::waitBody(false)) return false;
    uint32_t command = 0;
    for (const uint8_t byte : bytes) command = (command << 8) | byte;
    if (initializing && command != initializeCommand) return false;
    return dispatch(command) && mft::waitBody(false);
}

} // namespace

bool lens::setAperture(float fNumber) {
    return setLensAperture(fNumber);
}

void setup() {
    mft::begin();
    if (sendCustomG1Profile) prepareG1Profile();
    if (lens::useCustomApertureAtBoot) lens::setAperture(lens::initialAperture);
}

void loop() {
    if (!mft::awake()) {
        mft::release();
        session = Session::AwaitingWake;
        waitForBodyLow = false;
        delay(1);
        return;
    }
    if (waitForBodyLow && !mft::waitBody(false)) return;
    waitForBodyLow = false;
    if (!mft::waitBody(true)) return;
    const uint32_t bodyRiseUs = micros();

    constexpr uint32_t restartIdleUs = 3000;
    const bool mayRestart = session == Session::AwaitingInitialization ||
        uint32_t(bodyRiseUs - lastExchangeUs) >= restartIdleUs;
    if (session == Session::AwaitingWake || (mayRestart && isRestart(bodyRiseUs))) {
        mft::release();
        if (mft::waitWake(bodyRiseUs) && mft::pulseWake()) {
            session = Session::AwaitingInitialization;
        } else {
            session = Session::AwaitingWake;
            waitForBodyLow = true;
        }
        return;
    }

    const bool initializing = session == Session::AwaitingInitialization;
    const bool complete = mft::bodyAck() && exchangeCommand(initializing, bodyRiseUs);
    mft::release();
    if (initializing) session = complete ? Session::Running : Session::AwaitingWake;
    waitForBodyLow = !complete;
    lastExchangeUs = micros();
}
