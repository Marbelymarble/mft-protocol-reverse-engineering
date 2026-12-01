#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <driver/dedic_gpio.h>
#include <driver/gpio.h>
#include <driver/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <hal/cpu_ll.h>
#include <soc/gpio_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/io_mux_reg.h>

// ESP-IDF 4.4 declares C++ flag overloads inside this header's extern "C" block.
// The SPI2 calls here need only the plain enum constants.
#pragma push_macro("FLAG_ATTR")
#undef FLAG_ATTR
#define FLAG_ATTR(type)
#include <hal/spi_ll.h>
#pragma pop_macro("FLAG_ATTR")

#include "g1_profile.h"
#include "lens_settings.h"

#ifndef MFT_USB_DEBUG
#define MFT_USB_DEBUG 0
#endif
constexpr bool USB_DEBUG = MFT_USB_DEBUG != 0;
static_assert(lens::focalLengthMm > 0, "Focal length must be positive");
static_assert(lens::widestAperture >= 0.5f && lens::narrowestAperture <= 64.0f &&
              lens::widestAperture <= lens::initialAperture &&
              lens::initialAperture <= lens::narrowestAperture,
              "Use an ordered aperture range between f/0.5 and f/64");

float currentAperture = lens::initialAperture;
uint16_t currentApertureAv;
bool reportCustomAperture;
constexpr bool sendCustomG1Profile = lens::useCustomMetadata && lens::useCustomStartupProfile;
uint8_t customG1Profile[sizeof(g1::replyC3F02000)];

// Payloads exclude the leading byte count and trailing additive checksum.
// These observed example bytes are NOT a complete, decoded lens description.
// Replace them with captures for your lens/body when investigating compatibility.
uint8_t lensInfo[] = {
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

// GPIO numbers, not physical mount contact numbers. All are configurable.
constexpr gpio_num_t CLOCK_PIN = GPIO_NUM_1;    // Body -> ESP32-C3
constexpr gpio_num_t DATA_PIN = GPIO_NUM_3;     // Single bidirectional data line
constexpr gpio_num_t BODY_ACK_PIN = GPIO_NUM_4; // Body -> ESP32-C3
constexpr gpio_num_t LENS_ACK_PIN = GPIO_NUM_5; // ESP32-C3 -> body
constexpr bool USE_AWAKE_PIN = false; // Enable if the board stays powered while the body sleeps.
constexpr gpio_num_t AWAKE_PIN = GPIO_NUM_6;    // Optional body power/sleep sense, level shifted
constexpr uint32_t TIMEOUT_US = 250000;
constexpr uint32_t BYTE_TIMEOUT_US = 1000;
constexpr uint32_t RESTART_IDLE_US = 3000;
constexpr uint32_t RESTART_CLK_LOW_US = 32;
constexpr uint32_t G1_F4_COMMAND = 0xc0f40000;
constexpr uint32_t G1_E3_COMMAND = 0x81e30003;
constexpr uint32_t G1_E3_POLL_COMMAND = 0x81e30403;
constexpr uint32_t G6_PROFILE_QUERY = 0x8110187e;
constexpr uint32_t ENABLE_POLLING_COMMAND = 0xb1880302;
constexpr uint32_t G6_APERTURE_D504_COMMAND = 0xb1d2d504;
constexpr bool USE_G1_STARTUP = true; // Use the Panasonic G1 startup values captured with the H-FS1442A.
// --------------------------------------------------------------------

constexpr uint32_t CLOCK_MASK = 1U << CLOCK_PIN;
constexpr uint32_t DATA_MASK = 1U << DATA_PIN;
constexpr uint32_t BODY_ACK_MASK = 1U << BODY_ACK_PIN;
constexpr uint32_t LENS_ACK_MASK = 1U << LENS_ACK_PIN;
constexpr uint32_t AWAKE_MASK = 1U << AWAKE_PIN;
constexpr uint32_t SPI_CS_INPUT_REG = GPIO_FUNC0_IN_SEL_CFG_REG + FSPICS0_IN_IDX * sizeof(uint32_t);
// ESP32-C3 IO_MUX pin filter enable. IDF 4.4 lacks the public filter driver.
constexpr uint32_t CLOCK_PIN_FILTER_ENABLE = 1U << 15;
constexpr uint32_t FAST_DATA_OUT_MASK = 1U; // Dedicated output channel 0.

portMUX_TYPE byteLock = portMUX_INITIALIZER_UNLOCKED;
uint32_t byteTimeoutCycles;
uint32_t spiEndHoldCycles;
uint32_t fastClockMask;
uint32_t fastDataMask;
uint32_t fastAwakeMask;
bool fastReplyClock;
bool g6CaptureStatus;
uint8_t g6StoppedPolls;
bool g6Session;

enum class ClockWait : uint8_t { NotStarted, IdleHigh, Falling, Rising, SpiDone, SpiCount, Complete };
struct ShiftResult {
    uint16_t bits;
    ClockWait wait;
};
struct TransactionDiagnostics {
    ShiftResult lastTransmit;
    ShiftResult lastReceive;
    uint16_t lastTransmitExpected;
    uint32_t lastSpiBitCount;
    uint32_t spiOverrunBits;
    uint32_t spiOverrunExpected;
    uint16_t spiEmptyCountExpected;
    uint8_t spiEmptyCount;
    uint16_t profileBytesSent;
    uint16_t profileBytesExpected;
};
TransactionDiagnostics diagnostics;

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

bool lens::setAperture(float fNumber) {
    if (!useCustomMetadata || !(fNumber >= widestAperture && fNumber <= narrowestAperture)) {
        return false;
    }
    currentAperture = fNumber;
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

inline uint32_t __attribute__((always_inline)) sampleBus() {
    return REG_READ(GPIO_IN_REG);
}

inline bool __attribute__((always_inline)) busAwake(uint32_t inputs) {
    return !USE_AWAKE_PIN || (inputs & AWAKE_MASK) != 0;
}

bool awake() { return busAwake(sampleBus()); }

inline void __attribute__((always_inline)) ack(bool high) {
    if (high) REG_WRITE(GPIO_OUT_W1TS_REG, LENS_ACK_MASK);
    else REG_WRITE(GPIO_OUT_W1TC_REG, LENS_ACK_MASK);
}

inline void __attribute__((always_inline)) releaseBus() {
    REG_WRITE(GPIO_ENABLE_W1TC_REG, DATA_MASK);
    ack(false);
}

void serviceLensConsole();

template <bool allowConsole = false>
bool waitBody(bool high) {
    const uint32_t start = micros();
    bool consolePending = USB_DEBUG && allowConsole;
    uint32_t elapsed;
    do {
        const uint32_t inputs = sampleBus();
        if (!busAwake(inputs)) return false;
        if (((inputs & BODY_ACK_MASK) != 0) == high) return true;
        elapsed = micros() - start;
        // Check for interactive input once in a live-view frame gap.
        if (consolePending && elapsed >= 5000 && elapsed < TIMEOUT_US) {
            consolePending = false;
            serviceLensConsole();
        }
    } while (elapsed < TIMEOUT_US);
    return false;
}

inline bool __attribute__((always_inline)) waitClock(bool high, uint32_t start,
                                                      uint32_t& inputs) {
    // Read the CPU's dedicated GPIO input directly. Debug bookkeeping and
    // general-purpose GPIO register reads cost too much inside a 220 ns half-cycle.
    do {
        inputs = cpu_ll_read_dedic_gpio_in();
        if (USE_AWAKE_PIN && (inputs & fastAwakeMask) == 0) return false;
        if (((inputs & fastClockMask) != 0) == high) return true;
    } while (uint32_t(ESP.getCycleCount() - start) < byteTimeoutCycles);
    return false;
}

inline void __attribute__((always_inline)) readyForByte(bool pulseAck) {
    if (pulseAck && (REG_READ(GPIO_OUT_REG) & LENS_ACK_MASK)) {
        // The previous reply byte leaves ACK high. Pulse it low to signal the next byte.
        ack(false);
        esp_rom_delay_us(1);
    }
    ack(true);
}

inline void __attribute__((always_inline)) routeData(uint32_t outputSignal) {
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + DATA_PIN * sizeof(uint32_t),
              GPIO_FUNC0_OEN_SEL | outputSignal);
}

inline void __attribute__((always_inline)) writeData(bool high) {
    if (high) RV_SET_CSR(CSR_GPIO_OUT_USER, FAST_DATA_OUT_MASK);
    else RV_CLEAR_CSR(CSR_GPIO_OUT_USER, FAST_DATA_OUT_MASK);
}

template <bool transmit>
inline ShiftResult __attribute__((always_inline)) clockGpioByte(uint8_t& value,
                                                                 uint32_t start) {
    uint8_t received = 0;
    uint8_t remaining = transmit ? value : 0;
    uint32_t inputs;
    uint32_t lastFall = 0;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        if (!waitClock(false, start, inputs)) return {bit, ClockWait::Falling};
        if (transmit) {
            if (bit == 0) REG_WRITE(GPIO_ENABLE_W1TS_REG, DATA_MASK);
            else writeData((remaining & 1U) != 0);
            remaining >>= 1;
        } else if (bit == 7) {
            lastFall = ESP.getCycleCount();
        }
        if (!waitClock(true, start, inputs)) return {bit, ClockWait::Rising};
        if (!transmit && (inputs & fastDataMask)) received |= 1U << bit;
    }
    if (!transmit) {
        value = received;
        // The known bus rates have low pulses near 1 us and 0.22 us.
        // Distinguish them at 0.5 us using the last receive bit.
        fastReplyClock = uint32_t(ESP.getCycleCount() - lastFall) < byteTimeoutCycles / 2000;
    }
    return {8, ClockWait::Complete};
}

template <bool transmit>
inline bool __attribute__((always_inline)) transferGpioByte(uint8_t& value, bool pulseAck) {
    portENTER_CRITICAL(&byteLock);
    if (transmit) {
        routeData(CPU_GPIO_OUT0_IDX);
        writeData((value & 1U) != 0);
    }
    readyForByte(pulseAck);
    const uint32_t start = ESP.getCycleCount();
    uint32_t inputs;
    ShiftResult result = {0, ClockWait::IdleHigh};
    if (waitClock(true, start, inputs)) result = clockGpioByte<transmit>(value, start);
    const bool complete = result.wait == ClockWait::Complete;
    REG_WRITE(GPIO_ENABLE_W1TC_REG, DATA_MASK);
    if (!transmit || !complete) ack(false);
    portEXIT_CRITICAL(&byteLock);
    if (USB_DEBUG) {
        if (transmit) {
            diagnostics.lastTransmit = result;
            diagnostics.lastTransmitExpected = 8;
        } else {
            diagnostics.lastReceive = result;
        }
    }
    return complete;
}

inline void __attribute__((always_inline)) selectSpi(bool selected) {
    REG_WRITE(SPI_CS_INPUT_REG, GPIO_SIG0_IN_SEL |
        (selected ? GPIO_MATRIX_CONST_ZERO_INPUT : GPIO_MATRIX_CONST_ONE_INPUT));
}

void configureSpi() {
    spi_ll_slave_init(&GPSPI2);
    spi_ll_slave_set_mode(&GPSPI2, 3, false);
    spi_ll_set_rx_lsbfirst(&GPSPI2, true);
    spi_ll_set_tx_lsbfirst(&GPSPI2, true);
}

// SPI2 shifts the data on the camera clock. Count edges only to end our local
// chip-select pulse at the requested length. The mount supplies no CS signal.
inline ShiftResult __attribute__((always_inline)) clockSpi(size_t bitCount, uint32_t start) {
    uint32_t inputs;
    for (size_t bit = 0; bit < bitCount; ++bit) {
        if (!waitClock(false, start, inputs)) return {uint16_t(bit), ClockWait::Falling};
        if (!waitClock(true, start, inputs)) return {uint16_t(bit), ClockWait::Rising};
        // A body can take hundreds of microseconds to start a burst. Once
        // it starts, time out only if it stops clocking the next byte.
        if ((bit & 7U) == 7U) start = ESP.getCycleCount();
    }
    // Let the final rising edge reach the SPI input before releasing DATA
    // and ending the synthetic CS pulse. Close before the camera parks CLK.
    const uint32_t holdStart = ESP.getCycleCount();
    while (uint32_t(ESP.getCycleCount() - holdStart) < spiEndHoldCycles) {}
    return {uint16_t(bitCount), ClockWait::Complete};
}

bool IRAM_ATTR __attribute__((noinline)) transmitSpi(const uint8_t* bytes, size_t count,
                                                     bool pulseAck) {
    if (count == 0 || count > SPI_LL_CPU_MAX_BIT_LEN / 8) return false;
    const size_t bitCount = count * 8;
    portENTER_CRITICAL(&byteLock);
    selectSpi(false);
    routeData(FSPIQ_OUT_IDX);
    spi_ll_slave_reset(&GPSPI2);
    for (size_t offset = 0; offset < count; offset += 4) {
        uint32_t word = 0;
        for (size_t i = 0; i < 4 && offset + i < count; ++i) {
            word |= uint32_t(bytes[offset + i]) << (8 * i);
        }
        GPSPI2.data_buf[offset / 4] = word;
    }
    spi_ll_cpu_tx_fifo_reset(&GPSPI2);
    spi_ll_clear_intr(&GPSPI2, SPI_LL_INTR_TRANS_DONE);
    spi_ll_slave_user_start(&GPSPI2);

    // The body releases DATA before a reply. Enable the pad at idle so the
    // first falling edge only has to propagate through SPI2, not enable GPIO.
    const bool clockHigh = (cpu_ll_read_dedic_gpio_in() & fastClockMask) != 0;
    if (clockHigh) {
        selectSpi(true);
        REG_WRITE(GPIO_ENABLE_W1TS_REG, DATA_MASK);
    }
    readyForByte(pulseAck);
    const uint32_t start = ESP.getCycleCount();
    uint32_t inputs;
    ShiftResult result = {0, ClockWait::IdleHigh};
    if (clockHigh || waitClock(true, start, inputs)) {
        if (!clockHigh) {
            selectSpi(true);
            REG_WRITE(GPIO_ENABLE_W1TS_REG, DATA_MASK);
        }
        result = clockSpi(bitCount, start);
    }
    REG_WRITE(GPIO_ENABLE_W1TC_REG, DATA_MASK);
    selectSpi(false);
    if (result.wait == ClockWait::Complete) {
        const uint32_t doneStart = ESP.getCycleCount();
        const uint32_t doneCycles = byteTimeoutCycles / 50; // 20 us to finish after CS rises.
        while (!spi_ll_usr_is_done(&GPSPI2) &&
               uint32_t(ESP.getCycleCount() - doneStart) < doneCycles) {}
        const size_t shifted = spi_ll_slave_get_rcv_bitlen(&GPSPI2);
        if (USB_DEBUG) diagnostics.lastSpiBitCount = shifted;
        if (!spi_ll_usr_is_done(&GPSPI2)) {
            result.wait = ClockWait::SpiDone;
        } else if (shifted <= 1) {
            // Both byte and burst replies can report an empty length after
            // GPIO saw every rising edge and SPI2 signaled TRANS_DONE.
            // Preserve Lens ACK so the body can finish the handshake.
            if (USB_DEBUG && diagnostics.spiEmptyCountExpected == 0) {
                diagnostics.spiEmptyCount = shifted;
                diagnostics.spiEmptyCountExpected = bitCount;
            }
        } else if (shifted + 1 < bitCount) {
            result.wait = ClockWait::SpiCount;
        } else if (USB_DEBUG && shifted > bitCount && diagnostics.spiOverrunBits == 0) {
            // The requested edges have already passed on CLK. Retain the
            // first surplus count and let the next body handshake determine
            // whether the camera accepted the reply.
            diagnostics.spiOverrunBits = shifted;
            diagnostics.spiOverrunExpected = bitCount;
        }
    }
    const bool complete = result.wait == ClockWait::Complete;
    if (!complete) ack(false);
    portEXIT_CRITICAL(&byteLock);
    if (!complete) {
        // A timeout before CS was asserted may leave SPI2 waiting for a frame.
        periph_module_reset(PERIPH_SPI2_MODULE);
        configureSpi();
    }
    if (USB_DEBUG) {
        diagnostics.lastTransmit = result;
        diagnostics.lastTransmitExpected = bitCount;
    }
    return complete;
}

bool IRAM_ATTR __attribute__((noinline)) receiveByte(uint8_t& value) {
    return transferGpioByte<false>(value, false);
}

bool IRAM_ATTR __attribute__((noinline)) sendByte(uint8_t value, bool pulseAck = true) {
    if (fastReplyClock) return transmitSpi(&value, 1, pulseAck);
    return transferGpioByte<true>(value, pulseAck);
}

// Body sends N bytes, then clocks back the modulo-256 sum from the lens.
bool receiveWithChecksum(uint8_t* bytes, size_t count, uint8_t* received = nullptr) {
    uint8_t sum = 0;
    for (size_t i = 0; i < count; ++i) {
        uint8_t value;
        if (!receiveByte(value)) return false;
        if (bytes) bytes[i] = value;
        if (received) ++*received;
        sum += value;
    }
    return waitBody(false) && sendByte(sum);
}

// Lens replies with byte count, payload, sum(payload). Count is not summed.
template <size_t N>
bool sendPacket(const uint8_t (&bytes)[N]) {
    static_assert(N <= 255, "Packet too long");
    if (!sendByte(N)) return false;
    uint8_t sum = 0;
    for (uint8_t value : bytes) {
        if (!waitBody(false) || !sendByte(value)) return false;
        sum += value;
    }
    return waitBody(false) && sendByte(sum);
}

bool sendG1ReplyByte(uint8_t value, uint8_t ackHighUs, uint16_t ackLowUs) {
    delayMicroseconds(ackHighUs);
    ack(false);
    delayMicroseconds(ackLowUs);
    return awake() && sendByte(value, false);
}

template <size_t N>
bool sendG1StartupPacket(const uint8_t (&bytes)[N], uint8_t lengthAckLowUs, const char*& stage) {
    static_assert(N >= 3 && N <= 255, "G1 startup timing requires at least three payload bytes");
    // Measured on the G1 and H-FS1442A at 500 kHz. Lens ACK is still high
    // from the command checksum when the body releases its ACK.
    stage = "G1 startup packet length timeout";
    if (!sendG1ReplyByte(uint8_t(N), 7, lengthAckLowUs)) return false;

    uint8_t sum = 0;
    stage = "G1 startup packet payload timeout";
    for (size_t i = 0; i < N; ++i) {
        constexpr uint8_t highUs[] = {1, 6, 21, 19};
        constexpr uint8_t lowUs[] = {2, 62, 27, 27};
        const size_t timing = i < 3 ? i : 3;
        if (!waitBody(false) || !sendG1ReplyByte(bytes[i], highUs[timing], lowUs[timing])) return false;
        sum += bytes[i];
    }

    stage = "G1 startup packet checksum timeout";
    if (!waitBody(false) || !sendG1ReplyByte(sum, 19, 27) || !waitBody(false)) return false;
    delayMicroseconds(42);
    return awake();
}

bool sendG1F4(const char*& stage) {
    // Length, payload and checksum from the G1 / H-FS1442A capture.
    constexpr uint8_t reply[] = {0x05, 0x00, 0x40, 0x00, 0x02, 0x00, 0x42};
    struct AckTiming { uint8_t highUs; uint8_t lowUs; };
    // Hold Lens ACK high after Body ACK drops, then leave it low before each byte.
    constexpr AckTiming timing[] = {{9, 38}, {4, 2}, {9, 62}, {19, 26}, {28, 27}, {28, 26}, {28, 27}};
    static_assert(sizeof(reply) == sizeof(timing) / sizeof(timing[0]), "Missing F4 ACK timing");

    for (size_t i = 0; i < sizeof(reply); ++i) {
        stage = "F4 waiting for Body ACK low before reply byte";
        if (i != 0 && !waitBody(false)) return false;
        if (i == 0) stage = "F4 length byte clock timeout";
        else if (i == sizeof(reply) - 1) stage = "F4 reply checksum clock timeout";
        else stage = "F4 payload byte clock timeout";
        if (!sendG1ReplyByte(reply[i], timing[i].highUs, timing[i].lowUs)) return false;
    }
    stage = "F4 waiting for Body ACK low after reply";
    if (!waitBody(false)) return false;
    delayMicroseconds(51);
    return awake();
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

bool sendProfile(const ProfileReply& reply, const char*& stage) {
    if (USB_DEBUG) diagnostics.profileBytesExpected = reply.size;
    // Both length bytes have individual ACK cycles. The length includes the checksum.
    stage = "profile length low byte timeout";
    if (!sendG1ReplyByte(uint8_t(reply.size), 10, reply.lengthAckLowUs)) return false;
    stage = "profile length high byte timeout";
    if (!waitBody(false) || !sendG1ReplyByte(uint8_t(reply.size >> 8), 4, 2)) return false;

    stage = "profile waiting for Body ACK low before burst";
    if (!waitBody(false)) return false;
    delayMicroseconds(9);
    ack(false);
    delayMicroseconds(reply.burstAckLowUs);

    // Body ACK stays high through the stream. Each burst gets its own Lens ACK
    // pulse and SPI2 frame. Copy from flash before masking interrupts in SPI2 setup.
    stage = "profile burst clock timeout";
    uint8_t burst[SPI_LL_CPU_MAX_BIT_LEN / 8];
    for (size_t offset = 0; offset < reply.size;) {
        const size_t remaining = reply.size - offset;
        const size_t count = remaining < sizeof(burst) ? remaining : sizeof(burst);
        std::memcpy(burst, reply.bytes + offset, count);
        if (!awake() || !transmitSpi(burst, count, false)) return false;
        offset += count;
        if (USB_DEBUG) diagnostics.profileBytesSent = offset;
        if (offset == reply.size) break;

        delayMicroseconds(6);
        ack(false);
        delayMicroseconds(70);
        if (!(sampleBus() & BODY_ACK_MASK)) {
            stage = "profile Body ACK dropped between bursts";
            return false;
        }
    }

    stage = "profile waiting for Body ACK low after reply";
    if (!waitBody(false)) return false;
    delayMicroseconds(4);
    return awake();
}

bool receivePayload(const char*& stage, uint8_t expected = 0) {
    stage = "waiting for Body ACK before payload";
    if (!waitBody(true)) return false;
    uint8_t count;
    stage = "payload length clock timeout";
    if (!receiveByte(count)) return false;
    if (expected && count != expected) {
        stage = "unexpected payload length";
        return false;
    }
    // Acknowledge known control packets without simulating motors or decoding
    // undocumented fields. The advertised status stays at the configured values.
    stage = "payload or checksum clock timeout";
    return receiveWithChecksum(nullptr, count);
}

template <size_t N>
bool sendE3Reply(const uint8_t (&reply)[N], uint8_t lengthAckLowUs,
                 uint8_t burstAckLowUs, const char*& stage) {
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
    // Both length bytes are individually handshaken. Data and checksum
    // follow under a single Lens ACK pulse.
    stage = "81 E3 length low byte timeout";
    if (!sendG1ReplyByte(N, 10, lengthAckLowUs)) return false;
    stage = "81 E3 length high byte timeout";
    if (!waitBody(false) || !sendG1ReplyByte(0x00, 4, 2)) return false;

    stage = "81 E3 waiting for Body ACK low before burst";
    if (!waitBody(false)) return false;
    delayMicroseconds(9);
    ack(false);
    delayMicroseconds(burstAckLowUs);
    stage = "81 E3 reply burst clock timeout";
    return awake() && transmitSpi(bytes, N, false);
}

bool sendG6ApertureReply(bool open, uint16_t capturedAv, uint16_t ackHighUs, bool stopDown,
                         const char*& stage) {
    // Both observed commands use an ACK-only exchange, a one-byte
    // count, then a contiguous two-byte aperture reply.
    delayMicroseconds(10);
    ack(false);
    stage = "G6 aperture waiting for Body ACK high";
    if (!waitBody(true)) return false;
    delayMicroseconds(stopDown ? 126 : (open ? 80 : 117));
    if (!awake()) return false;
    ack(true);
    delayMicroseconds(ackHighUs);
    ack(false);
    stage = "G6 aperture waiting for Body ACK low";
    if (!waitBody(false)) return false;
    delayMicroseconds(stopDown ? 94 : (open ? 52 : 85));
    stage = "G6 aperture length timeout";
    if (!awake() || !sendByte(2, false) || !waitBody(false)) return false;

    // The body waits for a new Lens ACK pulse after the length byte.
    delayMicroseconds(stopDown ? 42 : 10);
    ack(false);
    delayMicroseconds(57);
    uint8_t aperture[2];
    writeWord(aperture, reportCustomAperture ? currentApertureAv : capturedAv);
    stage = "G6 aperture reply timeout";
    return awake() && transmitSpi(aperture, sizeof(aperture), false);
}

bool dispatch(uint32_t command, const char*& stage) {
    // The third byte is a shutter argument. The stock lens follows the
    // command checksum with an ACK exchange and one zero byte.
    if (g6Session && (command >> 16) == 0xb189U) {
        delayMicroseconds(10);
        ack(false);
        stage = "B1 89 waiting for Body ACK high";
        if (!waitBody(true)) return false;
        delayMicroseconds(38);
        if (!awake()) return false;
        ack(true);
        delayMicroseconds(196);
        ack(false);
        stage = "B1 89 waiting for Body ACK low";
        if (!waitBody(false)) return false;
        delayMicroseconds(43);
        stage = "B1 89 reply clock timeout";
        return awake() && sendByte(0x00, false);
    }
    if (command == G6_PROFILE_REPLY.command) {
        g6Session = true;
        g6CaptureStatus = false;
        return sendProfile(G6_PROFILE_REPLY, stage);
    }
    if (g6Session && command == G6_CAPTURE_TABLE_0700_REPLY.command) {
        return sendProfile(G6_CAPTURE_TABLE_0700_REPLY, stage);
    }
    if (g6Session && command == G6_CAPTURE_TABLE_REPLY.command) {
        return sendProfile(G6_CAPTURE_TABLE_REPLY, stage);
    }
    if (g6Session && command == G6_CAPTURE_TABLE_D504_REPLY.command) {
        return sendProfile(G6_CAPTURE_TABLE_D504_REPLY, stage);
    }
    if (g6Session && (command == 0xb1d70000 || command == 0xb1d29d03 ||
                      command == G6_APERTURE_D504_COMMAND || command == G6_STOP_DOWN_COMMAND)) {
        const bool open = command == 0xb1d70000;
        const bool d504 = command == G6_APERTURE_D504_COMMAND;
        const bool stopDown = command == G6_STOP_DOWN_COMMAND;
        const uint16_t aperture = stopDown ? 0x06f3 : (d504 ? 0x04e0 : 0x03ba);
        const uint16_t holdUs = stopDown ? 22839 : (d504 ? 185 : (open ? 184 : 221));
        if (!sendG6ApertureReply(open, aperture, holdUs, stopDown, stage)) return false;
        g6StoppedPolls = stopDown ? 6 : 0;
        g6CaptureStatus = true;
        return true;
    }
    if (USE_G1_STARTUP) {
        for (const auto& reply : G1_PROFILE_REPLIES) {
            if (reply.command == command) return sendProfile(reply, stage);
        }
    }
    // Timed G1 replies and profile transfers own the checksum-to-reply ACK turnaround.
    const bool timedReply = command == G1_F4_COMMAND || command == G1_E3_COMMAND ||
        command == G1_E3_POLL_COMMAND ||
        (g6Session && command == ENABLE_POLLING_COMMAND) ||
        (USE_G1_STARTUP && (command == 0xc0f60000 || command == 0xc0f90000));
    if (!timedReply) ack(false);
    // The final two bytes vary during operation. Treat them as arguments
    // to the same counted-payload command.
    if ((command >> 16) == 0x6010) return receivePayload(stage);

    switch (command) { // Byte order below matches a wire hex dump, left to right.
    case 0xb0f20000: // Steven Bell's initialization sequence.
        g6Session = false;
        // The caller already saw Body ACK low after the checksum. On the G1
        // it can return high before this handler starts.
        stage = "init waiting for Body ACK high after checksum";
        if (!waitBody(true)) return false;
        delayMicroseconds(12); // Body ACK to Lens ACK on the captured G1 handshake.
        stage = "init camera slept before reply";
        if (!awake()) return false;
        ack(true);
        // The working G1 lens holds Lens ACK high for about 207 ms here.
        for (unsigned i = 0; i < (USE_G1_STARTUP ? 207U : 500U); ++i) {
            if (!awake()) return false;
            delay(1);
        }
        ack(false);
        stage = "init waiting for Body ACK low after pause";
        if (!waitBody(false)) return false;
        if (USE_G1_STARTUP) delayMicroseconds(43);
        stage = "init waiting for clocks for 00";
        // Prepare DATA before announcing the reply with Lens ACK.
        return sendByte(0x00, false);
    case 0xc0f60000: {
        const uint8_t reply[] = {0x00, 0x0a, USE_G1_STARTUP ? 0x11 : 0x10, 0xc4, 0x09};
        return USE_G1_STARTUP ? sendG1StartupPacket(reply, 38, stage) : sendPacket(reply);
    }
    case G1_F4_COMMAND:
        return sendG1F4(stage);
    case 0xa0f50100: { // Wait for the clock to return to its idle level.
        const uint32_t start = micros();
        do {
            const uint32_t inputs = sampleBus();
            if (!busAwake(inputs)) return false;
            if (inputs & CLOCK_MASK) return true;
        } while (uint32_t(micros() - start) < TIMEOUT_US);
        return false;
    }
    case 0xc0f90000:
        return USE_G1_STARTUP ? sendG1StartupPacket(g1LensInfo, 44, stage) : sendPacket(g1LensInfo);
    case 0xc1f90000:
        return sendPacket(lensInfo);
    case 0xa042ffff: // The G1 clocks a checksum, then pauses CLK before the next command.
        return true;
    case 0xc1800106: // E-PL1 observed poll
    case 0xc1800102: // E-P1 observed poll
        return sendPacket(status);
    case 0x60f00000:
        return receivePayload(stage, 5);
    case 0x608006fe:
    case 0x6080fe02:
        return receivePayload(stage, 10);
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
            if (!sendE3Reply(stoppedStatus, first ? 263 : 235, 79, stage)) return false;
            --g6StoppedPolls;
            return true;
        }
        // The G6 also requests this short status during capture, after
        // B1 D7 / B1 D2. The six replies in the burst trace match.
        static DRAM_ATTR const uint8_t g6ShortStatus[] = {
            0xa0, 0xe0, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff,
            0xba, 0x03, 0x03, 0x00, 0x00, 0x80, 0xf2, 0x02,
            0x6b, 0x03, 0xb1, 0x03, 0xff, 0x03, 0x55, 0x04,
            0xb5, 0x04, 0x01, 0x06, 0xf6, 0x06, 0x00, 0x80,
            0x0d, 0x00, 0x78,
        };
        if (g6Session && g6CaptureStatus) return sendE3Reply(g6ShortStatus, 232, 80, stage);
        // G6-1442A-startup-late.wfm. Last byte is the additive checksum.
        static DRAM_ATTR const uint8_t g6StartupStatus[] = {
            0x00, 0xe0, 0x00, 0x00, 0x01, 0x01, 0xff, 0xff,
            0xc2, 0x03, 0x0b, 0x00, 0x00, 0x80, 0xd7, 0x02,
            0x5c, 0x03, 0xaa, 0x03, 0xfe, 0x03, 0x5c, 0x04,
            0xc5, 0x04, 0x2e, 0x06, 0x31, 0x07, 0x00, 0x80,
            0x0d, 0x00, 0x38,
        };
        if (g6Session) return sendE3Reply(g6StartupStatus, 251, 67, stage);
        // H-FS1442A capture. The two length bytes have individual handshakes.
        // The 34 data bytes and checksum share one handshake.
        // Keep these bytes in RAM because SPI2 setup reads them with interrupts masked.
        static DRAM_ATTR const uint8_t tail[] = {
            0x00, 0xe0, 0x00, 0x00, 0x14, 0x01, 0xff, 0xff,
            0xee, 0x04, 0xa1, 0x00, 0x00, 0x80, 0x0a, 0x01,
            0xc6, 0x01, 0xba, 0x02, 0xca, 0x03, 0xf9, 0x04,
            0x4e, 0x06, 0x0b, 0x07, 0xd6, 0x07, 0x00, 0x80,
            0x0d, 0x00, 0x2e,
        };
        return sendE3Reply(tail, 240, 80, stage);
    }
    case G1_E3_POLL_COMMAND: {
        g6CaptureStatus = false;
        // G6 live view, fullpayloadnormal.wfm and fullpayloadoff.wfm.
        static DRAM_ATTR const uint8_t g6LiveStatus[] = {
            0xa0, 0xe0, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff,
            0xba, 0x03, 0x03, 0x00, 0x00, 0x80, 0xf2, 0x02,
            0x6b, 0x03, 0xb1, 0x03, 0xff, 0x03, 0x55, 0x04,
            0xb5, 0x04, 0x02, 0x06, 0xf7, 0x06, 0x6b, 0x03,
            0x6b, 0x03, 0x6b, 0x03, 0x6b, 0x03, 0x1d, 0x00,
            0xc2,
        };
        if (g6Session) return sendE3Reply(g6LiveStatus, 216, 85, stage);
        // Static poll response recovered from repeated G1 / H-FS1442A
        // exchanges in NewFile1.wfm. The final byte is the captured checksum.
        static DRAM_ATTR const uint8_t poll[] = {
            0x00, 0xe0, 0x00, 0x00, 0x14, 0x01, 0xff, 0xff,
            0xee, 0x04, 0xa1, 0x00, 0x00, 0x80, 0x0a, 0x01,
            0xc6, 0x01, 0xba, 0x02, 0xca, 0x03, 0xf9, 0x04,
            0x4e, 0x06, 0x0b, 0x07, 0xd5, 0x07, 0xc6, 0x01,
            0xc6, 0x01, 0xc6, 0x01, 0xc6, 0x01, 0x0d, 0x00,
            0xc9,
        };
        return sendE3Reply(poll, 240, 85, stage);
    }
    case ENABLE_POLLING_COMMAND:
        if (g6Session) {
            // After the checksum the G6 waits for Lens ACK to fall
            // before it raises Body ACK for the next phase.
            delayMicroseconds(10);
            ack(false);
        }
        stage = "B1 88 waiting for Body ACK high";
        if (!waitBody(true)) return false;
        if (g6Session) {
            // Pulse Lens ACK while the body holds ACK high, then
            // wait for it to release ACK before the final byte.
            delayMicroseconds(38);
            if (!awake()) return false;
            ack(true);
            delayMicroseconds(246);
            ack(false);
            stage = "B1 88 waiting for Body ACK low";
            if (!waitBody(false)) return false;
            delayMicroseconds(43);
            stage = "B1 88 reply clock timeout";
            return awake() && sendByte(0x00, false);
        }
        ack(true);
        delayMicroseconds(2);
        ack(false);
        return waitBody(false) && sendByte(0x00);
    default:
        stage = "unsupported command";
        return false; // Do not fabricate responses for unknown commands.
    }
}

// Save recent transactions without formatting text or touching USB between
// exchanges. Dump the newest records once the body stops sending commands.
struct TraceRecord {
    const char* stage;
    uint32_t pins;
    uint8_t bytes[4];
    uint8_t count;
    TransactionDiagnostics diagnostics;
};
constexpr size_t TRACE_CAPACITY = 16;
TraceRecord trace[TRACE_CAPACITY];
size_t traceHead;
size_t traceCount;

uint32_t tracePins() {
    return sampleBus() | (REG_READ(GPIO_OUT_REG) & LENS_ACK_MASK);
}

void recordTransaction(const char* stage, const uint8_t (&bytes)[4], uint8_t count) {
    if (!USB_DEBUG) return;
    TraceRecord& record = trace[traceHead];
    record.stage = stage;
    record.pins = tracePins();
    std::memcpy(record.bytes, bytes, sizeof(record.bytes));
    record.count = count;
    record.diagnostics = diagnostics;
    traceHead = (traceHead + 1) % TRACE_CAPACITY;
    if (traceCount < TRACE_CAPACITY) ++traceCount;
}

bool printTrace(const TraceRecord& record) {
    const auto& diagnostics = record.diagnostics;
    const uint32_t inputs = record.pins;
    const uint8_t* bytes = record.bytes;
    const uint8_t count = record.count;
    const char* stage = record.stage;
    char line[256];
    int length = std::snprintf(line, sizeof(line),
                               "MFT DEBUG: %s | CLK=%u DATA=%u BODY_ACK=%u LENS_ACK=%u",
                               stage, unsigned((inputs & CLOCK_MASK) != 0),
                               unsigned((inputs & DATA_MASK) != 0),
                               unsigned((inputs & BODY_ACK_MASK) != 0),
                               unsigned((inputs & LENS_ACK_MASK) != 0));
    if (length > 0 && size_t(length) < sizeof(line)) {
        const size_t space = sizeof(line) - size_t(length);
        length += std::snprintf(line + length, space, " | rx=%u/4 bytes=%02X %02X %02X %02X",
                                unsigned(count), unsigned(bytes[0]), unsigned(bytes[1]),
                                unsigned(bytes[2]), unsigned(bytes[3]));
        const bool receiveFailed = diagnostics.lastReceive.wait >= ClockWait::IdleHigh &&
            diagnostics.lastReceive.wait <= ClockWait::SpiCount;
        const ShiftResult result = receiveFailed ? diagnostics.lastReceive : diagnostics.lastTransmit;
        if (result.wait >= ClockWait::IdleHigh && result.wait <= ClockWait::SpiCount &&
            length > 0 && size_t(length) < sizeof(line)) {
            const char* waitingFor = result.wait == ClockWait::IdleHigh ? "idle-high"
                : result.wait == ClockWait::Falling ? "falling"
                : result.wait == ClockWait::Rising ? "rising"
                : result.wait == ClockWait::SpiDone ? "SPI2-done" : "SPI2-count";
            length += std::snprintf(line + length, sizeof(line) - size_t(length),
                                    " %s=%u/%u wait=%s", receiveFailed ? "rx_bits" : "tx",
                                    unsigned(result.bits),
                                    receiveFailed ? 8U : unsigned(diagnostics.lastTransmitExpected), waitingFor);
            if (result.wait >= ClockWait::SpiDone && length > 0 && size_t(length) < sizeof(line)) {
                length += std::snprintf(line + length, sizeof(line) - size_t(length),
                                        " spi_bits=%u", unsigned(diagnostics.lastSpiBitCount));
            }
        }
        if (diagnostics.spiOverrunBits && length > 0 && size_t(length) < sizeof(line)) {
            length += std::snprintf(line + length, sizeof(line) - size_t(length),
                                    " spi_overrun=%u/%u", unsigned(diagnostics.spiOverrunBits),
                                    unsigned(diagnostics.spiOverrunExpected));
        }
        if (diagnostics.profileBytesExpected && length > 0 && size_t(length) < sizeof(line)) {
            length += std::snprintf(line + length, sizeof(line) - size_t(length),
                                    " profile_bytes=%u/%u", unsigned(diagnostics.profileBytesSent),
                                    unsigned(diagnostics.profileBytesExpected));
        }
        if (diagnostics.spiEmptyCountExpected && length > 0 && size_t(length) < sizeof(line)) {
            length += std::snprintf(line + length, sizeof(line) - size_t(length),
                                    " spi_count=%u/%u", unsigned(diagnostics.spiEmptyCount),
                                    unsigned(diagnostics.spiEmptyCountExpected));
        }
    }
    if (length > 0 && size_t(length) < sizeof(line) && Serial.availableForWrite() >= length + 1) {
        line[length++] = '\n';
        return Serial.write(reinterpret_cast<const uint8_t*>(line), size_t(length)) == size_t(length);
    }
    return false;
}

void serviceLensConsole() {
    if (!USB_DEBUG) return;
    static char command[32];
    static size_t length = 0;
    static bool overflow = false;
    for (unsigned i = 0; i < sizeof(command) && Serial.available() > 0; ++i) {
        const int ch = Serial.read();
        if (ch < 0) break;
        if (ch != '\r' && ch != '\n') {
            if (length < sizeof(command) - 1) command[length++] = char(ch);
            else overflow = true;
            continue;
        }

        if (length == 0) continue;
        command[length] = '\0';
        char reply[144];
        int written;
        if (!overflow && std::strcmp(command, "lens") == 0) {
            written = std::snprintf(reply, sizeof(reply),
                "%.24s | target %u mm f/%.2f [%.2f–%.2f] | %s OIS %s | profile %s | aperture %s\n",
                lens::name, unsigned(lens::focalLengthMm), double(currentAperture),
                double(lens::widestAperture), double(lens::narrowestAperture),
                lens::focusMode == lens::FocusMode::Manual ? "MF" : "AF",
                lens::opticalStabilization ? "yes" : "no",
                sendCustomG1Profile ? "custom" : "captured",
                reportCustomAperture ? "custom" : "captured");
        } else if (!overflow && std::strcmp(command, "aperture captured") == 0) {
            reportCustomAperture = false;
            writeWord(status + 9, capturedOlympusAv);
            written = std::snprintf(reply, sizeof(reply), "Reporting captured aperture\n");
        } else if (!overflow && std::strncmp(command, "aperture ", 9) == 0) {
            const char* number = command + 9;
            char* end;
            const float value = std::strtof(number, &end);
            if (end != number && *end == '\0' && lens::setAperture(value)) {
                written = std::snprintf(reply, sizeof(reply), "Aperture set to f/%.2f\n", double(value));
            } else {
                written = std::snprintf(reply, sizeof(reply),
                    "Use a number from %.2f to %.2f with custom metadata enabled.\n",
                    double(lens::widestAperture), double(lens::narrowestAperture));
            }
        } else {
            written = std::snprintf(reply, sizeof(reply),
                                    "Commands: lens, aperture <f-number>, aperture captured\n");
        }
        length = 0;
        overflow = false;
        if (written > 0 && size_t(written) < sizeof(reply) &&
            Serial.availableForWrite() >= written) {
            Serial.write(reinterpret_cast<const uint8_t*>(reply), size_t(written));
        }
    }
}

void serviceDebugIdle(const char* stage, bool stalledHigh = false) {
    if (!USB_DEBUG) return;
    while (traceCount && bool(sampleBus() & BODY_ACK_MASK) == stalledHigh) {
        const size_t oldest = (traceHead + TRACE_CAPACITY - traceCount) % TRACE_CAPACITY;
        if (!printTrace(trace[oldest])) break;
        --traceCount;
    }

    static uint32_t lastIdleReport = 0;
    const uint32_t now = millis();
    if (traceCount || uint32_t(now - lastIdleReport) < 1000) return;
    lastIdleReport = now;
    const uint32_t inputs = tracePins();
    char line[144];
    const int length = std::snprintf(line, sizeof(line),
        "MFT DEBUG: %s | CLK=%u DATA=%u BODY_ACK=%u LENS_ACK=%u | %.24s %u mm\n",
        stage, unsigned((inputs & CLOCK_MASK) != 0), unsigned((inputs & DATA_MASK) != 0),
        unsigned((inputs & BODY_ACK_MASK) != 0), unsigned((inputs & LENS_ACK_MASK) != 0),
        lens::name, unsigned(lens::focalLengthMm));
    if (length > 0 && size_t(length) < sizeof(line) && Serial.availableForWrite() >= length) {
        Serial.write(reinterpret_cast<const uint8_t*>(line), size_t(length));
    }
}

bool startupRequested() {
    // At G1 startup the body raises ACK with CLK and DATA still low.
    // Live polling can park CLK low between frames, but raises it at
    // Body ACK. Qualify the startup levels before pulsing Lens ACK.
    const uint32_t start = micros();
    do {
        const uint32_t inputs = sampleBus();
        if (!busAwake(inputs) ||
            (inputs & (CLOCK_MASK | DATA_MASK | BODY_ACK_MASK)) != BODY_ACK_MASK) {
            return false;
        }
    } while (uint32_t(micros() - start) < RESTART_CLK_LOW_US);
    return true;
}

void pulseStartupAck() {
    ack(true);
    for (unsigned i = 0; i < 10 && awake(); ++i) delay(1);
    ack(false);
    fastReplyClock = false;
    g6Session = false;
}

void setup() {
    gpio_config_t inputs = {};
    inputs.pin_bit_mask = CLOCK_MASK | DATA_MASK | BODY_ACK_MASK;
    inputs.mode = GPIO_MODE_INPUT;
    ESP_ERROR_CHECK(gpio_config(&inputs));
    if (USE_AWAKE_PIN) {
        inputs.pin_bit_mask = AWAKE_MASK;
        inputs.pull_down_en = GPIO_PULLDOWN_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&inputs));
    }
    releaseBus();
    gpio_config_t output = {};
    output.pin_bit_mask = LENS_ACK_MASK;
    output.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&output));
    periph_module_enable(PERIPH_SPI2_MODULE);
    configureSpi();
    selectSpi(false);
    esp_rom_gpio_connect_in_signal(CLOCK_PIN, FSPICLK_IN_IDX, false);
    esp_rom_gpio_connect_in_signal(DATA_PIN, FSPID_IN_IDX, false);
    // Both transmit paths share the pad and use GPIO to control output enable.
    writeData(false);
    routeData(CPU_GPIO_OUT0_IDX);
    const int busInputs[] = {CLOCK_PIN, DATA_PIN, AWAKE_PIN};
    dedic_gpio_bundle_config_t fastInputs = {};
    fastInputs.gpio_array = busInputs;
    fastInputs.array_size = USE_AWAKE_PIN ? 3 : 2;
    fastInputs.flags.in_en = true;
    dedic_gpio_bundle_handle_t bundle;
    ESP_ERROR_CHECK(dedic_gpio_new_bundle(&fastInputs, &bundle));
    uint32_t bundleMask;
    ESP_ERROR_CHECK(dedic_gpio_get_in_mask(bundle, &bundleMask));
    fastClockMask = bundleMask & -bundleMask;
    fastDataMask = fastClockMask << 1;
    fastAwakeMask = fastDataMask << 1;
    REG_SET_BIT(IO_MUX_GPIO0_REG + CLOCK_PIN * sizeof(uint32_t), CLOCK_PIN_FILTER_ENABLE);

    const uint32_t cpuMhz = getCpuFrequencyMhz();
    byteTimeoutCycles = cpuMhz * BYTE_TIMEOUT_US;
    spiEndHoldCycles = (cpuMhz + 9) / 10; // At least 100 ns.
    if (USB_DEBUG) {
        Serial.begin(115200);
        Serial.setTxTimeoutMs(0);
    }
    if (sendCustomG1Profile) prepareG1Profile();
    if (lens::useCustomApertureAtBoot) lens::setAperture(lens::initialAperture);
}

void loop() {
    static bool started = false;
    static bool needBodyLow = true;
    static uint32_t lastExchangeUs = 0;
    if (!awake()) {
        releaseBus();
        started = false;
        needBodyLow = true;
        serviceLensConsole();
        serviceDebugIdle("camera asleep");
        delay(1);
        return;
    }
    if (!started) {
        if (!waitBody(true)) {
            serviceLensConsole();
            serviceDebugIdle("waiting for startup ACK");
            return;
        }
        pulseStartupAck();
        if (!awake()) return;
        started = true;
        lastExchangeUs = micros();
    }
    if (needBodyLow && !waitBody(false)) {
        releaseBus();
        serviceDebugIdle("waiting for BODY_ACK low", true);
        return;
    }
    if (!waitBody<true>(true)) {
        releaseBus();
        serviceDebugIdle("waiting for command ACK");
        return;
    }
    if (!USE_AWAKE_PIN && uint32_t(micros() - lastExchangeUs) >= RESTART_IDLE_US &&
        startupRequested()) {
        if (USB_DEBUG) diagnostics = {};
        recordTransaction("camera restart ACK", {0, 0, 0, 0}, 0);
        pulseStartupAck();
        lastExchangeUs = micros();
        needBodyLow = true;
        return;
    }
    needBodyLow = true;
    uint8_t bytes[4] = {};
    uint8_t received = 0;
    if (USB_DEBUG) diagnostics = {};
    bool ok = receiveWithChecksum(bytes, sizeof(bytes), USB_DEBUG ? &received : nullptr);
    const char* stage = received == sizeof(bytes) ? "checksum timeout" : "command byte timeout";
    uint32_t command = 0;
    if (ok) {
        for (uint8_t value : bytes) command = (command << 8) | value;
        ok = waitBody(false);
        stage = "ACK held after checksum";
        if (ok) {
            stage = "reply timeout";
            ok = dispatch(command, stage);
            if (ok) stage = "handled";
        }
    }
    if (ok && !waitBody(false)) {
        ok = false;
        stage = "ACK held after reply";
    }
    needBodyLow = !ok; // A completed transaction has already observed ACK low.
    releaseBus();
    lastExchangeUs = micros();
    recordTransaction(stage, bytes, received);
}
