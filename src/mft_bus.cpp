#include "mft_bus.h"

#include <Arduino.h>
#include <driver/dedic_gpio.h>
#include <driver/gpio.h>
#include <driver/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <hal/cpu_ll.h>
#include <soc/gpio_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/io_mux_reg.h>

// The IDF 4.4 header emits C++ flag operators inside an extern "C" block.
#pragma push_macro("FLAG_ATTR")
#undef FLAG_ATTR
#define FLAG_ATTR(type)
#include <hal/spi_ll.h>
#pragma pop_macro("FLAG_ATTR")

namespace mft {
namespace {

constexpr gpio_num_t clockPin = GPIO_NUM_1;
constexpr gpio_num_t dataPin = GPIO_NUM_3;
constexpr gpio_num_t bodyAckPin = GPIO_NUM_4;
constexpr gpio_num_t lensAckPin = GPIO_NUM_5;
constexpr gpio_num_t awakePin = GPIO_NUM_6;
constexpr bool useAwakePin = false;

constexpr uint32_t clockMask = 1U << clockPin;
constexpr uint32_t dataMask = 1U << dataPin;
constexpr uint32_t bodyAckMask = 1U << bodyAckPin;
constexpr uint32_t lensAckMask = 1U << lensAckPin;
constexpr uint32_t awakeMask = 1U << awakePin;
constexpr uint32_t clockFilterEnable = 1U << 15;
constexpr uint32_t spiSelectRegister =
    GPIO_FUNC0_IN_SEL_CFG_REG + FSPICS0_IN_IDX * sizeof(uint32_t);
constexpr uint32_t handshakeTimeoutUs = 250000;
constexpr uint32_t byteTimeoutUs = 1000;
constexpr uint32_t wakeDelayUs = 6827;
constexpr uint32_t wakePulseUs = 1515;

static_assert(burstCapacity == SPI_LL_CPU_MAX_BIT_LEN / 8, "Unexpected SPI2 buffer size");

portMUX_TYPE transferLock = portMUX_INITIALIZER_UNLOCKED;
uint32_t byteTimeoutCycles;
uint32_t fastClockLowCycles;
uint32_t spiHoldCycles;
uint32_t clockInput;
uint32_t dataInput;
uint32_t awakeInput;
bool fastReply;

inline __attribute__((always_inline)) bool waitClockEdge(bool high, uint32_t start,
                                                        uint32_t& inputs) {
    do {
        inputs = cpu_ll_read_dedic_gpio_in();
        if (useAwakePin && !(inputs & awakeInput)) return false;
        if (((inputs & clockInput) != 0) == high) return true;
    } while (uint32_t(ESP.getCycleCount() - start) < byteTimeoutCycles);
    return false;
}

inline __attribute__((always_inline)) void routeData(uint32_t signal) {
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + dataPin * sizeof(uint32_t),
              GPIO_FUNC0_OEN_SEL | signal);
}

inline __attribute__((always_inline)) void driveData(bool high) {
    if (high) RV_SET_CSR(CSR_GPIO_OUT_USER, 1U);
    else RV_CLEAR_CSR(CSR_GPIO_OUT_USER, 1U);
}

inline __attribute__((always_inline)) void releaseData() {
    REG_WRITE(GPIO_ENABLE_W1TC_REG, dataMask);
}

inline __attribute__((always_inline)) void announceByte(bool pulseAck) {
    if (pulseAck && (REG_READ(GPIO_OUT_REG) & lensAckMask)) {
        lensAck(false);
        esp_rom_delay_us(1);
    }
    lensAck(true);
}

template <bool write>
inline __attribute__((always_inline)) bool shiftByte(uint8_t& value, uint32_t start) {
    uint32_t inputs;
    if (!waitClockEdge(true, start, inputs)) return false;
    uint8_t received = 0;
    uint8_t remaining = value;
    uint32_t lastFall = 0;
    for (unsigned bit = 0; bit < 8; ++bit) {
        if (!waitClockEdge(false, start, inputs)) return false;
        if (write) {
            if (bit == 0) REG_WRITE(GPIO_ENABLE_W1TS_REG, dataMask);
            else driveData(remaining & 1U);
            remaining >>= 1;
        } else if (bit == 7) {
            lastFall = ESP.getCycleCount();
        }
        if (!waitClockEdge(true, start, inputs)) return false;
        if (!write && (inputs & dataInput)) received |= 1U << bit;
    }
    if (!write) {
        value = received;
        fastReply = uint32_t(ESP.getCycleCount() - lastFall) < fastClockLowCycles;
    }
    return true;
}

template <bool write>
inline __attribute__((always_inline)) bool transferByte(uint8_t& value, bool pulseAck,
                                                       uint32_t receiveHoldUs = 0) {
    portENTER_CRITICAL(&transferLock);
    if (write) {
        routeData(CPU_GPIO_OUT0_IDX);
        driveData(value & 1U);
    }
    announceByte(pulseAck);
    const bool complete = shiftByte<write>(value, ESP.getCycleCount());
    releaseData();
    if (!write && complete && receiveHoldUs) esp_rom_delay_us(receiveHoldUs);
    if (!write || !complete) lensAck(false);
    portEXIT_CRITICAL(&transferLock);
    return complete;
}

inline __attribute__((always_inline)) void selectSpi(bool selected) {
    REG_WRITE(spiSelectRegister, GPIO_SIG0_IN_SEL |
        (selected ? GPIO_MATRIX_CONST_ZERO_INPUT : GPIO_MATRIX_CONST_ONE_INPUT));
}

void configureSpi() {
    spi_ll_slave_init(&GPSPI2);
    spi_ll_slave_set_mode(&GPSPI2, 3, false);
    spi_ll_set_rx_lsbfirst(&GPSPI2, true);
    spi_ll_set_tx_lsbfirst(&GPSPI2, true);
}

// The body supplies CLK. Count complete bytes to frame our internal SPI2 CS.
inline __attribute__((always_inline)) bool clockBurst(std::size_t count, uint32_t start) {
    uint32_t inputs;
    for (std::size_t bit = 0; bit < count * 8; ++bit) {
        if (!waitClockEdge(false, start, inputs) || !waitClockEdge(true, start, inputs)) {
            return false;
        }
        if ((bit & 7U) == 7U) start = ESP.getCycleCount();
    }
    const uint32_t lastEdge = ESP.getCycleCount();
    while (uint32_t(ESP.getCycleCount() - lastEdge) < spiHoldCycles) {}
    return true;
}

bool IRAM_ATTR __attribute__((noinline)) transferSpi(const uint8_t* bytes, std::size_t count,
                                                     bool pulseAck) {
    if (count == 0 || count > burstCapacity) return false;
    // Load the SPI words before masking interrupts so callers can use flash data.
    uint32_t words[burstCapacity / 4] = {};
    for (std::size_t i = 0; i < count; ++i) {
        words[i / 4] |= uint32_t(bytes[i]) << (8 * (i % 4));
    }

    portENTER_CRITICAL(&transferLock);
    selectSpi(false);
    routeData(FSPIQ_OUT_IDX);
    spi_ll_slave_reset(&GPSPI2);
    for (std::size_t i = 0; i < (count + 3) / 4; ++i) GPSPI2.data_buf[i] = words[i];
    spi_ll_cpu_tx_fifo_reset(&GPSPI2);
    spi_ll_clear_intr(&GPSPI2, SPI_LL_INTR_TRANS_DONE);
    spi_ll_slave_user_start(&GPSPI2);

    const bool idle = (cpu_ll_read_dedic_gpio_in() & clockInput) != 0;
    if (idle) {
        selectSpi(true);
        REG_WRITE(GPIO_ENABLE_W1TS_REG, dataMask);
    }
    announceByte(pulseAck);
    const uint32_t start = ESP.getCycleCount();
    uint32_t inputs;
    bool complete = idle || waitClockEdge(true, start, inputs);
    if (complete) {
        if (!idle) {
            selectSpi(true);
            REG_WRITE(GPIO_ENABLE_W1TS_REG, dataMask);
        }
        complete = clockBurst(count, start);
    }

    releaseData();
    selectSpi(false);
    if (complete) {
        const uint32_t closed = ESP.getCycleCount();
        const uint32_t finishCycles = byteTimeoutCycles / 50;
        while (!spi_ll_usr_is_done(&GPSPI2) &&
               uint32_t(ESP.getCycleCount() - closed) < finishCycles) {}
        const std::size_t bits = spi_ll_slave_get_rcv_bitlen(&GPSPI2);
        // SPI2 can report 0 or 1 after a complete GPIO count and TRANS_DONE.
        complete = spi_ll_usr_is_done(&GPSPI2) && (bits <= 1 || bits + 1 >= count * 8);
    }
    if (!complete) lensAck(false);
    portEXIT_CRITICAL(&transferLock);

    if (!complete) {
        periph_module_reset(PERIPH_SPI2_MODULE);
        configureSpi();
    }
    return complete;
}

} // namespace

void begin() {
    gpio_config_t input = {};
    input.pin_bit_mask = clockMask | dataMask | bodyAckMask;
    input.mode = GPIO_MODE_INPUT;
    ESP_ERROR_CHECK(gpio_config(&input));
    if (useAwakePin) {
        input.pin_bit_mask = awakeMask;
        input.pull_down_en = GPIO_PULLDOWN_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&input));
    }
    release();
    gpio_config_t output = {};
    output.pin_bit_mask = lensAckMask;
    output.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&output));

    const int pins[] = {clockPin, dataPin, awakePin};
    dedic_gpio_bundle_config_t fastInputs = {};
    fastInputs.gpio_array = pins;
    fastInputs.array_size = useAwakePin ? 3 : 2;
    fastInputs.flags.in_en = true;
    dedic_gpio_bundle_handle_t bundle;
    ESP_ERROR_CHECK(dedic_gpio_new_bundle(&fastInputs, &bundle));
    uint32_t mask;
    ESP_ERROR_CHECK(dedic_gpio_get_in_mask(bundle, &mask));
    clockInput = mask & -mask;
    dataInput = clockInput << 1;
    awakeInput = clockInput << 2;
    REG_SET_BIT(IO_MUX_GPIO0_REG + clockPin * sizeof(uint32_t), clockFilterEnable);

    periph_module_enable(PERIPH_SPI2_MODULE);
    configureSpi();
    selectSpi(false);
    esp_rom_gpio_connect_in_signal(clockPin, FSPICLK_IN_IDX, false);
    esp_rom_gpio_connect_in_signal(dataPin, FSPID_IN_IDX, false);
    driveData(false);
    routeData(CPU_GPIO_OUT0_IDX);
    const uint32_t cpuMhz = getCpuFrequencyMhz();
    byteTimeoutCycles = cpuMhz * byteTimeoutUs;
    fastClockLowCycles = cpuMhz / 2;
    spiHoldCycles = (cpuMhz + 9) / 10;
}

bool awake() {
    return !useAwakePin || (REG_READ(GPIO_IN_REG) & awakeMask);
}

bool bodyAck() {
    return (REG_READ(GPIO_IN_REG) & bodyAckMask) != 0;
}

bool clockHigh() {
    return (REG_READ(GPIO_IN_REG) & clockMask) != 0;
}

void IRAM_ATTR lensAck(bool high) {
    if (high) REG_WRITE(GPIO_OUT_W1TS_REG, lensAckMask);
    else REG_WRITE(GPIO_OUT_W1TC_REG, lensAckMask);
}

void release() {
    releaseData();
    lensAck(false);
}

bool waitBody(bool high) {
    const uint32_t start = micros();
    do {
        if (!awake()) return false;
        if (bodyAck() == high) return true;
    } while (uint32_t(micros() - start) < handshakeTimeoutUs);
    return false;
}

bool waitClockIdle() {
    const uint32_t start = micros();
    do {
        if (!awake()) return false;
        if (clockHigh()) return true;
    } while (uint32_t(micros() - start) < handshakeTimeoutUs);
    return false;
}

bool waitWake(uint32_t bodyRiseUs) {
    do {
        // A wake request holds Body ACK high and CLK low throughout the delay.
        if (!awake() || !bodyAck() || clockHigh()) return false;
    } while (uint32_t(micros() - bodyRiseUs) < wakeDelayUs);
    return true;
}

bool pulseWake() {
    fastReply = false;
    lensAck(true);
    const uint32_t start = micros();
    do {
        if (!awake()) {
            release();
            return false;
        }
    } while (uint32_t(micros() - start) < wakePulseUs);
    lensAck(false);
    return waitBody(false);
}

bool IRAM_ATTR __attribute__((noinline)) readByte(uint8_t& value) {
    value = 0;
    return transferByte<false>(value, false);
}

bool IRAM_ATTR __attribute__((noinline)) writeByte(uint8_t value, bool pulseAck) {
    if (fastReply) return transferSpi(&value, 1, pulseAck);
    return transferByte<true>(value, pulseAck);
}

bool readWithChecksum(uint8_t* bytes, std::size_t count, bool initializing) {
    uint8_t sum = 0;
    for (std::size_t i = 0; i < count; ++i) {
        uint8_t byte = 0;
        if (initializing) {
            // In the stock G6 wake exchange, Lens ACK stays high for 9 us
            // after each byte and low for 5 us between command bytes.
            if (!transferByte<false>(byte, false, 9)) return false;
            if (i + 1 < count) delayMicroseconds(5);
        } else if (!readByte(byte)) {
            return false;
        }
        if (bytes) bytes[i] = byte;
        sum += byte;
    }
    if (!waitBody(false)) return false;
    if (initializing) delayMicroseconds(79);
    return awake() && writeByte(sum);
}

bool writeBurst(const uint8_t* bytes, std::size_t count) {
    return transferSpi(bytes, count, false);
}

} // namespace mft
