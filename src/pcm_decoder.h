#pragma once

#include <Arduino.h>

namespace PcmDecoder {
constexpr uint16_t kBitUs = 150;
constexpr uint16_t kSyncMinUs = 2500;
constexpr uint16_t kSyncMaxUs = 2900;
constexpr uint16_t kEdgeQueueSize = 256;
constexpr uint16_t kEdgeQueueMask = kEdgeQueueSize - 1;
constexpr uint16_t kMaxFrameBits = 192;
constexpr uint32_t kSignalTimeoutMs = 200;

struct EdgeSample {
    uint16_t durationUs;
};

static EdgeSample edgeQueue[kEdgeQueueSize];
static volatile uint16_t edgeHead = 0;
static volatile uint16_t edgeTail = 0;
static volatile bool edgeOverflow = false;
static volatile uint32_t totalEdges = 0;
static uint32_t lastEdgeUs = 0;
static portMUX_TYPE edgeMux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t frameBits[kMaxFrameBits];
static uint16_t frameBitCount = 0;
static uint8_t nextBit = 0;
static bool collectingFrame = false;
constexpr uint16_t kPcmChannelCenters[] = {
    454, 513, 510, 510, 510, 510, 510, 510};
static uint16_t channels[8] = {
    kPcmChannelCenters[0], kPcmChannelCenters[1],
    kPcmChannelCenters[2], kPcmChannelCenters[3],
    kPcmChannelCenters[4], kPcmChannelCenters[5],
    kPcmChannelCenters[6], kPcmChannelCenters[7]};
static uint32_t lastValidFrameMs = 0;
static uint32_t syncCount = 0;
static uint32_t validFrameCount = 0;
static uint32_t invalidFrameCount = 0;
static uint32_t invalidRunCount = 0;
static uint32_t frameOverflowCount = 0;
static uint32_t edgeOverflowCount = 0;
static uint16_t lastDurationUs = 0;
static uint16_t lastFrameBitCount = 0;
static uint16_t lastFramePrefix = 0;
static bool failsafeActive = true;

constexpr uint16_t kSixBitCodes[64] = {
    0x3F8, 0x3F3, 0x3E3, 0x3E7, 0x3C7, 0x3CF, 0x38F, 0x39F,
    0x0FF, 0x07F, 0x03F, 0x33F, 0x31F, 0x30F, 0x387, 0x3C3,
    0x0FC, 0x0F3, 0x0E7, 0x0CF, 0x3CC, 0x39C, 0x33C, 0x333,
    0x3F0, 0x3E0, 0x383, 0x307, 0x31C, 0x398, 0x38C, 0x338,
    0x0C7, 0x073, 0x067, 0x0E3, 0x0F8, 0x07C, 0x01F, 0x00F,
    0x0CC, 0x0C3, 0x063, 0x033, 0x330, 0x318, 0x30C, 0x303,
    0x03C, 0x078, 0x0F0, 0x0E0, 0x0C0, 0x3C0, 0x380, 0x300,
    0x060, 0x070, 0x030, 0x038, 0x018, 0x01C, 0x00C, 0x007};

constexpr uint8_t kCrcTable[16] = {
    0x6B, 0xD6, 0xC7, 0xE5, 0xA1, 0x29, 0x52, 0xA4,
    0x23, 0x46, 0x8C, 0x73, 0xE6, 0xA7, 0x25, 0x4A};

struct AxisCalibration {
    uint16_t rawLow;
    uint16_t rawCenter;
    uint16_t rawHigh;
    int16_t hidLow;
    int16_t hidCenter;
    int16_t hidHigh;
};

constexpr AxisCalibration kAxisCalibrations[] = {
    {164, 513, 863, -32767, 0, 32767},
    {234, 454, 940, -32767, 0, 32767},
    {180, 510, 864, -32767, 0, 32767},
    {0, 510, 1023, -32767, 0, 32767},
    {161, 510, 862, -32767, 0, 32767},
    {0, 510, 1023, -32767, 0, 32767},
    {0, 510, 1023, -32767, 0, 32767},
    {0, 510, 1023, -32767, 0, 32767},
};

void IRAM_ATTR onEdge() {
    const uint32_t nowUs = micros();
    const uint32_t durationUs = nowUs - lastEdgeUs;
    lastEdgeUs = nowUs;
    if (durationUs > UINT16_MAX) {
        return;
    }

    portENTER_CRITICAL_ISR(&edgeMux);
    ++totalEdges;
    const uint16_t nextHead = (edgeHead + 1) & kEdgeQueueMask;
    if (nextHead == edgeTail) {
        edgeOverflow = true;
    } else {
        edgeQueue[edgeHead].durationUs = static_cast<uint16_t>(durationUs);
        edgeHead = nextHead;
    }
    portEXIT_CRITICAL_ISR(&edgeMux);
}

bool popEdgeDuration(uint16_t& durationUs) {
    bool available = false;
    portENTER_CRITICAL(&edgeMux);
    if (edgeTail != edgeHead) {
        durationUs = edgeQueue[edgeTail].durationUs;
        edgeTail = (edgeTail + 1) & kEdgeQueueMask;
        available = true;
    }
    portEXIT_CRITICAL(&edgeMux);
    return available;
}

bool takeOverflow() {
    bool overflowed;
    portENTER_CRITICAL(&edgeMux);
    overflowed = edgeOverflow;
    edgeOverflow = false;
    portEXIT_CRITICAL(&edgeMux);
    return overflowed;
}

void resetFrameCapture() {
    frameBitCount = 0;
    collectingFrame = false;
    nextBit = 0;
}

void reset() {
    portENTER_CRITICAL(&edgeMux);
    edgeHead = 0;
    edgeTail = 0;
    edgeOverflow = false;
    portEXIT_CRITICAL(&edgeMux);
    lastEdgeUs = micros();
    resetFrameCapture();
    for (uint8_t i = 0; i < 8; ++i) {
        channels[i] = kPcmChannelCenters[i];
    }
    lastValidFrameMs = 0;
    failsafeActive = true;
}

bool decodeSymbol(uint16_t encoded, uint8_t& decoded) {
    for (uint8_t i = 0; i < 64; ++i) {
        if (kSixBitCodes[i] == encoded) {
            decoded = i;
            return true;
        }
    }
    return false;
}

bool decodePacket(const uint8_t* bits, uint16_t offset, bool inverted,
                  uint32_t& packet) {
    uint8_t groups[4] = {};
    uint16_t bitOffset = offset;

    for (uint8_t group = 0; group < 4; ++group) {
        uint16_t encoded = 0;
        for (uint8_t bit = 0; bit < 10; ++bit) {
            encoded = static_cast<uint16_t>(
                (encoded << 1) | (bits[bitOffset++] ^ inverted));
        }
        if (!decodeSymbol(encoded, groups[group])) {
            return false;
        }
    }

    packet = (static_cast<uint32_t>(groups[0]) << 18) |
             (static_cast<uint32_t>(groups[1]) << 12) |
             (static_cast<uint32_t>(groups[2]) << 6) |
             static_cast<uint32_t>(groups[3]);

    uint8_t expectedCrc = 0;
    for (uint8_t bit = 0; bit < 16; ++bit) {
        if (packet & (1UL << (8 + bit))) {
            expectedCrc ^= kCrcTable[bit];
        }
    }
    return static_cast<uint8_t>(packet) == expectedCrc;
}

uint16_t clampChannel(int32_t value) {
    if (value < 0) {
        return 0;
    }
    if (value > 1023) {
        return 1023;
    }
    return static_cast<uint16_t>(value);
}

bool decodeFrame() {
    for (uint8_t inverted = 0; inverted <= 1; ++inverted) {
        for (uint16_t headerOffset = 0; headerOffset <= 12; ++headerOffset) {
            bool oddFrame = false;
            uint8_t headerBits = 0;
            if (headerOffset + 8 <= frameBitCount &&
                frameBits[headerOffset + 0] == inverted &&
                frameBits[headerOffset + 1] == inverted &&
                frameBits[headerOffset + 2] == inverted &&
                frameBits[headerOffset + 3] == inverted &&
                frameBits[headerOffset + 4] == inverted &&
                frameBits[headerOffset + 5] == inverted &&
                frameBits[headerOffset + 6] == (1 ^ inverted) &&
                frameBits[headerOffset + 7] == (1 ^ inverted)) {
                oddFrame = true;
                headerBits = 8;
            } else if (headerOffset + 6 <= frameBitCount &&
                       frameBits[headerOffset + 0] == inverted &&
                       frameBits[headerOffset + 1] == inverted &&
                       frameBits[headerOffset + 2] == inverted &&
                       frameBits[headerOffset + 3] == inverted &&
                       frameBits[headerOffset + 4] == (1 ^ inverted) &&
                       frameBits[headerOffset + 5] == (1 ^ inverted)) {
                headerBits = 6;
            } else {
                continue;
            }

            const uint16_t payloadOffset = headerOffset + headerBits;
            if (payloadOffset + 160 > frameBitCount) {
                continue;
            }

            uint16_t position[4];
            uint8_t delta[4];
            bool packetsValid = true;
            for (uint8_t packetIndex = 0; packetIndex < 4; ++packetIndex) {
                uint32_t packet;
                if (!decodePacket(frameBits, payloadOffset + packetIndex * 40,
                                  inverted, packet)) {
                    packetsValid = false;
                    break;
                }

                const uint8_t auxiliary = (packet >> 22) & 0x03;
                const uint8_t expectedAuxiliary = (packetIndex & 1) ? 0 : 2;
                if ((auxiliary & 0x02) != expectedAuxiliary) {
                    packetsValid = false;
                    break;
                }
                position[packetIndex] = (packet >> 8) & 0x03FF;
                delta[packetIndex] = (packet >> 18) & 0x0F;
            }
            if (!packetsValid) {
                continue;
            }

            for (uint8_t packetIndex = 0; packetIndex < 4; ++packetIndex) {
                const uint8_t positionChannel =
                    static_cast<uint8_t>(packetIndex * 2 + (oddFrame ? 0 : 1));
                const uint8_t deltaChannel = positionChannel ^ 1;
                channels[positionChannel] = position[packetIndex];
                channels[deltaChannel] =
                    clampChannel(static_cast<int32_t>(channels[deltaChannel]) +
                                 (static_cast<int32_t>(delta[packetIndex]) - 8) * 4);
            }

            lastValidFrameMs = millis();
            failsafeActive = false;
            return true;
        }
    }
    return false;
}

void appendRun(uint16_t durationUs) {
    if (!collectingFrame) {
        return;
    }

    const uint16_t runBits =
        static_cast<uint16_t>((durationUs + kBitUs / 2) / kBitUs);
    const uint16_t expectedUs = runBits * kBitUs;
    const uint16_t errorUs = durationUs > expectedUs
                                 ? durationUs - expectedUs
                                 : expectedUs - durationUs;
    if (runBits == 0 || runBits > 18 || errorUs > 60) {
        ++invalidRunCount;
        resetFrameCapture();
        return;
    }
    if (frameBitCount + runBits > kMaxFrameBits) {
        ++frameOverflowCount;
        resetFrameCapture();
        return;
    }

    const uint8_t runBit = nextBit;
    for (uint16_t i = 0; i < runBits; ++i) {
        frameBits[frameBitCount++] = runBit;
    }
    nextBit ^= 1;
}

void processEdgeDurations() {
    if (takeOverflow()) {
        ++edgeOverflowCount;
        resetFrameCapture();
    }

    uint16_t durationUs;
    while (popEdgeDuration(durationUs)) {
        lastDurationUs = durationUs;
        if (durationUs >= kSyncMinUs && durationUs <= kSyncMaxUs) {
            ++syncCount;
            if (collectingFrame) {
                lastFrameBitCount = frameBitCount;
                lastFramePrefix = 0;
                const uint16_t prefixBits =
                    frameBitCount < 16 ? frameBitCount : 16;
                for (uint16_t i = 0; i < prefixBits; ++i) {
                    lastFramePrefix =
                        static_cast<uint16_t>((lastFramePrefix << 1) | frameBits[i]);
                }
                if (decodeFrame()) {
                    ++validFrameCount;
                } else {
                    ++invalidFrameCount;
                }
            }
            frameBitCount = 0;
            nextBit = 0;
            collectingFrame = true;
        } else {
            appendRun(durationUs);
        }
    }
}

void updateFailsafe(uint32_t nowMs) {
    if (!failsafeActive && nowMs - lastValidFrameMs > kSignalTimeoutMs) {
        for (uint8_t i = 0; i < 8; ++i) {
            channels[i] = kPcmChannelCenters[i];
        }
        failsafeActive = true;
    }
}

int16_t toCalibratedHidAxis(uint16_t channel,
                            const AxisCalibration& calibration) {
    if (channel <= calibration.rawLow) {
        return calibration.hidLow;
    }
    if (channel >= calibration.rawHigh) {
        return calibration.hidHigh;
    }

    if (channel <= calibration.rawCenter) {
        const int32_t span = static_cast<int32_t>(calibration.hidCenter) -
                             static_cast<int32_t>(calibration.hidLow);
        const int32_t rawSpan =
            static_cast<int32_t>(calibration.rawCenter) -
            static_cast<int32_t>(calibration.rawLow);
        if (rawSpan == 0) {
            return calibration.hidCenter;
        }
        return static_cast<int16_t>(
            static_cast<int32_t>(calibration.hidLow) +
            ((static_cast<int32_t>(channel) -
              static_cast<int32_t>(calibration.rawLow)) *
             span) /
                rawSpan);
    }

    const int32_t span = static_cast<int32_t>(calibration.hidHigh) -
                         static_cast<int32_t>(calibration.hidCenter);
    const int32_t rawSpan =
        static_cast<int32_t>(calibration.rawHigh) -
        static_cast<int32_t>(calibration.rawCenter);
    if (rawSpan == 0) {
        return calibration.hidCenter;
    }
    return static_cast<int16_t>(
        static_cast<int32_t>(calibration.hidCenter) +
        ((static_cast<int32_t>(channel) -
          static_cast<int32_t>(calibration.rawCenter)) *
         span) /
            rawSpan);
}

void getHidAxes(int16_t axes[8]) {
    axes[0] = toCalibratedHidAxis(channels[1], kAxisCalibrations[0]);
    axes[1] = toCalibratedHidAxis(channels[0], kAxisCalibrations[1]);
    axes[2] = toCalibratedHidAxis(channels[3], kAxisCalibrations[2]);
    axes[3] = -toCalibratedHidAxis(channels[2], kAxisCalibrations[4]);
    axes[4] = toCalibratedHidAxis(channels[5], kAxisCalibrations[3]);
    axes[5] = toCalibratedHidAxis(channels[4], kAxisCalibrations[5]);
    axes[6] = toCalibratedHidAxis(channels[7], kAxisCalibrations[7]);
    axes[7] = toCalibratedHidAxis(channels[6], kAxisCalibrations[6]);
}

}  // namespace PcmDecoder
