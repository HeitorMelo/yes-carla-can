#include "CanFormat.h"

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace canlab {
namespace {

constexpr std::uint16_t CrcPolynomial = 0x4599;

struct SourceBit {
    bool value;
    Field field;
    int logicalIndex;
};

void appendWireBit(WireFrame& wire, bool logicalOne, Field field, int logicalIndex,
                   bool stuffed = false) {
    // The bus API stores dominant as true, while the frame is logical bits.
    wire.bits.push_back(Bit{!logicalOne, field, logicalIndex, stuffed});
}

void appendField(std::vector<SourceBit>& bits, std::uint32_t value, unsigned width, Field field) {
    for (unsigned index = 0; index < width; ++index) {
        const bool logicalOne = ((value >> (width - index - 1)) & 1u) != 0;
        const int logicalIndex =
            field == Field::CRC ? static_cast<int>(index) : static_cast<int>(bits.size());
        bits.push_back({logicalOne, field, logicalIndex});
    }
}

void appendStuffedBits(WireFrame& wire, const std::vector<SourceBit>& bits, std::size_t crcStart) {
    if (bits.empty())
        return;

    BitRun run;
    for (std::size_t i = 0; i < bits.size(); ++i) {
        if (i == crcStart)
            wire.crc_start = wire.bits.size();

        const auto& bit = bits[i];
        appendWireBit(wire, bit.value, bit.field, bit.logicalIndex);
        run.observe(bit.value);

        if (run.stuffDue()) {
            const bool stuffedValue = !run.previous();
            appendWireBit(wire, stuffedValue, bit.field, -1, true);
            run.acceptStuff(stuffedValue);
        }
    }
}

bool readLogicalBit(const std::vector<bool>& busDominant, std::size_t index) {
    return !busDominant[index];
}

DecodeResult decodeFailure(DecodeResult result, DecodeStatus status, int wireIndex = -1) {
    result.status = status;
    result.error_wire_index = wireIndex;
    return result;
}

} // namespace

std::uint16_t CanCodec::crc15(const std::vector<bool>& bits) {
    std::uint16_t crc = 0;
    for (bool bit : bits) {
        const bool feedback = ((crc >> 14) & 1u) != static_cast<unsigned>(bit);
        crc = static_cast<std::uint16_t>((crc << 1) & 0x7fff);
        if (feedback)
            crc ^= CrcPolynomial;
    }

    return crc;
}

WireFrame CanCodec::serialize(const CanFrame& frame) {
    frame.validate();

    WireFrame wire;
    wire.frame = frame;

    // Build the protected logical stream once; append its CRC before stuffing.
    std::vector<SourceBit> bits;
    appendField(bits, 0, 1, Field::SOF);
    appendField(bits, frame.id, 11, Field::Arbitration);
    appendField(bits, 0, 1, Field::Arbitration); // RTR
    appendField(bits, 0, 2, Field::Control);     // IDE and r0
    appendField(bits, frame.dlc, 4, Field::Control);

    for (unsigned byte = 0; byte < frame.dlc; ++byte)
        appendField(bits, frame.data[byte], 8, Field::Data);

    for (const auto& bit : bits)
        wire.unstuffed_crc_input.push_back(bit.value);

    wire.crc = crc15(wire.unstuffed_crc_input);

    const auto crcStart = bits.size();
    appendField(bits, wire.crc, format::CrcBits, Field::CRC);
    appendStuffedBits(wire, bits, crcStart);
    wire.crc_end = wire.bits.size();

    appendWireBit(wire, true, Field::CRC_Delimiter, 0);
    appendWireBit(wire, true, Field::ACK, 0);
    appendWireBit(wire, true, Field::ACK_Delimiter, 0);
    for (int i = 0; i < 7; ++i)
        appendWireBit(wire, true, Field::EOF_Field, i);
    for (int i = 0; i < 3; ++i)
        appendWireBit(wire, true, Field::Intermission, i);

    return wire;
}

DecodeResult CanCodec::decodeBusBits(const std::vector<bool>& busDominant, bool requireAck,
                                     bool requireIntermission, AckCheck ackCheck) {
    DecodeResult result;
    std::vector<bool> logicalBits;
    std::size_t wireIndex = 0;
    BitRun run;
    std::size_t protectedLength = format::HeaderBits;
    std::size_t expectedLength = protectedLength + format::CrcBits;

    // Decode the header first to learn the payload length. Stuffing continues
    // without interruption through the CRC field.
    while (logicalBits.size() < expectedLength) {
        if (wireIndex >= busDominant.size()) {
            return decodeFailure(result, DecodeStatus::Truncated);
        }

        const bool logicalOne = readLogicalBit(busDominant, wireIndex++);
        logicalBits.push_back(logicalOne);
        run.observe(logicalOne);

        if (run.stuffDue()) {
            if (wireIndex >= busDominant.size()) {
                return decodeFailure(result, DecodeStatus::Truncated);
            }

            const bool stuffedBit = readLogicalBit(busDominant, wireIndex);
            if (!run.acceptStuff(stuffedBit)) {
                return decodeFailure(result, DecodeStatus::StuffError, wireIndex);
            }

            ++wireIndex;
        }

        if (logicalBits.size() == format::HeaderBits) {
            const auto dlc = format::dataLength(logicalBits);
            if (dlc > 8) {
                return decodeFailure(result, DecodeStatus::FormError, wireIndex);
            }

            protectedLength = format::HeaderBits + dlc * 8;
            expectedLength = protectedLength + format::CrcBits;
        }
    }

    if (logicalBits[0]) {
        return decodeFailure(result, DecodeStatus::FormError, 0);
    }

    // RTR and IDE must match the supported standard-data format. Reserved r0
    // is accepted at either polarity and remains part of the CRC input.
    if (logicalBits[12] || logicalBits[13]) {
        return decodeFailure(result, DecodeStatus::FormError, 12);
    }

    result.frame = format::decodeFrame(logicalBits);

    if (!format::crcMatches(logicalBits, protectedLength)) {
        return decodeFailure(result, DecodeStatus::CRCError, wireIndex);
    }

    const std::size_t tailLength = !requireAck ? 1 : requireIntermission ? 13 : 10;
    if (busDominant.size() != wireIndex + tailLength) {
        result.status = busDominant.size() < wireIndex + tailLength ? DecodeStatus::Truncated
                                                                    : DecodeStatus::ExtraBits;
        return result;
    }

    const auto ackIndex = wireIndex + 1;
    for (; wireIndex < busDominant.size(); ++wireIndex) {
        const bool isAck = requireAck && wireIndex == ackIndex;
        if (isAck && ackCheck == AckCheck::Skip)
            continue;
        if (busDominant[wireIndex] != isAck) {
            return decodeFailure(result, isAck ? DecodeStatus::AckError : DecodeStatus::FormError,
                                 wireIndex);
        }
    }

    result.status = DecodeStatus::Valid;
    return result;
}

} // namespace canlab
