#pragma once

#include "CanCodec.h"

namespace canlab::format {

inline constexpr std::size_t HeaderBits = 19;
inline constexpr std::size_t CrcBits = 15;

// Input is destuffed logical bits, MSB first. Callers validate the length and
// supported header before reading fields or constructing a payload.
inline unsigned readBits(const std::vector<bool>& bits, std::size_t start, unsigned width) {
    unsigned value = 0;

    for (unsigned bit = 0; bit < width; ++bit)
        value = (value << 1) | static_cast<unsigned>(bits[start + bit]);

    return value;
}

inline unsigned dataLength(const std::vector<bool>& bits) {
    return readBits(bits, 15, 4);
}

inline CanFrame decodeFrame(const std::vector<bool>& bits) {
    CanFrame frame;
    frame.id = static_cast<std::uint16_t>(readBits(bits, 1, 11));
    frame.dlc = static_cast<std::uint8_t>(dataLength(bits));

    for (unsigned byte = 0; byte < frame.dlc; ++byte)
        frame.data[byte] = static_cast<std::uint8_t>(readBits(bits, HeaderBits + byte * 8, 8));

    return frame;
}

inline bool crcMatches(const std::vector<bool>& bits, std::size_t protectedLength) {
    const std::vector<bool> input(bits.begin(), bits.begin() + protectedLength);
    return CanCodec::crc15(input) == readBits(bits, protectedLength, CrcBits);
}

// Reserved r0 is transmitted dominant but receivers accept either polarity.
inline bool invalidFixedBit(std::size_t index, bool logicalOne) {
    return logicalOne && (index == 0 || index == 12 || index == 13);
}

inline const char* fieldName(Field field) {
    switch (field) {
    case Field::SOF:
        return "SOF";
    case Field::Arbitration:
        return "Arbitration";
    case Field::Control:
        return "Control";
    case Field::Data:
        return "Data";
    case Field::CRC:
        return "CRC";
    case Field::CRC_Delimiter:
        return "CRC_Delimiter";
    case Field::ACK:
        return "ACK";
    case Field::ACK_Delimiter:
        return "ACK_Delimiter";
    case Field::EOF_Field:
        return "EOF";
    case Field::Intermission:
        return "Intermission";
    }

    return "Unknown";
}

} // namespace canlab::format
