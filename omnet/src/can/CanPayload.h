#pragma once

#include "CanFrame.h"
#include <string>

namespace canlab {

inline unsigned hexDigit(char digit) {
    if (digit >= '0' && digit <= '9')
        return digit - '0';

    if (digit >= 'a' && digit <= 'f')
        return digit - 'a' + 10;

    if (digit >= 'A' && digit <= 'F')
        return digit - 'A' + 10;

    throw std::invalid_argument("invalid hexadecimal payload character");
}

inline CanFrame parseHexFrame(unsigned long id, const std::string& payload) {
    if (id > 0x7ff || payload.size() > 16 || payload.size() % 2)
        throw std::invalid_argument("invalid standard CAN ID or payload length");

    CanFrame frame;
    frame.id = static_cast<std::uint16_t>(id);
    frame.dlc = static_cast<std::uint8_t>(payload.size() / 2);

    for (unsigned byte = 0; byte < frame.dlc; ++byte)
        frame.data[byte] = static_cast<std::uint8_t>((hexDigit(payload[byte * 2]) << 4) |
                                                     hexDigit(payload[byte * 2 + 1]));

    return frame;
}

inline std::string payloadHex(const CanFrame& frame) {
    constexpr char digits[] = "0123456789abcdef";
    std::string result;
    result.reserve(frame.dlc * 2);

    for (unsigned byte = 0; byte < frame.dlc; ++byte) {
        result += digits[frame.data[byte] >> 4];
        result += digits[frame.data[byte] & 0xf];
    }

    return result;
}

} // namespace canlab
