#pragma once

#include "../can/CanFrame.h"
#include "CanEvent_m.h"

namespace canlab {

// Bus admission checks integer ID/DLC bounds before this conversion.
inline CanFrame eventFrame(const CanEvent& event) {
    CanFrame frame;
    frame.id = static_cast<std::uint16_t>(event.getCanId());
    frame.dlc = static_cast<std::uint8_t>(event.getDlc());

    for (unsigned byte = 0; byte < frame.data.size(); ++byte)
        frame.data[byte] = event.getData(byte);

    return frame;
}

// OMNeT++ takes ownership on send(). Callers add ECU/UID/attempt metadata.
inline CanEvent* frameEvent(const char* name, const char* type, const CanFrame& frame) {
    auto* event = new CanEvent(name);
    event->setEventType(type);
    event->setCanId(frame.id);
    event->setDlc(frame.dlc);

    for (unsigned byte = 0; byte < frame.data.size(); ++byte)
        event->setData(byte, frame.data[byte]);

    return event;
}

} // namespace canlab
