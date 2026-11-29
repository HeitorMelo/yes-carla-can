#include "CanBusModule.h"
#include "CanEvent_m.h"

#include "../can/CanPayload.h"
#include <sstream>
#include <string>

using namespace omnetpp;

namespace canlab {

namespace {
std::string stateName(ControllerState state) {
    switch (state) {
    case ControllerState::ErrorActive:
        return "error_active";
    case ControllerState::ErrorPassive:
        return "error_passive";
    case ControllerState::BusOff:
        return "bus_off";
    }
    return "unknown";
}

} // namespace

void CanBusModule::sendWireObservation(const char* type, bool dominant) {
    auto* observation = new CanEvent("wireObservation");
    observation->setEventType(type);
    observation->setDominant(dominant);

    send(observation, "bitTap");
}

void CanBusModule::writeTrace(const char* name, const char* reason, int index, const char* field,
                              unsigned tecBefore, unsigned recBefore, const PendingFrame* frame) {
    if (!trace)
        return;

    const PendingFrame& record = frame ? *frame : active;
    const auto& ctl = controller(record.ecu);
    const auto now = static_cast<int64_t>(simTime().inUnit(SIMTIME_NS));

    // Simulation run and timestamp.
    trace << "{\"time_ns\":" << now << ",\"run\":\""
          << getEnvir()->getConfigEx()->getActiveConfigName()
          << "\",\"run_number\":" << getEnvir()->getConfigEx()->getActiveRunNumber()
          << ",\"seed\":" << par("experimentSeed").intValue();

    // Frame identity and payload.
    trace << ",\"ecu\":\"" << record.ecu << "\",\"frame_uid\":\"" << record.uid
          << "\",\"attempt\":" << record.attempt << ",\"can_id\":" << record.frame.id
          << ",\"dlc\":" << static_cast<unsigned>(record.frame.dlc) << ",\"payload_hex\":\""
          << payloadHex(record.frame) << '"';

    // Observed event and protocol position.
    trace << ",\"event\":\"" << name << "\",\"reason\":\"" << reason << "\",\"field\":\"" << field
          << "\",\"bit_index\":" << index;

    // Controller counters and confinement state.
    trace << ",\"tec_before\":" << tecBefore << ",\"tec_after\":" << ctl.tec()
          << ",\"rec_before\":" << recBefore << ",\"rec_after\":" << ctl.rec() << ",\"state\":\""
          << stateName(ctl.state()) << "\",\"queue_depth\":" << queue.size();

    if (std::string(name) == "tx_success" || std::string(name) == "frame_wire") {
        trace << ",\"wire_samples\":\"";
        for (const bool dominant : sampledBusBits)
            trace << (dominant ? '1' : '0');
        trace << "\"";
    }

    trace << "}\n";
    trace.flush();
}

} // namespace canlab
