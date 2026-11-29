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

void CanBusModule::sendWireObservation(const char* type, bool dominant, simtime_t duration) {
    auto* observation = new CanEvent("wireObservation");
    observation->setEventType(type);
    observation->setDominant(dominant);
    observation->setTimeNs(simTime().inUnit(SIMTIME_NS));
    observation->setDurationNs(duration.inUnit(SIMTIME_NS));
    observation->setBitField(hasRecovery() ? "Recovery" : busReserved() ? "Frame" : "Idle");

    send(observation, "bitTap");
}

void CanBusModule::observeSample(bool dominant, const NodeSamples& samples) {
    sendWireObservation("wire_sample", dominant, bitDuration);
    if (!trace || !par("traceNodeSamples").boolValue())
        return;

    for (const auto& ecu : nodeNames) {
        const auto& node = nodes.at(ecu).can;
        const auto& sample = samples.at(ecu);
        trace << "{\"event\":\"node_sample\",\"time_ns\":" << sample.timeNs << ",\"ecu\":\"" << ecu
              << "\",\"resolved_dominant\":" << (dominant ? "true" : "false")
              << ",\"observed_dominant\":" << (sample.observedDominant ? "true" : "false")
              << ",\"drive_dominant\":" << (sample.intendedDominant ? "true" : "false")
              << ",\"activity\":\"" << nodeActivityName(sample.activity) << "\""
              << ",\"phase\":\"before_commit\",\"tec\":" << node.controller().tec()
              << ",\"rec\":" << node.controller().rec() << ",\"state\":\""
              << stateName(node.controller().state()) << "\"}\n";
    }
}

void CanBusModule::writeTrace(const char* name, const char* reason, int index, const char* field,
                              unsigned tecBefore, unsigned recBefore, const PendingFrame* frame) {
    if (!trace)
        return;

    const PendingFrame& record = frame ? *frame : active;
    const auto found = nodes.find(record.ecu);
    const CanController empty;
    const auto& ctl = found == nodes.end() ? empty : found->second.can.controller();
    const auto now = static_cast<int64_t>(simTime().inUnit(SIMTIME_NS));

    // Simulation run and timestamp.
    trace << "{\"time_ns\":" << now << ",\"run\":\""
          << getEnvir()->getConfigEx()->getActiveConfigName()
          << "\",\"run_number\":" << getEnvir()->getConfigEx()->getActiveRunNumber()
          << ",\"seed\":" << par("experimentSeed").intValue();

    // Frame identity and payload.
    trace << ",\"ecu\":\"" << record.ecu << "\",\"frame_uid\":\"" << record.uid
          << "\",\"attempt\":" << record.attempt << ",\"can_id\":" << record.frame.id
          << ",\"source_ecu\":\"" << record.sourceEcu << "\""
          << ",\"dlc\":" << static_cast<unsigned>(record.frame.dlc) << ",\"payload_hex\":\""
          << payloadHex(record.frame) << '"';

    trace << ",\"release_time_ns\":" << record.releaseTimeNs;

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
