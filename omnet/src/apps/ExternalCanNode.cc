#include "ExternalCanNode.h"
#include "../can/ExternalControl.h"
#include "CanMessages.h"

#include <memory>
#include <sstream>

using namespace omnetpp;

namespace canlab {
Define_Module(ExternalCanNode);

namespace {
const char* token(const char* value) {
    return value[0] ? value : "-";
}
} // namespace

void ExternalCanNode::initialize() {
    ecu = par("ecuName").stdstringValue();
    const auto limit = par("maxObservations").intValue();
    if (!simulationToken(ecu) || limit < 1 || limit > 65536)
        throw cRuntimeError("invalid external ECU name or observation limit");
    maxObservations = static_cast<unsigned>(limit);
    bitNs = SimTime(par("bitDuration")).inUnit(SIMTIME_NS);
}

void ExternalCanNode::recordObservation(const CanEvent& event) {
    onObservation(event);
    if (observations.size() >= maxObservations) {
        ++dropped;
        return;
    }
    const bool wire = std::string(event.getEventType()).find("wire_") == 0;
    std::ostringstream row;
    row << "OBS " << event.getTimeNs() << ' ' << event.getEventType() << ' '
        << (wire ? "-" : token(event.getEcu())) << ' ' << event.getDominant() << ' '
        << event.getDurationNs() << ' ' << (wire ? -1 : event.getTec()) << ' '
        << (wire ? -1 : event.getRec()) << ' ' << token(event.getControllerState()) << ' '
        << (wire ? -1 : event.getCanId()) << ' ';
    const auto hex = wire ? std::string() : payloadHex(eventFrame(event));
    row << (hex.empty() ? "-" : hex) << ' ' << token(event.getFrameUid()) << ' '
        << event.getAttempt() << ' ' << token(event.getReason()) << '\n';
    observations.push_back(row.str());
}

void ExternalCanNode::handleMessage(cMessage* message) {
    std::unique_ptr<CanEvent> event(check_and_cast<CanEvent*>(message));
    if (message->arrivedOn("observe")) {
        recordObservation(*event);
    } else if (message->arrivedOn("result")) {
        if (!event->getCommandUid()[0]) {
            onInputResult(*event);
            return;
        }
        if (results.size() >= MaxNodeCommands)
            throw cRuntimeError("external result limit exceeded");
        std::ostringstream row;
        row << "CMD " << event->getTimeNs() << ' ' << event->getCommandUid() << ' '
            << event->getStatus() << ' ' << event->getReason() << '\n';
        results.push_back(row.str());
    } else if (message->arrivedOn("command")) {
        event->setFrameUid(event->getCommandUid());
        forwardInput(event.release());
    } else {
        throw cRuntimeError("unknown external-node input gate");
    }
}

void ExternalCanNode::forwardInput(CanEvent* input) {
    if (std::string(input->getEventType()) != "sample_override")
        input->setEcu(ecu.c_str());
    send(input, "busInput");
}

void ExternalCanNode::submitInput(CanEvent* input) {
    std::unique_ptr<CanEvent> owned(input);
    if (localInputCount >= MaxNodeCommands)
        throw cRuntimeError("native input limit exceeded in this window");
    ++localInputCount;
    input->setCommandUid("");
    const auto uid = "native:" + std::to_string(localSequence++);
    input->setFrameUid(uid.c_str());
    input->setSchedulingPriority(-2);
    forwardInput(owned.release());
}

std::string ExternalCanNode::drain() {
    std::ostringstream output;
    output << "NODE " << ecu << ' ' << bitNs << '\n';
    for (const auto& result : results)
        output << result;
    for (const auto& observation : observations)
        output << observation;
    output << "DROPPED " << dropped << '\n';
    results.clear();
    observations.clear();
    dropped = 0;
    localInputCount = 0;
    return output.str();
}

} // namespace canlab
