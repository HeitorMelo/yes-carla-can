#include "../can/InputRejected.h"
#include "CanBusModule.h"
#include "CanEvent_m.h"

#include <memory>

using namespace omnetpp;

namespace canlab {

void CanBusModule::handleSampleOverride(CanEvent* message) {
    std::unique_ptr<CanEvent> fault(message);
    const std::string ecu = fault->getEcu();
    if (std::string(fault->getEventType()) != "sample_override" || !nodes.count(ecu) ||
        !nodes.at(ecu).can.canOverrideSample() || (clockPaused && !event->isScheduled())) {
        throw InputRejected("invalid_local_sample",
                            "sample_override requires one eligible node and a pending sample");
    }

    auto& node = nodes.at(ecu).can;
    const bool dominant = fault->getDominant();
    node.overrideNextSample(dominant);

    PendingFrame record = active;
    record.ecu = ecu;
    writeTrace("sample_override", dominant ? "dominant" : "recessive", -1, "",
               node.controller().tec(), node.controller().rec(), &record);
}

void CanBusModule::acceptDigital(CanEvent* input) {
    std::unique_ptr<CanEvent> request(input);
    if (std::string(input->getEventType()) != "digital_drive" || input->getDurationBits() <= 0)
        throw InputRejected("invalid_digital_drive",
                            "digitalIn requires a bounded digital_drive interval");

    if (!clockPaused && (simTime() - bitStartTime).raw() % bitDuration.raw() != 0)
        throw InputRejected("unaligned_drive", "digital_drive must begin on a whole-bit boundary");
    digital.expire(simTime().inUnit(SIMTIME_NS));
    try {
        digital.add(input->getEcu(), input->getDominant(), simTime().inUnit(SIMTIME_NS),
                    bitDuration.inUnit(SIMTIME_NS), input->getDurationBits(),
                    par("maxDigitalSources").intValue(), par("maxDigitalBits").intValue());
    } catch (const std::invalid_argument& error) {
        throw InputRejected("invalid_digital_interval",
                            std::string("digital_drive: ") + error.what());
    }

    if (trace)
        trace << "{\"event\":\"digital_input\",\"time_ns\":" << simTime().inUnit(SIMTIME_NS)
              << ",\"digital_source\":\"" << input->getEcu()
              << "\",\"duration_bits\":" << input->getDurationBits()
              << ",\"dominant\":" << (input->getDominant() ? "true" : "false") << "}\n";

    if (clockPaused) {
        if (event->isScheduled())
            cancelEvent(event);
        event->setSchedulingPriority(0);
        if (!queue.empty())
            scheduleBusStart(simTime());
        else
            scheduleSample();
    }
}

void CanBusModule::handleExternalInput(CanEvent* input) {
    const int port = input->getArrivalGate()->getIndex();
    std::unique_ptr<CanEvent> result(input->dup());
    const std::string type = input->getEventType();
    try {
        // Each admission method consumes input, including validation failures.
        if (type == "tx_request")
            acceptRequest(input);
        else if (type == "digital_drive")
            acceptDigital(input);
        else if (type == "sample_override")
            handleSampleOverride(input);
        else if (type == "controller_reset")
            handleControllerRequest(input);
        else {
            delete input;
            throw InputRejected("unknown_input", "unsupported external input");
        }
        result->setStatus("submitted");
        result->setReason("-");
    } catch (const InputRejected& error) {
        result->setStatus("rejected");
        result->setReason(error.reason.c_str());
    }
    result->setEventType("input_result");
    result->setTimeNs(simTime().inUnit(SIMTIME_NS));
    send(result.release(), "externalOut", port);
}

} // namespace canlab
