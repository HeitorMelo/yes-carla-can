#include "../can/PassiveWireDecoder.h"
#include "CanEvent_m.h"

#include <fstream>
#include <memory>
#include <omnetpp.h>
#include <string>

using namespace omnetpp;

namespace canlab {

// Passive signal history. Protocol field labels are best-effort decoding;
// controller acceptance and confinement remain separate node conclusions.
class PassiveObserver : public cSimpleModule {
private:
    PassiveWireDecoder decoder;
    std::ofstream output;
    simtime_t previousSample;
    simtime_t idleSince = SIMTIME_ZERO;
    bool idle = true;
    bool firstSample = true;
    unsigned frameNumber = 0;
    unsigned wireIndex = 0;
    unsigned recessiveBits = 0;
    bool observingFrame = false;

    void recordSample(const CanEvent& sample);
    void recordIdle(simtime_t start, simtime_t end);

protected:
    void initialize() override;
    void handleMessage(cMessage* message) override;
    void finish() override;
};

Define_Module(PassiveObserver);

void PassiveObserver::initialize() {
    if (!par("enabled").boolValue())
        return;
    output.open(par("outputFile").stringValue(), std::ios::out | std::ios::trunc);
    if (!output)
        throw cRuntimeError("cannot open passive observer output");
}

void PassiveObserver::handleMessage(cMessage* message) {
    std::unique_ptr<CanEvent> sample(check_and_cast<CanEvent*>(message));
    if (!output)
        return;

    const std::string type = sample->getEventType();
    if (type == "wire_idle") {
        decoder.reset();
        observingFrame = false;
        wireIndex = 0;
        ++frameNumber;
    } else if (type == "wire_idle_begin") {
        idleSince = simTime();
        idle = true;
    } else if (type == "wire_idle_span") {
        recordIdle(simTime() - SimTime(sample->getDurationNs(), SIMTIME_NS), simTime());
        idle = false;
        decoder.reset();
        observingFrame = false;
        wireIndex = 0;
    } else if (type == "wire_sample") {
        idle = false;
        recordSample(*sample);
    }
}

void PassiveObserver::recordIdle(simtime_t start, simtime_t end) {
    if (end <= start)
        return;
    output << "{\"event\":\"idle_span\",\"time_ns\":" << start.inUnit(SIMTIME_NS)
           << ",\"end_ns\":" << end.inUnit(SIMTIME_NS)
           << ",\"dominant\":false,\"sampled\":false}\n";
}

void PassiveObserver::recordSample(const CanEvent& sample) {
    if (sample.getDominant() && (!observingFrame || recessiveBits >= 11)) {
        decoder.reset();
        wireIndex = 0;
        observingFrame = true;
    }
    recessiveBits = sample.getDominant() ? 0 : recessiveBits + 1;
    const auto observation = observingFrame ? decoder.sample(sample.getDominant())
                                            : ObservedBit{"Idle", -1, false, true};
    const auto now = simTime().inUnit(SIMTIME_NS);
    const auto interval = firstSample ? 0 : (simTime() - previousSample).inUnit(SIMTIME_NS);

    output << "{\"event\":\"wire_sample\",\"time_ns\":" << now << ",\"interval_ns\":" << interval
           << ",\"frame\":" << frameNumber << ",\"wire_index\":" << wireIndex++
           << ",\"dominant\":" << (sample.getDominant() ? "true" : "false")
           << ",\"bit_start_ns\":" << sample.getTimeNs() - 1
           << ",\"duration_ns\":" << sample.getDurationNs() << ",\"bus_state\":\""
           << sample.getBitField() << "\",\"field\":\"" << observation.field
           << "\",\"logical_index\":" << observation.logicalIndex
           << ",\"stuffed\":" << (observation.stuffed ? "true" : "false")
           << ",\"valid\":" << (observation.valid ? "true" : "false") << ",\"can_id\":"
           << (decoder.hasIdentifier() ? static_cast<int>(decoder.identifier()) : -1) << "}\n";
    previousSample = simTime();
    firstSample = false;
}

void PassiveObserver::finish() {
    if (output && idle)
        recordIdle(idleSince, simTime());
}

} // namespace canlab
