#pragma once

#include <cstdint>
#include <omnetpp.h>
#include <string>
#include <vector>

namespace canlab {

class CanEvent;

// Application/drive interface for a CanNode registered in the shared bus.
// No sockets, clock ownership or strategy is implemented by this module.
class ExternalCanNode : public omnetpp::cSimpleModule {
public:
    std::string drain();

protected:
    void initialize() override;
    void handleMessage(omnetpp::cMessage* message) override;
    // Optional compiled extension point for reactions inside a network window.
    virtual void onObservation(const CanEvent&) {}
    virtual void onInputResult(const CanEvent&) {}
    // Takes ownership. Immediate native inputs use the same bus admissions,
    // with separate callbacks instead of unsolicited transport command results.
    void submitInput(CanEvent* input);

private:
    std::string ecu;
    unsigned maxObservations = 0;
    std::uint64_t dropped = 0;
    std::int64_t bitNs = 0;
    std::vector<std::string> observations;
    std::vector<std::string> results;
    unsigned localInputCount = 0;
    std::uint64_t localSequence = 0;
    void recordObservation(const CanEvent& event);
    void forwardInput(CanEvent* input);
};

} // namespace canlab
