#pragma once

#include "../can/PassiveWireDecoder.h"
#include "ExternalCanNode.h"

#include <string>

namespace canlab {

// Native bit-banger A4 (Error-Injection) external CAN node.
// Passively tracks resolved bus bits and schedules a whole-bit-aligned dominant
// digital_drive on a recessive bit past arbitration for the targeted CAN ID.
class ErrorInjectionNode : public ExternalCanNode {
public:
    ~ErrorInjectionNode() override;

protected:
    void initialize() override;
    void handleMessage(omnetpp::cMessage* message) override;
    void finish() override;
    void onObservation(const CanEvent& event) override;
    void onInputResult(const CanEvent& result) override;

private:
    enum class TargetField { CrcDelimiter, AckDelimiter, DataBit };

    bool enabled = true;
    int targetCanId = 0x601;
    TargetField targetField = TargetField::CrcDelimiter;
    unsigned targetLogicalBit = 19;
    int driveBits = 1;
    int maxInterventions = 64;
    int interventions = 0;
    omnetpp::simtime_t startAt = SIMTIME_ZERO;
    omnetpp::simtime_t stopAt = SIMTIME_ZERO;
    omnetpp::simtime_t bitDuration = SIMTIME_ZERO;
    PassiveWireDecoder decoder;
    omnetpp::cMessage* driveTimer = nullptr;

    bool nextBitMatchesTarget() const;
    void cancelPendingDrive();
    void injectDominantBit();
};

} // namespace canlab
