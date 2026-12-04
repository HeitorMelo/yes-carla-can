#include "ErrorInjectionNode.h"
#include "CanEvent_m.h"

#include <string>

using namespace omnetpp;

namespace canlab {
Define_Module(ErrorInjectionNode);

ErrorInjectionNode::~ErrorInjectionNode() {
    cancelAndDelete(driveTimer);
    driveTimer = nullptr;
}

void ErrorInjectionNode::initialize() {
    ExternalCanNode::initialize();

    enabled = par("enabled").boolValue();
    targetCanId = par("targetCanId").intValue();
    const std::string fieldName = par("targetField").stdstringValue();
    const auto logicalBit = par("targetLogicalBit").intValue();
    driveBits = par("driveBits").intValue();
    maxInterventions = par("maxInterventions").intValue();
    startAt = SimTime(par("startAt"));
    stopAt = SimTime(par("stopAt"));
    bitDuration = SimTime(par("bitDuration"));

    if (targetCanId < -1 || targetCanId > 0x7ff)
        throw cRuntimeError("ErrorInjectionNode targetCanId must be -1 or 0..0x7ff");
    if (fieldName == "crc_delimiter")
        targetField = TargetField::CrcDelimiter;
    else if (fieldName == "ack_delimiter")
        targetField = TargetField::AckDelimiter;
    else if (fieldName == "data")
        targetField = TargetField::DataBit;
    else
        throw cRuntimeError("ErrorInjectionNode targetField must be crc_delimiter, ack_delimiter, "
                            "or data");

    if (logicalBit < 19 || logicalBit >= 19 + 64)
        throw cRuntimeError("ErrorInjectionNode targetLogicalBit must be in [19, 82]");
    targetLogicalBit = static_cast<unsigned>(logicalBit);

    if (driveBits < 1 || driveBits > 65536)
        throw cRuntimeError("ErrorInjectionNode driveBits must be in [1, 65536]");
    if (maxInterventions < -1)
        throw cRuntimeError("ErrorInjectionNode maxInterventions must be >= -1");
    if (stopAt < startAt)
        throw cRuntimeError("ErrorInjectionNode stopAt must be >= startAt");
    if (bitDuration < SimTime(2, SIMTIME_NS))
        throw cRuntimeError("ErrorInjectionNode bitDuration must be at least 2ns");

    interventions = 0;
    decoder.reset();
    driveTimer = new cMessage("a4BitDriveTimer");
    // Fire before CanBusModule::BeginBit (priority 0) on the next whole-bit boundary.
    driveTimer->setSchedulingPriority(-3);
}

void ErrorInjectionNode::handleMessage(cMessage* message) {
    if (message == driveTimer) {
        injectDominantBit();
        return;
    }
    ExternalCanNode::handleMessage(message);
}

void ErrorInjectionNode::finish() {
    cancelAndDelete(driveTimer);
    driveTimer = nullptr;
    ExternalCanNode::finish();
}

void ErrorInjectionNode::cancelPendingDrive() {
    if (driveTimer && driveTimer->isScheduled())
        cancelEvent(driveTimer);
}

bool ErrorInjectionNode::nextBitMatchesTarget() const {
    switch (targetField) {
    case TargetField::CrcDelimiter:
        return decoder.nextBitIsCrcDelimiter();
    case TargetField::AckDelimiter:
        return decoder.nextBitIsAckDelimiter();
    case TargetField::DataBit:
        return decoder.nextBitIsDataBit(targetLogicalBit);
    }
    return false;
}

void ErrorInjectionNode::onObservation(const CanEvent& event) {
    const std::string type = event.getEventType();
    if (type == "wire_idle" || type == "wire_idle_begin") {
        decoder.reset();
        cancelPendingDrive();
        return;
    }
    if (type != "wire_sample")
        return;

    decoder.sample(event.getDominant());
    if (!enabled || !decoder.valid())
        return;
    if (maxInterventions >= 0 && interventions >= maxInterventions)
        return;
    if (targetCanId >= 0 &&
        (!decoder.hasIdentifier() || decoder.identifier() != static_cast<std::uint16_t>(targetCanId)))
        return;
    if (!nextBitMatchesTarget())
        return;

    // wire_sample arrives at bitStartTime + 1ns; align the digital_drive to bitStartTime + bitDuration.
    const simtime_t nextBitStart = simTime() + bitDuration - SimTime(1, SIMTIME_NS);
    if (nextBitStart < startAt || nextBitStart >= stopAt)
        return;
    if (driveTimer && !driveTimer->isScheduled())
        scheduleAt(nextBitStart, driveTimer);
}

void ErrorInjectionNode::injectDominantBit() {
    if (maxInterventions >= 0 && interventions >= maxInterventions)
        return;
    auto* drive = new CanEvent("a4ErrorInjectionDrive");
    drive->setEventType("digital_drive");
    drive->setDominant(true);
    drive->setDurationBits(driveBits);
    submitInput(drive);
    ++interventions;
}

void ErrorInjectionNode::onInputResult(const CanEvent& result) {
    if (std::string(result.getStatus()) != "submitted")
        throw cRuntimeError("ErrorInjectionNode native drive rejected: %s", result.getReason());
}

} // namespace canlab
