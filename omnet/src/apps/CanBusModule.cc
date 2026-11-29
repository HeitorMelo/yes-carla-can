#include "CanBusModule.h"
#include "../can/CanFormat.h"
#include "CanEvent_m.h"

#include <climits>
#include <memory>
#include <string>

using namespace omnetpp;

namespace canlab {
Define_Module(CanBusModule);

void CanBusModule::beginBit() {
    if (busy && !busReserved()) {
        finishAttempt();
        return;
    }

    if (!busy && !queue.empty()) {
        scheduleBusStart(simTime());
        return;
    }

    if (busy || hasRecovery())
        scheduleSample();
}

void CanBusModule::scheduleSample() {
    attackDominant = attackNextBit;
    attackNextBit = false;
    bitStartTime = simTime();
    event->setKind(ResolveBit);

    // A wire observer acts on prior samples before this sampling event.
    scheduleAt(simTime() + SimTime(1, SIMTIME_NS), event);
}

void CanBusModule::resolveBit() {
    // Every node contributes its own frame, ACK, recovery flag or idle drive.
    std::vector<Drive> drives;
    drives.reserve(nodeNames.size() + 1);
    const bool ackEnabled = par("ackEnabled").boolValue();
    for (size_t i = 0; i < nodeNames.size(); ++i)
        drives.push_back(
            Drive{static_cast<unsigned>(i), nodes.at(nodeNames[i]).can.drivesDominant(ackEnabled)});
    drives.push_back(Drive{static_cast<unsigned>(nodeNames.size()), attackDominant});

    const auto resolution = CanBus::resolve(drives);
    const bool wasFailed = failed;
    if (busy && !wasFailed) {
        const auto& bit = nodes.at(contenders.front().ecu).can.transmitBit();
        sampledBusBits.push_back(resolution.dominant);
        if (attackDominant)
            writeTrace("attack_drive", "dominant_override", static_cast<int>(attemptBitIndex),
                       format::fieldName(bit.field));

        sendWireObservation("wire_sample", resolution.dominant);
        if (bit.field == Field::Arbitration) {
            const auto& ctl = controller(active.ecu);
            writeTrace("arbitration_bit", resolution.dominant ? "dominant" : "recessive",
                       static_cast<int>(attemptBitIndex), format::fieldName(bit.field), ctl.tec(),
                       ctl.rec());
        }
    } else if (busy) {
        const auto& ctl = controller(active.ecu);
        writeTrace("error_recovery_bit", resolution.dominant ? "dominant" : "recessive",
                   static_cast<int>(attemptBitIndex), "ErrorRecovery", ctl.tec(), ctl.rec());
    }

    // Sampling advances local protocol progress. Commit counters, activity changes
    // and deliveries after every node has observed this same resolved bit.
    const auto samples = sampleNodes(resolution.dominant);
    const auto errors = receiverErrors(samples);
    if (wasFailed)
        for (const auto& ecu : nodeNames)
            if (samples.at(ecu).received.event == ReceiveEvent::FrameComplete)
                throw cRuntimeError("unsupported frame completion during error recovery");

    commitRecoveries(samples);
    commitErrors(samples, errors);
    commitArbitration(samples);
    if (busy && !failed) {
        commitReceivers(samples);
        commitTransmissions(samples);
    }

    if (busy && ++attemptBitIndex > recoveryBitLimit)
        throw cRuntimeError("unsupported error recovery did not converge");

    event->setKind(BeginBit);
    scheduleAt(bitStartTime + bitDuration, event);
}

void CanBusModule::finishAttempt() {
    if (!failed) {
        validateResolvedFrame(true);
        for (const auto& contender : contenders)
            if (!nodes.at(contender.ecu).can.transmitSucceeded())
                throw cRuntimeError("valid frame ended without an EOF completion event");

        const auto& ctl = controller(active.ecu);
        writeTrace("frame_wire", "resolved_samples_complete", -1, "", ctl.tec(), ctl.rec());
    }

    for (const auto& ecu : nodeNames)
        nodes.at(ecu).can.endFrame();
    contenders.clear();
    busy = false;
    failed = false;
    attackNextBit = false;
    sendWireObservation("wire_idle");

    // Admission follows same-time releases, even if the queue is empty now.
    scheduleBusStart(simTime());
}

void CanBusModule::validateResolvedFrame(bool includeIntermission) const {
    // Format guard only: transmitters already checked their own local ACK.
    const auto decoded =
        CanCodec::decodeBusBits(sampledBusBits, true, includeIntermission, AckCheck::Skip);
    if (!decoded)
        throw cRuntimeError("resolved CAN frame failed validation (status=%d); refusing delivery",
                            static_cast<int>(decoded.status));
}

void CanBusModule::scheduleBusStart(simtime_t when) {
    event->setKind(StartBus);
    event->setSchedulingPriority(SHRT_MAX - 1);
    scheduleAt(when, event);
}

void CanBusModule::handleSampleOverride(CanEvent* message) {
    std::unique_ptr<CanEvent> fault(message);
    const std::string ecu = fault->getEcu();
    if (std::string(fault->getEventType()) != "sample_override" || !nodes.count(ecu) || !busy ||
        failed || !nodes.at(ecu).can.canOverrideSample()) {
        throw cRuntimeError(
            "sample_override requires one eligible node and a pending frame sample");
    }

    auto& node = nodes.at(ecu).can;
    const bool dominant = fault->getDominant();
    node.overrideNextSample(dominant);

    PendingFrame record = active;
    record.ecu = ecu;
    writeTrace("sample_override", dominant ? "dominant" : "recessive", -1, "",
               node.controller().tec(), node.controller().rec(), &record);
}

void CanBusModule::handleMessage(cMessage* message) {
    if (!message->isSelfMessage()) {
        if (message->arrivedOn("txIn")) {
            acceptRequest(check_and_cast<CanEvent*>(message));
        } else if (message->arrivedOn("attackIn")) {
            auto* drive = check_and_cast<CanEvent*>(message);
            const bool validDrive = busy && !failed &&
                                    std::string(drive->getEventType()) == "attack_drive" &&
                                    drive->getDominant();
            if (validDrive)
                attackNextBit = true;
            else
                writeTrace("attack_drive_rejected", "bus_not_sampling_frame",
                           static_cast<int>(sampledBusBits.size()));
            delete drive;
        } else if (message->arrivedOn("sampleFaultIn")) {
            handleSampleOverride(check_and_cast<CanEvent*>(message));
        }
        return;
    }

    switch (message->getKind()) {
    case StartBus:
        beginAttempt();
        break;
    case BeginBit:
        beginBit();
        break;
    case ResolveBit:
        resolveBit();
        break;
    default:
        throw cRuntimeError("unknown CAN bus self-message kind");
    }
}

void CanBusModule::finish() {
    if (event)
        cancelAndDelete(event);

    event = nullptr;
    if (trace.is_open())
        trace.close();
}

} // namespace canlab
