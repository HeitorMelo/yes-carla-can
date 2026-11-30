#include "CanBusModule.h"
#include "../can/CanFormat.h"
#include "../can/InputRejected.h"
#include "CanEvent_m.h"

#include <climits>
#include <memory>
#include <string>

using namespace omnetpp;

namespace canlab {
Define_Module(CanBusModule);

void CanBusModule::beginBit() {
    digital.expire(simTime().inUnit(SIMTIME_NS));
    applyControllerResets();
    if (busy && !busReserved()) {
        finishAttempt();
        return;
    }

    if (!busy && !busReserved() && !queue.empty()) {
        scheduleBusStart(simTime());
        return;
    }

    if (busy || busReserved() || hasRecovery() || digital.active())
        scheduleSample();
    else
        pauseClock();
}

void CanBusModule::scheduleSample() {
    attackDominant = attackNextBit;
    attackNextBit = false;
    if (clockPaused && simTime() > idleSince)
        sendWireObservation("wire_idle_span", false, simTime() - idleSince);
    clockPaused = false;
    bitStartTime = simTime();
    event->setKind(ResolveBit);

    // A wire observer acts on prior samples before this sampling event.
    scheduleAt(simTime() + SimTime(1, SIMTIME_NS), event);
}

void CanBusModule::resolveBit() {
    // Every node contributes its own frame, ACK, recovery flag or idle drive.
    std::vector<Drive> drives;
    drives.reserve(nodeNames.size() + 2);
    const bool ackEnabled = par("ackEnabled").boolValue();
    for (size_t i = 0; i < nodeNames.size(); ++i)
        drives.push_back(
            Drive{static_cast<unsigned>(i), nodes.at(nodeNames[i]).can.drivesDominant(ackEnabled)});
    drives.push_back(Drive{static_cast<unsigned>(nodeNames.size()), attackDominant});

    drives.push_back(Drive{static_cast<unsigned>(nodeNames.size() + 1), digital.dominant()});
    const auto resolution = CanBus::resolve(drives);
    const bool wasFailed = failed;
    if (busy)
        sampledBusBits.push_back(resolution.dominant);
    if (busy && !wasFailed && nodes.at(active.ecu).can.hasTransmitBit()) {
        const auto& bit = nodes.at(contenders.front().ecu).can.transmitBit();
        if (attackDominant)
            writeTrace("attack_drive", "dominant_override", static_cast<int>(attemptBitIndex),
                       format::fieldName(bit.field));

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
    observeSample(resolution.dominant, samples);
    const auto errors = receiverErrors(samples);
    commitRecoveries(samples);
    commitErrors(samples, errors);
    commitArbitration(samples);
    commitReceivers(samples);
    commitTransmissions(samples);
    if (busy)
        ++attemptBitIndex;

    event->setKind(BeginBit);
    scheduleAt(bitStartTime + bitDuration, event);
}

void CanBusModule::finishAttempt() {
    for (const auto& contender : contenders) {
        if (!nodes.at(contender.ecu).can.transmitSucceeded())
            continue;

        const auto& ctl = controller(contender.ecu);
        writeTrace("frame_wire", "resolved_samples_complete", -1, "", ctl.tec(), ctl.rec(),
                   &contender);
    }

    for (const auto& ecu : nodeNames)
        nodes.at(ecu).can.endFrame();
    contenders.clear();
    active = {};
    busy = false;
    failed = false;
    attackNextBit = false;
    sendWireObservation("wire_idle");

    // Admission follows same-time releases, even if the queue is empty now.
    scheduleBusStart(simTime());
}

void CanBusModule::scheduleBusStart(simtime_t when) {
    event->setKind(StartBus);
    event->setSchedulingPriority(SHRT_MAX - 1);
    scheduleAt(when, event);
}

void CanBusModule::handleMessage(cMessage* message) {
    if (!message->isSelfMessage()) {
        try {
            if (message->arrivedOn("externalIn")) {
                handleExternalInput(check_and_cast<CanEvent*>(message));
            } else if (message->arrivedOn("digitalIn")) {
                acceptDigital(check_and_cast<CanEvent*>(message));
            } else if (message->arrivedOn("txIn")) {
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
            } else if (message->arrivedOn("controllerIn")) {
                handleControllerRequest(check_and_cast<CanEvent*>(message));
            }
        } catch (const InputRejected& error) {
            throw cRuntimeError("%s", error.what());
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

void CanBusModule::pauseClock() {
    clockPaused = true;
    idleSince = simTime();
    sendWireObservation("wire_idle_begin");
}

void CanBusModule::finish() {
    if (event)
        cancelAndDelete(event);

    event = nullptr;
    if (trace.is_open())
        trace.close();
}

} // namespace canlab
