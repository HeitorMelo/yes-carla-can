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
    if (!nodes.at(contenders.front().ecu).can.hasTransmitBit()) {
        finishFrame();
        return;
    }

    attackDominant = attackNextBit;
    attackNextBit = false;
    bitStartTime = simTime();
    event->setKind(ResolveBit);

    // A wire observer acts on prior samples before this sampling event.
    scheduleAt(simTime() + SimTime(1, SIMTIME_NS), event);
}

void CanBusModule::resolveBit() {
    if (contenders.empty())
        throw cRuntimeError("CAN bus sampled a bit without an active transmitter");

    // Collect every driver's value, then resolve the single shared bus value.
    // Contenders can be erased after arbitration; keep this bit by value.
    const auto bitIndex = sampledBusBits.size();
    const auto bit = nodes.at(contenders.front().ecu).can.transmitBit();
    const bool isAckSlot = bit.field == Field::ACK;

    std::vector<Drive> drives;
    drives.reserve(contenders.size() + 2);
    for (size_t i = 0; i < contenders.size(); ++i)
        drives.push_back(Drive{static_cast<unsigned>(i + 1),
                               nodes.at(contenders[i].ecu).can.transmitBit().dominant});

    const bool ack = isAckSlot && par("ackEnabled").boolValue() && acknowledgementPresent();
    if (isAckSlot)
        drives.push_back(Drive{static_cast<unsigned>(contenders.size() + 1), ack});
    drives.push_back(Drive{static_cast<unsigned>(contenders.size() + 2), attackDominant});

    const auto resolution = CanBus::resolve(drives);
    sampledBusBits.push_back(resolution.dominant);
    if (attackDominant)
        writeTrace("attack_drive", "dominant_override", static_cast<int>(bitIndex),
                   format::fieldName(bit.field));

    sendWireObservation("wire_sample", resolution.dominant);

    // Each receiver and transmitter interprets the same sample using its own
    // protocol state. The bus itself does not decide a node's outcome.
    const auto samples = sampleNodes(resolution.dominant);
    const auto errors = receiverErrors(samples);

    std::vector<size_t> arbitrationLosers;
    std::vector<size_t> errorTransmitters;
    bool ackError = false;
    for (size_t i = 0; i < contenders.size(); ++i) {
        const auto result = samples.at(contenders[i].ecu).transmitted;
        if (result == TxObservation::ArbitrationLost) {
            arbitrationLosers.push_back(i);
        } else if (result == TxObservation::BitError || result == TxObservation::AckError) {
            errorTransmitters.push_back(i);
            ackError |= result == TxObservation::AckError;
        }
    }

    if ((!errorTransmitters.empty() || !errors.empty()) &&
        (bit.field == Field::Arbitration || bit.field == Field::EOF_Field ||
         bit.field == Field::Intermission))
        throw cRuntimeError("unsupported error at arbitration or frame-completion boundary");

    // All observations are now collected. No counter, delivery, or error-flag
    // update above can change another controller's observation of this bit.
    sampleRecoveries(resolution.dominant);

    if (bit.field == Field::Arbitration) {
        const auto& traceFrame = contenders.front();
        const auto& traceController = controller(traceFrame.ecu);
        writeTrace("arbitration_bit", resolution.dominant ? "dominant" : "recessive",
                   static_cast<int>(bitIndex), format::fieldName(bit.field), traceController.tec(),
                   traceController.rec(), &traceFrame);
    }

    // Apply the node outcomes and schedule the next bit or error sequence.
    const bool passiveReceiversContinued =
        errorTransmitters.empty() && handlePassiveReceiverErrors(errors);
    if (!errorTransmitters.empty() || (!errors.empty() && !passiveReceiversContinued)) {
        if (!arbitrationLosers.empty())
            throw cRuntimeError("unsupported simultaneous arbitration loss and error detection");
        const char* reason = ackError                    ? "ack_error"
                             : errorTransmitters.empty() ? "receiver_error"
                                                         : "bit_error";
        failAttempt(reason, errorTransmitters, format::fieldName(bit.field), errors);
        return;
    }

    commitReceivers(samples);

    for (const auto index : arbitrationLosers) {
        const auto& contender = contenders[index];
        const auto& ctl = controller(contender.ecu);
        writeTrace("arbitration_lost", "recessive_vs_dominant", static_cast<int>(bitIndex),
                   format::fieldName(bit.field), ctl.tec(), ctl.rec(), &contender);

        nodes.at(contender.ecu).can.loseArbitration();
        requeueHead(contender);
    }

    for (auto it = arbitrationLosers.rbegin(); it != arbitrationLosers.rend(); ++it)
        contenders.erase(contenders.begin() + *it);

    if (contenders.empty())
        throw cRuntimeError("all CAN transmitters lost arbitration on a resolved bus bit");

    active = contenders.front();
    const auto& transmitter = nodes.at(active.ecu).can;
    if (bit.field == Field::EOF_Field && transmitter.hasTransmitBit() &&
        transmitter.transmitBit().field == Field::Intermission)
        deliverFrame();

    event->setKind(BeginBit);
    scheduleAt(bitStartTime + bitDuration, event);
}

void CanBusModule::finishFrame() {
    validateResolvedFrame(true);
    if (!deliveredFrame)
        throw cRuntimeError("valid frame ended without an EOF completion event");

    const auto& txController = controller(active.ecu);
    writeTrace("frame_wire", "resolved_samples_complete", -1, "", txController.tec(),
               txController.rec());

    for (const auto& ecu : nodeNames)
        nodes.at(ecu).can.endFrame();
    contenders.clear();
    busy = false;
    attackNextBit = false;
    sendWireObservation("wire_idle");

    // Admission always runs after same-time releases, even if the queue is
    // empty now. A request arriving on this boundary must not miss it.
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
    case ErrorBit: {
        sampleErrorBit();
        break;
    }
    case FinishError:
        sendWireObservation("wire_idle");
        failed = false;
        busy = false;
        scheduleBusStart(simTime());
        break;
    case IdleRecovery:
        bitStartTime = simTime() - SimTime(1, SIMTIME_NS);
        sampleRecoveries(CanBus::resolve({}).dominant);
        if (!queue.empty()) {
            // IdleRecovery is sampled 1 ns into its bit. Resume at the next
            // bit boundary, as in the normal BeginBit/ResolveBit path.
            const auto nextBoundary = simTime() + bitDuration - SimTime(1, SIMTIME_NS);
            scheduleBusStart(nextBoundary > simTime() ? nextBoundary
                                                      : simTime() + SimTime(1, SIMTIME_NS));
        } else if (hasRecovery()) {
            scheduleAt(simTime() + bitDuration, event);
        }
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
