#include "CanBusModule.h"
#include "CanEvent_m.h"

#include <string>
#include <algorithm>
#include <set>
#include <sstream>
#include <climits>

using namespace omnetpp;

namespace canlab {
Define_Module(CanBusModule);

namespace {
std::string fieldName(Field field) {
    switch (field) {
    case Field::SOF:
        return "SOF";
    case Field::Arbitration:
        return "Arbitration";
    case Field::Control:
        return "Control";
    case Field::Data:
        return "Data";
    case Field::CRC:
        return "CRC";
    case Field::CRC_Delimiter:
        return "CRC_Delimiter";
    case Field::ACK:
        return "ACK";
    case Field::ACK_Delimiter:
        return "ACK_Delimiter";
    case Field::EOF_Field:
        return "EOF";
    case Field::Intermission:
        return "Intermission";
    }
    return "Unknown";
}
} // namespace

void CanBusModule::initialize() {
    bitDuration = SimTime(par("bitDuration"));
    if (bitDuration <= SIMTIME_ZERO)
        throw cRuntimeError("bitDuration must be positive (configured %s)", par("bitDuration").str().c_str());
    const auto configuredQueueDepth = par("maxQueueDepth").intValue();
    if (configuredQueueDepth <= 0)
        throw cRuntimeError("maxQueueDepth must be positive");
    maxQueueDepth = static_cast<size_t>(configuredQueueDepth);
    nodeNames = cStringTokenizer(par("ecuNames").stringValue(), ",").asVector();
    for (const auto& name : nodeNames)
        if (!nodes.emplace(name, Node{}).second)
            throw cRuntimeError("duplicate ECU name: %s", name.c_str());
    if (nodeNames.empty())
        throw cRuntimeError("ecuNames must contain at least one controller");
    std::set<std::string> initialized;
    for (auto entry : cStringTokenizer(par("initialCounters").stringValue(), ";").asVector()) {
        std::replace(entry.begin(), entry.end(), ',', ' ');
        std::istringstream input(entry);
        std::string ecu, extra;
        int tec, rec;
        if (!(input >> ecu >> tec >> rec) || input >> extra || !nodes.count(ecu) ||
            !initialized.insert(ecu).second || tec < 0 || tec > 256 || rec < 0 || rec > 255)
            throw cRuntimeError("initialCounters requires unique ECU,TEC(0..256),REC(0..255) entries");
        nodes.at(ecu).controller = CanController(tec, rec);
    }
    receiverNames = cStringTokenizer(par("receiverNames").stringValue(), ",").asVector();
    if (receiverNames.size() != static_cast<size_t>(gateSize("rxOut")))
        throw cRuntimeError("receiverNames count must match rxOut gate count");
    for (const auto& name : receiverNames)
        if (!nodes.count(name))
            throw cRuntimeError("unknown receiver ECU: %s", name.c_str());
    if (par("traceFile").stringValue()[0] != '\0') {
        trace.open(par("traceFile").stringValue(), std::ios::out | std::ios::trunc);
        if (!trace)
            throw cRuntimeError("cannot open trace output %s", par("traceFile").stringValue());
    }
    event = new cMessage("canBusEvent");
    event->setKind(StartBus);
}

void CanBusModule::beginBit() {
    if (bitIndex >= wire.bits.size()) {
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
    const auto bit = contenders.front().wire.bits[bitIndex];
    const bool isAckSlot = bit.field == Field::ACK;
    std::vector<Drive> drives;
    drives.reserve(contenders.size() + 2);
    for (size_t i = 0; i < contenders.size(); ++i)
        drives.push_back(Drive{static_cast<unsigned>(i + 1), contenders[i].wire.bits[bitIndex].dominant});

    const bool ack = isAckSlot && par("ackEnabled").boolValue() && acknowledgementPresent();
    if (isAckSlot)
        drives.push_back(Drive{static_cast<unsigned>(contenders.size() + 1), ack});
    drives.push_back(Drive{static_cast<unsigned>(contenders.size() + 2), attackDominant});
    const auto resolution = CanBus::resolve(drives);
    sampledBusBits.push_back(resolution.dominant);
    if (attackDominant)
        writeTrace("attack_drive", "dominant_override", static_cast<int>(bitIndex),
                   fieldName(bit.field).c_str());
    sendWireObservation("wire_sample", resolution.dominant);

    // Each receiver and transmitter interprets the same sample using its own
    // protocol state. The bus itself does not decide a node's outcome.
    const auto samples = sampleReceivers(resolution.dominant);
    std::vector<ReceiverError> receiverErrors;
    for (const auto& sample : samples)
        if (sample.received.event == ReceiveEvent::ErrorDetected)
            receiverErrors.push_back(ReceiverError{sample.ecu, sample.received.status,
                                                   sample.received.wireBitIndex});

    std::vector<size_t> arbitrationLosers;
    std::vector<size_t> errorTransmitters;
    bool ackError = false;
    for (size_t i = 0; i < contenders.size(); ++i) {
        const auto& candidate = contenders[i];
        const auto& candidateBit = candidate.wire.bits[bitIndex];
        const auto& txController = controller(candidate.pending.ecu);
        const auto result = txController.observeTransmitBit(
            candidateBit, nodes.at(candidate.pending.ecu).observedBit(resolution.dominant));
        if (result == TxObservation::ArbitrationLost) {
            arbitrationLosers.push_back(i);
        } else if (result == TxObservation::BitError || result == TxObservation::AckError) {
            errorTransmitters.push_back(i);
            ackError |= result == TxObservation::AckError;
        }
    }

    if ((!errorTransmitters.empty() || !receiverErrors.empty()) &&
        (bit.field == Field::Arbitration || bit.field == Field::EOF_Field ||
         bit.field == Field::Intermission))
        throw cRuntimeError("unsupported error at arbitration or frame-completion boundary");

    // All observations are now collected. No counter, delivery, or error-flag
    // update above can change another controller's observation of this bit.
    sampleRecoveries(resolution.dominant);
    for (const auto& ecu : nodeNames)
        nodes.at(ecu).hasSampleOverride = false;

    if (bit.field == Field::Arbitration) {
        const auto& traceFrame = contenders.front().pending;
        const auto& traceController = controller(traceFrame.ecu);
        writeTrace("arbitration_bit", resolution.dominant ? "dominant" : "recessive",
                   static_cast<int>(bitIndex), fieldName(bit.field).c_str(), traceController.tec(),
                   traceController.rec(), &traceFrame);
    }

    // Apply the node outcomes and schedule the next bit or error sequence.
    const bool passiveReceiversContinued = errorTransmitters.empty() &&
                                          handlePassiveReceiverErrors(receiverErrors);
    if (!errorTransmitters.empty() || (!receiverErrors.empty() && !passiveReceiversContinued)) {
        if (!arbitrationLosers.empty())
            throw cRuntimeError("unsupported simultaneous arbitration loss and error detection");
        const char* reason = ackError ? "ack_error" :
                             errorTransmitters.empty() ? "receiver_error" : "bit_error";
        failAttempt(reason, errorTransmitters, fieldName(bit.field).c_str(), receiverErrors);
        return;
    }
    commitReceivers(samples);
    for (const auto index : arbitrationLosers) {
        const auto& contender = contenders[index];
        const auto& ctl = controller(contender.pending.ecu);
        writeTrace("arbitration_lost", "recessive_vs_dominant", static_cast<int>(bitIndex),
                   fieldName(bit.field).c_str(), ctl.tec(), ctl.rec(), &contender.pending);
        requeueHead(contender.pending);
    }
    for (auto it = arbitrationLosers.rbegin(); it != arbitrationLosers.rend(); ++it)
        contenders.erase(contenders.begin() + *it);
    if (contenders.empty())
        throw cRuntimeError("all CAN transmitters lost arbitration on a resolved bus bit");

    active = contenders.front().pending;
    wire = contenders.front().wire;
    if (bit.field == Field::EOF_Field && bitIndex + 1 < wire.bits.size() &&
        wire.bits[bitIndex + 1].field == Field::Intermission)
        deliverFrame();
    ++bitIndex;
    event->setKind(BeginBit);
    scheduleAt(bitStartTime + bitDuration, event);
}

void CanBusModule::finishFrame() {
    // Each transmitter already checked its own ACK observation. The shared
    // samples are only an additional frame-format guard here.
    const auto decoded = CanCodec::decodeBusBits(sampledBusBits, true, true, AckCheck::Skip);
    if (!decoded)
        throw cRuntimeError("resolved CAN frame failed final validation "
                            "(status=%d); refusing delivery",
                            static_cast<int>(decoded.status));
    if (!deliveredFrame)
        throw cRuntimeError("valid frame ended without an EOF completion event");
    const auto& txController = controller(active.ecu);
    writeTrace("frame_wire", "resolved_samples_complete", -1, "", txController.tec(), txController.rec());
    contenders.clear();
    busy = false;
    attackNextBit = false;
    sendWireObservation("wire_idle");
    // Admission always runs after same-time releases, even if the queue is
    // empty now. A request arriving on this boundary must not miss it.
    event->setKind(StartBus);
    event->setSchedulingPriority(SHRT_MAX - 1);
    scheduleAt(simTime(), event);
}

void CanBusModule::handleMessage(cMessage* message) {
    if (!message->isSelfMessage()) {
        if (message->arrivedOn("txIn")) {
            acceptRequest(check_and_cast<CanEvent*>(message));
        } else if (message->arrivedOn("attackIn")) {
            auto* drive = check_and_cast<CanEvent*>(message);
            const bool validDrive = busy && !failed && std::string(drive->getEventType()) == "attack_drive" &&
                                    drive->getDominant();
            if (validDrive)
                attackNextBit = true;
            else
                writeTrace("attack_drive_rejected", "bus_not_sampling_frame", static_cast<int>(bitIndex));
            delete drive;
        } else if (message->arrivedOn("sampleFaultIn")) {
            auto* fault = check_and_cast<CanEvent*>(message);
            const std::string ecu = fault->getEcu();
            if (std::string(fault->getEventType()) != "sample_override" || !nodes.count(ecu) ||
                !busy || failed || nodes.at(ecu).errorDetected ||
                !nodes.at(ecu).controller.mayAcknowledge() || nodes.at(ecu).receiver.complete() ||
                nodes.at(ecu).hasSampleOverride) {
                delete fault;
                throw cRuntimeError("sample_override requires one eligible node and a pending frame sample");
            }
            auto& node = nodes.at(ecu);
            node.hasSampleOverride = true;
            node.sampleOverride = fault->getDominant();
            PendingFrame record = active;
            record.ecu = ecu;
            writeTrace("sample_override", node.sampleOverride ? "dominant" : "recessive", -1, "",
                       node.controller.tec(), node.controller.rec(), &record);
            delete fault;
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
        event->setKind(StartBus);
        event->setSchedulingPriority(SHRT_MAX - 1);
        scheduleAt(simTime(), event);
        break;
    case IdleRecovery:
        bitStartTime = simTime() - SimTime(1, SIMTIME_NS);
        sampleRecoveries(CanBus::resolve({}).dominant);
        if (!queue.empty()) {
            event->setKind(StartBus);
            event->setSchedulingPriority(SHRT_MAX - 1);
            // IdleRecovery is sampled 1 ns into its bit. Resume at the next
            // bit boundary, as in the normal BeginBit/ResolveBit path.
            const auto nextBoundary = simTime() + bitDuration - SimTime(1, SIMTIME_NS);
            scheduleAt(nextBoundary > simTime() ? nextBoundary : simTime() + SimTime(1, SIMTIME_NS), event);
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
