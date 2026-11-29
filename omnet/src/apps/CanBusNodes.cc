#include "CanBusModule.h"
#include "CanEvent_m.h"

#include <algorithm>
#include <string>

using namespace omnetpp;

namespace canlab {

namespace {
ErrorKind receiveErrorKind(DecodeStatus status) {
    switch (status) {
    case DecodeStatus::StuffError: return ErrorKind::Stuff;
    case DecodeStatus::CRCError: return ErrorKind::CRC;
    case DecodeStatus::FormError: return ErrorKind::Form;
    default: return ErrorKind::Bit;
    }
}
} // namespace

CanController& CanBusModule::controller(const std::string& ecu) { return nodes.at(ecu).controller; }

bool CanBusModule::isTransmitter(const std::string& ecu) const {
    return std::any_of(contenders.begin(), contenders.end(),
                       [&](const Contender& contender) { return contender.pending.ecu == ecu; });
}

bool CanBusModule::acknowledgementPresent() const {
    for (const auto& ecu : nodeNames)
        if (!isTransmitter(ecu) && nodes.at(ecu).canAcknowledge())
            return true;
    return false;
}

std::vector<CanBusModule::NodeSample> CanBusModule::sampleReceivers(bool dominant) {
    std::vector<NodeSample> samples;
    for (const auto& ecu : nodeNames) {
        auto& node = nodes.at(ecu);
        if (!node.controller.mayAcknowledge() || node.errorDetected || node.recovery.active())
            continue;
        const auto received = node.sample(node.observedBit(dominant), simTime().inUnit(SIMTIME_NS));
        if (!isTransmitter(ecu))
            samples.push_back(NodeSample{ecu, received});
    }
    return samples;
}

void CanBusModule::commitReceivers(const std::vector<NodeSample>& samples) {
    for (const auto& sample : samples) {
        if (sample.received.event != ReceiveEvent::FrameComplete)
            continue;
        auto& ctl = controller(sample.ecu);
        const auto beforeTec = ctl.tec();
        const auto beforeRec = ctl.rec();
        ctl.successfulReceive();

        PendingFrame record = active;
        record.ecu = sample.ecu;
        record.frame = sample.received.frame;
        const auto bit = static_cast<int>(sample.received.wireBitIndex);
        writeTrace("rx_accept", "incremental_frame_complete", bit, "EOF", beforeTec, beforeRec, &record);
        if (sample.ecu == "ActuatorGateway")
            writeTrace("actuator_update", "incremental_frame_complete", bit, "EOF", beforeTec, beforeRec,
                       &record);
        for (size_t gate = 0; gate < receiverNames.size(); ++gate)
            if (receiverNames[gate] == sample.ecu)
                sendDelivery(static_cast<int>(gate), sample.received.frame);
    }
}

bool CanBusModule::hasRecovery() const {
    for (const auto& ecu : nodeNames)
        if (nodes.at(ecu).recovery.active())
            return true;
    return false;
}

void CanBusModule::sampleRecoveries(bool dominant) {
    for (const auto& ecu : nodeNames) {
        auto& node = nodes.at(ecu);
        if (!node.recovery.active())
            continue;
        RecoveryObservation observed;
        try {
            observed = node.recovery.sample(dominant);
        } catch (const std::runtime_error& error) {
            throw cRuntimeError("ECU %s: %s", ecu.c_str(), error.what());
        }
        auto& ctl = node.controller;
        auto beforeTec = ctl.tec();
        auto beforeRec = ctl.rec();
        if (node.deferredAck && observed.dominantDuringPassiveFlag) {
            ctl.transmitError(ErrorKind::Ack, TransmitErrorContext{true, false});
            node.deferredAck = false;
            writeTrace("ack_counter_context", "dominant_during_passive_flag", -1, "ErrorFlag",
                       beforeTec, beforeRec, &node.recoveryFrame);
        }
        if (!node.errorAsTransmitter && observed.dominantAfterFlag) {
            beforeTec = ctl.tec();
            beforeRec = ctl.rec();
            ctl.receiveError(ErrorKind::Bit, ReceiveErrorContext{false, true});
            writeTrace("receiver_error_context", "dominant_first_bit_after_flag", -1, "ErrorDelimiter",
                       beforeTec, beforeRec, &node.recoveryFrame);
        }
        if (!observed.complete)
            continue;
        node.receiver.reset();
        node.deferredAck = false;
        if (node.errorAsTransmitter && ctl.state() == ControllerState::ErrorPassive)
            node.eligibleAt = bitStartTime + bitDuration * 9; // next boundary, then eight suspend bits
        writeTrace("node_recovered", "delimiter_and_intermission_complete", -1, "Intermission",
                   ctl.tec(), ctl.rec(), &node.recoveryFrame);
        // errorDetected stays set until the NEXT attempt starts. This node
        // cannot mistake a dominant bit inside the current frame for SOF.
    }
}

bool CanBusModule::handlePassiveReceiverErrors(const std::vector<ReceiverError>& errors) {
    if (errors.empty())
        return false;
    for (const auto& error : errors)
        if (controller(error.ecu).state() != ControllerState::ErrorPassive)
            return false;
    for (const auto& error : errors)
        beginNodeError(error.ecu, receiveErrorKind(error.status), false,
                       "passive_receiver_detected_error", static_cast<int>(error.bit), "");
    return true;
}

void CanBusModule::deliverFrame() {
    // Do not replace a transmitter's local ACK decision with the wire sample.
    const auto decoded = CanCodec::decodeBusBits(sampledBusBits, true, false, AckCheck::Skip);
    if (!decoded)
        throw cRuntimeError("resolved CAN frame failed EOF validation (status=%d); refusing delivery",
                            static_cast<int>(decoded.status));
    deliveredFrame = true;
    for (const auto& contender : contenders) {
        auto& ctl = controller(contender.pending.ecu);
        const auto beforeTec = ctl.tec();
        const auto beforeRec = ctl.rec();
        ctl.successfulTransmit();
        if (ctl.state() == ControllerState::ErrorPassive)
            nodes.at(contender.pending.ecu).eligibleAt = bitStartTime + bitDuration * 12;
        writeTrace("tx_success", "valid_frame_complete", -1, "EOF", beforeTec, beforeRec, &contender.pending);
    }
    active = contenders.front().pending;
}

void CanBusModule::beginNodeError(const std::string& ecu, ErrorKind kind, bool transmitter,
                                  const char* reason, int index, const char* field) {
    auto& node = nodes.at(ecu);
    auto& ctl = node.controller;
    if (node.errorDetected)
        throw cRuntimeError("ECU %s detected another error during its recovery", ecu.c_str());

    const auto beforeTec = ctl.tec();
    const auto beforeRec = ctl.rec();
    const bool activeFlag = ctl.emitsActiveErrorFlag();
    node.errorDetected = true;
    node.errorAsTransmitter = transmitter;
    node.deferredAck = transmitter && kind == ErrorKind::Ack &&
                       ctl.state() == ControllerState::ErrorPassive;
    node.recoveryFrame = active;
    node.recoveryFrame.ecu = ecu;
    if (transmitter)
        ctl.transmitError(kind);
    else
        ctl.receiveError(kind);

    writeTrace(transmitter ? (kind == ErrorKind::Ack ? "ack_error" : "bit_error") : "receiver_error",
               reason, index, field, beforeTec, beforeRec, &node.recoveryFrame);
    if (ctl.state() == ControllerState::BusOff) {
        writeTrace("bus_off", "tec_exceeded_255", index, field, beforeTec, beforeRec, &node.recoveryFrame);
        for (auto it = queue.begin(); it != queue.end();) {
            if (it->ecu == ecu) {
                writeTrace("tx_blocked_bus_off", "pending_frame_removed", -1, "", ctl.tec(), ctl.rec(), &*it);
                it = queue.erase(it);
            } else {
                ++it;
            }
        }
        return; // A bus-off node has no flag drive and no automatic recovery.
    }
    node.recovery.start(activeFlag);
    writeTrace("node_flag_started", activeFlag ? "active" : "passive", index, "ErrorFlag",
               ctl.tec(), ctl.rec(), &node.recoveryFrame);
    if (transmitter) {
        requeueHead(node.recoveryFrame);
        writeTrace("retry_scheduled", reason, index, field, ctl.tec(), ctl.rec(), &node.recoveryFrame);
    }
}

void CanBusModule::failAttempt(const char* reason, const std::vector<size_t>& errorTransmitters,
                               const char* errorField, const std::vector<ReceiverError>& receiverErrors) {
    if (contenders.size() != 1)
        throw cRuntimeError("unsupported error during multiple simultaneous transmissions");
    active = contenders.front().pending;
    const bool ackError = std::string(reason) == "ack_error";
    // A passive missing-ACK transmitter can coexist with receivers accepting
    // the original frame. Distinct completion outcomes belong to Stage 4.
    if (ackError && controller(active.ecu).state() == ControllerState::ErrorPassive) {
        for (const auto& ecu : nodeNames)
            if (!isTransmitter(ecu) && nodes.at(ecu).canAcknowledge())
                throw cRuntimeError("unsupported passive missing ACK with accepting receivers");
    }
    failed = true;
    attackNextBit = false;
    for (const auto i : errorTransmitters)
        beginNodeError(contenders.at(i).pending.ecu, ackError ? ErrorKind::Ack : ErrorKind::Bit,
                       true, reason, static_cast<int>(bitIndex), errorField);
    for (const auto& error : receiverErrors)
        beginNodeError(error.ecu, receiveErrorKind(error.status), false,
                       "receiver_detected_error", static_cast<int>(error.bit), errorField);
    errorWireIndex = bitIndex + 1;
    event->setKind(ErrorBit);
    scheduleAt(bitStartTime + bitDuration + SimTime(1, SIMTIME_NS), event);
}

void CanBusModule::sampleErrorBit() {
    bitStartTime = simTime() - SimTime(1, SIMTIME_NS);
    const auto& transmitter = contenders.front().pending.ecu;
    auto& txNode = nodes.at(transmitter);
    std::vector<Drive> drives;
    for (size_t i = 0; i < nodeNames.size(); ++i)
        drives.push_back(Drive{static_cast<unsigned>(i), nodes.at(nodeNames[i]).recovery.drivesDominant()});
    if (!txNode.errorDetected) {
        if (errorWireIndex >= wire.bits.size())
            throw cRuntimeError("unsupported error extends beyond the transmitted frame");
        drives.push_back(Drive{static_cast<unsigned>(nodeNames.size()), wire.bits[errorWireIndex].dominant});
        if (wire.bits[errorWireIndex].field == Field::ACK && par("ackEnabled").boolValue())
            drives.push_back(Drive{static_cast<unsigned>(nodeNames.size() + 1), acknowledgementPresent()});
    }
    const bool dominant = CanBus::resolve(drives).dominant;
    writeTrace("error_recovery_bit", dominant ? "dominant" : "recessive",
               static_cast<int>(errorWireIndex), "ErrorRecovery",
               txNode.controller.tec(), txNode.controller.rec());

    // Sample all decoders and transmitters before committing error outcomes.
    std::vector<ReceiverError> errors;
    for (const auto& ecu : nodeNames) {
        auto& node = nodes.at(ecu);
        if (ecu == transmitter || node.errorDetected || !node.controller.mayAcknowledge())
            continue;
        const auto sample = node.sample(dominant, simTime().inUnit(SIMTIME_NS));
        if (sample.event == ReceiveEvent::ErrorDetected)
            errors.push_back(ReceiverError{ecu, sample.status, sample.wireBitIndex});
        else if (sample.event == ReceiveEvent::FrameComplete)
            throw cRuntimeError("unsupported frame completion during error recovery");
    }
    bool txError = false;
    ErrorKind txErrorKind = ErrorKind::Bit;
    if (!txNode.errorDetected) {
        const auto observation = txNode.controller.observeTransmitBit(
            wire.bits[errorWireIndex], txNode.observedBit(dominant));
        if (observation == TxObservation::ArbitrationLost)
            throw cRuntimeError("unsupported arbitration loss during error recovery");
        txError = observation == TxObservation::BitError || observation == TxObservation::AckError;
        if (observation == TxObservation::AckError)
            txErrorKind = ErrorKind::Ack;
    }
    sampleRecoveries(dominant);
    if (txError)
        beginNodeError(transmitter, txErrorKind, true,
                       txErrorKind == ErrorKind::Ack ? "ack_error" : "error_flag_detected",
                       static_cast<int>(errorWireIndex), "ErrorFlag");
    for (const auto& error : errors)
        beginNodeError(error.ecu, receiveErrorKind(error.status), false, "error_flag_detected",
                       static_cast<int>(error.bit), "ErrorFlag");
    ++errorWireIndex;

    bool allFinished = !hasRecovery();
    for (const auto& ecu : nodeNames)
        if (nodes.at(ecu).controller.mayAcknowledge() && !nodes.at(ecu).errorDetected)
            allFinished = false;
    if (allFinished) {
        contenders.clear();
        event->setKind(FinishError);
        scheduleAt(bitStartTime + bitDuration, event);
    } else {
        if (errorWireIndex > wire.bits.size() + 64)
            throw cRuntimeError("unsupported error recovery did not converge");
        event->setKind(ErrorBit);
        scheduleAt(bitStartTime + bitDuration + SimTime(1, SIMTIME_NS), event);
    }
}

void CanBusModule::sendDelivery(int gateIndex, const CanFrame& receivedFrame) {
    auto* delivery = new CanEvent("validCanDelivery");
    delivery->setEventType("rx_delivery");
    delivery->setEcu(active.ecu.c_str()); // trace provenance, not wire authentication
    delivery->setFrameUid(active.uid.c_str());
    delivery->setAttempt(static_cast<int>(active.attempt));
    delivery->setCanId(receivedFrame.id);
    delivery->setDlc(receivedFrame.dlc);
    for (int i = 0; i < 8; ++i)
        delivery->setData(i, receivedFrame.data[i]);
    send(delivery, "rxOut", gateIndex);
}

} // namespace canlab
