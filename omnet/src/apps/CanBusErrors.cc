#include "CanBusModule.h"

#include <string>

using namespace omnetpp;

namespace canlab {

namespace {
ErrorKind receiveErrorKind(DecodeStatus status) {
    switch (status) {
    case DecodeStatus::StuffError:
        return ErrorKind::Stuff;
    case DecodeStatus::CRCError:
        return ErrorKind::CRC;
    case DecodeStatus::FormError:
        return ErrorKind::Form;
    default:
        return ErrorKind::Bit;
    }
}
} // namespace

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

void CanBusModule::beginNodeError(const std::string& ecu, ErrorKind kind, bool transmitter,
                                  const char* reason, int index, const char* field) {
    auto& node = nodes.at(ecu);
    auto& ctl = node.can.controller();

    if (node.can.hasError())
        throw cRuntimeError("ECU %s detected another error during its recovery", ecu.c_str());

    const auto beforeTec = ctl.tec();
    const auto beforeRec = ctl.rec();

    node.recoveryFrame = active;
    node.recoveryFrame.ecu = ecu;
    const bool activeFlag = node.can.beginError(kind, transmitter);

    writeTrace(transmitter ? (kind == ErrorKind::Ack ? "ack_error" : "bit_error")
                           : "receiver_error",
               reason, index, field, beforeTec, beforeRec, &node.recoveryFrame);

    if (ctl.state() == ControllerState::BusOff) {
        writeTrace("bus_off", "tec_exceeded_255", index, field, beforeTec, beforeRec,
                   &node.recoveryFrame);

        for (auto it = queue.begin(); it != queue.end();) {
            if (it->ecu == ecu) {
                writeTrace("tx_blocked_bus_off", "pending_frame_removed", -1, "", ctl.tec(),
                           ctl.rec(), &*it);
                it = queue.erase(it);
            } else {
                ++it;
            }
        }

        return; // A bus-off node has no flag drive and no automatic recovery.
    }

    writeTrace("node_flag_started", activeFlag ? "active" : "passive", index, "ErrorFlag",
               ctl.tec(), ctl.rec(), &node.recoveryFrame);

    if (transmitter) {
        requeueHead(node.recoveryFrame);
        writeTrace("retry_scheduled", reason, index, field, ctl.tec(), ctl.rec(),
                   &node.recoveryFrame);
    }
}

void CanBusModule::failAttempt(const char* reason, const std::vector<size_t>& errorTransmitters,
                               const char* errorField,
                               const std::vector<ReceiverError>& receiverErrors) {
    if (contenders.size() != 1)
        throw cRuntimeError("unsupported error during multiple simultaneous transmissions");

    active = contenders.front();
    const bool ackError = std::string(reason) == "ack_error";

    // A passive missing-ACK transmitter can coexist with receivers accepting
    // the original frame. Distinct completion outcomes belong to Stage 4.
    if (ackError && controller(active.ecu).state() == ControllerState::ErrorPassive) {
        for (const auto& ecu : nodeNames)
            if (nodes.at(ecu).can.canAcknowledge())
                throw cRuntimeError("unsupported passive missing ACK with accepting receivers");
    }

    failed = true;
    attackNextBit = false;

    for (const auto i : errorTransmitters)
        beginNodeError(contenders.at(i).ecu, ackError ? ErrorKind::Ack : ErrorKind::Bit, true,
                       reason, static_cast<int>(sampledBusBits.size() - 1), errorField);

    for (const auto& error : receiverErrors)
        beginNodeError(error.ecu, receiveErrorKind(error.status), false, "receiver_detected_error",
                       static_cast<int>(error.bit), errorField);

    errorWireIndex = sampledBusBits.size();
    event->setKind(ErrorBit);
    scheduleAt(bitStartTime + bitDuration + SimTime(1, SIMTIME_NS), event);
}

void CanBusModule::sampleErrorBit() {
    bitStartTime = simTime() - SimTime(1, SIMTIME_NS);
    const auto& transmitter = contenders.front().ecu;
    auto& txNode = nodes.at(transmitter);

    std::vector<Drive> drives;
    for (size_t i = 0; i < nodeNames.size(); ++i)
        drives.push_back(
            Drive{static_cast<unsigned>(i), nodes.at(nodeNames[i]).can.drivesErrorFlag()});

    if (txNode.can.transmitting()) {
        if (!txNode.can.hasTransmitBit())
            throw cRuntimeError("unsupported error extends beyond the transmitted frame");

        const auto& bit = txNode.can.transmitBit();
        drives.push_back(Drive{static_cast<unsigned>(nodeNames.size()), bit.dominant});
        if (bit.field == Field::ACK && par("ackEnabled").boolValue())
            drives.push_back(
                Drive{static_cast<unsigned>(nodeNames.size() + 1), acknowledgementPresent()});
    }

    const bool dominant = CanBus::resolve(drives).dominant;
    writeTrace("error_recovery_bit", dominant ? "dominant" : "recessive",
               static_cast<int>(errorWireIndex), "ErrorRecovery", txNode.can.controller().tec(),
               txNode.can.controller().rec());

    // Sample all decoders and transmitters before committing error outcomes.
    const auto samples = sampleNodes(dominant);
    const auto errors = receiverErrors(samples);

    for (const auto& ecu : nodeNames)
        if (samples.at(ecu).received.event == ReceiveEvent::FrameComplete)
            throw cRuntimeError("unsupported frame completion during error recovery");

    const auto txObservation = samples.at(transmitter).transmitted;
    if (txObservation == TxObservation::ArbitrationLost)
        throw cRuntimeError("unsupported arbitration loss during error recovery");

    sampleRecoveries(dominant);
    if (txObservation == TxObservation::BitError || txObservation == TxObservation::AckError)
        beginNodeError(
            transmitter, txObservation == TxObservation::AckError ? ErrorKind::Ack : ErrorKind::Bit,
            true, txObservation == TxObservation::AckError ? "ack_error" : "error_flag_detected",
            static_cast<int>(errorWireIndex), "ErrorFlag");

    for (const auto& error : errors)
        beginNodeError(error.ecu, receiveErrorKind(error.status), false, "error_flag_detected",
                       static_cast<int>(error.bit), "ErrorFlag");

    ++errorWireIndex;

    bool allFinished = !hasRecovery();
    for (const auto& ecu : nodeNames)
        if (nodes.at(ecu).can.controller().mayAcknowledge() && !nodes.at(ecu).can.hasError())
            allFinished = false;

    if (allFinished) {
        contenders.clear();
        event->setKind(FinishError);
        scheduleAt(bitStartTime + bitDuration, event);
    } else {
        if (errorWireIndex > recoveryBitLimit)
            throw cRuntimeError("unsupported error recovery did not converge");
        event->setKind(ErrorBit);
        scheduleAt(bitStartTime + bitDuration + SimTime(1, SIMTIME_NS), event);
    }
}

} // namespace canlab
