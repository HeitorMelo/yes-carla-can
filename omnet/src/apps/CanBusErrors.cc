#include "../can/CanFormat.h"
#include "CanBusModule.h"

#include <algorithm>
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

void CanBusModule::commitErrors(const NodeSamples& samples,
                                const std::vector<ReceiverError>& errors) {
    std::vector<std::string> transmitters;
    for (const auto& contender : contenders) {
        const auto observed = samples.at(contender.ecu).transmitted;
        if (observed == TxObservation::BitError || observed == TxObservation::AckError)
            transmitters.push_back(contender.ecu);
    }

    if (transmitters.empty() && errors.empty())
        return;

    const bool wasFailed = failed;
    const bool passiveReceiversOnly =
        transmitters.empty() &&
        std::all_of(errors.begin(), errors.end(), [&](const ReceiverError& error) {
            return controller(error.ecu).state() == ControllerState::ErrorPassive;
        });

    if (!passiveReceiversOnly && contenders.size() != 1)
        throw cRuntimeError("unsupported error during multiple simultaneous transmissions");

    const auto field = samples.at(active.ecu).transmitField;
    if (!wasFailed &&
        (field == Field::Arbitration || field == Field::EOF_Field || field == Field::Intermission))
        throw cRuntimeError("unsupported error at arbitration or frame-completion boundary");

    for (const auto& ecu : transmitters) {
        if (samples.at(ecu).transmitted == TxObservation::AckError &&
            controller(ecu).state() == ControllerState::ErrorPassive)
            for (const auto& receiver : nodeNames)
                if (nodes.at(receiver).can.canAcknowledge())
                    throw cRuntimeError("unsupported passive missing ACK with accepting receivers");
    }

    if (!passiveReceiversOnly) {
        failed = true;
        attackNextBit = false;
    }

    const char* fieldName = wasFailed ? "ErrorFlag" : format::fieldName(field);
    for (const auto& ecu : transmitters) {
        const bool ackError = samples.at(ecu).transmitted == TxObservation::AckError;
        const char* reason = ackError    ? "ack_error"
                             : wasFailed ? "error_flag_detected"
                                         : "bit_error";
        beginNodeError(ecu, ackError ? ErrorKind::Ack : ErrorKind::Bit, true, reason,
                       static_cast<int>(attemptBitIndex), fieldName);
    }

    for (const auto& error : errors) {
        const char* reason = "receiver_detected_error";
        if (wasFailed)
            reason = "error_flag_detected";
        else if (passiveReceiversOnly)
            reason = "passive_receiver_detected_error";

        beginNodeError(error.ecu, receiveErrorKind(error.status), false, reason,
                       static_cast<int>(error.bit),
                       passiveReceiversOnly && !wasFailed ? "" : fieldName);
    }
}

void CanBusModule::commitArbitration(const NodeSamples& samples) {
    for (auto it = contenders.begin(); it != contenders.end();) {
        const auto& sample = samples.at(it->ecu);
        if (sample.transmitted != TxObservation::ArbitrationLost) {
            ++it;
            continue;
        }

        if (failed)
            throw cRuntimeError("unsupported arbitration loss during error recovery");

        const auto& ctl = controller(it->ecu);
        writeTrace("arbitration_lost", "recessive_vs_dominant",
                   static_cast<int>(sample.transmitBitIndex),
                   format::fieldName(sample.transmitField), ctl.tec(), ctl.rec(), &*it);
        nodes.at(it->ecu).can.loseArbitration();
        requeueHead(*it);
        it = contenders.erase(it);
    }

    if (busy && contenders.empty())
        throw cRuntimeError("all CAN transmitters lost arbitration on a resolved bus bit");
    if (!contenders.empty())
        active = contenders.front();
}

} // namespace canlab
