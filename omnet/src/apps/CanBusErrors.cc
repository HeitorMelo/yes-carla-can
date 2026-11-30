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
                                  const char* reason, int index, const char* field,
                                  TransmitErrorContext context) {
    auto& node = nodes.at(ecu);
    auto& ctl = node.can.controller();

    if (node.can.hasError())
        throw cRuntimeError("ECU %s detected another error during its recovery", ecu.c_str());

    const auto beforeTec = ctl.tec();
    const auto beforeRec = ctl.rec();

    const auto pending = std::find_if(contenders.begin(), contenders.end(),
                                      [&](const PendingFrame& frame) { return frame.ecu == ecu; });
    node.recoveryFrame =
        transmitter && pending != contenders.end() ? *pending : node.receiveContext;
    node.recoveryFrame.ecu = ecu;
    const bool activeFlag = node.can.beginError(kind, transmitter, context);

    writeTrace(transmitter ? (kind == ErrorKind::Ack ? "ack_error" : "bit_error")
                           : "receiver_error",
               reason, index, field, beforeTec, beforeRec, &node.recoveryFrame);

    if (ctl.state() == ControllerState::BusOff) {
        blockBusOff(ecu, index, field, beforeTec, beforeRec);
        return;
    }

    writeTrace("node_flag_started", activeFlag ? "active" : "passive", index, "ErrorFlag",
               ctl.tec(), ctl.rec(), &node.recoveryFrame);

    if (transmitter && node.can.policy().automaticRetry) {
        requeueHead(node.recoveryFrame);
        writeTrace("retry_scheduled", reason, index, field, ctl.tec(), ctl.rec(),
                   &node.recoveryFrame);
    } else if (transmitter) {
        writeTrace("tx_failed", "one_shot_error", index, field, ctl.tec(), ctl.rec(),
                   &node.recoveryFrame);
    }
}

void CanBusModule::blockBusOff(const std::string& ecu, int index, const char* field,
                               unsigned beforeTec, unsigned beforeRec) {
    const auto& node = nodes.at(ecu);
    const auto& ctl = node.can.controller();
    writeTrace("bus_off", "tec_exceeded_255", index, field, beforeTec, beforeRec,
               &node.recoveryFrame);

    for (auto it = queue.begin(); it != queue.end();) {
        if (it->ecu == ecu) {
            writeTrace("tx_blocked_bus_off", "pending_frame_removed", -1, "", ctl.tec(), ctl.rec(),
                       &*it);
            it = queue.erase(it);
        } else {
            ++it;
        }
    }
}

void CanBusModule::commitErrors(const NodeSamples& samples,
                                const std::vector<ReceiverError>& errors) {
    std::vector<std::string> transmitters;
    for (const auto& contender : contenders) {
        const auto observed = samples.at(contender.ecu).transmitted;
        if (observed == TxObservation::BitError || observed == TxObservation::StuffError ||
            observed == TxObservation::AckError)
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

    const auto source = samples.find(active.ecu);
    const auto field = source == samples.end() ? Field::SOF : source->second.transmitField;
    if (!passiveReceiversOnly) {
        failed = true;
        attackNextBit = false;
    }

    const char* fieldName = wasFailed ? "ErrorFlag" : format::fieldName(field);
    for (const auto& ecu : transmitters) {
        const auto& sample = samples.at(ecu);
        const bool ackError = sample.transmitted == TxObservation::AckError;
        const bool stuffError = sample.transmitted == TxObservation::StuffError;
        const auto kind = ackError     ? ErrorKind::Ack
                          : stuffError ? ErrorKind::Stuff
                                       : ErrorKind::Bit;
        const char* reason = ackError     ? "ack_error"
                             : stuffError ? "arbitration_stuff_error"
                             : wasFailed  ? "error_flag_detected"
                                          : "bit_error";
        beginNodeError(ecu, kind, true, reason, static_cast<int>(sample.transmitBitIndex),
                       format::fieldName(sample.transmitField),
                       TransmitErrorContext{false, stuffError});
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
    bool changed = false;
    for (auto it = contenders.begin(); it != contenders.end();) {
        const auto& sample = samples.at(it->ecu);
        if (sample.transmitted != TxObservation::ArbitrationLost) {
            ++it;
            continue;
        }

        const auto& ctl = controller(it->ecu);
        writeTrace("arbitration_lost", "recessive_vs_dominant",
                   static_cast<int>(sample.transmitBitIndex),
                   format::fieldName(sample.transmitField), ctl.tec(), ctl.rec(), &*it);
        changed = true;
        nodes.at(it->ecu).can.loseArbitration();
        if (nodes.at(it->ecu).can.policy().automaticRetry)
            requeueHead(*it);
        else
            writeTrace("tx_failed", "one_shot_arbitration_lost", -1, "Arbitration", ctl.tec(),
                       ctl.rec(), &*it);
        it = contenders.erase(it);
    }

    if (!changed)
        return;
    if (contenders.empty()) {
        // An independent digital source may have won arbitration. Receivers
        // retain their sampled header; queued transmitters wait for bus idle.
        active = {};
        busy = false;
    } else {
        active = contenders.front();
    }
    updateReceiveContexts();
}

} // namespace canlab
