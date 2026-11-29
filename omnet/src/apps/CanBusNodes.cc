#include "CanBusModule.h"
#include "CanMessages.h"

#include <algorithm>
#include <string>

using namespace omnetpp;

namespace canlab {

CanController& CanBusModule::controller(const std::string& ecu) {
    return nodes.at(ecu).can.controller();
}

bool CanBusModule::busReserved() const {
    return std::any_of(nodeNames.begin(), nodeNames.end(),
                       [&](const std::string& ecu) { return nodes.at(ecu).can.reservesBus(); });
}

CanBusModule::PendingFrame CanBusModule::currentSource() const {
    PendingFrame source;
    unsigned count = 0;
    for (const auto& contender : contenders) {
        const auto& node = nodes.at(contender.ecu).can;
        if (node.transmitting() && !node.transmitSucceeded()) {
            source = contender;
            ++count;
        }
    }
    return count == 1 ? source : PendingFrame{};
}

void CanBusModule::updateReceiveContexts() {
    const auto source = currentSource();
    for (const auto& ecu : nodeNames)
        if (nodes.at(ecu).can.activity() == NodeActivity::Receiving)
            nodes.at(ecu).receiveContext = source;
}

CanBusModule::NodeSamples CanBusModule::sampleNodes(bool dominant) {
    NodeSamples samples;

    for (const auto& ecu : nodeNames) {
        try {
            samples.emplace(ecu, nodes.at(ecu).can.sample(dominant, simTime().inUnit(SIMTIME_NS),
                                                          par("ackEnabled").boolValue()));
        } catch (const std::runtime_error& error) {
            throw cRuntimeError("ECU %s: %s", ecu.c_str(), error.what());
        }
    }

    return samples;
}

std::vector<CanBusModule::ReceiverError>
CanBusModule::receiverErrors(const NodeSamples& samples) const {
    std::vector<ReceiverError> errors;

    for (const auto& ecu : nodeNames) {
        const auto& received = samples.at(ecu).received;
        if (received.event == ReceiveEvent::ErrorDetected)
            errors.push_back({ecu, received.status, received.wireBitIndex});
    }

    return errors;
}

void CanBusModule::commitReceivers(const NodeSamples& samples) {
    for (const auto& ecu : nodeNames) {
        const auto& received = samples.at(ecu).received;
        if (received.event == ReceiveEvent::Overload) {
            auto& node = nodes.at(ecu);
            node.recoveryFrame = node.receiveContext;
            if (node.can.transmitting()) {
                const auto source =
                    std::find_if(contenders.begin(), contenders.end(),
                                 [&](const PendingFrame& frame) { return frame.ecu == ecu; });
                if (source != contenders.end())
                    node.recoveryFrame = *source;
            }
            node.recoveryFrame.ecu = ecu;
            node.can.beginOverload();
            const auto& ctl = node.can.controller();
            writeTrace("overload_started", "dominant_in_intermission", -1, "Intermission",
                       ctl.tec(), ctl.rec(), &node.recoveryFrame);
        }
        if (received.event == ReceiveEvent::StartOfFrame) {
            nodes.at(ecu).can.commitReceive(samples.at(ecu));
            nodes.at(ecu).receiveContext = currentSource();
        }
        if (received.event != ReceiveEvent::FrameComplete)
            continue;

        auto& ctl = controller(ecu);
        const auto beforeTec = ctl.tec();
        const auto beforeRec = ctl.rec();
        nodes.at(ecu).can.commitReceive(samples.at(ecu));

        PendingFrame record = nodes.at(ecu).receiveContext;
        record.ecu = ecu;
        record.frame = received.frame;
        const auto bit = static_cast<int>(received.wireBitIndex);
        writeTrace("rx_accept", "incremental_frame_complete", bit, "EOF", beforeTec, beforeRec,
                   &record);
        if (ecu == "ActuatorGateway")
            writeTrace("actuator_update", "incremental_frame_complete", bit, "EOF", beforeTec,
                       beforeRec, &record);

        for (size_t gate = 0; gate < receiverNames.size(); ++gate)
            if (receiverNames[gate] == ecu)
                sendDelivery(static_cast<int>(gate), record);
    }
}

bool CanBusModule::hasRecovery() const {
    return std::any_of(nodeNames.begin(), nodeNames.end(),
                       [&](const std::string& ecu) { return nodes.at(ecu).can.recovering(); });
}

void CanBusModule::commitRecoveries(const NodeSamples& samples) {
    for (const auto& ecu : nodeNames) {
        auto& node = nodes.at(ecu);
        const auto observed = node.can.commitRecovery(samples.at(ecu));

        if (observed.ackCounterChanged)
            writeTrace("ack_counter_context", "dominant_during_passive_flag", -1, "ErrorFlag",
                       observed.tecBefore, observed.recBefore, &node.recoveryFrame);

        if (observed.receiveCounterChanged)
            writeTrace("receiver_error_context", "dominant_first_bit_after_flag", -1,
                       "ErrorDelimiter", observed.tecBefore, observed.recBefore,
                       &node.recoveryFrame);

        if (observed.event != RecoveryEvent::None) {
            const char* reason = "";
            switch (observed.event) {
            case RecoveryEvent::FlagBitError:
                reason = "flag_bit_error";
                break;
            case RecoveryEvent::DelimiterError:
                reason = "delimiter_form_error";
                break;
            case RecoveryEvent::DominantRun:
                reason = "extended_dominant_run";
                break;
            case RecoveryEvent::Overload:
                reason = "overload_started";
                break;
            case RecoveryEvent::StartOfFrame:
                reason = "sof_in_third_intermission_bit";
                break;
            case RecoveryEvent::None:
                break;
            }
            writeTrace("recovery_transition", reason, -1, "Recovery", observed.tecBefore,
                       observed.recBefore, &node.recoveryFrame);
        }
        if (observed.flagStarted) {
            const auto& ctl = node.can.controller();
            writeTrace("node_flag_started", node.can.drivesErrorFlag() ? "active" : "passive", -1,
                       "ErrorFlag", ctl.tec(), ctl.rec(), &node.recoveryFrame);
        }
        if (observed.event == RecoveryEvent::StartOfFrame)
            node.receiveContext = currentSource();
        if (observed.busOff)
            blockBusOff(ecu, -1, "Recovery", observed.tecBefore, observed.recBefore);

        if (!observed.complete)
            continue;

        if (observed.suspendBits)
            node.eligibleAt = bitStartTime + bitDuration * (1 + observed.suspendBits);

        const auto& ctl = node.can.controller();
        const char* reason = observed.event == RecoveryEvent::StartOfFrame
                                 ? "sof_in_third_intermission_bit"
                                 : "delimiter_and_intermission_complete";
        writeTrace("node_recovered", reason, -1, "Intermission", ctl.tec(), ctl.rec(),
                   &node.recoveryFrame);
    }
}

void CanBusModule::commitTransmissions(const NodeSamples& samples) {
    for (const auto& contender : contenders) {
        const auto& sample = samples.at(contender.ecu);
        if (!sample.transmitComplete)
            continue;

        auto& node = nodes.at(contender.ecu).can;
        auto& ctl = node.controller();
        const auto beforeTec = ctl.tec();
        const auto beforeRec = ctl.rec();
        node.commitTransmit(sample);

        if (ctl.state() == ControllerState::ErrorPassive)
            nodes.at(contender.ecu).eligibleAt = bitStartTime + bitDuration * 12;

        writeTrace("tx_success", "valid_frame_complete", -1, "EOF", beforeTec, beforeRec,
                   &contender);
    }
}

void CanBusModule::sendDelivery(int gateIndex, const PendingFrame& accepted) {
    auto* delivery = frameEvent("validCanDelivery", "rx_delivery", accepted.frame);
    delivery->setEcu(accepted.ecu.c_str());
    delivery->setSourceEcu(accepted.sourceEcu.c_str()); // simulator provenance only
    delivery->setReleaseTimeNs(accepted.releaseTimeNs);
    delivery->setAcceptedTimeNs(simTime().inUnit(SIMTIME_NS));
    delivery->setFrameUid(accepted.uid.c_str());
    delivery->setAttempt(static_cast<int>(accepted.attempt));
    send(delivery, "rxOut", gateIndex);
}

} // namespace canlab
