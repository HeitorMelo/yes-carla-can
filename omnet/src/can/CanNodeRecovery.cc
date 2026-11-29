#include "CanNode.h"

#include <stdexcept>

namespace canlab {

bool CanNode::beginError(ErrorKind kind, bool transmitter, TransmitErrorContext context) {
    if (hasError())
        throw std::logic_error("CAN node detected another error during its recovery");

    const bool activeFlag = controller_.emitsActiveErrorFlag();
    failedAsTransmitter_ = transmitter;
    recoveryReservesBus_ = transmitter || activeFlag;
    deferredAck_ = transmitter && kind == ErrorKind::Ack &&
                   controller_.state() == ControllerState::ErrorPassive;

    if (transmitter)
        controller_.transmitError(kind, context);
    else
        controller_.receiveError(kind);

    hasSampleOverride_ = false;
    if (!controller_.mayAcknowledge()) {
        activity_ = NodeActivity::Detached;
    } else {
        recovery_.start(activeFlag);
        activity_ = NodeActivity::Recovering;
    }

    return activeFlag;
}

void CanNode::beginOverload() {
    if (!controller_.mayAcknowledge())
        return;

    // An overload flag is always dominant, including on an error-passive node.
    failedAsTransmitter_ = transmitting();
    recoveryReservesBus_ = true;
    deferredAck_ = false;
    recovery_.start(true, true);
    activity_ = NodeActivity::Recovering;
}

NodeRecoveryObservation CanNode::commitRecovery(const NodeObservation& sample) {
    NodeRecoveryObservation result;
    if (!sample.recovering)
        return result;

    const auto& observed = sample.recovery;
    result.event = observed.event;
    result.tecBefore = controller_.tec();
    result.recBefore = controller_.rec();
    result.ackCounterChanged = deferredAck_ && observed.dominantDuringPassiveFlag;
    result.receiveCounterChanged = !failedAsTransmitter_ && observed.dominantAfterFlag;

    if (result.ackCounterChanged) {
        controller_.transmitError(ErrorKind::Ack, TransmitErrorContext{true, false});
        deferredAck_ = false;
    }
    if (result.receiveCounterChanged)
        controller_.receiveError(ErrorKind::Bit, ReceiveErrorContext{false, true});

    const bool activeFlag = controller_.emitsActiveErrorFlag();
    switch (observed.event) {
    case RecoveryEvent::FlagBitError:
    case RecoveryEvent::DominantRun:
        controller_.signalingError(failedAsTransmitter_);
        break;
    case RecoveryEvent::DelimiterError:
        if (failedAsTransmitter_)
            controller_.transmitError(ErrorKind::Form);
        else
            controller_.receiveError(ErrorKind::Form);
        break;
    case RecoveryEvent::Overload:
        recoveryReservesBus_ = true;
        recovery_.start(true, true);
        break;
    case RecoveryEvent::StartOfFrame:
        receiver_.reset();
        receiver_.sample(true, sample.timeNs); // retain the observed SOF for the next sample
        deferredAck_ = false;
        activity_ = NodeActivity::Receiving;
        result.complete = true;
        return result;
    case RecoveryEvent::None:
        break;
    }

    result.busOff = !controller_.mayAcknowledge();
    if (result.busOff) {
        activity_ = NodeActivity::Detached;
        return result;
    }

    if (observed.event == RecoveryEvent::FlagBitError ||
        observed.event == RecoveryEvent::DelimiterError) {
        recovery_.start(activeFlag);
        recoveryReservesBus_ |= activeFlag;
        deferredAck_ = false;
        result.flagStarted = true;
    }

    result.complete = observed.complete;
    if (result.complete) {
        receiver_.reset();
        deferredAck_ = false;
        result.suspendBits = failedAsTransmitter_ ? controller_.suspendTransmissionBits() : 0;
        activity_ = NodeActivity::Idle;
    }

    return result;
}

} // namespace canlab
