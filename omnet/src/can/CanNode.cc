#include "CanNode.h"

#include <stdexcept>

namespace canlab {

bool CanNode::drivesDominant(bool ackEnabled) const {
    if (!controller_.mayAcknowledge())
        return false;

    if (recovering())
        return recovery_.drivesDominant();

    if (transmitting())
        return hasTransmitBit() && transmitBit().dominant;

    return ackEnabled && canAcknowledge() && receiver_.atAckSlot();
}

bool CanNode::reservesBus() const {
    if (!controller_.mayAcknowledge())
        return false;

    if (transmitting())
        return hasTransmitBit();

    if (recovering())
        return recoveryReservesBus_;

    return activity_ == NodeActivity::Receiving && !receiver_.complete();
}

bool CanNode::canAcknowledge() const {
    return activity_ == NodeActivity::Receiving && controller_.mayAcknowledge() &&
           receiver_.ackEligible();
}

bool CanNode::canOverrideSample() const {
    return (transmitting() || activity_ == NodeActivity::Receiving) &&
           controller_.mayAcknowledge() && !receiver_.complete() && !hasSampleOverride_;
}

void CanNode::beginFrame() {
    if (recovering())
        return;

    receiver_.reset();
    hasSampleOverride_ = false;
    activity_ = controller_.mayAcknowledge() ? NodeActivity::Receiving : NodeActivity::Idle;
}

void CanNode::startTransmit(const CanFrame& frame) {
    if (activity_ != NodeActivity::Receiving || !controller_.mayTransmit())
        throw std::logic_error("CAN node cannot start transmission in its current activity");

    transmitWire_ = CanCodec::serialize(frame);
    transmitCursor_ = 0;
    transmitSucceeded_ = false;
    activity_ = NodeActivity::Transmitting;
}

void CanNode::loseArbitration() {
    // Keep the decoder's already observed header when switching to reception.
    if (transmitting())
        activity_ = NodeActivity::Receiving;
}

void CanNode::endFrame() {
    if (!hasError())
        activity_ = NodeActivity::Idle;
}

const Bit& CanNode::transmitBit() const {
    if (!hasTransmitBit())
        throw std::logic_error("CAN node has no pending transmit bit");

    return transmitWire_.bits[transmitCursor_];
}

void CanNode::overrideNextSample(bool dominant) {
    if (!canOverrideSample())
        throw std::logic_error("CAN node cannot override its next sample");

    hasSampleOverride_ = true;
    sampleOverride_ = dominant;
}

NodeObservation CanNode::sample(bool dominant, std::int64_t timeNs) {
    NodeObservation result;
    if (!controller_.mayAcknowledge())
        return result;

    if (recovering()) {
        result.recovering = true;
        result.recovery = recovery_.sample(dominant);
        return result;
    }

    if (hasError() || activity_ == NodeActivity::Idle)
        return result;

    const bool observed = hasSampleOverride_ ? sampleOverride_ : dominant;
    hasSampleOverride_ = false;
    const auto received = receiver_.sample(observed, timeNs);

    if (transmitting()) {
        const auto& bit = transmitBit();
        result.transmitted = controller_.observeTransmitBit(bit, observed);
        result.transmitBitIndex = transmitCursor_;
        result.transmitField = bit.field;
        result.transmitComplete = received.event == ReceiveEvent::FrameComplete &&
                                  result.transmitted == TxObservation::Match;
        ++transmitCursor_;
    } else {
        result.received = received;
    }

    return result;
}

void CanNode::commitTransmit(const NodeObservation& sample) {
    if (sample.transmitComplete) {
        controller_.successfulTransmit();
        transmitSucceeded_ = true;
    }
}

bool CanNode::beginError(ErrorKind kind, bool transmitter) {
    if (hasError())
        throw std::logic_error("CAN node detected another error during its recovery");

    const bool activeFlag = controller_.emitsActiveErrorFlag();
    failedAsTransmitter_ = transmitter;
    recoveryReservesBus_ = transmitter || activeFlag;
    deferredAck_ = transmitter && kind == ErrorKind::Ack &&
                   controller_.state() == ControllerState::ErrorPassive;

    if (transmitter)
        controller_.transmitError(kind);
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

NodeRecoveryObservation CanNode::commitRecovery(const NodeObservation& sample) {
    NodeRecoveryObservation result;
    if (!sample.recovering)
        return result;

    const auto& observed = sample.recovery;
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

    result.complete = observed.complete;
    if (result.complete) {
        receiver_.reset();
        deferredAck_ = false;
        result.suspendBits = failedAsTransmitter_ ? controller_.suspendTransmissionBits() : 0;
        activity_ = NodeActivity::Detached;
    }

    return result;
}

} // namespace canlab
