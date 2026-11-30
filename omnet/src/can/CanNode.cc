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
    return policy_.acknowledge && activity_ == NodeActivity::Receiving &&
           controller_.mayAcknowledge() && receiver_.ackEligible();
}

bool CanNode::resetBusOff() {
    if (policy_.busOffReset != BusOffReset::Manual ||
        controller_.state() != ControllerState::BusOff)
        return false;

    const auto policy = policy_;
    *this = CanNode();
    policy_ = policy;
    return true;
}

bool CanNode::canOverrideSample() const {
    return controller_.mayAcknowledge() && !hasSampleOverride_;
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

NodeObservation CanNode::sample(bool dominant, std::int64_t timeNs, bool ackEnabled) {
    NodeObservation result;
    result.timeNs = timeNs;
    result.intendedDominant = drivesDominant(ackEnabled);
    result.activity = activity_;
    result.observedDominant = dominant;
    if (!controller_.mayAcknowledge())
        return result;

    const bool observed = hasSampleOverride_ ? sampleOverride_ : dominant;
    hasSampleOverride_ = false;
    result.observedDominant = observed;
    if (recovering()) {
        result.recovering = true;
        result.recovery = recovery_.sample(observed);
        return result;
    }

    if (activity_ == NodeActivity::Idle) {
        if (!observed)
            return result;
        beginFrame();
    }

    const auto received = receiver_.sample(observed, timeNs);

    if (hasTransmitBit()) {
        const auto& bit = transmitBit();
        // Intermission is interpreted locally as overload or a new SOF,
        // rather than retracting a completed transmission as a bit error.
        if (bit.field != Field::Intermission)
            result.transmitted = controller_.observeTransmitBit(bit, observed);
        result.transmitBitIndex = transmitCursor_;
        result.transmitField = bit.field;
        result.transmitComplete = bit.field == Field::EOF_Field && bit.logical_bit_index == 6 &&
                                  result.transmitted == TxObservation::Match && !receiver_.failed();
        ++transmitCursor_;
    }
    if (!transmitting() || received.event == ReceiveEvent::Overload ||
        (received.event == ReceiveEvent::StartOfFrame &&
         result.transmitField == Field::Intermission))
        result.received = received;

    return result;
}

void CanNode::commitTransmit(const NodeObservation& sample) {
    if (sample.transmitComplete) {
        controller_.successfulTransmit();
        transmitSucceeded_ = true;
    }
}

void CanNode::commitReceive(const NodeObservation& sample) {
    if (sample.received.event == ReceiveEvent::FrameComplete)
        controller_.successfulReceive();
    else if (sample.received.event == ReceiveEvent::StartOfFrame)
        activity_ = NodeActivity::Receiving;
}

} // namespace canlab
