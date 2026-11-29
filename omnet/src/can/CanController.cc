#include "CanController.h"

#include <algorithm>

namespace canlab {

ControllerState CanController::state() const {
    if (tec_ > 255)
        return ControllerState::BusOff;

    if (tec_ > 127 || rec_ > 127)
        return ControllerState::ErrorPassive;

    return ControllerState::ErrorActive;
}

TxObservation CanController::observeTransmitBit(const Bit& transmitted,
                                                bool observedDominant) const {
    // ACK is decided by this transmitter's sample, including the absence of
    // a dominant bit. Matching its own recessive ACK drive is an ACK error.
    if (transmitted.field == Field::ACK)
        return observedDominant ? TxObservation::Match : TxObservation::AckError;

    if (transmitted.dominant == observedDominant)
        return TxObservation::Match;

    if (!transmitted.dominant && transmitted.field == Field::Arbitration)
        return transmitted.stuffed ? TxObservation::StuffError : TxObservation::ArbitrationLost;

    return TxObservation::BitError;
}

void CanController::transmitError(ErrorKind kind, TransmitErrorContext context) {
    if (state() == ControllerState::BusOff)
        return;

    if (kind == ErrorKind::Stuff && context.arbitrationStuffException)
        return;

    // Bosch exception: an error-passive transmitter does not increase TEC for
    // an ACK error only when its passive error flag remains recessive.
    if (kind == ErrorKind::Ack && state() == ControllerState::ErrorPassive &&
        !context.dominantDuringPassiveErrorFlag)
        return;

    tec_ = std::min(256u, tec_ + 8u);
}

void CanController::receiveError(ErrorKind kind, ReceiveErrorContext context) {
    if (state() == ControllerState::BusOff)
        return;

    const bool flagError = context.dominantFirstBitAfterErrorFlag ||
                           (context.bitErrorDuringActiveErrorFlag && kind == ErrorKind::Bit);
    rec_ = std::min(255u, rec_ + (flagError ? 8u : 1u));
}

void CanController::signalingError(bool transmitter) {
    if (transmitter)
        transmitError(ErrorKind::Bit);
    else
        receiveError(ErrorKind::Bit, ReceiveErrorContext{true, false});
}

void CanController::successfulTransmit() {
    if (state() == ControllerState::BusOff)
        return;

    if (tec_ > 0)
        --tec_;
}

void CanController::successfulReceive() {
    if (state() == ControllerState::BusOff)
        return;

    if (rec_ > 127)
        rec_ = 119;
    else if (rec_ > 0)
        --rec_;
}

} // namespace canlab
