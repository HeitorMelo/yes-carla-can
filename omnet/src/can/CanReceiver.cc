#include "CanFormat.h"

#include <cstddef>
#include <vector>

namespace canlab {

ReceiveSampleResult CanReceiver::result(ReceiveEvent event, DecodeStatus status,
                                        std::size_t wireIndex, std::int64_t timeNs) const {
    ReceiveSampleResult value;
    value.event = event;
    value.status = status;
    value.wireBitIndex = wireIndex;
    value.timeNs = timeNs;

    if (logicalBits_.size() >= format::HeaderBits) {
        const unsigned dlc = format::dataLength(logicalBits_);
        const std::size_t frameLength = format::HeaderBits + dlc * 8;
        if (dlc <= 8 && logicalBits_.size() >= frameLength) {
            value.frame = format::decodeFrame(logicalBits_);
        }
    }

    return value;
}

ReceiveSampleResult CanReceiver::fail(DecodeStatus status, std::size_t wireIndex,
                                      std::int64_t timeNs) {
    phase_ = Phase::Failed;
    return result(ReceiveEvent::ErrorDetected, status, wireIndex, timeNs);
}

ReceiveSampleResult CanReceiver::finishRaw(std::size_t wireIndex, std::int64_t timeNs) {
    // Suppress ACK now; signal a CRC mismatch after the ACK delimiter.
    crcError_ = !format::crcMatches(logicalBits_, protectedLength_);

    phase_ = Phase::CRC_Delimiter;
    return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);
}

ReceiveSampleResult CanReceiver::sample(bool busDominant, std::int64_t timeNs) {
    if (phase_ == Phase::Failed) {
        return result(ReceiveEvent::None, DecodeStatus::NeedMore, frameWireIndex_, timeNs);
    }

    if (phase_ == Phase::Complete) {
        if (!busDominant) {
            return result(ReceiveEvent::None, DecodeStatus::NeedMore, frameWireIndex_, timeNs);
        }

        reset(); // A new dominant bit after EOF/intermission starts the next frame.
    }

    if (phase_ == Phase::Idle) {
        if (!busDominant) {
            return result(ReceiveEvent::None, DecodeStatus::NeedMore, 0, timeNs);
        }

        logicalBits_.push_back(false); // dominant SOF
        frameWireIndex_ = 1;
        bitRun_.observe(false);
        phase_ = Phase::RawFrame;
        return result(ReceiveEvent::StartOfFrame, DecodeStatus::NeedMore, 0, timeNs);
    }

    const std::size_t wireIndex = frameWireIndex_++;
    const bool logicalOne = !busDominant;

    switch (phase_) {
    case Phase::RawFrame: {
        if (bitRun_.stuffDue()) {
            if (!bitRun_.acceptStuff(logicalOne)) {
                return fail(DecodeStatus::StuffError, wireIndex, timeNs);
            }

            if (logicalBits_.size() == expectedCrcBits_) {
                return finishRaw(wireIndex, timeNs);
            }

            return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);
        }

        logicalBits_.push_back(logicalOne);
        bitRun_.observe(logicalOne);
        if (format::invalidFixedBit(logicalBits_.size() - 1, logicalOne))
            return fail(DecodeStatus::FormError, wireIndex, timeNs);

        if (logicalBits_.size() == format::HeaderBits) {
            const unsigned dlc = format::dataLength(logicalBits_);
            if (dlc > 8) {
                return fail(DecodeStatus::FormError, wireIndex, timeNs);
            }

            protectedLength_ = format::HeaderBits + dlc * 8;
            expectedCrcBits_ = protectedLength_ + format::CrcBits;
        }

        if (logicalBits_.size() == expectedCrcBits_ && !bitRun_.stuffDue()) {
            return finishRaw(wireIndex, timeNs);
        }

        return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);
    }

    case Phase::CRC_Delimiter:
        if (!logicalOne) {
            return fail(DecodeStatus::FormError, wireIndex, timeNs);
        }

        ackEligible_ = !crcError_;
        phase_ = Phase::ACK;
        return result(ackEligible_ ? ReceiveEvent::AckEligible : ReceiveEvent::None,
                      ackEligible_ ? DecodeStatus::Valid : DecodeStatus::NeedMore, wireIndex,
                      timeNs);

    case Phase::ACK:
        // The ACK slot is shared. No ACK from another node is not a receive error.
        phase_ = Phase::ACK_Delimiter;

        return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);

    case Phase::ACK_Delimiter:
        if (!logicalOne) {
            return fail(DecodeStatus::FormError, wireIndex, timeNs);
        }
        if (crcError_) {
            return fail(DecodeStatus::CRCError, wireIndex, timeNs);
        }

        phase_ = Phase::EOF_Field;
        eofBitsRemaining_ = 7;

        return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);

    case Phase::EOF_Field:
        if (!logicalOne) {
            return fail(DecodeStatus::FormError, wireIndex, timeNs);
        }

        if (--eofBitsRemaining_ == 1) {
            phase_ = Phase::EOF_Last;
            return result(ReceiveEvent::FrameComplete, DecodeStatus::Valid, wireIndex, timeNs);
        }

        return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);

    case Phase::EOF_Last:
        // Acceptance is already final. The seventh EOF bit is don't-care for
        // receivers; transmitters check that bit independently.
        phase_ = Phase::Intermission;
        eofBitsRemaining_ = 3;
        return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);

    case Phase::Intermission:
        if (busDominant) {
            if (eofBitsRemaining_ > 1)
                return result(ReceiveEvent::Overload, DecodeStatus::Valid, wireIndex, timeNs);

            reset();
            sample(true, timeNs); // the third intermission bit is the new SOF
            return result(ReceiveEvent::StartOfFrame, DecodeStatus::NeedMore, 0, timeNs);
        }
        if (--eofBitsRemaining_ == 0)
            phase_ = Phase::Complete;
        return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);

    case Phase::Idle:
    case Phase::Complete:
    case Phase::Failed:
        break;
    }

    return result(ReceiveEvent::None, DecodeStatus::NeedMore, wireIndex, timeNs);
}

void CanReceiver::reset() {
    phase_ = Phase::Idle;
    logicalBits_.clear();
    frameWireIndex_ = 0;
    protectedLength_ = format::HeaderBits;
    expectedCrcBits_ = format::HeaderBits + format::CrcBits;

    bitRun_ = BitRun{};
    eofBitsRemaining_ = 0;
    ackEligible_ = false;
    crcError_ = false;
}

} // namespace canlab
