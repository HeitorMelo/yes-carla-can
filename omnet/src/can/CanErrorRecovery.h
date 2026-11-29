#pragma once

#include <stdexcept>

namespace canlab {

struct RecoveryObservation {
    bool complete = false;
    bool dominantAfterFlag = false;
    bool dominantDuringPassiveFlag = false;
};

// Whole-bit error signaling and recovery for one controller. start() takes
// effect on the bit AFTER detection. No shared bus state lives in this class.
class CanErrorRecovery {
public:
    bool active() const { return phase_ != Phase::Ready; }
    bool drivesDominant() const { return phase_ == Phase::Flag && activeFlag_; }

    void start(bool activeFlag) {
        activeFlag_ = activeFlag;
        phase_ = Phase::Flag;
        count_ = 0;
        waitingDominant_ = 0;
        firstAfterFlag_ = false;
    }

    RecoveryObservation sample(bool dominant) {
        RecoveryObservation result;

        switch (phase_) {
        case Phase::Ready:
            break;

        case Phase::Flag:
            if (activeFlag_ && !dominant)
                throw std::runtime_error("unsupported recessive sample during active error flag");

            result.dominantDuringPassiveFlag = !activeFlag_ && dominant;

            if (activeFlag_ || count_ == 0 || dominant == previousDominant_)
                ++count_;
            else
                count_ = 1;
            previousDominant_ = dominant;

            if (count_ == 6) {
                phase_ = Phase::Delimiter;
                count_ = 0;
                firstAfterFlag_ = true;
            }
            break;

        case Phase::Delimiter:
            result.dominantAfterFlag = firstAfterFlag_ && dominant;
            firstAfterFlag_ = false;

            if (count_ == 0 && dominant) {
                if (++waitingDominant_ > 7)
                    throw std::runtime_error("unsupported extended dominant error flag overlap");
                break;
            }

            if (dominant)
                throw std::runtime_error("unsupported dominant bit in error delimiter");

            if (++count_ == 8) {
                phase_ = Phase::Intermission;
                count_ = 0;
            }
            break;

        case Phase::Intermission:
            if (dominant)
                throw std::runtime_error("unsupported dominant bit during error intermission");

            if (++count_ == 3) {
                phase_ = Phase::Ready;
                result.complete = true;
            }
            break;
        }

        return result;
    }

private:
    enum class Phase { Ready, Flag, Delimiter, Intermission };

    Phase phase_ = Phase::Ready;
    bool activeFlag_ = false;
    bool previousDominant_ = false;
    bool firstAfterFlag_ = false;
    unsigned count_ = 0;
    unsigned waitingDominant_ = 0;
};

} // namespace canlab
