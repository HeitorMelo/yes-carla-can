#pragma once

namespace canlab {

enum class RecoveryEvent {
    None,
    FlagBitError,
    DelimiterError,
    DominantRun,
    Overload,
    StartOfFrame
};

struct RecoveryObservation {
    RecoveryEvent event = RecoveryEvent::None;
    bool complete = false;
    bool dominantAfterFlag = false;
    bool dominantDuringPassiveFlag = false;
};

// One node's whole-bit flag, delimiter and intermission. New signaling starts
// only when the caller commits an observation, after all nodes have sampled.
class CanErrorRecovery {
public:
    bool active() const { return phase_ != Phase::Ready; }
    bool overload() const { return overload_; }
    bool drivesDominant() const { return phase_ == Phase::Flag && activeFlag_; }

    void start(bool activeFlag, bool overload = false) {
        activeFlag_ = activeFlag;
        overload_ = overload;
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
            if (activeFlag_ && !dominant) {
                result.event = RecoveryEvent::FlagBitError;
                break;
            }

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
            result.dominantAfterFlag = !overload_ && firstAfterFlag_ && dominant;
            firstAfterFlag_ = false;

            if (count_ == 0 && dominant) {
                // Six flag bits plus eight waiting bits give the active 14-bit
                // threshold. Passive flags count eight following dominant bits.
                if (++waitingDominant_ == 8) {
                    result.event = RecoveryEvent::DominantRun;
                    waitingDominant_ = 0;
                }
                break;
            }

            if (dominant) {
                result.event =
                    count_ == 7 ? RecoveryEvent::Overload : RecoveryEvent::DelimiterError;
                break;
            }

            waitingDominant_ = 0;
            if (++count_ == 8) {
                phase_ = Phase::Intermission;
                count_ = 0;
            }
            break;

        case Phase::Intermission:
            if (dominant) {
                result.event = count_ < 2 ? RecoveryEvent::Overload : RecoveryEvent::StartOfFrame;
            } else if (++count_ == 3) {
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
    bool overload_ = false;
    bool previousDominant_ = false;
    bool firstAfterFlag_ = false;
    unsigned count_ = 0;
    unsigned waitingDominant_ = 0;
};

} // namespace canlab
