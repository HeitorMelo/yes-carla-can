#pragma once

#include "BitRun.h"
#include <cstdint>

namespace canlab {

// Passive SOF/header destuffer. Input consists only of resolved bus samples;
// idle() is called after an error sequence or the completed intermission.
class WireObserver {
public:
    void idle() { *this = WireObserver{}; }

    void sample(bool dominant) {
        const bool bit = !dominant;

        if (!started_) {
            if (!dominant)
                return;

            started_ = true;
            logicalCount_ = 1; // SOF
            bitRun_.observe(false);
            return;
        }

        if (invalid_)
            return;

        if (bitRun_.stuffDue()) {
            if (!bitRun_.acceptStuff(bit)) {
                invalid_ = true;
                return;
            }
            return;
        }

        if (logicalCount_ >= 1 && logicalCount_ <= 11) {
            id_ = static_cast<std::uint16_t>((id_ << 1) | bit);
        }

        if (logicalCount_ >= 12 && logicalCount_ <= 13 && bit) {
            invalid_ = true; // unsupported RTR and IDE; either r0 value is accepted
        }

        if (logicalCount_ >= 15 && logicalCount_ <= 18) {
            dlc_ = (dlc_ << 1) | static_cast<unsigned>(bit);
        }

        ++logicalCount_;

        bitRun_.observe(bit);
    }

    bool nextDataBitIs(std::uint16_t id, int logicalIndex) const {
        return started_ && !invalid_ && !bitRun_.stuffDue() && logicalCount_ >= 19 && dlc_ <= 8 &&
               logicalIndex >= 19 && static_cast<unsigned>(logicalIndex) < 19 + dlc_ * 8 &&
               id_ == id && logicalCount_ == static_cast<unsigned>(logicalIndex);
    }

private:
    bool started_ = false;
    bool invalid_ = false;
    BitRun bitRun_;
    unsigned logicalCount_ = 0;
    unsigned dlc_ = 0;
    std::uint16_t id_ = 0;
};

} // namespace canlab
