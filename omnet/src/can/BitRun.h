#pragma once

namespace canlab {

// Consecutive logical bits in a stuffed region. Callers choose when stuffing
// applies and keep their own field/CRC progress. A stuff bit starts a new run.
class BitRun {
public:
    bool stuffDue() const { return length_ == 5; }
    bool previous() const { return previous_; }

    void observe(bool logicalOne) {
        length_ = length_ && logicalOne == previous_ ? length_ + 1 : 1;
        previous_ = logicalOne;
    }

    bool acceptStuff(bool logicalOne) {
        if (logicalOne == previous_)
            return false;

        observe(logicalOne);
        return true;
    }

private:
    bool previous_ = false;
    unsigned length_ = 0;
};

} // namespace canlab
