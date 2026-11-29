#pragma once

#include "SimulationName.h"
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>

namespace canlab {

// Independent ideal digital drivers. Recessive means release; no source can
// override another source's dominant drive. Time and intervals are whole bits.

class DigitalInput {
public:
    struct Interval {
        bool dominant;
        std::int64_t untilNs;
    };

    void add(const std::string& source, bool dominant, std::int64_t nowNs, std::int64_t bitNs,
             unsigned bits, unsigned maxSources, unsigned maxBits) {
        if (!simulationToken(source) || sources_.count(source) || sources_.size() >= maxSources ||
            !bits || bits > maxBits || bitNs <= 0 || nowNs < 0 ||
            bits > static_cast<std::uint64_t>((INT64_MAX - nowNs) / bitNs))
            throw std::invalid_argument("invalid, duplicate or oversized digital interval");
        sources_.emplace(source, Interval{dominant, nowNs + bitNs * bits});
    }

    void expire(std::int64_t nowNs) {
        for (auto it = sources_.begin(); it != sources_.end();)
            if (it->second.untilNs <= nowNs)
                it = sources_.erase(it);
            else
                ++it;
    }

    bool active() const { return !sources_.empty(); }
    bool dominant() const {
        for (const auto& source : sources_)
            if (source.second.dominant)
                return true;
        return false;
    }

private:
    std::map<std::string, Interval> sources_;
};

} // namespace canlab
