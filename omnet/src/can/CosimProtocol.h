#pragma once

#include "CanPayload.h"
#include "SimulationName.h"
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

namespace canlab {

struct ScheduledFrame {
    std::int64_t releaseNs = 0;
    std::string ecu;
    std::string uid;
    CanFrame frame;
};

struct StepRequest {
    bool precise = false;
    std::int64_t targetNs = 0;
    std::vector<ScheduledFrame> frames;
};

// STEP is retained for old clients. STEP2 specifies exact releases and returns
// acceptance timestamps, endpoint, source provenance, UID and attempt.
inline StepRequest parseStep(const std::string& text, std::int64_t nowNs) {
    StepRequest result;
    std::istringstream input(text);
    std::string line, command, extra;
    std::getline(input, line);
    std::istringstream header(line);
    if (!(header >> command >> result.targetNs) || (header >> extra) ||
        (command != "STEP" && command != "STEP2") || result.targetNs <= nowNs)
        throw std::invalid_argument("invalid step header");
    result.precise = command == "STEP2";

    while (std::getline(input, line)) {
        if (line.empty())
            continue;
        ScheduledFrame frame;
        frame.releaseNs = nowNs;
        std::istringstream fields(line);
        std::string hex;
        long id;
        if (result.precise && (!(fields >> command >> frame.releaseNs) || command != "FRAME"))
            throw std::invalid_argument("expected timestamped FRAME");
        if (!(fields >> frame.ecu >> id >> hex) || id < 0 || id > 0x7ff ||
            (result.precise && !(fields >> frame.uid)) || (fields >> extra) ||
            frame.releaseNs < nowNs || frame.releaseNs > result.targetNs ||
            !simulationToken(frame.ecu) || (result.precise && !simulationToken(frame.uid)) ||
            result.frames.size() >= 4096)
            throw std::invalid_argument("invalid scheduled frame");
        frame.frame = parseHexFrame(id, hex == "-" ? "" : hex);
        result.frames.push_back(frame);
    }
    return result;
}

} // namespace canlab
