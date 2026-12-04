#pragma once

#include "CanPayload.h"
#include "ExternalControl.h"
#include "SimulationName.h"
#include <cstdint>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace canlab {

struct ScheduledFrame {
    std::int64_t releaseNs = 0;
    std::string ecu;
    std::string uid;
    CanFrame frame;
};

struct WindowRequest {
    bool precise = false;
    bool external = false;
    std::int64_t targetNs = 0;
    std::vector<ScheduledFrame> frames;
    std::vector<NodeCommand> commands;
};

// Parse frame releases and optional external-node commands for one window.
// The supported protocol variants use the STEP, STEP2 and STEP3 wire tokens.
inline WindowRequest parseWindow(const std::string& text, std::int64_t nowNs) {
    WindowRequest result;
    std::istringstream input(text);
    std::string line, command, extra;
    std::getline(input, line);
    std::istringstream header(line);
    if (!(header >> command >> result.targetNs) || (header >> extra) ||
        (command != "STEP" && command != "STEP2" && command != "STEP3") || result.targetNs <= nowNs)
        throw std::invalid_argument("invalid window header");
    result.precise = command != "STEP";
    result.external = command == "STEP3";
    std::set<std::string> commandIds;

    while (std::getline(input, line)) {
        if (line.empty())
            continue;
        ScheduledFrame frame;
        frame.releaseNs = nowNs;
        std::istringstream fields(line);
        std::string hex;
        long id;
        if (result.precise) {
            if (!(fields >> command))
                throw std::invalid_argument("expected FRAME or NODE");
            if (result.external && command == "NODE") {
                auto action = parseNodeCommand(fields, nowNs, result.targetNs);
                if (result.commands.size() >= MaxNodeCommands ||
                    !commandIds.insert(action.uid).second)
                    throw std::invalid_argument("duplicate or excessive node commands");
                result.commands.push_back(std::move(action));
                continue;
            }
            if (command != "FRAME" || !(fields >> frame.releaseNs))
                throw std::invalid_argument("expected timestamped FRAME");
        }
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
