#pragma once

#include "CanPayload.h"
#include "SimulationName.h"
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>

namespace canlab {

inline constexpr unsigned MaxNodeCommands = 128;

struct NodeCommand {
    std::int64_t timeNs = 0;
    std::string uid;
    std::string action;
    std::string target;
    CanFrame frame;
    bool dominant = false;
    int durationBits = 0;
};

// No strategy or executable code crosses this boundary: only timed inputs.
inline NodeCommand parseNodeCommand(std::istringstream& fields, std::int64_t nowNs,
                                    std::int64_t targetNs) {
    NodeCommand command;
    std::string extra;
    if (!(fields >> command.timeNs >> command.uid >> command.action) || command.timeNs < nowNs ||
        command.timeNs > targetNs || !simulationToken(command.uid))
        throw std::invalid_argument("invalid node command time or UID");

    if (command.action == "SEND") {
        long id;
        std::string hex;
        if (!(fields >> id >> hex) || id < 0 || id > 0x7ff)
            throw std::invalid_argument("invalid node frame");
        command.frame = parseHexFrame(id, hex == "-" ? "" : hex);
    } else if (command.action == "DRIVE" || command.action == "LOCAL_SAMPLE") {
        unsigned dominant;
        if (command.action == "LOCAL_SAMPLE" &&
            (!(fields >> command.target) || !simulationToken(command.target)))
            throw std::invalid_argument("invalid local observation target");
        if (!(fields >> dominant) || dominant > 1)
            throw std::invalid_argument("invalid dominant/recessive value");
        command.dominant = dominant != 0;
        if (command.action == "DRIVE" &&
            (!(fields >> command.durationBits) || command.durationBits <= 0 ||
             command.durationBits > 65536))
            throw std::invalid_argument("invalid whole-bit interval");
    } else if (command.action != "RESET") {
        throw std::invalid_argument("unknown node action");
    }
    if (fields >> extra)
        throw std::invalid_argument("trailing node command fields");
    return command;
}

} // namespace canlab
