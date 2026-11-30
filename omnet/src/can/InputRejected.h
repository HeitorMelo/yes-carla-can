#pragma once

#include <stdexcept>
#include <string>

namespace canlab {

// Expected input-admission failure, distinct from a simulator/runtime error.
class InputRejected : public std::invalid_argument {
public:
    const std::string reason;
    InputRejected(const char* code, const std::string& detail)
        : std::invalid_argument(detail), reason(code) {}
};

} // namespace canlab
