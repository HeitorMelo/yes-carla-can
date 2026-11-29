#pragma once

#include <algorithm>
#include <cctype>
#include <string>

namespace canlab {

// Identifiers shared by configuration, protocol tokens and JSON provenance.
inline bool simulationToken(const std::string& value) {
    return !value.empty() && value.size() <= 128 &&
           std::all_of(value.begin(), value.end(), [](unsigned char c) {
               return std::isalnum(c) || c == '_' || c == '-' || c == '.' || c == ':';
           });
}

} // namespace canlab
