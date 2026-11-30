#pragma once

namespace canlab {

// Explicit experiment policies, separate from error detection/confinement.
enum class BusOffReset { Disabled, Manual };

struct ControllerPolicy {
    bool automaticRetry = true;
    bool acknowledge = true;
    BusOffReset busOffReset = BusOffReset::Disabled;
};

} // namespace canlab
