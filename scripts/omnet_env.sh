#!/usr/bin/env bash
# Shared runtime setup. Source this file from the build/run entry points.
# Upstream setenv reads optional variables, so callers must not enable nounset.
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
omnet_dir="${OMNETPP_ROOT:-${project_root}/.tools/omnetpp-6.0.2}"

activate_omnet() {
    if [[ ! -f "${omnet_dir}/setenv" ]]; then
        echo "OMNeT++ is missing at ${omnet_dir}; run ./scripts/install_omnet.sh first." >&2
        return 1
    fi
    source "${omnet_dir}/setenv" -q
}
