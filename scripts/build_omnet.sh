#!/usr/bin/env bash
set -eo pipefail

source "$(dirname "${BASH_SOURCE[0]}")/omnet_env.sh"
if [[ ! -f "${omnet_dir}/Makefile.inc" ]]; then
    echo "OMNeT++ is not configured at ${omnet_dir}; run ./scripts/install_omnet.sh first." >&2
    exit 1
fi
activate_omnet
cd "${project_root}/omnet/src"
opp_makemake -f --deep -u Cmdenv -o canlab -lzmq
make -j"${OMNET_BUILD_JOBS:-$(nproc)}" MODE=release
echo "Built ${project_root}/omnet/src/canlab"
