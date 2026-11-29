#!/usr/bin/env bash
set -eo pipefail

source "$(dirname "${BASH_SOURCE[0]}")/omnet_env.sh"
activate_omnet
cd "$project_root"
exec ./omnet/src/canlab -u Cmdenv -n omnet/ned -f omnet/simulations/cosim.ini "$@"
