#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/lib/common.sh"
if [[ ${1:-} == --help && $# == 1 ]]; then printf '%s\n' 'Usage: build_real.sh' 'Build common interfaces and tests only; hardware driver is not implemented.'; exit 0; fi
[[ $# == 0 ]] || { fail 'Unknown arguments'; exit 1; }
cd "$PROJECT_ROOT"
cmake --preset real -S "$PROJECT_ROOT"
cmake --build --preset real --parallel
