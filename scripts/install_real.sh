#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/lib/common.sh"
if [[ ${1:-} == --help && $# == 1 ]]; then printf '%s\n' 'Usage: install_real.sh' 'Install common build dependencies locally; hardware driver is not implemented.'; exit 0; fi
[[ $# == 0 ]] || { fail 'Unknown arguments'; exit 1; }
check_platform
install_system_deps
check_common_deps
install_common_deps
printf '%s\n' 'Common dependencies installed under third_party/installed. Hardware driver and device-specific dependencies are not implemented; no device access was attempted.'
