#!/usr/bin/env bash
set -euo pipefail
if [[ ${1:-} == --help && $# == 1 ]]; then printf '%s\n' 'Usage: run_real.sh' 'Read-only hardware components are not implemented yet.'; exit 0; fi
printf '%s\n' 'Read-only hardware components are not implemented yet; no device access was attempted.' >&2
exit 1
