#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/cmake/Dependencies.lock"
if [[ ${1:-} == --help && $# == 1 ]]; then
  printf '%s\n' 'Usage: scripts/install_core_deps.sh' 'Download and verify the pinned ONNX Runtime C++ CPU release. System packages: cmake, C++ compiler, libyaml-cpp-dev, libssl-dev, curl.'
  exit 0
fi
[[ $# == 0 ]] || { printf 'Unknown arguments\n' >&2; exit 2; }
case "$(uname -m)" in
 x86_64) arch=x64; url=$ORT_X64_URL; expected=$ORT_X64_SHA256;;
 aarch64) arch=aarch64; url=$ORT_AARCH64_URL; expected=$ORT_AARCH64_SHA256;;
 *) printf 'Unsupported architecture\n' >&2; exit 1;;
esac
archive="$root/third_party/downloads/onnxruntime-linux-$arch-1.23.2.tgz"
install_dir="$root/third_party/installed/ort"
mkdir -p "$root/third_party/downloads" "$root/third_party/installed"
if [[ ! -f "$archive" ]]; then
  curl -fL --retry 2 "$url" -o "$archive.part"
  mv "$archive.part" "$archive"
fi
printf '%s  %s\n' "$expected" "$archive" | sha256sum -c -
if [[ -f "$install_dir/.verified-$expected" ]]; then
  printf 'ONNX Runtime already installed: %s\n' "$install_dir"
elif [[ -e "$install_dir" ]]; then
  printf 'Existing ONNX Runtime directory is not verified: %s\n' "$install_dir" >&2
  exit 1
else
  mkdir -p "$install_dir"
  tar -xzf "$archive" -C "$install_dir" --strip-components=1
  touch "$install_dir/.verified-$expected"
  printf 'ONNX Runtime installed: %s\n' "$install_dir"
fi
