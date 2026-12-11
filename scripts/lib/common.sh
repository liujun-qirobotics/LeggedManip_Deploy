#!/usr/bin/env bash
# Source-only helpers; no installs, network calls, or configuration changes.
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
fail() { printf 'Error: %s\n' "$*" >&2; return 1; }
check_platform() {
  [[ "$(uname -m)" == x86_64 || "$(uname -m)" == aarch64 ]] || fail "Unsupported architecture: $(uname -m)"
  [[ -r /etc/os-release ]] || fail "Cannot read /etc/os-release"
  local ID VERSION_ID
  source /etc/os-release
  [[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]] || fail "Only Ubuntu 22.04 has been verified"
}
check_common_deps() {
  local tool
  for tool in cmake c++; do command -v "$tool" >/dev/null || fail "Missing $tool" || return 1; done
}

install_apt_packages() {
  command -v dpkg-query >/dev/null || { fail "Debian package manager not found"; return 1; }
  local package state
  local -a missing=()
  for package in "$@"; do
    state=$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null || true)
    [[ "$state" == installed ]] || missing+=("$package")
  done
  if (( ${#missing[@]} )); then
    local -a apt_command=(apt-get)
    if (( EUID != 0 )); then
      command -v sudo >/dev/null || { fail "Missing packages: ${missing[*]}; install sudo or run install as root"; return 1; }
      apt_command=(sudo apt-get)
    fi
    printf 'Installing missing system dependencies: %s\n' "${missing[*]}"
    "${apt_command[@]}" update
    "${apt_command[@]}" install -y "${missing[@]}"
  fi
}
install_system_deps() {
  install_apt_packages build-essential cmake git curl pkg-config libssl-dev libeigen3-dev libyaml-cpp-dev ca-certificates
  local cmake_version
  cmake_version=$(cmake --version | head -n1 | awk '{print $3}')
  [[ "$(printf '%s\n%s\n' 3.21 "$cmake_version" | sort -V | head -n1)" == 3.21 ]] || { fail "CMake >= 3.21 required; found $cmake_version"; return 1; }
}

select_ort_arch() {
  case "$1" in
    x86_64) ORT_ASSET_ARCH=x64; ORT_URL=$ORT_X64_URL; ORT_SHA256=$ORT_X64_SHA256;;
    aarch64) ORT_ASSET_ARCH=aarch64; ORT_URL=$ORT_AARCH64_URL; ORT_SHA256=$ORT_AARCH64_SHA256;;
    *) fail "Unsupported architecture: $1"; return 1;;
  esac
}

# This file is maintained by the project and contains pinned literal values only.
source "$PROJECT_ROOT/cmake/Dependencies.lock"
checkout_dependency() {
  local url=$1 tag=$2 commit=$3 dest=$4
  if [[ ! -d "$dest/.git" ]]; then
    [[ ! -e "$dest" ]] || { fail "Existing non-git dependency path: $dest"; return 1; }
    git clone --depth 1 --branch "$tag" "$url" "$dest"
  fi
  [[ "$(git -C "$dest" rev-parse HEAD)" == "$commit" ]] || { fail "Wrong revision in $dest"; return 1; }
  [[ -z "$(git -C "$dest" status --porcelain)" ]] || { fail "Dependency has local changes: $dest"; return 1; }
}
install_common_deps() {
  local dep="$PROJECT_ROOT/third_party/installed" dep_build="$PROJECT_ROOT/build/dependencies"
  local machine archive ORT_ASSET_ARCH ORT_URL ORT_SHA256
  machine=$(uname -m)
  select_ort_arch "$machine"
  archive="$PROJECT_ROOT/third_party/downloads/onnxruntime-linux-$ORT_ASSET_ARCH-1.23.2.tgz"
  printf 'Detected architecture: %s (ONNX Runtime %s)\n' "$machine" "$ORT_ASSET_ARCH"
  if [[ -f "$dep/unitree_sdk2/lib/libddsc.so" ]]; then
    local elf_arch
    elf_arch=$(LC_ALL=C readelf -h "$dep/unitree_sdk2/lib/libddsc.so" | awk -F: '/Machine:/ {gsub(/^[ \t]+/, "", $2); print $2}')
    case "$machine:$elf_arch" in
      x86_64:*X86-64*|aarch64:*AArch64*) ;;
      *) fail "Installed SDK2 architecture mismatch ($elf_arch vs $machine); use a fresh third_party/installed directory"; return 1;;
    esac
  fi
  local tool
  for tool in git curl sha256sum tar; do command -v "$tool" >/dev/null || { fail "Missing $tool"; return 1; }; done
  mkdir -p "$PROJECT_ROOT/third_party/downloads" "$dep" "$dep_build"
  checkout_dependency "$UNITREE_URL" "$UNITREE_TAG" "$UNITREE_COMMIT" "$PROJECT_ROOT/third_party/unitree_sdk2"
  checkout_dependency "$CYCLONEDDS_URL" "$CYCLONEDDS_TAG" "$CYCLONEDDS_COMMIT" "$PROJECT_ROOT/third_party/cyclonedds"
  if [[ ! -f "$archive" ]]; then
    local temp="$archive.part"
    rm -f -- "$temp"
    curl -fL --retry 2 "$ORT_URL" -o "$temp"
    mv -- "$temp" "$archive"
  fi
  printf '%s  %s\n' "$ORT_SHA256" "$archive" | sha256sum -c - || { fail 'ONNX Runtime archive checksum mismatch'; return 1; }
  if [[ ! -f "$dep/ort/.verified-$ORT_SHA256" ]]; then
    [[ ! -e "$dep/ort" ]] || { fail "Existing unverified ORT directory: $dep/ort"; return 1; }
    mkdir -p "$dep/ort"
    tar -xzf "$archive" -C "$dep/ort" --strip-components=1
    touch "$dep/ort/.verified-$ORT_SHA256"
  fi
  if [[ ! -f "$dep/unitree_sdk2/lib/libunitree_sdk2.a" ]]; then
    cmake -S "$PROJECT_ROOT/third_party/unitree_sdk2" -B "$dep_build/unitree_sdk2" -DBUILD_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX="$dep/unitree_sdk2" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$dep_build/unitree_sdk2" --parallel
    cmake --install "$dep_build/unitree_sdk2"
  fi
  if [[ ! -f "$dep/cyclonedds-tools/.installed-$CYCLONEDDS_COMMIT" ]]; then
    env -u LD_LIBRARY_PATH -u CMAKE_PREFIX_PATH -u AMENT_PREFIX_PATH cmake -S "$PROJECT_ROOT/third_party/cyclonedds" -B "$dep_build/cyclonedds" -DENABLE_SHM=OFF -DBUILD_DDSPERF=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX="$dep/cyclonedds-tools" -DCMAKE_BUILD_TYPE=Release
    env -u LD_LIBRARY_PATH cmake --build "$dep_build/cyclonedds" --parallel 4
    env -u LD_LIBRARY_PATH cmake --install "$dep_build/cyclonedds"
    touch "$dep/cyclonedds-tools/.installed-$CYCLONEDDS_COMMIT"
  fi
}
