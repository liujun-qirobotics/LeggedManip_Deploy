#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../third_party"
mkdir -p downloads
cd downloads
fetch_weight() {
  local url=$1 hash=$2 file=${1##*/}
  if ! echo "$hash  $file" | sha256sum -c --status 2>/dev/null; then
    curl -fL --retry 2 "$url" -o "$file.part"
    echo "$hash  $file.part" | sha256sum -c -
    mv "$file.part" "$file"
  fi
  echo "$file OK"
}
fetch_weight https://github.com/dougsm/ggcnn/releases/download/v0.1/ggcnn_weights_cornell.zip 465ef506f1fad68cf1ce461fbda3bbe0686ab9ed221e25db8e87b803c9527514
fetch_weight https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n-seg.pt 361fbfabab285c3237700b6bb91d7ecfa602cd945fffda8dbe1242829b71e73f
