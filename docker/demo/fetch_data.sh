#!/usr/bin/env bash
# Download the authors' Smith Hall Outdoor data (public Google Drive links of the README).
# Usage: bash docker/demo/fetch_data.sh <data folder> [full]
set -euo pipefail
dest=${1:?usage: fetch_data.sh <data folder> [full]}
mode=${2:-quick}
mkdir -p "$dest"

get() { # <Drive file id> <name> <size in bytes>
  local try
  for try in $(seq 1 40); do
    if [ -f "$dest/$2" ] && [ "$(stat -c %s "$dest/$2")" = "$3" ]; then return 0; fi
    curl -fsSL -C - --speed-limit 1000 --speed-time 60 -o "$dest/$2" \
      "https://drive.usercontent.google.com/download?id=$1&export=download&confirm=t" ||
      { echo "try $try for $2 stopped, resuming" >&2; sleep 5; }
  done
  echo "could not download $2 (Google Drive quota?)" >&2
  return 1
}

get 1mv-hcOr5Kyq-nAcrXk7wvJfH5ILPgKYt intrinsics.txt 99
get 1d5rvUcc959RyUpqTlRTET3_RYd1mr7OD pointcloud_with_norm.ply 72301179
get 1-ekIO2bXeCvJdVnyuX1RXx8QiQoTnyYu 25_images.zip 107080087
mkdir -p "$dest/25_images"
python3 -m zipfile -e "$dest/25_images.zip" "$dest/25_images"
if [ "$mode" = full ]; then
  get 1myHnMrSc0u_Gb8SZ6EOdj6CSelHhy-dJ 450_images.zip 1871953078
  mkdir -p "$dest/450_images"
  python3 -m zipfile -e "$dest/450_images.zip" "$dest/450_images"
fi
find "$dest" -maxdepth 2 -iname '*.jpg' | wc -l
