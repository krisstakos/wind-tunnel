#!/bin/sh
# Builds the app if needed, then starts it. Usage: ./run.sh [model file]
set -e
dir=$(dirname "$(readlink -f "$0")")
make -s -C "$dir" -j"$(nproc)"
exec "$dir/wind-tunnel" "$@"
