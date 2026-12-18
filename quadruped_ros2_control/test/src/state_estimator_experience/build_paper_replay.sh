#!/usr/bin/env bash
set -eu
dir=$(dirname "$0")
g++ -O3 -DNDEBUG -fopenmp -std=c++17 -I/usr/include/eigen3 "$dir/paper_replay.cpp" \
    "$dir"/legacy35/*.cpp -o "${1:-/tmp/paper_replay}"
