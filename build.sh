#!/bin/sh
# Compile the C ray caster (needs gcc). Falls back to single-thread if OpenMP is missing.
set -e
cd "$(dirname "$0")/sim/native"
gcc -O3 -march=native -fopenmp -shared -fPIC raycast.c -o libraycast.so 2>/dev/null || \
gcc -O3 -shared -fPIC raycast.c -o libraycast.so
echo "built sim/native/libraycast.so"
