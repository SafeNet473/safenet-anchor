#!/bin/sh
# Host tests for the anchor: the ESP's voice batching. No hardware.
#   tests/run.sh          (needs common/: git submodule update --init)
set -e
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cc -std=c11 -Wall -Wextra -Icommon -Iesp/main -o "$out/batch" tests/test_voice_batch.c
"$out/batch"
echo "safenet-anchor: all host tests passed"
