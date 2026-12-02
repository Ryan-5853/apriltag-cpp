#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
cc -std=c11 -O3 -Wall -Wextra -Werror -fPIC -shared native/capture.c -o native/libcapture.so.tmp
mv native/libcapture.so.tmp native/libcapture.so
