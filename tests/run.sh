#!/bin/sh
# Build and run the test of CanIsolatorC6/RestartLog.h on the computer
cd "$(dirname "$0")" && o="${TMPDIR:-/tmp}/isolator_restart_log_test" &&
c++ -std=c++17 -g -fsanitize=undefined -Wall -Wno-unused -I ../CanIsolatorC6 -o "$o" restart_log.cpp && "$o"
