#!/bin/sh
cd "$(dirname "$0")" && mkdir -p ../sim/build && c++ -std=c++17 -O1 -Wall -Wextra -o ../sim/build/logic_test logic_test.cpp && ../sim/build/logic_test
