#!/bin/sh
cd "$(dirname "$0")" && mkdir -p build && c++ -std=c++17 -O1 -Wall -Wextra -o build/logic_test logic_test.cpp && build/logic_test
