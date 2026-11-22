#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build-tests
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_tracker.cpp -o build-tests/test_tracker
./build-tests/test_tracker
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer tests/test_stereo_pair.cpp -o build-tests/test_stereo_pair
./build-tests/test_stereo_pair
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer tests/test_dense_stereo.cpp -o build-tests/test_dense_stereo
./build-tests/test_dense_stereo
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_session_log.cpp -o build-tests/test_session_log
./build-tests/test_session_log
