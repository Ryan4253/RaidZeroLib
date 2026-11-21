cd -
cmake -S . -B build
cmake --build build -j
./build/rz_tests
