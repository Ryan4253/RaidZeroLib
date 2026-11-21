cd -
find include/RaidZeroLib src/RaidZeroLib test -iname '*.?pp' | xargs clang-format -i -style=file
