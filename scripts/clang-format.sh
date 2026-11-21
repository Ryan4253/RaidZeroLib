cd -
find include/RaidZeroLib src/RaidZeroLib test -path include/RaidZeroLib/ThirdParty -prune -o -iname '*.?pp' -print | xargs clang-format -i -style=file
