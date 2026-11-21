cd -
cd build
lcov --directory . --capture --output-file coverage.info
lcov --remove coverage.info '/usr/*' --output-file coverage.info
lcov --remove coverage.info '*/build/_deps/*' --output-file coverage.info
lcov --remove coverage.info '*/include/RaidZeroLib/ThirdParty/*' --output-file coverage.info
lcov --remove coverage.info '*/test/*' --output-file coverage.info
lcov --list coverage.info
