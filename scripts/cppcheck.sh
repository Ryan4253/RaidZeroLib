cd -
cppcheck --enable=all --suppress=missingInclude --suppress=missingIncludeSystem --suppress=unmatchedSuppression --suppress=unusedFunction --suppress='*:include/au/*' --config-exclude=include/au --error-exitcode=1 -I include src/RaidZeroLib
