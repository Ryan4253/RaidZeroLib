cd -
cppcheck --enable=all --suppress=missingInclude --suppress=missingIncludeSystem --suppress=unmatchedSuppression --suppress=unusedFunction --suppress='*:include/RaidZeroLib/ThirdParty/*' --suppress='*:include/pros/*' --config-exclude=include/RaidZeroLib/ThirdParty --config-exclude=include/pros --error-exitcode=1 -I include src/RaidZeroLib
