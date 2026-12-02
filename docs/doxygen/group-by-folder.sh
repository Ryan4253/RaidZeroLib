#!/bin/sh
# Doxygen input filter: puts everything a header declares in namespace rz into the group named after its folder, so
# api/Hardware/Motor.hpp and impl/Pros/Hardware/MotorDevice.hpp both land in Hardware (groups are defined in
# groups.dox). The group opens and closes on the namespace's own lines (Doxygen does not carry a group into a
# namespace), so line numbers stay the same.
group=$(basename "$(dirname "$1")")
sed -e "s#^namespace rz {\$#namespace rz { /** @addtogroup $group */ /** @{ */#" \
    -e 's#^}  // namespace rz$#/** @} */ }  // namespace rz#' "$1"
