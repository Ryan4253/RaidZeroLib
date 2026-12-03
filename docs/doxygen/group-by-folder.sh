#!/bin/sh
# Doxygen input filter: puts everything in namespace rz into the group named after the header's folder.
# Each group's description goes in groups.dox.
group=$(basename "$(dirname "$1")")
sed -e "s#^namespace rz {\$#namespace rz { /** @addtogroup $group */ /** @{ */#" \
    -e 's#^}  // namespace rz$#/** @} */ }  // namespace rz#' "$1"
