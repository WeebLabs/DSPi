# Fails the build when an extracted radio blob is not the pinned file (cmake -P).
# -D: DIR (extraction directory), and SHA_<name> for each of fw clm btfw nvram.
foreach(name fw clm btfw nvram)
    file(SHA256 "${DIR}/${name}.bin" _got)
    if(NOT _got STREQUAL "${SHA_${name}}")
        file(REMOVE "${DIR}/${name}.bin")
        message(FATAL_ERROR "radio blob ${name}.bin SHA-256 ${_got} is not the pinned ${SHA_${name}}; "
                            "DSPI_RADIO_FW_DIR points at a different cyw43-driver firmware copy")
    endif()
endforeach()
