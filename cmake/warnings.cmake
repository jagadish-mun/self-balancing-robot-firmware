# Firmware compile rules (CLAUDE.md section 3). Apply to every target we own.
function(fw_target_options tgt)
  target_compile_options(${tgt} PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Werror)
endfunction()

# Extra flags for code that ships on the MCU (core/, drivers/, platform/).
# Tests keep exceptions/RTTI because GoogleTest uses them.
function(fw_firmware_options tgt)
  fw_target_options(${tgt})
  target_compile_options(${tgt} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>)
endfunction()
