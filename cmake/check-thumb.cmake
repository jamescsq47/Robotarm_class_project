# ARM ELF mapping symbols identify instruction sets even in static libraries.
execute_process(COMMAND "${READELF}" -sW "${ELF}"
  OUTPUT_VARIABLE symbols COMMAND_ERROR_IS_FATAL ANY)
if(symbols MATCHES "[ \t]\\$a([.\r\n]|$)")
  message(FATAL_ERROR "ARM-state code in Cortex-M4 firmware. Select a GNU toolchain with a Thumb Cortex-M multilib.")
endif()
if(NOT symbols MATCHES "[ \t]\\$t([.\r\n]|$)")
  message(FATAL_ERROR "Missing Thumb mapping symbols in firmware.")
endif()
