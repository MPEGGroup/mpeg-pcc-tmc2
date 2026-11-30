execute_process(COMMAND "${PROGRAM}" "${MODE}"
                RESULT_VARIABLE result ERROR_VARIABLE error)
if(NOT result STREQUAL "1" OR
   NOT error MATCHES "explicit SH mapping requires at least one component")
  message(FATAL_ERROR "${MODE}: unexpected exit '${result}' or error '${error}'")
endif()
