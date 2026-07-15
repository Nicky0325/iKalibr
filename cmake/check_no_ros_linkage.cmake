foreach (binary IN LISTS BINARIES)
    execute_process(
            COMMAND ldd "${binary}"
            RESULT_VARIABLE result
            OUTPUT_VARIABLE dependencies
            ERROR_VARIABLE error)
    if (NOT result EQUAL 0)
        message(FATAL_ERROR "ldd failed for ${binary}: ${error}")
    endif ()
    if (dependencies MATCHES "libros|librosbag|libcatkin|libcv_bridge|libtf")
        message(FATAL_ERROR "standalone binary links ROS libraries: ${binary}\n${dependencies}")
    endif ()
endforeach ()
