# Include from the top-level CMakeLists.txt:  include(rtos/freertos.cmake)
set(RTOS_DIR ${CMAKE_CURRENT_LIST_DIR})
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${RTOS_DIR}/kernel/tasks.c
    ${RTOS_DIR}/kernel/list.c
    ${RTOS_DIR}/kernel/queue.c
    ${RTOS_DIR}/kernel/event_groups.c
    ${RTOS_DIR}/kernel/port/port.c
    ${RTOS_DIR}/kernel/port/portasm.c
    ${RTOS_DIR}/cmsis/cmsis_os2.c
    ${RTOS_DIR}/rtos_hooks.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${RTOS_DIR}/config
    ${RTOS_DIR}/kernel/include
    ${RTOS_DIR}/kernel/port
    ${RTOS_DIR}/cmsis)
# Without this cmsis_os2.c does not see SysTick and the RTOS tick is never connected.
set_source_files_properties(${RTOS_DIR}/cmsis/cmsis_os2.c
    PROPERTIES COMPILE_DEFINITIONS "_RTE_")
