cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ASSET_TRACKING)


# ==============================================================================
#  Sources
# ==============================================================================

target_sources(app PRIVATE
    # Entry point — only calls ctrl_task_start()
    src/main.c

    # Application layer — state machines + shared utilities
    app/ctrl_task/ctrl_task.c
    app/gnss_task.c
    app/lte_task.c
    app/queue/queue.c
    app/watchdog/watchdog.c

    # Driver layer — hardware only, no state machine logic
    drivers/uart/uart.c
    drivers/led/led.c
    drivers/debug/debug.c
    drivers/modem/modem.c
)

# ==============================================================================
# Include paths
# ==============================================================================

target_include_directories(app PRIVATE

    app/ctrl_task
    app/queue
    app/watchdog

    drivers/uart
    drivers/led
    drivers/debug
    drivers/modem
)
