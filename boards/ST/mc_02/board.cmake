
# OpenOCD runner configuration
board_runner_args(openocd "--config=${BOARD_DIR}/support/openocd.cfg")

# Probe-rs runner configuration (alternative)
board_runner_args(probe-rs "--chip=STM32H723VGTx")

# JLink runner configuration (alternative)
board_runner_args(jlink "--device=STM32H723VG" "--speed=4000")

# PyOCD runner configuration (alternative)
board_runner_args(pyocd "--target=stm32h723vgtx")

# Include runner scripts
include(${ZEPHYR_BASE}/boards/common/openocd.board.cmake)
include(${ZEPHYR_BASE}/boards/common/probe-rs.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
include(${ZEPHYR_BASE}/boards/common/pyocd.board.cmake)

