# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ir-transmitter)

execute_process(
	COMMAND
		${PYTHON_EXECUTABLE}
		${CMAKE_CURRENT_LIST_DIR}/../scripts/gpio_controller_compat.py
		${EDT_PICKLE}
		"ir-rx-gpios"
	OUTPUT_VARIABLE IR_RX_GPIO_COMPAT
	OUTPUT_STRIP_TRAILING_WHITESPACE
	COMMAND_ERROR_IS_FATAL ANY
)

if (IR_RX_GPIO_COMPAT STREQUAL "nordic,nrf-gpio")
	set(platform nordic)
else()
	message(FATAL_ERROR "Unsupported gpio controller: ${IR_RX_GPIO_COMPAT}")
endif()

target_sources(app PRIVATE
	src/main.c
	src/usb.c
	src/platform/${platform}.c
)
target_include_directories(app PRIVATE
	include
)
