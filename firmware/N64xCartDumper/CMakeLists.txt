cmake_minimum_required(VERSION 3.13)

# The cart bus is bit-banged with cycle-counted delays, and the bus timing
# has only been tested with the Debug build (-Og).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# Pull in the Pico SDK. Must come before project().
include(${CMAKE_CURRENT_LIST_DIR}/pico_sdk_import.cmake)

if(PICO_SDK_VERSION_STRING VERSION_LESS "2.0.0")
  message(FATAL_ERROR "Pico SDK 2.0.0 or later is required, found ${PICO_SDK_VERSION_STRING}")
endif()

project(N64xCartDumper C CXX ASM)
set(CMAKE_C_STANDARD 11)

# TinyUSB enables debug logging in Debug builds. The log goes to stdio,
# which is disabled below, so keep the logging off unless LOG is given.
if(NOT DEFINED LOG)
  set(LOG 0)
endif()

pico_sdk_init()

add_executable(N64xCartDumper
  src/main.c
  src/virtualdisk.c
  src/usb_descriptors.c
  src/n64cartinterface.c
  src/joybus.c
  )

target_include_directories(N64xCartDumper PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/src
  )

target_compile_options(N64xCartDumper PRIVATE -Wall -Wextra)

# USB IDs. Empty selects the TinyUSB test IDs; see usb_descriptors.c.
set(N64XCART_USB_VID "" CACHE STRING "USB vendor ID, for example 0x1234")
set(N64XCART_USB_PID "" CACHE STRING "USB product ID, for example 0x5678")
if(N64XCART_USB_VID)
  target_compile_definitions(N64xCartDumper PRIVATE USB_VID=${N64XCART_USB_VID})
endif()
if(N64XCART_USB_PID)
  target_compile_definitions(N64xCartDumper PRIVATE USB_PID=${N64XCART_USB_PID})
endif()

# Firmware version for the cart report, from git describe at configure
# time. Rerun cmake after a commit to update it.
if(NOT DEFINED N64XCART_VERSION)
  find_package(Git QUIET)
  if(GIT_FOUND)
    execute_process(
      COMMAND ${GIT_EXECUTABLE} describe --tags --always --dirty
      WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
      OUTPUT_VARIABLE N64XCART_GIT_VERSION
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET)
  endif()
  if(NOT N64XCART_GIT_VERSION)
    set(N64XCART_GIT_VERSION "unknown")
  endif()
  set(N64XCART_VERSION "${N64XCART_GIT_VERSION}")
endif()
message(STATUS "N64xCartDumper version: ${N64XCART_VERSION}")
target_compile_definitions(N64xCartDumper PRIVATE N64XCART_VERSION="${N64XCART_VERSION}")

# Status LED: GPIO29 on hardware v2.1, GPIO26 on the legacy v1.1 board.
# The TinyUSB board support library reads PICO_DEFAULT_LED_PIN too, so the
# definition is public.
set(N64XCART_LED_PIN 29 CACHE STRING "GPIO of the status LED: 29 for hardware v2.1, 26 for v1.1")
target_compile_definitions(N64xCartDumper PUBLIC PICO_DEFAULT_LED_PIN=${N64XCART_LED_PIN})

pico_generate_pio_header(N64xCartDumper ${CMAKE_CURRENT_LIST_DIR}/src/joybus.pio)

target_link_libraries(N64xCartDumper PRIVATE
  pico_stdlib
  pico_unique_id
  hardware_pio
  tinyusb_device
  tinyusb_board
  )

# GPIO0 and GPIO1, the default UART pins, are cart bus lines AD0 and AD1,
# and USB is used for mass storage, so stdio is disabled on both.
pico_enable_stdio_uart(N64xCartDumper 0)
pico_enable_stdio_usb(N64xCartDumper 0)

pico_add_extra_outputs(N64xCartDumper)
