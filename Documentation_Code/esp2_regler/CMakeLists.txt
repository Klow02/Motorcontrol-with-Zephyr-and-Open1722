# CMake for ESP2 (controller node)
# ---------------------------------------------------------------------------
# Build file of the ESP2 Zephyr application. It compiles src/main.c and the motor
# driver together with the code shared by both ESPs (../common, including the
# controller) and the header-only Open1722 library (IEEE 1722 packet definitions).
cmake_minimum_required(VERSION 3.20.0)
# Load Zephyr's build system (ZEPHYR_BASE is set by the west environment)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esp2_regler)

# Where is the Open1722 library? (folder that contains "include/avtp/...")
# Either set the environment variable OPEN1722_DIR or pass it when building:
#   west build ... -- -DOPEN1722_DIR=/path/to/Open1722
set(OPEN1722_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../Open1722")
# Safety check: stop with a clear message if the path is empty
if(NOT OPEN1722_DIR)
  message(FATAL_ERROR "OPEN1722_DIR nicht gesetzt (Pfad zum geklonten Open1722-Repository)")
endif()

# Folder with the code shared by ESP1 and ESP2
set(COMMON ${CMAKE_CURRENT_SOURCE_DIR}/../common)

# Source files of this application:
#   main.c       - ESP2 program (receive thread, control loop)
#   motor.c      - H-bridge driver (PWM + direction pins)
#   avtp_link.c  - build/parse IEEE 1722 (ACF-CAN) packets
#   netzwerk.c   - WLAN connection and UDP helper functions
#   can_bus.c    - sending CAN frames (TWAI)
#   pid.c        - generic PID controller
#   regelung.c   - speed (PI + ramp + feed-forward) and angle (PID) control
target_sources(app PRIVATE
  src/main.c
  src/motor.c
  ${COMMON}/avtp_link.c
  ${COMMON}/netzwerk.c
  ${COMMON}/can_bus.c
  ${COMMON}/pid.c
  ${COMMON}/regelung.c
)

# For our purposes Open1722 consists of header files only -> only the include path is needed
target_include_directories(app PRIVATE ${COMMON} ${OPEN1722_DIR}/include)
