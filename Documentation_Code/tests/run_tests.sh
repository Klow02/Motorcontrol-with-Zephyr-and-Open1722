#!/bin/sh
## @file run_tests.sh
## @brief Runs all tests on the PC (no hardware needed).
##
## @details
## Requirements: gcc, python3 and the Open1722 repository (variable OPEN1722_DIR
## must point to its folder, e.g.  OPEN1722_DIR=/tmp/Open1722 sh tests/run_tests.sh).
##
## Steps:
##   1. build tests/test_avtp.c   (1722 packet builder/parser of the ESPs, common/avtp_link.c)
##   2. build and run tests/test_pid.c (simulated motor + common/regelung.c controller)
##   3. tests/test_python_vs_c.py : Python packet code <-> C packet code, byte-identical?
##   4. tests/test_dashboard.py   : dashboard end-to-end test with simulated ESPs/browser
## "set -e" stops at the first failing step; the last line is only printed if all passed.
set -e
# work from the project root, no matter where the script is called from
cd "$(dirname "$0")/.."
# abort with a message if OPEN1722_DIR is not set
: "${OPEN1722_DIR:?Bitte OPEN1722_DIR auf den Open1722-Ordner setzen}"
# temporary folder for the compiled test programs
T=$(mktemp -d)
# include paths: our common/ folder and the Open1722 headers
INC="-Icommon -I$OPEN1722_DIR/include"
gcc -Wall -o $T/test_avtp tests/test_avtp.c common/avtp_link.c $INC 
gcc -Wall -o $T/test_pid tests/test_pid.c common/pid.c common/regelung.c $INC -lm && $T/test_pid
python3 tests/test_python_vs_c.py $T/test_avtp
python3 tests/test_dashboard.py
echo "=== Alle Tests bestanden ==="
