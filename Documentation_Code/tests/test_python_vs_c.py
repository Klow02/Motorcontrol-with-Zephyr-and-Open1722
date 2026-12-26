"""
@file test_python_vs_c.py
@brief Checks Python <-> real Open1722 library (via the C test program test_avtp).

@details
Usage: @c python3 tests/test_python_vs_c.py <path-to-compiled-test_avtp>
(see run_tests.sh).  Four checks:
 1. C builds a packet  -> Python decodes it
 2. Python builds a packet -> C decodes it
 3. the Python packet is byte-identical to the C packet (same parameters)
 4. a packet with the wrong stream ID is rejected by both
Any failed @c assert aborts the script with an error.
"""
import subprocess, sys
sys.path.insert(0, "pi_dashboard")
from avtp_motor import Sender, Empfaenger

## Path of the compiled C test program (argument 1; fallback /tmp/test_avtp).
EXE = sys.argv[1] if len(sys.argv) > 1 else "/tmp/test_avtp"

# 1) C builds a packet -> Python reads it
## Packet built by C as a hex string (stream 0xAABBCCDD02000001, CAN ID 0x101, counter 258).
hexpaket = subprocess.check_output([EXE, "build"]).decode().strip()
rx = Empfaenger(0xAABBCCDD02000001)
res = rx.lesen(bytes.fromhex(hexpaket))
assert res == (0x101, bytes([1,2,3,4,5,6,7,8])), res
print("C -> Python: OK", hex(res[0]), res[1].hex())

# 2) Python builds a packet -> C reads it (other stream ID: 0xAABBCCDD01000001)
tx = Sender(0xAABBCCDD01000001)
p = tx.paket(0x100, bytes([1, 0x10, 0x27, 0, 0, 0, 0, 0]))
out = subprocess.check_output([EXE, "parse", p.hex()]).decode().split()
assert out == ["100", "0110270000000000"], out
print("Python -> C: OK", out)

# 3) Python packet is byte-identical to the C packet (same parameters)
tx2 = Sender(0xAABBCCDD02000001); tx2.zaehler = 258
assert tx2.paket(0x101, bytes([1,2,3,4,5,6,7,8])).hex() == hexpaket
print("Byte-identisch: OK")

# 4) wrong stream ID is rejected (in C and Python)
assert Empfaenger(0xDEAD).lesen(bytes.fromhex(hexpaket)) is None
assert subprocess.run([EXE, "parse", hexpaket]).returncode == 1  # C expects ...01000001
print("Fremder Strom wird verworfen: OK")
