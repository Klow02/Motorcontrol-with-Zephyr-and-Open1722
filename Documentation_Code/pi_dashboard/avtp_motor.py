"""
@file avtp_motor.py
@brief Build and parse IEEE-1722 packets (ACF-CAN-Brief over UDP) in pure Python.

@details
This is the Python counterpart of @c common/avtp_link.c running on the ESP32s.
Every message of the motor project is one CAN frame (11/29-bit ID plus exactly
8 data bytes).  IEEE 1722 (AVTP) can transport CAN frames natively ("ACF-CAN"),
so the very same message format is used on WLAN (1722 over UDP) and on the real
CAN bus.

Packet layout (32 bytes in total, ALL numbers are "big endian" = network byte
order, i.e. the most significant byte comes first):

@verbatim
  Byte  0.. 3  UDP encapsulation : 32-bit packet counter
  Byte  4.. 7  NTSCF header, word 0:
                 bit 31..24  subtype            = 0x82 (NTSCF)
                 bit 23      sv (stream valid)  = 1
                 bit 22..20  version            = 0
                 bit 19      reserved           = 0
                 bit 18..8   data length (11 b) = 16 (8 byte ACF header + 8 byte data)
                 bit  7..0   sequence number    = low 8 bits of the packet counter
  Byte  8..15  NTSCF header, 64-bit stream ID
  Byte 16..19  ACF-CAN-Brief header, word 0:
                 bit 31..25  message type       = 0x02 (ACF CAN Brief)
                 bit 24..16  length in 32-bit words = 4 (header 2 words + data 2 words)
                 bit 15..0   flags / bus ID     = 0 (RTR, EFF, ... unused)
  Byte 20..23  ACF-CAN-Brief header, word 1: CAN identifier (29 bit)
  Byte 24..31  payload: the 8 CAN data bytes
@endverbatim

The module was tested against the real Open1722 library
(@c tests/test_python_vs_c.py): a packet built by C is read correctly here and
vice versa.

@note Only the "CAN-Brief" variant is implemented, because it is the only one
      the project needs.
"""
import struct

## @brief Total length of every packet in bytes (4 UDP + 12 NTSCF + 8 ACF + 8 data).
PAKET_LAENGE = 32


class Sender:
    """
    @brief Builds the packets of ONE stream (own stream ID and own counter).

    @details
    A stream is identified by its 64-bit stream ID.  The sender increments a
    packet counter with every packet so that the receiver can detect lost
    packets.  Use one @ref Sender instance per stream; the project uses one
    each for SOLLWERT, MESSWERT and REGLER (see @c dashboard.py).
    """

    def __init__(self, stream_id):
        """
        @brief Create a sender for one stream.
        @param stream_id 64-bit stream ID (e.g. 0xAABBCCDD01000001).
        """
        ## 64-bit stream ID written into every packet.
        self.stream_id = stream_id
        ## Packet counter; incremented after every packet (wraps at 32 bit on the wire).
        self.zaehler = 0

    def paket(self, can_id, daten):
        """
        @brief Build one complete 32-byte packet.
        @param can_id CAN identifier of the message (<= 0x7FF for standard
                      frames; the field itself has 29 bits).
        @param daten  Exactly 8 payload bytes (@c bytes or @c bytearray).
        @return The finished packet as @c bytes, ready for @c socket.sendto().
        @note Increments the packet counter as a side effect.
        """
        assert len(daten) == 8
        # Bytes 0..3: UDP encapsulation = 32-bit packet counter (big endian)
        udp_kopf = struct.pack(">I", self.zaehler & 0xFFFFFFFF)

        # NTSCF header, 1st word: type 0x82 | SV=1 | version=0 | R=0 | length (11 bit) | counter
        acf_laenge = 16  # 8 bytes ACF header + 8 bytes data
        wort0 = (0x82 << 24) | (1 << 23) | (acf_laenge << 8) | (self.zaehler & 0xFF)
        # ">IQ" = big-endian 32-bit word 0 followed by the 64-bit stream ID
        ntscf = struct.pack(">IQ", wort0, self.stream_id)

        # ACF-CAN-Brief, 1st word: type=2 (CAN Brief) | length in 32-bit words (=4)
        # all flag bits (RTR, EFF, ...) and the bus ID stay 0
        acf0 = (0x02 << 25) | ((acf_laenge // 4) << 16)
        # 2nd word = CAN ID (29 bit), followed by the 8 data bytes
        acf = struct.pack(">II", acf0, can_id & 0x1FFFFFFF) + bytes(daten)

        self.zaehler += 1
        return udp_kopf + ntscf + acf


class Empfaenger:
    """
    @brief Parses the packets of ONE stream; packets of other streams are dropped.

    @details
    Besides decoding, the receiver counts gaps in the packet counter, which
    shows how many packets were lost on the way (see @ref luecken).
    """

    def __init__(self, stream_id):
        """
        @brief Create a receiver for one stream.
        @param stream_id 64-bit stream ID that is accepted; all others are ignored.
        """
        ## 64-bit stream ID this receiver accepts.
        self.stream_id = stream_id
        ## Next expected packet counter value (@c None until the first packet).
        self.erwartet = None
        ## Number of times a packet was missing (counter jumped).
        self.luecken = 0

    def lesen(self, paket):
        """
        @brief Decode one received packet.
        @param paket Raw UDP payload (@c bytes), at least 32 bytes long.
        @return Tuple (can_id, daten) with @c daten being the 8 payload bytes,
                or @c None if the packet is too short, belongs to another
                stream, or is not an NTSCF/ACF-CAN-Brief packet of version 0.
        @note Updates the sequence tracking (@ref erwartet / @ref luecken)
              only for accepted packets.
        """
        if len(paket) < PAKET_LAENGE:
            return None
        # ">IIQII" = UDP counter, NTSCF word 0, stream ID, ACF word 0, CAN ID
        zaehler, wort0, stream_id, acf0, ident = struct.unpack(">IIQII", paket[:24])

        if (wort0 >> 24) != 0x82:            # not NTSCF
            return None
        if (wort0 >> 20) & 0x7 != 0:         # only version 0
            return None
        if stream_id != self.stream_id:      # different stream
            return None
        if ((wort0 >> 8) & 0x7FF) != 16:     # payload must be ACF(8) + data(8)
            return None
        if (acf0 >> 25) != 0x02:             # not ACF-CAN-Brief
            return None

        if self.erwartet is not None and zaehler != self.erwartet:
            self.luecken += 1
        self.erwartet = (zaehler + 1) & 0xFFFFFFFF
        return ident & 0x1FFFFFFF, paket[24:32]
