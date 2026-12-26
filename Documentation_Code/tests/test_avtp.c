/**
 * @file test_avtp.c
 * @brief Host test program for common/avtp_link.c (runs on the PC, not on the ESP).
 *
 * @details
 * Used by tests/test_python_vs_c.py to compare the C implementation (which
 * uses the real Open1722 library) with the Python implementation.
 *
 * Usage:
 *   - <tt>test_avtp build</tt>       : builds one packet (stream 0xAABBCCDD02000001,
 *                                      packet counter 258, CAN ID 0x101, data 1..8)
 *                                      and prints it as a hex string on stdout.
 *   - <tt>test_avtp parse \<hex\></tt> : reads a hex-encoded packet (e.g. built by Python),
 *                                      expecting stream 0xAABBCCDD01000001, and prints
 *                                      "CAN-ID data-bytes".  Prints INVALID and exits with 1
 *                                      if the packet is rejected.
 *
 * Exit codes: 0 = ok, 1 = packet rejected (parse), 2 = wrong command line.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "avtp_link.h"
/**
 * @brief Entry point; selects "build" or "parse" mode from the command line.
 * @param argc Number of arguments.
 * @param argv argv[1] = "build" or "parse"; for "parse" argv[2] = packet as hex string.
 * @return 0 on success, 1 if the packet to parse is invalid, 2 on wrong usage.
 */
int main(int argc, char **argv)
{
    /* ---- Mode "build": make a packet and print it as hex ---- */
    if (argc >= 2 && !strcmp(argv[1], "build")) {
        avtp_sender_t s; avtp_sender_init(&s, 0xAABBCCDD02000001ULL);
        s.zaehler = 258;                          /* fixed counter so the output is reproducible */
        uint8_t d[8] = {1,2,3,4,5,6,7,8}, buf[64]; /* payload and output buffer */
        size_t n = avtp_paket_bauen(&s, 0x101, d, buf);
        for (size_t i = 0; i < n; i++) printf("%02x", buf[i]);   /* one hex byte after the other */
        printf("\n");
        return 0;
    }
    /* ---- Mode "parse": decode a hex string into bytes, then parse the packet ---- */
    if (argc >= 3 && !strcmp(argv[1], "parse")) {
        uint8_t buf[64]; size_t n = strlen(argv[2]) / 2;   /* 2 hex characters = 1 byte */
        for (size_t i = 0; i < n; i++) { unsigned v; sscanf(argv[2] + 2*i, "%2x", &v); buf[i] = (uint8_t)v; }
        avtp_empfaenger_t e; avtp_empfaenger_init(&e, 0xAABBCCDD01000001ULL);   /* accepted stream ID */
        uint32_t id; uint8_t d[8];
        if (!avtp_paket_lesen(&e, buf, n, &id, d)) { printf("INVALID\n"); return 1; }
        printf("%x %02x%02x%02x%02x%02x%02x%02x%02x\n", id, d[0],d[1],d[2],d[3],d[4],d[5],d[6],d[7]);
        return 0;
    }
    return 2;   /* neither "build" nor "parse" given */
}
