/**
 * @file avtp_link.c
 * @brief Implementation of the IEEE 1722 packet builder / parser.
 *
 * @details See avtp_link.h for the packet layout. The code below follows that
 * layout step by step: UDP encapsulation header, NTSCF header, ACF-CAN-Brief.
 *
 * @ingroup avtp_link
 */
#include "avtp_link.h"

#include <string.h>

#include "avtp/AlternativeHeader.h"
#include "avtp/CommonHeader.h"
#include "avtp/Udp.h"
#include "avtp/acf/AcfCommon.h"
#include "avtp/acf/CanBrief.h"
#include "avtp/acf/Ntscf.h"

/**
 * @brief Initialise a sender (see avtp_link.h).
 * @param[out] s         Sender state.
 * @param[in]  stream_id Stream-ID for all packets of this sender.
 */
void avtp_sender_init(avtp_sender_t *s, uint64_t stream_id)
{
    s->stream_id = stream_id;
    s->zaehler = 0;
}

/**
 * @brief Initialise a receiver (see avtp_link.h).
 * @param[out] e         Receiver state.
 * @param[in]  stream_id Stream-ID to listen for.
 */
void avtp_empfaenger_init(avtp_empfaenger_t *e, uint64_t stream_id)
{
    e->stream_id = stream_id;
    e->erwarteter_zaehler = 0;
    e->luecken = 0;
    e->erstes_paket = true;
}

/**
 * @brief Build one packet (see avtp_link.h).
 *
 * @details Order of operations:
 *  -# Write the 4-byte UDP encapsulation header (32-bit sequence number).
 *  -# Write the 12-byte NTSCF header (Stream-ID, 8-bit sequence number).
 *     The data length is only known after the ACF message exists, so it is
 *     filled in last.
 *  -# Let Open1722 create the ACF-CAN-Brief message (CAN ID + data); the
 *     library fills in message length and padding itself.
 *  -# Patch the NTSCF data length and advance the sender counter.
 *
 * @param[in,out] s      Sender state (counter incremented).
 * @param[in]     can_id CAN identifier.
 * @param[in]     daten  8 CAN data bytes.
 * @param[out]    puffer Output buffer (>= ::AVTP_PAKET_LAENGE bytes).
 * @return Packet length in bytes.
 */
size_t avtp_paket_bauen(avtp_sender_t *s, uint32_t can_id,
                        const uint8_t daten[8], uint8_t *puffer)
{
    uint8_t *p = puffer;

    /* 1) UDP encapsulation: just a 32-bit packet counter (4 bytes) */
    Avtp_Udp_t *udp = (Avtp_Udp_t *)p;
    Avtp_Udp_Init(udp);
    Avtp_Udp_SetEncapsulationSeqNo(udp, s->zaehler);
    p += AVTP_UDP_HEADER_LEN;

    /* 2) NTSCF header (12 bytes): Stream-ID + 8-bit counter.
     *    The data length is entered later, once we know it (see step 4). */
    Avtp_Ntscf_t *ntscf = (Avtp_Ntscf_t *)p;
    Avtp_Ntscf_InitV0(ntscf);
    Avtp_Ntscf_SetSequenceNum_V0(ntscf, s->zaehler & 0xFFu);
    Avtp_Ntscf_SetStreamId_V0(ntscf, s->stream_id);
    p += AVTP_NTSCF_HEADER_LEN_V0;

    /* 3) ACF-CAN-Brief: CAN ID + 8 data bytes (the library writes the
     *    message length and padding bytes itself). A local copy of the data
     *    is passed because the library takes a non-const pointer. */
    uint8_t kopie[8];
    memcpy(kopie, daten, 8);
    Avtp_CanBrief_t *can = (Avtp_CanBrief_t *)p;
    Avtp_CanBrief_CreateAcfMessage(can, can_id, kopie, 8, false);
    size_t acf_laenge = Avtp_AcfCommon_GetAcfMsgLengthInBytes((Avtp_AcfCommon_t *)can);

    /* 4) Now add the total payload length to the NTSCF header */
    Avtp_Ntscf_SetNtscfDataLength_V0(ntscf, (uint16_t)acf_laenge);

    s->zaehler++;
    return AVTP_UDP_HEADER_LEN + AVTP_NTSCF_HEADER_LEN_V0 + acf_laenge;
}

/**
 * @brief Read and validate a received packet (see avtp_link.h).
 *
 * @details Validation steps (any failure -> return false):
 *  -# Packet is at least as long as all three headers.
 *  -# NTSCF header is valid (type 0x82, length fits into the packet), version is 0.
 *  -# Stream-ID matches the one this receiver listens to.
 *  -# ACF-CAN-Brief is valid and carries at most 8 payload bytes.
 * Only after all checks pass are the output values written and the gap
 * counter updated (a gap = received counter differs from the expected one).
 *
 * @param[in,out] e      Receiver state.
 * @param[in]     puffer Received bytes.
 * @param[in]     laenge Number of received bytes.
 * @param[out]    can_id Receives the CAN identifier.
 * @param[out]    daten  Receives 8 data bytes (unused bytes are 0).
 * @return true if the packet was accepted.
 */
bool avtp_paket_lesen(avtp_empfaenger_t *e, const uint8_t *puffer, size_t laenge,
                      uint32_t *can_id, uint8_t daten[8])
{
    /* Minimum length: UDP encapsulation + NTSCF header + ACF header */
    if (laenge < AVTP_UDP_HEADER_LEN + AVTP_NTSCF_HEADER_LEN_V0 + AVTP_CAN_BRIEF_HEADER_LEN) {
        return false;
    }

    /* 1) UDP encapsulation: read the packet counter (used for gap detection below) */
    uint32_t zaehler = Avtp_Udp_GetEncapsulationSeqNo((const Avtp_Udp_t *)puffer);

    /* 2) Check the NTSCF header (type, version, does the length fit into the packet?) */
    const uint8_t *p = puffer + AVTP_UDP_HEADER_LEN;
    size_t rest = laenge - AVTP_UDP_HEADER_LEN;
    if (!Avtp_Ntscf_IsValid((const Avtp_Ntscf_t *)p, rest)) {
        return false;
    }
    if (Avtp_AlternativeHeader_GetVersion((const Avtp_AlternativeHeader_t *)p) != 0) {
        return false;                       /* we only know version 0 */
    }
    const Avtp_Ntscf_t *ntscf = (const Avtp_Ntscf_t *)p;
    if (Avtp_Ntscf_GetStreamId_V0(ntscf) != e->stream_id) {
        return false;                       /* packet of a different stream */
    }
    size_t nutzlast = Avtp_Ntscf_GetNtscfDataLength_V0(ntscf);
    if (AVTP_NTSCF_HEADER_LEN_V0 + nutzlast > rest) {
        return false;
    }

    /* 3) Check the ACF-CAN-Brief message and unpack it */
    const Avtp_CanBrief_t *can = (const Avtp_CanBrief_t *)(p + AVTP_NTSCF_HEADER_LEN_V0);
    if (!Avtp_CanBrief_IsValid(can, nutzlast)) {
        return false;
    }
    size_t n = Avtp_CanBrief_GetPayloadLength(can);
    if (n > 8) {
        return false;
    }
    memset(daten, 0, 8);
    memcpy(daten, Avtp_CanBrief_GetPayload(can), n);
    *can_id = Avtp_CanBrief_GetCanIdentifier(can);

    /* 4) Packet is good -> update the counter bookkeeping */
    if (!e->erstes_paket && zaehler != e->erwarteter_zaehler) {
        e->luecken++;
    }
    e->erstes_paket = false;
    e->erwarteter_zaehler = zaehler + 1;
    return true;
}
