/*
 * costar_radio.h — radio transmissions over a costar channel device.
 *
 * A radio is a channel.  Each transmission is one frame, which its sender
 * sends when the preamble starts; the medium (a scenario's [[radio]]) passes
 * it to every other radio, with the power it has there.  The frame says what is
 * sent, how, and when: the receiver works out from its own frequency, mode and
 * addresses whether it hears it, what else is on the air at the same time, and
 * when each part has arrived.
 *
 * Multi-byte numbers are big-endian.
 *
 *   byte 0       kind: COSTAR_RADIO_PACKET, or COSTAR_RADIO_CUT
 *   byte 1       PHY: COSTAR_RADIO_BLE_1M, ...
 *   bytes 2-3    frequency in MHz
 *   byte 4       power in dBm, signed: as sent; as received after the medium
 *   byte 5       flags: COSTAR_RADIO_CORRUPTED
 *   bytes 6-13   when the preamble started, in nanoseconds of virtual time
 *   bytes 14-17  from there to the end of the address, in nanoseconds
 *   bytes 18-22  the address as it is on the air, its first bit in the least
 *                significant bit of byte 18 (802.15.4: the SFD)
 *   byte 23      how many bits of address
 *   byte 24      the whitening's initial value; 0 for none
 *   byte 25      how many bits of the body are the CRC
 *   bytes 26-27  how many bits the body has
 *   bytes 28-    the body: header, payload and CRC before whitening, in the
 *                order they are sent, the first in the least significant bit
 *
 * So the body of a Bluetooth LE packet is its PDU and CRC as the specification
 * writes them, and that of an 802.15.4 frame its length, the MAC frame and the
 * FCS.  A wire fault's match and match_hex are compared with the body.
 *
 * COSTAR_RADIO_CUT says that a transmission stopped before its end: the frame
 * is the same up to byte 17, where bytes 14-17 are how long it was on the air.
 */
#ifndef COSTAR_RADIO_H
#define COSTAR_RADIO_H

#define COSTAR_RADIO_PACKET 1u
#define COSTAR_RADIO_CUT 2u

/* PHYs. */
#define COSTAR_RADIO_BLE_1M 1u
#define COSTAR_RADIO_BLE_2M 2u
#define COSTAR_RADIO_BLE_CODED_S8 3u /* 125 kbit/s */
#define COSTAR_RADIO_BLE_CODED_S2 4u /* 500 kbit/s */
#define COSTAR_RADIO_802154 5u       /* O-QPSK, 250 kbit/s, 2.4 GHz */
#define COSTAR_RADIO_NRF_1M 6u       /* Nordic's own */
#define COSTAR_RADIO_NRF_2M 7u

/* Flags. */
#define COSTAR_RADIO_CORRUPTED 0x01u /* the medium spoiled it: the CRC is wrong */

#define COSTAR_RADIO_HEADER 28u
#define COSTAR_RADIO_CUT_LENGTH 18u

#endif /* COSTAR_RADIO_H */
