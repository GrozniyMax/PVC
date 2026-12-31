/**
  ******************************************************************************
  * @file    protocol.h
  * @brief   Binary protocol between the stand and the PC client program
  *          over USART6 (38400 baud).
  *
  *          Frame layout (all multi-byte fields are little-endian):
  *
  *             +------+------+-----+------+---------+------+
  *             | 0xAA | 0x55 | LEN | TYPE | PAYLOAD | CRC8 |
  *             +------+------+-----+------+---------+------+
  *
  *          LEN     - number of payload bytes (0..PROTOCOL_PAYLOAD_MAX);
  *          TYPE    - one of PROTOCOL_TYPE_x below;
  *          PAYLOAD - LEN bytes;
  *          CRC8    - CRC-8 (poly 0x07, init 0x00) over TYPE + PAYLOAD.
  *
  *          Commands of the client program:
  *            PING  - no payload; the stand answers PONG (version string);
  *            SCALE - payload = 3 x uint16 (percent 0..200, order X,Y,Z);
  *                    the stand applies the multipliers to the magnetometer
  *                    axes and answers SCALE_OK with the applied values;
  *                    out-of-range values are rejected with an ERR frame.
  *          Periodic messages of the stand (10 per second):
  *            DATA - payload (9 bytes): int16 X, int16 Y, int16 Z (magnetic
  *                   field in milligauss, AFTER the scale multipliers),
  *                   uint16 heading (degrees x 10, 0..3599, direction the
  *                   compass arrow points to) and a flags byte (bit 0 - the
  *                   magnetometer was read successfully for this sample);
  *            TEXT - ASCII information message (banner);
  *            ERR  - ASCII error message.
  ******************************************************************************
  */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/* Frame bytes */
#define PROTOCOL_SYNC1          0xAAu
#define PROTOCOL_SYNC2          0x55u
#define PROTOCOL_PAYLOAD_MAX    32u
#define PROTOCOL_FRAME_MAX      (PROTOCOL_PAYLOAD_MAX + 5u)

/* Frame types */
#define PROTOCOL_TYPE_PING      0x01u  /* PC -> stand: are you there?         */
#define PROTOCOL_TYPE_PONG      0x02u  /* stand -> PC: version string         */
#define PROTOCOL_TYPE_SCALE     0x03u  /* PC -> stand: set scale factors      */
#define PROTOCOL_TYPE_SCALE_OK  0x04u  /* stand -> PC: scale factors applied  */
#define PROTOCOL_TYPE_DATA      0x05u  /* stand -> PC: field vector sample    */
#define PROTOCOL_TYPE_TEXT      0x06u  /* stand -> PC: information message    */
#define PROTOCOL_TYPE_ERR       0x07u  /* stand -> PC: error message          */

/* DATA payload layout: 3 x int16 + uint16 + flags = 9 bytes */
#define PROTOCOL_DATA_LEN       9u

/* Limits of the scale factors sent by the client program */
#define PROTOCOL_SCALE_MIN_PCT  0u
#define PROTOCOL_SCALE_MAX_PCT  200u

/* Decoder state (one instance per receive channel) */
typedef struct
{
    uint8_t  state;                     /* PROTOCOL_RX_x                     */
    uint8_t  len;                       /* payload length from the header    */
    uint8_t  type;                      /* frame type from the header        */
    uint8_t  payload[PROTOCOL_PAYLOAD_MAX];
    uint8_t  pos;                       /* bytes of the payload collected    */
} ProtocolRx;

#define PROTOCOL_RX_SYNC1   0u
#define PROTOCOL_RX_SYNC2   1u
#define PROTOCOL_RX_LEN     2u
#define PROTOCOL_RX_TYPE    3u
#define PROTOCOL_RX_PAYLOAD 4u
#define PROTOCOL_RX_CRC     5u

/* A fully received frame (valid CRC) */
typedef struct
{
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTOCOL_PAYLOAD_MAX];
} ProtocolFrame;

/* CRC-8 (poly 0x07, init 0x00) - identical implementation on both sides */
uint8_t protocol_crc8(const uint8_t *data, uint16_t len);

/* Resets the frame decoder. */
void protocol_rx_init(ProtocolRx *rx);

/*
 * Feeds one received byte to the decoder. Returns true when a complete
 * frame with a valid CRC has been assembled (rx->frame is then filled);
 * damaged frames are silently discarded.
 */
bool protocol_rx_byte(ProtocolRx *rx, uint8_t byte, ProtocolFrame *frame);

/*
 * Serializes a frame into out (must hold at least len + 5 bytes) and
 * returns the total frame length.
 */
uint16_t protocol_frame(uint8_t type, const uint8_t *payload, uint8_t len,
                        uint8_t *out);

#endif /* PROTOCOL_H */
