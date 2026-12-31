/**
  ******************************************************************************
  * @file    protocol.c
  * @brief   Frame codec of the stand <-> PC protocol. See protocol.h.
  ******************************************************************************
  */
#include "protocol.h"

#include <string.h>

uint8_t protocol_crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00u;
    uint16_t i;
    uint8_t bit;

    for (i = 0u; i < len; i++)
    {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; bit++)
        {
            if ((crc & 0x80u) != 0u)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

void protocol_rx_init(ProtocolRx *rx)
{
    rx->state = PROTOCOL_RX_SYNC1;
    rx->len = 0u;
    rx->type = 0u;
    rx->pos = 0u;
}

bool protocol_rx_byte(ProtocolRx *rx, uint8_t byte, ProtocolFrame *frame)
{
    switch (rx->state)
    {
    case PROTOCOL_RX_SYNC1:
        if (byte == PROTOCOL_SYNC1)
        {
            rx->state = PROTOCOL_RX_SYNC2;
        }
        break;

    case PROTOCOL_RX_SYNC2:
        if (byte == PROTOCOL_SYNC2)
        {
            rx->state = PROTOCOL_RX_LEN;
        }
        else if (byte == PROTOCOL_SYNC1)
        {
            rx->state = PROTOCOL_RX_SYNC2; /* AA AA 55 ... - stay in sync */
        }
        else
        {
            rx->state = PROTOCOL_RX_SYNC1;
        }
        break;

    case PROTOCOL_RX_LEN:
        if (byte <= PROTOCOL_PAYLOAD_MAX)
        {
            rx->len = byte;
            rx->pos = 0u;
            rx->state = PROTOCOL_RX_TYPE;
        }
        else
        {
            rx->state = PROTOCOL_RX_SYNC1; /* impossible length - resync */
        }
        break;

    case PROTOCOL_RX_TYPE:
        rx->type = byte;
        rx->state = (rx->len != 0u) ? PROTOCOL_RX_PAYLOAD : PROTOCOL_RX_CRC;
        break;

    case PROTOCOL_RX_PAYLOAD:
        rx->payload[rx->pos] = byte;
        rx->pos++;
        if (rx->pos >= rx->len)
        {
            rx->state = PROTOCOL_RX_CRC;
        }
        break;

    case PROTOCOL_RX_CRC:
    {
        uint8_t crc_buf[PROTOCOL_PAYLOAD_MAX + 1u];
        uint8_t crc;

        crc_buf[0] = rx->type;
        memcpy(crc_buf + 1, rx->payload, rx->len);
        crc = protocol_crc8(crc_buf, (uint16_t)(rx->len + 1u));

        rx->state = PROTOCOL_RX_SYNC1;
        if (crc == byte)
        {
            frame->type = rx->type;
            frame->len = rx->len;
            memcpy(frame->payload, rx->payload, rx->len);
            return true;
        }
        break;
    }

    default:
        rx->state = PROTOCOL_RX_SYNC1;
        break;
    }
    return false;
}

uint16_t protocol_frame(uint8_t type, const uint8_t *payload, uint8_t len,
                        uint8_t *out)
{
    uint8_t crc_buf[PROTOCOL_PAYLOAD_MAX + 1u];
    uint16_t pos = 0u;

    crc_buf[0] = type;
    for (pos = 0u; pos < len; pos++)
    {
        crc_buf[pos + 1u] = payload[pos];
    }

    out[0] = PROTOCOL_SYNC1;
    out[1] = PROTOCOL_SYNC2;
    out[2] = len;
    out[3] = type;
    for (pos = 0u; pos < len; pos++)
    {
        out[4u + pos] = payload[pos];
    }
    out[4u + len] = protocol_crc8(crc_buf, (uint16_t)(len + 1u));
    return (uint16_t)(len + 5u);
}
