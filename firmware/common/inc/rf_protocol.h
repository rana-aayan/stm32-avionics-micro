#ifndef RF_PROTOCOL_H
#define RF_PROTOCOL_H

#include <stdint.h>

#define RF_SYNC_HEADER      0xAAU
#define RF_FAILSAFE_MS      250U

/* Control flags bitmask */
#define RF_FLAG_ARM_REQ     (1U << 0)
#define RF_FLAG_KILL        (1U << 1)
#define RF_FLAG_ANGLE_MODE  (1U << 2)

typedef struct __attribute__((packed)) {
    uint8_t  header;      /* 0xAA sync byte */
    uint8_t  seq_num;     /* Rolling sequence counter */
    uint16_t throttle;    /* 0 - 1000 */
    int16_t  roll;        /* -500 - +500 */
    int16_t  pitch;       /* -500 - +500 */
    int16_t  yaw;         /* -500 - +500 */
    uint8_t  flags;       /* RF_FLAG_* bitmask */
    uint16_t crc16;       /* CRC-16/CCITT-FALSE */
} rf_control_packet_t;

#endif /* RF_PROTOCOL_H */
