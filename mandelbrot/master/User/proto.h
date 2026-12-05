#ifndef __PROTO_H
#define __PROTO_H

#include <stdint.h>

/*
 * request: seq op addr data..
 * reply:   seq op status data..   (big endian)
 *
 * 01 PING                            -> version(2) slave_count
 * 02 SCAN                            -> addresses
 * 10 WRITE  reg bytes..
 * 11 READ   reg len                  -> bytes
 * 12 CMD    cmd timeout(2) params..  -> status error args[16]
 *           addr 0 = all slaves      -> (addr result error) for each
 * 20 BOOT
 * 21 CHUNK  offset(2) bytes(max 64)
 * 22 FINISH size(4) crc32(4)
 */

#define PROTO_PORT        1000

#define OP_PING           0x01
#define OP_SCAN           0x02
#define OP_WRITE          0x10
#define OP_READ           0x11
#define OP_CMD            0x12
#define OP_BOOT           0x20
#define OP_CHUNK          0x21
#define OP_FINISH         0x22

#define ST_OK             0x00
#define ST_BAD_REQUEST    0x01
#define ST_I2C_ERROR      0x02
#define ST_TIMEOUT        0x03
#define ST_SLAVE_ERROR    0x04    // data[0] = slave error

void Proto_Open(void);
void Proto_Task(void);

#endif
