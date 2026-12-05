#include <string.h>
#include "debug.h"
#include "eth_driver.h"
#include "i2c_bus.h"
#include "proto.h"

#define MASTER_VERSION  0x0100
#define RX_MAX          128
#define TX_MAX          (3 + 256)

static uint8_t sock;
static uint8_t opened = 0;

static uint8_t  rx_buf[RX_MAX];
static uint32_t rx_len;
static uint8_t  rx_ip[4];
static uint16_t rx_port;
static volatile uint8_t rx_pending = 0;

static uint8_t tx_buf[TX_MAX];
static uint8_t sock_buf[512];

static void udp_recv(struct _SOCK_INF *s, uint32_t ip, uint16_t port, uint8_t *buf, uint32_t len)
{
    (void)s;
    if (rx_pending || len < 3 || len > RX_MAX)
        return;

    for (int i = 0; i < 4; i++) {
        rx_ip[i] = ip & 0xFF;
        ip >>= 8;
    }
    rx_port = port;
    memcpy(rx_buf, buf, len);
    rx_len = len;
    rx_pending = 1;
}

void Proto_Open(void)
{
    SOCK_INF inf;
    uint8_t any[4] = {255, 255, 255, 255};
    uint8_t err;

    if (opened)
        return;

    memset(&inf, 0, sizeof(inf));
    memcpy(inf.IPAddr, any, 4);
    inf.DesPort = PROTO_PORT;
    inf.SourPort = PROTO_PORT;
    inf.ProtoType = PROTO_TYPE_UDP;
    inf.RecvBufLen = sizeof(sock_buf);
    inf.AppCallBack = udp_recv;

    err = WCHNET_SocketCreat(&sock, &inf);
    if (err != WCHNET_ERR_SUCCESS) {
        printf("udp socket error %02X\r\n", err);
        return;
    }
    WCHNET_ModifyRecvBuf(sock, (uint32_t)sock_buf, sizeof(sock_buf));
    opened = 1;
    printf("listening on udp %d\r\n", PROTO_PORT);
}

static uint8_t slave_result(uint8_t addr, int r, uint8_t *err)
{
    *err = 0;
    if (r == SLAVE_ERR_TIMEOUT)
        return ST_TIMEOUT;
    if (r)
        return ST_I2C_ERROR;
    if (I2C_ReadRegs(addr, REG_ERROR, err, 1))
        return ST_I2C_ERROR;
    return *err ? ST_SLAVE_ERROR : ST_OK;
}

static uint16_t crc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

static uint32_t handle(const uint8_t *req, uint32_t len)
{
    uint8_t op = req[1];
    uint8_t addr = req[2];
    const uint8_t *d = req + 3;
    uint32_t n = len - 3;
    uint8_t *out = tx_buf + 3;
    uint8_t err;
    int r;

    tx_buf[2] = ST_OK;

    switch (op) {
    case OP_PING:
        out[0] = MASTER_VERSION >> 8;
        out[1] = MASTER_VERSION & 0xFF;
        out[2] = bus_slave_count;
        return 3 + 3;

    case OP_SCAN:
        I2C_Scan();
        memcpy(out, bus_slaves, bus_slave_count);
        return 3 + bus_slave_count;

    case OP_WRITE:
        if (n < 2)
            break;
        if (I2C_WriteRegs(addr, d[0], d + 1, n - 1))
            tx_buf[2] = ST_I2C_ERROR;
        return 3;

    case OP_READ:
        if (n < 2 || d[1] == 0)
            break;
        if (I2C_ReadRegs(addr, d[0], out, d[1])) {
            tx_buf[2] = ST_I2C_ERROR;
            return 3;
        }
        return 3 + d[1];

    case OP_CMD: {
        uint16_t timeout;
        uint8_t regs[0x20];

        if (n < 3 || n - 3 > 0x70)
            break;
        timeout = (d[1] << 8) | d[2];
        if (timeout == 0)
            timeout = 1000;

        if (addr == 0) {
            uint32_t k = 3;
            for (uint8_t i = 0; i < bus_slave_count; i++) {
                uint8_t a = bus_slaves[i];
                r = Slave_Command(a, d[0], d + 3, n - 3, timeout);
                out[0] = a;
                out[1] = slave_result(a, r, &out[2]);
                out += 3;
                k += 3;
            }
            return k;
        }

        r = Slave_Command(addr, d[0], d + 3, n - 3, timeout);
        tx_buf[2] = slave_result(addr, r, &err);
        if (tx_buf[2] == ST_TIMEOUT || tx_buf[2] == ST_I2C_ERROR)
            return 3;
        if (I2C_ReadRegs(addr, 0, regs, sizeof(regs))) {
            tx_buf[2] = ST_I2C_ERROR;
            return 3;
        }
        out[0] = regs[REG_STATUS];
        out[1] = regs[REG_ERROR];
        memcpy(out + 2, regs + REG_ARGS, 16);
        return 3 + 18;
    }

    case OP_BOOT: {
        uint8_t status = 0;

        // app reboot, cmd reg read 0 again once the bootloader is up
        r = Slave_Command(addr, CMD_ENTER_BOOT, NULL, 0, 1000);
        if (r) {
            tx_buf[2] = slave_result(addr, r, &err);
            return 3;
        }
        if (I2C_ReadRegs(addr, REG_STATUS, &status, 1) ||
            (status != STATUS_BOOT && status != STATUS_UPDATING)) {
            tx_buf[2] = ST_SLAVE_ERROR;
            out[0] = status;
            return 4;
        }
        r = Slave_Command(addr, CMD_BOOT_START, NULL, 0, 500);
        tx_buf[2] = slave_result(addr, r, &out[0]);
        return tx_buf[2] == ST_SLAVE_ERROR ? 4 : 3;
    }

    case OP_CHUNK: {
        uint8_t p[REG_DATA - REG_ARGS + BOOT_CHUNK_MAX];
        uint8_t clen;
        uint16_t crc;

        if (n < 3 || n - 2 > BOOT_CHUNK_MAX)
            break;
        clen = n - 2;
        crc = crc16(d + 2, clen);
        memset(p, 0, sizeof(p));
        p[0] = d[0];
        p[1] = d[1];
        p[2] = clen;
        p[3] = crc >> 8;
        p[4] = crc & 0xFF;
        memcpy(p + (REG_DATA - REG_ARGS), d + 2, clen);

        r = Slave_Command(addr, CMD_BOOT_CHUNK, p, (REG_DATA - REG_ARGS) + clen, 500);
        tx_buf[2] = slave_result(addr, r, &out[0]);
        return tx_buf[2] == ST_SLAVE_ERROR ? 4 : 3;
    }

    case OP_FINISH:
        if (n != 8)
            break;
        r = Slave_Command(addr, CMD_BOOT_FINISH, d, 8, 2000);
        tx_buf[2] = slave_result(addr, r, &out[0]);
        return tx_buf[2] == ST_SLAVE_ERROR ? 4 : 3;
    }

    tx_buf[2] = ST_BAD_REQUEST;
    return 3;
}

void Proto_Task(void)
{
    uint32_t len;

    if (!rx_pending)
        return;

    tx_buf[0] = rx_buf[0];
    tx_buf[1] = rx_buf[1];
    len = handle(rx_buf, rx_len);

    WCHNET_SocketUdpSendTo(sock, tx_buf, &len, rx_ip, rx_port);
    rx_pending = 0;
}
