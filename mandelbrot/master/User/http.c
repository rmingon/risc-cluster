#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "eth_driver.h"
#include "http.h"
#include "mandel.h"
#include "page.h"

#define CONN_TIMEOUT_MS 5000

extern volatile uint32_t g_ms;

typedef struct {
    uint8_t used;
    uint8_t slot;
    uint8_t hdr_len;
    uint8_t hdr_pos;
    char hdr[128];
    const uint8_t *body;
    uint32_t body_len;
    uint32_t t0;
} conn_t;

static uint8_t listen_id = 0xFF;
static conn_t conns[WCHNET_MAX_SOCKET_NUM];
static uint8_t rx_buf[WCHNET_NUM_TCP][WCHNET_TCP_MSS];
static uint8_t slot_used[WCHNET_NUM_TCP];
static char req[256];
static char json[2048];

void Http_Init(void)
{
    SOCK_INF s;
    uint8_t err;

    memset(&s, 0, sizeof(s));
    s.SourPort = HTTP_PORT;
    s.ProtoType = PROTO_TYPE_TCP;
    err = WCHNET_SocketCreat(&listen_id, &s);
    if (err == WCHNET_ERR_SUCCESS)
        err = WCHNET_SocketListen(listen_id);
    if (err != WCHNET_ERR_SUCCESS) {
        printf("http: listen failed %02X\r\n", err);
        listen_id = 0xFF;
        return;
    }
    printf("http: listening on port %d\r\n", HTTP_PORT);
}

static void reply(uint8_t id, const char *type, const void *body, uint32_t len)
{
    conn_t *c = &conns[id];

    c->hdr_len = snprintf(c->hdr, sizeof(c->hdr),
        "HTTP/1.0 200 OK\r\nContent-Type: %s\r\nContent-Length: %lu\r\n"
        "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        type, (unsigned long)len);
    c->hdr_pos = 0;
    c->body = body;
    c->body_len = len;
}

static void not_found(uint8_t id)
{
    conn_t *c = &conns[id];

    c->hdr_len = snprintf(c->hdr, sizeof(c->hdr),
        "HTTP/1.0 404 Not Found\r\nConnection: close\r\n\r\n");
    c->hdr_pos = 0;
    c->body = NULL;
    c->body_len = 0;
}

static long arg(const char *q, const char *name, long def)
{
    int n = strlen(name);

    while (q && *q) {
        if (!strncmp(q, name, n) && q[n] == '=')
            return strtol(q + n + 1, NULL, 10);
        q = strchr(q, '&');
        if (q)
            q++;
    }
    return def;
}

static void handle(uint8_t id, char *r)
{
    char *path, *query, *end;

    if (strncmp(r, "GET ", 4)) {
        not_found(id);
        return;
    }
    path = r + 4;
    end = strchr(path, ' ');
    if (end)
        *end = 0;
    query = strchr(path, '?');
    if (query)
        *query++ = 0;

    if (!strcmp(path, "/")) {
        reply(id, "text/html", page_html, sizeof(page_html) - 1);
    } else if (!strcmp(path, "/status")) {
        int len = Mandel_Status(json, sizeof(json));
        reply(id, "application/json", json, len);
    } else if (!strcmp(path, "/img")) {
        reply(id, "application/octet-stream", mandel_img, sizeof(mandel_img));
    } else if (!strcmp(path, "/start")) {
        Mandel_Start(arg(query, "x", 0), arg(query, "y", 0),
                     arg(query, "d", 0), arg(query, "it", 64));
        reply(id, "text/plain", "ok", 2);
    } else {
        not_found(id);
    }
}

static void receive(uint8_t id)
{
    uint32_t len = WCHNET_SocketRecvLen(id, NULL);
    uint32_t n;

    if (!len)
        return;

    n = len < sizeof(req) - 1 ? len : sizeof(req) - 1;
    WCHNET_SocketRecv(id, (uint8_t *)req, &n);
    req[n] = 0;
    len -= n;
    if (len)
        WCHNET_SocketRecv(id, NULL, &len);

    if (conns[id].hdr_len)
        return;

    char *eol = strchr(req, '\r');
    if (eol)
        *eol = 0;
    handle(id, req);
}

static void free_conn(uint8_t id)
{
    if (conns[id].used)
        slot_used[conns[id].slot] = 0;
    conns[id].used = 0;
}

int Http_SockInt(uint8_t id, uint8_t intstat)
{
    conn_t *c = &conns[id];

    if (listen_id == 0xFF || id == listen_id)
        return 0;

    if (intstat & SINT_STAT_CONNECT) {
        // socket accepted by the listen one
        uint8_t slot;

        if (SocketInf[id].ProtoType != PROTO_TYPE_TCP)
            return 0;
        for (slot = 0; slot < WCHNET_NUM_TCP && slot_used[slot]; slot++)
            ;
        if (slot == WCHNET_NUM_TCP) {
            WCHNET_SocketClose(id, TCP_CLOSE_RST);
            return 1;
        }
        memset(c, 0, sizeof(*c));
        c->used = 1;
        c->slot = slot;
        c->t0 = g_ms;
        slot_used[slot] = 1;
        WCHNET_ModifyRecvBuf(id, (uint32_t)rx_buf[slot], WCHNET_TCP_MSS);
    }
    if (!c->used)
        return 0;

    if (intstat & SINT_STAT_RECV)
        receive(id);
    if (intstat & (SINT_STAT_DISCONNECT | SINT_STAT_TIM_OUT))
        free_conn(id);
    return 1;
}

static void close_conn(uint8_t id)
{
    free_conn(id);
    WCHNET_SocketClose(id, TCP_CLOSE_NORMAL);
}

void Http_Task(void)
{
    for (uint8_t id = 0; id < WCHNET_MAX_SOCKET_NUM; id++) {
        conn_t *c = &conns[id];
        uint32_t len;

        if (!c->used)
            continue;

        if (!c->hdr_len) {
            if (g_ms - c->t0 > CONN_TIMEOUT_MS)
                close_conn(id);
            continue;
        }

        if (c->hdr_pos < c->hdr_len) {
            len = c->hdr_len - c->hdr_pos;
            if (WCHNET_SocketSend(id, (uint8_t *)c->hdr + c->hdr_pos, &len) == WCHNET_ERR_SUCCESS)
                c->hdr_pos += len;
            if (c->hdr_pos < c->hdr_len)
                continue;
        }

        if (c->body_len) {
            len = c->body_len;
            if (WCHNET_SocketSend(id, (uint8_t *)c->body, &len) == WCHNET_ERR_SUCCESS) {
                c->body += len;
                c->body_len -= len;
            }
        }

        if (!c->body_len)
            close_conn(id);
        else if (g_ms - c->t0 > CONN_TIMEOUT_MS * 2)
            close_conn(id);
    }
}
