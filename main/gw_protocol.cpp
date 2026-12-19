#include "gw_protocol.h"
#include <string.h>
#include <strings.h>
#include <stdlib.h>

uint16_t gw_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) crc = (uint16_t)((crc >> 1) ^ 0xA001);
            else              crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

uint16_t gw_frame_build(uint8_t type, uint16_t seq, const char *payload,
                        uint8_t *out, uint16_t out_size)
{
    uint16_t plen = payload ? (uint16_t)strlen(payload) : 0;
    uint16_t total = (uint16_t)(plen + GW_FRAME_OVERHEAD);
    if (plen > GW_FRAME_MAX_PAYLOAD) return 0;
    if (out_size < total) return 0;

    uint16_t p = 0;
    out[p++] = GW_FRAME_HEAD0;
    out[p++] = GW_FRAME_HEAD1;
    out[p++] = GW_FRAME_VER;
    out[p++] = type;
    out[p++] = (uint8_t)(seq >> 8);
    out[p++] = (uint8_t)(seq & 0xFF);
    out[p++] = (uint8_t)(plen >> 8);
    out[p++] = (uint8_t)(plen & 0xFF);
    if (plen > 0) memcpy(&out[p], payload, plen);
    p += plen;

    /* CRC 覆盖 ver ~ payload（out[2] 起 6+plen 字节），低字节在前 */
    uint16_t crc = gw_crc16(&out[2], (uint16_t)(6 + plen));
    out[p++] = (uint8_t)(crc & 0xFF);
    out[p++] = (uint8_t)(crc >> 8);
    return p;
}

void GwFrameParser::reset()
{
    m_state = ST_HEAD0;
    m_pos = 0;
    m_len = 0;
    m_seq = 0;
    m_crc = 0;
    m_type = 0;
}

void GwFrameParser::feed(const uint8_t *data, uint16_t len, FrameCb cb)
{
    for (uint16_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        switch (m_state) {
        case ST_HEAD0:
            if (b == GW_FRAME_HEAD0) m_state = ST_HEAD1;
            break;

        case ST_HEAD1:
            if (b == GW_FRAME_HEAD1)      m_state = ST_VER;
            else if (b == GW_FRAME_HEAD0) m_state = ST_HEAD1;
            else                          m_state = ST_HEAD0;
            break;

        case ST_VER:
            if (b != GW_FRAME_VER) { m_state = ST_HEAD0; break; }
            m_buf[0] = b;
            m_state = ST_TYPE;
            break;

        case ST_TYPE:
            m_buf[1] = b;
            m_type = b;
            m_state = ST_SEQ_H;
            break;

        case ST_SEQ_H:
            m_buf[2] = b;
            m_seq = (uint16_t)((uint16_t)b << 8);
            m_state = ST_SEQ_L;
            break;

        case ST_SEQ_L:
            m_buf[3] = b;
            m_seq |= b;
            m_state = ST_LEN_H;
            break;

        case ST_LEN_H:
            m_buf[4] = b;
            m_len = (uint16_t)((uint16_t)b << 8);
            m_state = ST_LEN_L;
            break;

        case ST_LEN_L:
            m_buf[5] = b;
            m_len |= b;
            if (m_len > GW_FRAME_MAX_PAYLOAD) { m_state = ST_HEAD0; break; }
            m_pos = 0;
            m_state = (m_len > 0) ? ST_PAYLOAD : ST_CRC_L;
            break;

        case ST_PAYLOAD:
            m_buf[6 + m_pos] = b;
            m_pos++;
            if (m_pos >= m_len) m_state = ST_CRC_L;
            break;

        case ST_CRC_L:
            m_crc = b;
            m_state = ST_CRC_H;
            break;

        case ST_CRC_H:
        {
            m_crc |= (uint16_t)((uint16_t)b << 8);
            uint16_t calc = gw_crc16(m_buf, (uint16_t)(6 + m_len));
            m_state = ST_HEAD0;
            if (calc != m_crc) { m_crc_errors++; break; }
            m_buf[6 + m_len] = '\0';
            m_frames_ok++;
            if (cb) cb(m_type, m_seq, &m_buf[6], m_len);
            break;
        }

        default:
            m_state = ST_HEAD0;
            break;
        }
    }
}

/* ---------------- cJSON 小工具 ---------------- */

static const char *action_from_string(const char *s)
{
    if (s == NULL) return NULL;
    if (strcasecmp(s, "on") == 0 || strcasecmp(s, "true") == 0 ||
        strcmp(s, "1") == 0 || strcasecmp(s, "open") == 0) return "on";
    if (strcasecmp(s, "off") == 0 || strcasecmp(s, "false") == 0 ||
        strcmp(s, "0") == 0 || strcasecmp(s, "close") == 0) return "off";
    if (strcasecmp(s, "toggle") == 0 || strcasecmp(s, "flip") == 0) return "toggle";
    return NULL;
}

const char *gw_action_from_json(const cJSON *v)
{
    if (v == NULL) return NULL;
    if (cJSON_IsBool(v))   return cJSON_IsTrue(v) ? "on" : "off";
    if (cJSON_IsNumber(v)) return (v->valuedouble != 0.0) ? "on" : "off";
    if (cJSON_IsString(v)) return action_from_string(v->valuestring);
    if (cJSON_IsObject(v)) {
        const cJSON *a = cJSON_GetObjectItem(v, "action");
        if (a) { const char *r = gw_action_from_json(a); if (r) return r; }
        const cJSON *o = cJSON_GetObjectItem(v, "onoff");
        if (o) { const char *r = gw_action_from_json(o); if (r) return r; }
        const cJSON *s = cJSON_GetObjectItem(v, "state");
        if (s) { const char *r = gw_action_from_json(s); if (r) return r; }
        const cJSON *val = cJSON_GetObjectItem(v, "value");
        if (val) { const char *r = gw_action_from_json(val); if (r) return r; }
        const cJSON *cmd = cJSON_GetObjectItem(v, "cmd");
        if (cmd) { const char *r = gw_action_from_json(cmd); if (r) return r; }
    }
    return NULL;
}

bool gw_get_int(const cJSON *obj, const char *key, long *out)
{
    if (!cJSON_IsObject(obj)) return false;
    const cJSON *v = cJSON_GetObjectItem(obj, key);
    if (v == NULL) return false;
    if (cJSON_IsNumber(v)) { *out = (long)v->valuedouble; return true; }
    if (cJSON_IsString(v) && v->valuestring) {
        char *end = NULL;
        long x = strtol(v->valuestring, &end, 10);
        if (end != v->valuestring) { *out = x; return true; }
    }
    if (cJSON_IsBool(v)) { *out = cJSON_IsTrue(v) ? 1 : 0; return true; }
    return false;
}

bool gw_get_num(const cJSON *obj, const char *key, double *out)
{
    if (!cJSON_IsObject(obj)) return false;
    const cJSON *v = cJSON_GetObjectItem(obj, key);
    if (v == NULL) return false;
    if (cJSON_IsNumber(v)) { *out = v->valuedouble; return true; }
    if (cJSON_IsBool(v))   { *out = cJSON_IsTrue(v) ? 1.0 : 0.0; return true; }
    return false;
}
