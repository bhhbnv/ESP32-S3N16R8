/*
 * gw_sha256.h —— 自带 SHA-256（新大陆云平台安全鉴权用）
 * 仅在 config.h 的 CLOUD_AUTH_MODE == 1 时编译；默认走普通鉴权，用不到。
 */
#ifndef GW_SHA256_H
#define GW_SHA256_H

#include <stddef.h>

/* 计算字符串 in 的 SHA-256，结果以小写十六进制写入 out（建议 ≥65 字节） */
void gw_sha256_hex(const char *in, char *out, size_t out_size);

#endif /* GW_SHA256_H */
