#pragma once
/* RC用HTTPSの鍵と自己署名証明書を作る・検査する（mbedtlsのみに依存。PC上で単体テストできる）。
 * 鍵・証明書はどちらもDER形式。秘密鍵の中身はログに出さないこと。 */
#include <stddef.h>
#include <stdint.h>

#define RC_CERT_KEY_DER_MAX   160   /* P-256のSEC1形式は121バイト前後 */
#define RC_CERT_CRT_DER_MAX   768   /* 実際は500バイト前後 */

typedef struct {
    uint8_t  sha256[32];    /* 以下の全フィールドのSHA-256。保存値の破損検出用 */
    uint16_t key_len;
    uint16_t crt_len;
    uint8_t  key[RC_CERT_KEY_DER_MAX];
    uint8_t  crt[RC_CERT_CRT_DER_MAX];
} rc_cert_t;

typedef int (*rc_cert_rng_t)(void *ctx, unsigned char *buf, size_t len);

/* ECDSA P-256の鍵と自己署名証明書を作る。name はロボット名（"MimiClaw-XXXX"）。
 * 0=成功、それ以外はmbedtlsのエラー番号。失敗時は out を消去する。 */
int rc_cert_generate(rc_cert_t *out, const char *name, rc_cert_rng_t rng, void *rng_ctx);

/* 読み出した鍵と証明書が壊れておらず、互いに対応しているか。0=正常。 */
int rc_cert_check(const rc_cert_t *c, rc_cert_rng_t rng, void *rng_ctx);
