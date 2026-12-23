#include "rc_cert.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "mbedtls/ecp.h"
#include "mbedtls/error.h"
#include "mbedtls/oid.h"
#include "mbedtls/pk.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/sha256.h"
#include "mbedtls/x509_crt.h"

/* 有効期間は固定。生成時のロボットの時計は合っていないことがある（NTP前は1970年）ため使わない。
 * 開始日を2019-07-01より前にしているのは、Appleがそれ以降に発行された証明書の有効期間を
 * 825日以内に制限しているため（長期間使うロボットで期限切れの警告を増やさない）。 */
#define RC_CERT_NOT_BEFORE  "20190101000000"
#define RC_CERT_NOT_AFTER   "20491231235959"
#define RC_CERT_SERIAL_LEN  16

#define TRY(x) do { if ((ret = (x)) != 0) goto out; } while (0)

static int content_sha256(const rc_cert_t *c, uint8_t out[32])
{
    const size_t off = offsetof(rc_cert_t, key_len);
    return mbedtls_sha256((const unsigned char *)c + off, sizeof(*c) - off, out, 0);
}

int rc_cert_generate(rc_cert_t *out, const char *name, rc_cert_rng_t rng, void *rng_ctx)
{
    int ret;
    char dn[96], dns_local[72];
    unsigned char serial[RC_CERT_SERIAL_LEN];
    mbedtls_pk_context pk;
    mbedtls_x509write_cert w;

    memset(out, 0, sizeof(*out));
    mbedtls_pk_init(&pk);
    mbedtls_x509write_crt_init(&w);

    int n1 = snprintf(dn, sizeof(dn), "CN=%s,O=DMC AI-Mobility Challenge", name);
    int n2 = snprintf(dns_local, sizeof(dns_local), "%s.local", name);
    if (n1 <= 0 || n1 >= (int)sizeof(dn) || n2 <= 0 || n2 >= (int)sizeof(dns_local)) {
        ret = MBEDTLS_ERR_X509_BAD_INPUT_DATA;
        goto out;
    }

    TRY(mbedtls_pk_setup(&pk, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)));
    TRY(mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(pk), rng, rng_ctx));

    /* シリアルは証明書ごとに変える（発行者名とシリアルが同じ別の証明書はブラウザが拒否する）。
     * 先頭は正の数・先頭バイト非0になるようにする。 */
    TRY(rng(rng_ctx, serial, sizeof(serial)));
    serial[0] = (serial[0] & 0x7F) | 0x40;

    mbedtls_x509write_crt_set_version(&w, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&w, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&w, &pk);
    mbedtls_x509write_crt_set_issuer_key(&w, &pk);
    TRY(mbedtls_x509write_crt_set_serial_raw(&w, serial, sizeof(serial)));
    TRY(mbedtls_x509write_crt_set_validity(&w, RC_CERT_NOT_BEFORE, RC_CERT_NOT_AFTER));
    TRY(mbedtls_x509write_crt_set_subject_name(&w, dn));
    TRY(mbedtls_x509write_crt_set_issuer_name(&w, dn));

    /* ブラウザが「警告を越えて開ける」ための属性。
     * digitalSignature が無いとChromeは続行ボタンの出ないエラーにする。
     * iOSは serverAuth と DNS名(SAN) を要求する。 */
    TRY(mbedtls_x509write_crt_set_basic_constraints(&w, 0, -1));
    TRY(mbedtls_x509write_crt_set_key_usage(&w, MBEDTLS_X509_KU_DIGITAL_SIGNATURE));
    mbedtls_asn1_sequence eku = { 0 };
    eku.buf.tag = MBEDTLS_ASN1_OID;
    eku.buf.p   = (unsigned char *)MBEDTLS_OID_SERVER_AUTH;
    eku.buf.len = MBEDTLS_OID_SIZE(MBEDTLS_OID_SERVER_AUTH);
    TRY(mbedtls_x509write_crt_set_ext_key_usage(&w, &eku));

    mbedtls_x509_san_list san_local = { 0 }, san_name = { 0 };
    san_local.node.type = MBEDTLS_X509_SAN_DNS_NAME;
    san_local.node.san.unstructured_name.p   = (unsigned char *)dns_local;
    san_local.node.san.unstructured_name.len = strlen(dns_local);
    san_name.node.type = MBEDTLS_X509_SAN_DNS_NAME;
    san_name.node.san.unstructured_name.p    = (unsigned char *)name;
    san_name.node.san.unstructured_name.len  = strlen(name);
    san_name.next = &san_local;
    TRY(mbedtls_x509write_crt_set_subject_alternative_name(&w, &san_name));

    /* mbedtlsのDER書き出しはバッファの末尾に詰められる → 先頭へ移す */
    ret = mbedtls_pk_write_key_der(&pk, out->key, sizeof(out->key));
    if (ret <= 0) { ret = ret ? ret : MBEDTLS_ERR_X509_FATAL_ERROR; goto out; }
    out->key_len = (uint16_t)ret;
    memmove(out->key, out->key + sizeof(out->key) - ret, ret);
    mbedtls_platform_zeroize(out->key + ret, sizeof(out->key) - ret);

    ret = mbedtls_x509write_crt_der(&w, out->crt, sizeof(out->crt), rng, rng_ctx);
    if (ret <= 0) { ret = ret ? ret : MBEDTLS_ERR_X509_FATAL_ERROR; goto out; }
    out->crt_len = (uint16_t)ret;
    memmove(out->crt, out->crt + sizeof(out->crt) - ret, ret);
    memset(out->crt + ret, 0, sizeof(out->crt) - ret);
    ret = content_sha256(out, out->sha256);

out:
    mbedtls_x509write_crt_free(&w);
    mbedtls_pk_free(&pk);
    if (ret != 0) mbedtls_platform_zeroize(out, sizeof(*out));
    return ret;
}

int rc_cert_check(const rc_cert_t *c, rc_cert_rng_t rng, void *rng_ctx)
{
    if (c->key_len == 0 || c->key_len > sizeof(c->key) ||
        c->crt_len == 0 || c->crt_len > sizeof(c->crt)) {
        return MBEDTLS_ERR_X509_BAD_INPUT_DATA;
    }

    int ret;
    uint8_t sum[32];
    mbedtls_pk_context pk;
    mbedtls_x509_crt crt;
    mbedtls_pk_init(&pk);
    mbedtls_x509_crt_init(&crt);

    TRY(content_sha256(c, sum));
    if (memcmp(sum, c->sha256, sizeof(sum)) != 0) {
        ret = MBEDTLS_ERR_X509_CERT_VERIFY_FAILED;
        goto out;
    }
    TRY(mbedtls_pk_parse_key(&pk, c->key, c->key_len, NULL, 0, rng, rng_ctx));
    TRY(mbedtls_x509_crt_parse_der(&crt, c->crt, c->crt_len));
    if (mbedtls_pk_get_type(&pk) != MBEDTLS_PK_ECKEY || mbedtls_pk_get_bitlen(&pk) != 256) {
        ret = MBEDTLS_ERR_PK_TYPE_MISMATCH;
        goto out;
    }
    ret = mbedtls_pk_check_pair(&crt.pk, &pk, rng, rng_ctx);

out:
    mbedtls_x509_crt_free(&crt);
    mbedtls_pk_free(&pk);
    return ret;
}
