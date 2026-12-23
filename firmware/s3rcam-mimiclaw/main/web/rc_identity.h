#pragma once
#include "esp_err.h"
#include "rc_cert.h"

/* このロボット専用のHTTPS鍵と証明書をNVSから読み出す。無い・壊れている場合は作って保存する。
 * Wi-Fi起動後に呼ぶこと（ハードウェア乱数のエントロピー源がRFのため）。
 * 失敗したら ESP_OK 以外を返す。呼び出し側はHTTPSだけを諦める（共通鍵の予備は持たない）。
 * 使い終わったら rc_identity_free() で消去・解放する。 */
esp_err_t rc_identity_get(rc_cert_t **out);
void rc_identity_free(rc_cert_t *c);
