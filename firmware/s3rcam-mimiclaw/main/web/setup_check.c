#include "setup_check.h"

#include <ctype.h>
#include <string.h>

char *setup_trim(char *s)
{
    while (*s && isspace((unsigned char)*s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
    return s;
}

bool setup_key_equal(const char *a, const char *b)
{
    size_t n = strlen(b);
    if (n == 0 || strlen(a) != n) return false;
    unsigned char diff = 0;
    for (size_t i = 0; i < n; i++) diff |= (unsigned char)(a[i] ^ b[i]);
    return diff == 0;
}

static bool token_char(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           (c >= '0' && c <= '9') || c == '-' || c == '_';
}

bool setup_api_key_ok(const char *s)
{
    size_t n = strlen(s);
    if (strncmp(s, "sk-ant-", 7) != 0 || n < 20 || n >= 320) return false;
    for (size_t i = 0; i < n; i++) if (!token_char(s[i])) return false;
    return true;
}

bool setup_tg_token_ok(const char *s)
{
    size_t n = strlen(s), d = 0;
    if (n >= 128) return false;
    while (s[d] >= '0' && s[d] <= '9') d++;
    if (d < 5 || s[d] != ':') return false;
    if (n - d - 1 < 30) return false;
    for (size_t i = d + 1; i < n; i++) if (!token_char(s[i])) return false;
    return true;
}

bool setup_quick_boot(uint8_t prev, bool power_on, uint8_t *next)
{
    if (!power_on) {          /* 書き込み後の再起動・異常終了などは数えない */
        *next = 0;
        return false;
    }
    if (prev >= SETUP_QUICK_BOOTS) prev = 0;      /* 壊れた値は捨てる */
    if (prev + 1 >= SETUP_QUICK_BOOTS) {
        *next = 0;
        return true;
    }
    *next = (uint8_t)(prev + 1);
    return false;
}
