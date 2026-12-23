#include "telegram_cmd.h"

#include <string.h>

/* "/model@botname 2" の @botname を読み飛ばし、後ろの引数を返す */
static const char *skip_to_arg(const char *p)
{
    if (*p == '@') {
        while (*p && *p != ' ' && *p != '\n') p++;
    }
    while (*p == ' ' || *p == '\n') p++;
    return p;
}

static int ends_word(char c)
{
    return c == '\0' || c == ' ' || c == '\n' || c == '@';
}

tg_cmd_t tg_cmd_parse(const char *text, const char **arg)
{
    static const char empty[] = "";
    *arg = empty;
    if (!text) return TG_CMD_NONE;

    if (strncmp(text, "/reset", 6) == 0 && ends_word(text[6])) {
        *arg = skip_to_arg(text + 6);
        return TG_CMD_RESET;
    }
    if (strncmp(text, "/setting", 8) == 0) {
        /* "s" の打ち忘れ（/setting）も受け付ける */
        const char *p = text + (text[8] == 's' ? 9 : 8);
        if (ends_word(*p)) {
            *arg = skip_to_arg(p);
            return TG_CMD_SETTINGS;
        }
    }
    if (strncmp(text, "/model", 6) == 0) {
        const char *p = text + 6;
        if (ends_word(*p)) {
            *arg = skip_to_arg(p);
            return TG_CMD_MODEL;
        }
        /* 一覧の "/model1" はタップするとそのまま送られる。"@botname" が付くこともある。 */
        if (*p >= '0' && *p <= '9' && ends_word(p[1])) {
            static const char *digits[] = {"0","1","2","3","4","5","6","7","8","9"};
            *arg = digits[*p - '0'];
            return TG_CMD_MODEL;
        }
    }
    return TG_CMD_NONE;
}
