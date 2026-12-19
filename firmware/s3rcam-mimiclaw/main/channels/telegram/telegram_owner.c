#include "telegram_owner.h"

#include <string.h>

static void copy_id(char *dst, const char *src)
{
    size_t n = 0;
    if (src) {
        while (src[n] && n < TG_OWNER_ID_MAX - 1) {
            dst[n] = src[n];
            n++;
        }
    }
    dst[n] = '\0';
}

void tg_owner_state_init(tg_owner_state_t *st, const char *owner_or_null)
{
    memset(st, 0, sizeof(*st));
    copy_id(st->owner, owner_or_null);
}

bool tg_owner_is_start_cmd(const char *text)
{
    if (!text || strncmp(text, "/start", 6) != 0) {
        return false;
    }
    char c = text[6];
    return c == '\0' || c == ' ' || c == '@' || c == '\n';
}

static bool refused_contains(const tg_owner_state_t *st, const char *chat_id)
{
    for (size_t i = 0; i < TG_OWNER_REFUSED_MAX; i++) {
        if (st->refused[i][0] && strcmp(st->refused[i], chat_id) == 0) {
            return true;
        }
    }
    return false;
}

tg_owner_action_t tg_owner_decide(tg_owner_state_t *st, const char *chat_id,
                                  const char *chat_type, const char *text)
{
    if (!chat_id || !chat_id[0]) {
        return TG_OWNER_IGNORE;
    }

    if (st->owner[0] == '\0') {
        if (!tg_owner_is_start_cmd(text)) {
            return TG_OWNER_NEED_START;
        }
        /* Only a one-to-one chat may become the owner: in a group, every
         * member would be able to drive the robot. */
        if (!chat_type || strcmp(chat_type, "private") != 0) {
            return TG_OWNER_NOT_PRIVATE;
        }
        copy_id(st->owner, chat_id);
        memset(st->refused, 0, sizeof(st->refused));
        st->refused_idx = 0;
        return TG_OWNER_CLAIMED;
    }

    if (strcmp(st->owner, chat_id) == 0) {
        return TG_OWNER_FORWARD;
    }

    /* Stranger: answer once (so a mistaken user knows why), then stay quiet
     * so the robot cannot be used to spam replies. */
    if (refused_contains(st, chat_id)) {
        return TG_OWNER_IGNORE;
    }
    copy_id(st->refused[st->refused_idx], chat_id);
    st->refused_idx = (st->refused_idx + 1) % TG_OWNER_REFUSED_MAX;
    return TG_OWNER_REFUSE;
}
