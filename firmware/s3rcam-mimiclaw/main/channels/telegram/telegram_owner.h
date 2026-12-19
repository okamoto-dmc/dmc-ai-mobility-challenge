#pragma once

/*
 * Telegram owner binding (pure logic, no ESP-IDF dependencies so it can be
 * unit-tested on the host).
 *
 * The first *private* chat that sends /start after a bot token is set becomes
 * the owner. Every other chat is refused. The owner is persisted by the caller
 * (telegram_bot.c stores it in NVS together with a hash of the bot token, so a
 * new token starts unclaimed again).
 */

#include <stdbool.h>
#include <stddef.h>

#define TG_OWNER_ID_MAX       32
#define TG_OWNER_REFUSED_MAX  16

typedef enum {
    TG_OWNER_FORWARD = 0,   /* owner's message: hand to the agent */
    TG_OWNER_CLAIMED,       /* this chat just became the owner (persist + greet) */
    TG_OWNER_NEED_START,    /* no owner yet and this was not /start: send a hint */
    TG_OWNER_NOT_PRIVATE,   /* no owner yet, /start from a group: explain, do not bind */
    TG_OWNER_REFUSE,        /* stranger: send a polite refusal (first time only) */
    TG_OWNER_IGNORE,        /* stranger already refused: drop silently */
} tg_owner_action_t;

typedef struct {
    char owner[TG_OWNER_ID_MAX];                       /* "" = unclaimed */
    char refused[TG_OWNER_REFUSED_MAX][TG_OWNER_ID_MAX]; /* ring of refused chats */
    size_t refused_idx;
} tg_owner_state_t;

/* Clear everything (owner and refusal memory). */
void tg_owner_state_init(tg_owner_state_t *st, const char *owner_or_null);

/* True if text is the /start command ("/start", "/start payload", "/start@bot"). */
bool tg_owner_is_start_cmd(const char *text);

/*
 * Decide what to do with one incoming message.
 *   chat_id   numeric chat id as string
 *   chat_type Telegram chat.type ("private", "group", "supergroup", "channel"); may be NULL
 *   text      message text or caption; may be NULL (photo without caption)
 * On TG_OWNER_CLAIMED, st->owner has already been set to chat_id.
 */
tg_owner_action_t tg_owner_decide(tg_owner_state_t *st, const char *chat_id,
                                  const char *chat_type, const char *text);
