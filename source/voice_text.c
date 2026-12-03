/*
 * voice_text.c  --  The words of the spoken guidance, English and Japanese.
 *
 * voice_compose turns one guidance event into a list of phrase clips. voice_text
 * writes the same list as on-screen text, so what's shown and what's said can't
 * drift apart. Pure: no 3DS dependencies, tested on a PC.
 *
 * Japanese puts the distance first ("300メートル先、左方向です。"). English puts it
 * last ("Turn left in 300 meters."). Phrase ids are listed in docs/JAPANESE_NAVI.md.
 */

#include "voice.h"
#include "voice_phrases.h"

#include <stdio.h>
#include <string.h>

typedef struct {
    const char *en;
    const char *ja;
} PhraseText;

static const PhraseText g_phrases[VP_COUNT] = {
    [VP_NONE] = { "", "" },
    [VP_EN_TURN_LEFT] = { "Turn left", "" },
    [VP_EN_TURN_RIGHT] = { "Turn right", "" },
    [VP_EN_KEEP_LEFT] = { "Keep left", "" },
    [VP_EN_KEEP_RIGHT] = { "Keep right", "" },
    [VP_EN_SHARP_LEFT] = { "Sharp left", "" },
    [VP_EN_SHARP_RIGHT] = { "Sharp right", "" },
    [VP_EN_UTURN] = { "Make a U-turn", "" },
    [VP_EN_STRAIGHT] = { "Continue straight", "" },
    [VP_EN_MERGE] = { "Merge", "" },
    [VP_EN_ENTER_ROUNDABOUT] = { "Enter the roundabout", "" },
    [VP_EN_AT_ROUNDABOUT] = { "At the roundabout,", "" },
    [VP_EN_TAKE_EXIT] = { "take exit", "" },
    [VP_EN_TAKE_EXIT_START] = { "Take exit", "" },
    [VP_EN_TAKE_THE_EXIT] = { "Take the exit", "" },
    [VP_EN_IN] = { "in", "" },
    [VP_EN_AT_NEXT] = { "at the next intersection", "" },
    [VP_EN_ARRIVED] = { "You have arrived at your destination.", "" },
    [VP_EN_D100] = { "", "" },
    [VP_EN_D300] = { "300 meters", "" },
    [VP_EN_D700] = { "", "" },
    [VP_EN_D1KM] = { "1 kilometer", "" },
    [VP_EN_D2KM] = { "2 kilometers", "" },
    [VP_JA_D100] = { "", "" },
    [VP_JA_D300] = { "", "300メートル先、" },
    [VP_JA_D700] = { "", "" },
    [VP_JA_D1KM] = { "", "1キロメートル先、" },
    [VP_JA_D2KM] = { "", "2キロメートル先、" },
    [VP_JA_LEFT] = { "", "左方向です。" },
    [VP_JA_RIGHT] = { "", "右方向です。" },
    [VP_JA_SLIGHT_LEFT] = { "", "左斜め前方向です。" },
    [VP_JA_SLIGHT_RIGHT] = { "", "右斜め前方向です。" },
    [VP_JA_SHARP_LEFT] = { "", "左後方向です。" },
    [VP_JA_SHARP_RIGHT] = { "", "右後方向です。" },
    [VP_JA_UTURN] = { "", "Uターンしてください。" },
    [VP_JA_STRAIGHT] = { "", "そのまま直進してください。" },
    [VP_JA_MERGE] = { "", "合流してください。" },
    [VP_JA_NEXT_JCT] = { "", "" },
    [VP_JA_ENTER_ROUNDABOUT] = { "", "ロータリーに入ってください。" },
    [VP_JA_ROUNDABOUT] = { "", "ロータリーを" },
    [VP_JA_ROUNDABOUT_EXIT] = { "", "番目の出口です。" },
    [VP_JA_EXIT] = { "", "番出口です。" },
    [VP_JA_TAKE_THE_EXIT] = { "", "出口です。" },
    [VP_JA_ARRIVED] = { "", "目的地に到着しました。" },
    [VP_DIGIT_0] = { "", "" },
    [VP_DIGIT_1] = { "", "" },
    [VP_DIGIT_2] = { "", "" },
    [VP_DIGIT_3] = { "", "" },
    [VP_DIGIT_4] = { "", "" },
    [VP_DIGIT_5] = { "", "" },
    [VP_DIGIT_6] = { "", "" },
    [VP_DIGIT_7] = { "", "" },
    [VP_DIGIT_8] = { "", "" },
    [VP_DIGIT_9] = { "", "" },
    [VP_EN_D500] = { "500 meters", "" },
    [VP_EN_GOOD_MORNING] = { "Good morning.", "" },
    [VP_EN_HELLO] = { "Hello.", "" },
    [VP_EN_GOOD_EVENING] = { "Good evening.", "" },
    [VP_EN_ROUTE_START] = { "Starting route guidance.", "" },
    [VP_EN_TRAFFIC_RULES] = { "Please follow the actual traffic rules.", "" },
    [VP_EN_ROUTE_SEARCH] = { "Searching for a route. Please wait.", "" },
    [VP_EN_RETURN_IN] = { "In", "" },
    [VP_EN_METERS] = { "meters, return to the route.", "" },
    [VP_EN_REROUTE] = { "Recalculating the route.", "" },
    [VP_EN_OFF_ROUTE] = { "You are off the route.", "" },
    [VP_EN_GPS_LOST] = { "GPS signal lost.", "" },
    [VP_EN_GPS_BACK] = { "GPS signal restored.", "" },
    [VP_EN_BREAK] = { "Would you like to take a break?", "" },
    [VP_EN_NEAR_DEST] = { "Your destination is nearby.", "" },
    [VP_EN_THANKS] = { "Thank you for driving.", "" },
    [VP_EN_REMAIN_DIST] = { "Remaining distance", "" },
    [VP_EN_REMAIN_TIME] = { "Remaining time", "" },
    [VP_EN_KILOMETERS] = { "kilometers", "" },
    [VP_EN_MINUTES] = { "minutes", "" },
    [VP_EN_AHEAD] = { "Ahead,", "" },
    [VP_EN_TIME] = { "The time is", "" },
    [VP_EN_HOURS] = { "hours", "" },
    [VP_EN_DATE] = { "Today is", "" },
    [VP_EN_MONTH] = { "month", "" },
    [VP_EN_DAY] = { "day", "" },
    [VP_EN_REPEAT_NEXT] = { "Repeating the next guidance point.", "" },
    [VP_JA_D500] = { "", "500メートル先、" },
    [VP_JA_SOON] = { "", "まもなく、" },
    [VP_JA_KONOSAKI] = { "", "この先、" },
    [VP_JA_GOOD_MORNING] = { "", "おはようございます。" },
    [VP_JA_HELLO] = { "", "こんにちは。" },
    [VP_JA_GOOD_EVENING] = { "", "こんばんは。" },
    [VP_JA_ROUTE_START] = { "", "ルート案内を開始します。" },
    [VP_JA_TRAFFIC_RULES] = { "", "実際の交通規制に従って走行してください。" },
    [VP_JA_ROUTE_SEARCH] = { "", "ルートを探索します。しばらくお待ちください。" },
    [VP_JA_RETURN_IN] = { "", "あと" },
    [VP_JA_RETURN_TAIL] = { "", "メートルで元ルートに戻ります。" },
    [VP_JA_REROUTE] = { "", "ルートを再探索します。" },
    [VP_JA_OFF_ROUTE] = { "", "ルートから外れました。" },
    [VP_JA_GPS_LOST] = { "", "GPS信号を見失いました。" },
    [VP_JA_GPS_BACK] = { "", "GPS信号を回復しました。" },
    [VP_JA_BREAK] = { "", "そろそろ休憩しませんか。" },
    [VP_JA_NEAR_DEST] = { "", "まもなく目的地周辺です。" },
    [VP_JA_THANKS] = { "", "お疲れさまでした。" },
    [VP_JA_REMAIN_DIST] = { "", "残りの距離は" },
    [VP_JA_KILOMETERS] = { "", "キロメートルです。" },
    [VP_JA_REMAIN_TIME] = { "", "残り時間は" },
    [VP_JA_MINUTES] = { "", "分です。" },
    [VP_JA_TIME] = { "", "ただいまの時刻は" },
    [VP_JA_HOUR] = { "", "時" },
    [VP_JA_DATE] = { "", "ただいまの日付は" },
    [VP_JA_MONTH] = { "", "月" },
    [VP_JA_DAY] = { "", "日です。" },
    [VP_JA_REPEAT_NEXT] = { "", "次の案内地点を案内します。" },
    [VP_EN_NUM_0] = { "zero", "" },
    [VP_EN_NUM_1] = { "one", "" },
    [VP_EN_NUM_2] = { "two", "" },
    [VP_EN_NUM_3] = { "three", "" },
    [VP_EN_NUM_4] = { "four", "" },
    [VP_EN_NUM_5] = { "five", "" },
    [VP_EN_NUM_6] = { "six", "" },
    [VP_EN_NUM_7] = { "seven", "" },
    [VP_EN_NUM_8] = { "eight", "" },
    [VP_EN_NUM_9] = { "nine", "" },
    [VP_EN_NUM_10] = { "ten", "" },
    [VP_EN_NUM_11] = { "eleven", "" },
    [VP_EN_NUM_12] = { "twelve", "" },
    [VP_EN_NUM_13] = { "thirteen", "" },
    [VP_EN_NUM_14] = { "fourteen", "" },
    [VP_EN_NUM_15] = { "fifteen", "" },
    [VP_EN_NUM_16] = { "sixteen", "" },
    [VP_EN_NUM_17] = { "seventeen", "" },
    [VP_EN_NUM_18] = { "eighteen", "" },
    [VP_EN_NUM_19] = { "nineteen", "" },
    [VP_EN_TENS_20] = { "twenty", "" },
    [VP_EN_TENS_30] = { "thirty", "" },
    [VP_EN_TENS_40] = { "forty", "" },
    [VP_EN_TENS_50] = { "fifty", "" },
    [VP_EN_TENS_60] = { "sixty", "" },
    [VP_EN_TENS_70] = { "seventy", "" },
    [VP_EN_TENS_80] = { "eighty", "" },
    [VP_EN_TENS_90] = { "ninety", "" },
    [VP_EN_HUNDRED] = { "hundred", "" },
    [VP_EN_THOUSAND] = { "thousand", "" },
    [VP_EN_TO_DEST] = { "Distance to destination", "" },
    [VP_EN_ETA] = { "Estimated arrival is", "" },
    [VP_JA_NUM_0] = { "", "ゼロ" },
    [VP_JA_NUM_1] = { "", "いち" },
    [VP_JA_NUM_2] = { "", "に" },
    [VP_JA_NUM_3] = { "", "さん" },
    [VP_JA_NUM_4] = { "", "よん" },
    [VP_JA_NUM_5] = { "", "ご" },
    [VP_JA_NUM_6] = { "", "ろく" },
    [VP_JA_NUM_7] = { "", "なな" },
    [VP_JA_NUM_8] = { "", "はち" },
    [VP_JA_NUM_9] = { "", "きゅう" },
    [VP_JA_NUM_10] = { "", "じゅう" },
    [VP_JA_NUM_100] = { "", "ひゃく" },
    [VP_JA_NUM_1000] = { "", "せん" },
    [VP_JA_NUM_300] = { "", "さんびゃく" },
    [VP_JA_NUM_600] = { "", "ろっぴゃく" },
    [VP_JA_NUM_800] = { "", "はっぴゃく" },
    [VP_JA_NUM_3000] = { "", "さんぜん" },
    [VP_JA_NUM_8000] = { "", "はっせん" },
    [VP_JA_TO_DEST] = { "", "目的地まで、あと" },
    [VP_JA_ETA] = { "", "到着予定は" },
};

/* ---- composing ---------------------------------------------------------- */

static void add(VoiceUtterance *u, int id) {
    if (u->count < VOICE_MAX_PHRASES) u->ids[u->count++] = id;
}

static int pick(bool ja, int en, int jp) { return ja ? jp : en; }

/* Plain digits, one to three of them. "14A" is not: the clips can't say letters. */
static bool is_number(const char *text) {
    size_t len = strlen(text);
    if (len == 0 || len > 3) return false;
    for (size_t i = 0; i < len; i++) {
        if (text[i] < '0' || text[i] > '9') return false;
    }
    return true;
}

/* A number from 0 to 9999 as words ("twenty five") or Japanese readings
 * ("にじゅうご", "さんびゃく"). Each piece is one clip. */
static int parse_count(const char *text) {
    int v = 0;
    for (size_t i = 0; text[i]; i++) v = v * 10 + (text[i] - '0');
    return v;
}

static void add_count_en(VoiceUtterance *u, int n) {
    if (n >= 1000) {
        add(u, VP_EN_NUM_1 + n / 1000 - 1);
        add(u, VP_EN_THOUSAND);
        n %= 1000;
        if (n == 0) return;
    }
    if (n >= 100) {
        add(u, VP_EN_NUM_1 + n / 100 - 1);
        add(u, VP_EN_HUNDRED);
        n %= 100;
        if (n == 0) return;
    }
    if (n < 20) {
        add(u, VP_EN_NUM_0 + n);
        return;
    }
    add(u, VP_EN_TENS_20 + (n / 10 - 2));
    if (n % 10) add(u, VP_EN_NUM_0 + n % 10);
}

static void add_count_ja(VoiceUtterance *u, int n) {
    if (n >= 1000) {
        int th = n / 1000;
        if (th == 1) add(u, VP_JA_NUM_1000);
        else if (th == 3) add(u, VP_JA_NUM_3000);
        else if (th == 8) add(u, VP_JA_NUM_8000);
        else { add(u, VP_JA_NUM_0 + th); add(u, VP_JA_NUM_1000); }
        n %= 1000;
        if (n == 0) return;
    }
    if (n >= 100) {
        int h = n / 100;
        if (h == 1) add(u, VP_JA_NUM_100);
        else if (h == 3) add(u, VP_JA_NUM_300);
        else if (h == 6) add(u, VP_JA_NUM_600);
        else if (h == 8) add(u, VP_JA_NUM_800);
        else { add(u, VP_JA_NUM_0 + h); add(u, VP_JA_NUM_100); }
        n %= 100;
        if (n == 0) return;
    }
    if (n >= 10) {
        int t = n / 10;
        if (t == 1) add(u, VP_JA_NUM_10);
        else { add(u, VP_JA_NUM_0 + t); add(u, VP_JA_NUM_10); }
        n %= 10;
        if (n == 0) return;
    }
    add(u, VP_JA_NUM_0 + n);
}

static void add_count(VoiceUtterance *u, bool ja, int n) {
    if (n < 0) n = 0;
    if (n > 9999) n = 9999;
    if (n == 0) {
        add(u, ja ? VP_JA_NUM_0 : VP_EN_NUM_0);
        return;
    }
    if (ja) add_count_ja(u, n);
    else add_count_en(u, n);
}

/* The distance clip for a band. FAR is 2 km or 1 km; EARLY is 500 m or 300 m. */
static int distance_phrase(const GuideInstruction *g, GuideEvent ev, bool ja) {
    if (ev == GUIDE_EVENT_FAR) {
        if (g->distance_m > 1000.0f) return ja ? VP_JA_D2KM : VP_EN_D2KM;
        return ja ? VP_JA_D1KM : VP_EN_D1KM;
    }
    if (ev == GUIDE_EVENT_EARLY) {
        if (g->distance_m > 300.0f) return ja ? VP_JA_D500 : VP_EN_D500;
        return ja ? VP_JA_D300 : VP_EN_D300;
    }
    return VP_NONE;
}

/* Turn actions that describe a whole junction rather than a plain direction. */
static bool is_junction_action(GuideTurn t) {
    return t == GUIDE_TURN_ROUNDABOUT || t == GUIDE_TURN_EXIT_LEFT || t == GUIDE_TURN_EXIT_RIGHT;
}

static void compose_english(VoiceUtterance *u, const GuideInstruction *g, GuideEvent ev) {
    int dist = distance_phrase(g, ev, false);
    bool junction = is_junction_action(g->turn);

    if (g->turn == GUIDE_TURN_STRAIGHT && ev == GUIDE_EVENT_SOON) add(u, VP_EN_AHEAD);

    switch (g->turn) {
        case GUIDE_TURN_STRAIGHT:    add(u, VP_EN_STRAIGHT); break;
        case GUIDE_TURN_LEFT:        add(u, VP_EN_TURN_LEFT); break;
        case GUIDE_TURN_RIGHT:       add(u, VP_EN_TURN_RIGHT); break;
        case GUIDE_TURN_SLIGHT_LEFT: add(u, VP_EN_KEEP_LEFT); break;
        case GUIDE_TURN_SLIGHT_RIGHT:add(u, VP_EN_KEEP_RIGHT); break;
        case GUIDE_TURN_SHARP_LEFT:  add(u, VP_EN_SHARP_LEFT); break;
        case GUIDE_TURN_SHARP_RIGHT: add(u, VP_EN_SHARP_RIGHT); break;
        case GUIDE_TURN_UTURN:       add(u, VP_EN_UTURN); break;
        case GUIDE_TURN_MERGE:       add(u, VP_EN_MERGE); break;
        case GUIDE_TURN_FORK_LEFT:   add(u, VP_EN_KEEP_LEFT); break;
        case GUIDE_TURN_FORK_RIGHT:  add(u, VP_EN_KEEP_RIGHT); break;
        case GUIDE_TURN_ROUNDABOUT:
            if (g->roundabout_exit > 0 && g->roundabout_exit < 100) {
                add(u, VP_EN_AT_ROUNDABOUT);
                add(u, VP_EN_TAKE_EXIT);
                add_count(u, false, g->roundabout_exit);
            } else {
                add(u, VP_EN_ENTER_ROUNDABOUT);
            }
            break;
        case GUIDE_TURN_EXIT_LEFT:
        case GUIDE_TURN_EXIT_RIGHT:
            /* Letters in an exit number can't be spoken, so the generic form is used. */
            if (is_number(g->exit_ref)) {
                add(u, VP_EN_TAKE_EXIT_START);
                add_count(u, false, parse_count(g->exit_ref));
            } else {
                add(u, VP_EN_TAKE_THE_EXIT);
            }
            break;
        default:
            return;     /* nothing to say for this turn */
    }

    if (ev == GUIDE_EVENT_SOON) {
        /* A junction action already says where: "Take exit 14." */
        if (!junction) add(u, VP_EN_AT_NEXT);
    } else if (dist != VP_NONE) {
        add(u, VP_EN_IN);
        add(u, dist);
    }
}

static void compose_japanese(VoiceUtterance *u, const GuideInstruction *g, GuideEvent ev) {
    int dist = distance_phrase(g, ev, true);

    /* Distance first. The final approach says "まもなく、" (straight: "この先、"). */
    if (ev == GUIDE_EVENT_SOON) {
        add(u, g->turn == GUIDE_TURN_STRAIGHT ? VP_JA_KONOSAKI : VP_JA_SOON);
    } else if (dist != VP_NONE) {
        add(u, dist);
    }

    switch (g->turn) {
        case GUIDE_TURN_STRAIGHT:    add(u, VP_JA_STRAIGHT); break;
        case GUIDE_TURN_LEFT:        add(u, VP_JA_LEFT); break;
        case GUIDE_TURN_RIGHT:       add(u, VP_JA_RIGHT); break;
        case GUIDE_TURN_SLIGHT_LEFT:
        case GUIDE_TURN_FORK_LEFT:   add(u, VP_JA_SLIGHT_LEFT); break;
        case GUIDE_TURN_SLIGHT_RIGHT:
        case GUIDE_TURN_FORK_RIGHT:  add(u, VP_JA_SLIGHT_RIGHT); break;
        case GUIDE_TURN_SHARP_LEFT:  add(u, VP_JA_SHARP_LEFT); break;
        case GUIDE_TURN_SHARP_RIGHT: add(u, VP_JA_SHARP_RIGHT); break;
        case GUIDE_TURN_UTURN:       add(u, VP_JA_UTURN); break;
        case GUIDE_TURN_MERGE:       add(u, VP_JA_MERGE); break;
        case GUIDE_TURN_ROUNDABOUT:
            if (g->roundabout_exit > 0 && g->roundabout_exit < 100) {
                add(u, VP_JA_ROUNDABOUT);
                add_count(u, true, g->roundabout_exit);
                add(u, VP_JA_ROUNDABOUT_EXIT);
            } else {
                add(u, VP_JA_ENTER_ROUNDABOUT);
            }
            break;
        case GUIDE_TURN_EXIT_LEFT:
        case GUIDE_TURN_EXIT_RIGHT:
            if (is_number(g->exit_ref)) {
                add_count(u, true, parse_count(g->exit_ref));
                add(u, VP_JA_EXIT);
            } else {
                add(u, VP_JA_TAKE_THE_EXIT);
            }
            break;
        default:
            break;
    }
}

/* Events that have no turn in them. Returns false for the turn events. */
static bool compose_notice(VoiceUtterance *u, bool ja, GuideEvent ev) {
    switch (ev) {
        case GUIDE_EVENT_ARRIVED:
            add(u, pick(ja, VP_EN_ARRIVED, VP_JA_ARRIVED));
            add(u, pick(ja, VP_EN_THANKS, VP_JA_THANKS));
            return true;
        case GUIDE_EVENT_NEAR_DEST:
            add(u, pick(ja, VP_EN_NEAR_DEST, VP_JA_NEAR_DEST));
            return true;
        case GUIDE_EVENT_REROUTED:
            add(u, pick(ja, VP_EN_REROUTE, VP_JA_REROUTE));
            return true;
        case GUIDE_EVENT_OFF_ROUTE:
            add(u, pick(ja, VP_EN_OFF_ROUTE, VP_JA_OFF_ROUTE));
            return true;
        case GUIDE_EVENT_GPS_LOST:
            add(u, pick(ja, VP_EN_GPS_LOST, VP_JA_GPS_LOST));
            return true;
        case GUIDE_EVENT_GPS_BACK:
            add(u, pick(ja, VP_EN_GPS_BACK, VP_JA_GPS_BACK));
            return true;
        case GUIDE_EVENT_BREAK:
            add(u, pick(ja, VP_EN_BREAK, VP_JA_BREAK));
            return true;
        default:
            return false;
    }
}

bool voice_compose(VoiceLang lang, const GuideInstruction *g, GuideEvent ev, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;

    bool ja = (lang == VOICE_LANG_JA);
    if (compose_notice(out, ja, ev)) return out->count > 0;

    /* The turn events. START has its own call, voice_compose_start. */
    if (ev != GUIDE_EVENT_FAR && ev != GUIDE_EVENT_EARLY && ev != GUIDE_EVENT_SOON) return false;
    if (!g) return false;
    if (g->turn == GUIDE_TURN_ARRIVE) return false;

    if (ja) compose_japanese(out, g, ev);
    else compose_english(out, g, ev);
    return out->count > 0;
}

static int greeting_for_hour(int hour, bool ja) {
    if (hour < 0 || hour > 23) return VP_NONE;
    if (hour >= 5 && hour <= 10) return pick(ja, VP_EN_GOOD_MORNING, VP_JA_GOOD_MORNING);
    if (hour >= 11 && hour <= 17) return pick(ja, VP_EN_HELLO, VP_JA_HELLO);
    return pick(ja, VP_EN_GOOD_EVENING, VP_JA_GOOD_EVENING);
}

bool voice_compose_start(VoiceLang lang, int hour, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    bool ja = (lang == VOICE_LANG_JA);
    int greet = greeting_for_hour(hour, ja);
    if (greet != VP_NONE) add(out, greet);
    add(out, pick(ja, VP_EN_ROUTE_START, VP_JA_ROUTE_START));
    add(out, pick(ja, VP_EN_TRAFFIC_RULES, VP_JA_TRAFFIC_RULES));
    return true;
}

bool voice_compose_search(VoiceLang lang, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    add(out, pick(lang == VOICE_LANG_JA, VP_EN_ROUTE_SEARCH, VP_JA_ROUTE_SEARCH));
    return true;
}

/* "In 300 meters, you will return to the planned route." Rounded to 10 m. */
bool voice_compose_return(VoiceLang lang, int meters, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    if (meters <= 0) return false;
    bool ja = (lang == VOICE_LANG_JA);
    meters = ((meters + 5) / 10) * 10;
    if (ja) {
        add(out, VP_JA_RETURN_IN);
        add_count(out, ja, meters);
        add(out, VP_JA_RETURN_TAIL);
    } else {
        add(out, VP_EN_RETURN_IN);
        add_count(out, ja, meters);
        add(out, VP_EN_METERS);
    }
    return true;
}

/* "Remaining distance 12 kilometers. Remaining time 25 minutes." */
bool voice_compose_remaining(VoiceLang lang, float remaining_m, float remaining_s, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    bool ja = (lang == VOICE_LANG_JA);
    int km = (int)(remaining_m / 1000.0f + 0.5f);
    if (km < 1) km = 1;
    int min = (int)(remaining_s / 60.0f + 0.5f);
    add(out, pick(ja, VP_EN_REMAIN_DIST, VP_JA_REMAIN_DIST));
    add_count(out, ja, km);
    add(out, pick(ja, VP_EN_KILOMETERS, VP_JA_KILOMETERS));
    add(out, pick(ja, VP_EN_REMAIN_TIME, VP_JA_REMAIN_TIME));
    add_count(out, ja, min);
    add(out, pick(ja, VP_EN_MINUTES, VP_JA_MINUTES));
    return true;
}

/* "The time is 10 hours 5 minutes." */
bool voice_compose_time(VoiceLang lang, int hour, int minute, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    bool ja = (lang == VOICE_LANG_JA);
    add(out, pick(ja, VP_EN_TIME, VP_JA_TIME));
    add_count(out, ja, hour);
    add(out, pick(ja, VP_EN_HOURS, VP_JA_HOUR));
    add_count(out, ja, minute);
    add(out, pick(ja, VP_EN_MINUTES, VP_JA_MINUTES));
    return true;
}

/* "Today is 11 month 15 day." */
bool voice_compose_date(VoiceLang lang, int month, int day, VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    bool ja = (lang == VOICE_LANG_JA);
    add(out, pick(ja, VP_EN_DATE, VP_JA_DATE));
    add_count(out, ja, month);
    add(out, pick(ja, VP_EN_MONTH, VP_JA_MONTH));
    add_count(out, ja, day);
    add(out, pick(ja, VP_EN_DAY, VP_JA_DAY));
    return true;
}

/* "Repeating the next guidance point." then the turn itself. */
bool voice_compose_repeat(VoiceLang lang, const GuideInstruction *g, int arrive_hour, int arrive_min,
                        VoiceUtterance *out) {
    if (!out) return false;
    out->count = 0;
    if (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA) return false;
    if (!g) return false;
    bool ja = (lang == VOICE_LANG_JA);

    add(out, pick(ja, VP_EN_REPEAT_NEXT, VP_JA_REPEAT_NEXT));

    /* The next manoeuvre, while there is one still ahead. */
    if (g->turn != GUIDE_TURN_ARRIVE && g->phase != GUIDE_PHASE_ARRIVED) {
        GuideEvent ev = GUIDE_EVENT_SOON;
        if (g->distance_m > 1000.0f) ev = GUIDE_EVENT_FAR;
        else if (g->distance_m > 100.0f) ev = GUIDE_EVENT_EARLY;
        VoiceUtterance turn;
        if (voice_compose(lang, g, ev, &turn)) {
            for (int i = 0; i < turn.count; i++) add(out, turn.ids[i]);
        }
    }

    /* Distance to the destination, in whole kilometres (at least one). */
    if (g->remaining_m > 0.0f) {
        int km = (int)(g->remaining_m / 1000.0f + 0.5f);
        if (km < 1) km = 1;
        add(out, pick(ja, VP_EN_TO_DEST, VP_JA_TO_DEST));
        add_count(out, ja, km);
        add(out, pick(ja, VP_EN_KILOMETERS, VP_JA_KILOMETERS));
    }

    /* Estimated arrival, when the clock is known. */
    if (arrive_hour >= 0 && arrive_hour <= 23 && arrive_min >= 0 && arrive_min <= 59) {
        add(out, pick(ja, VP_EN_ETA, VP_JA_ETA));
        add_count(out, ja, arrive_hour);
        add(out, pick(ja, VP_EN_HOURS, VP_JA_HOUR));
        add_count(out, ja, arrive_min);
        add(out, pick(ja, VP_EN_MINUTES, VP_JA_MINUTES));
    }
    return out->count > 0;
}

VoicePriority voice_priority_for(GuideEvent ev) {
    switch (ev) {
        case GUIDE_EVENT_SOON:
        case GUIDE_EVENT_OFF_ROUTE:
            return VOICE_PRIO_URGENT;
        case GUIDE_EVENT_FAR:
        case GUIDE_EVENT_GPS_LOST:
        case GUIDE_EVENT_GPS_BACK:
        case GUIDE_EVENT_BREAK:
            return VOICE_PRIO_CHATTER;
        default:
            return VOICE_PRIO_NORMAL;
    }
}

/* ---- text --------------------------------------------------------------- */

void voice_text(VoiceLang lang, const VoiceUtterance *u, char *out, size_t size) {
    if (!out || size == 0) return;
    out[0] = '\0';
    if (!u || (lang != VOICE_LANG_EN && lang != VOICE_LANG_JA)) return;

    bool ja = (lang == VOICE_LANG_JA);
    size_t used = 0;
    int prev = VP_NONE;

    for (int i = 0; i < u->count; i++) {
        int id = u->ids[i];
        if (id <= VP_NONE || id >= VP_COUNT) continue;

        const char *text = ja ? g_phrases[id].ja : g_phrases[id].en;
        if (!text[0]) continue;

        /* English words are space-separated, but a number's digits run together. */
        bool digits = (id >= VP_DIGIT_0 && id <= VP_DIGIT_9);
        bool prev_digit = (prev >= VP_DIGIT_0 && prev <= VP_DIGIT_9);
        /* A capital starts a new sentence: close the last one, as the speech does. */
        if (!ja && used > 0 && text[0] >= 'A' && text[0] <= 'Z'
            && out[used - 1] != '.' && out[used - 1] != ',') {
            if (used + 2 >= size) break;
            out[used++] = '.';
            out[used] = '\0';
        }
        if (!ja && used > 0 && !(digits && prev_digit)) {
            if (used + 1 >= size) break;
            out[used++] = ' ';
            out[used] = '\0';
        }

        size_t len = strlen(text);
        if (used + len >= size) break;
        memcpy(out + used, text, len);
        used += len;
        out[used] = '\0';
        prev = id;
    }

    /* English sentences end with a full stop. */
    if (!ja && used > 0 && out[used - 1] != '.' && used + 1 < size) {
        out[used++] = '.';
        out[used] = '\0';
    }
}
