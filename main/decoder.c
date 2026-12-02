/* A Mode S bit lasts 1 us. The radio gives us a power reading every 0.75 us,
 * and its filter spreads a pulse across several readings. Comparing two
 * adjacent readings would throw much of the evidence away. The existing C
 * trellis instead scores the waveform predicted by a sequence of bits. */
#include "receiver.h"
#include "selftest.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/* Where decode time goes, by stage. Built only with -DDECODER_PROFILE (the
 * T-Echo build), which supplies radio_clock_us(). */
enum { P_PREAMBLE, P_BEST, P_OTHERS, P_HINT, P_FAMILY, P_TEST, P_IDLE, P_STAGES };
#ifdef DECODER_PROFILE
#include "radio_bus.h"
static uint64_t prof_us[P_STAGES]; static uint32_t prof_calls[P_STAGES], prof_positions, prof_captures;
#define PROF_START() uint32_t prof_t=radio_clock_us()
#define PROF_MARK(stage) do { uint32_t now_=radio_clock_us(); prof_us[stage]+=now_-prof_t; prof_calls[stage]++; prof_t=now_; } while (0)
void decoder_profile(char *out, size_t capacity) {
    static const char *names[P_STAGES]={"preamble","best","others","hint","family","test","idle"};
    size_t used=snprintf(out,capacity,"SXPROF captures=%lu positions=%lu",(unsigned long)prof_captures,(unsigned long)prof_positions);
    for (int i=0;i<P_STAGES && used<capacity;i++)
        used+=snprintf(out+used,capacity-used," %s_ms=%lu/%lu",names[i],(unsigned long)(prof_us[i]/1000u),(unsigned long)prof_calls[i]);
    if (used<capacity) snprintf(out+used,capacity-used,"\n");
}
#else
#define PROF_START() do {} while (0)
#define PROF_MARK(stage) do {} while (0)
void decoder_profile(char *out, size_t capacity) { if (capacity) out[0]=0; }
#endif
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#endif

#include "demod/preamble.c"
#include "demod/sequence.c"
#include "demod/repeat.c"
#include "demod/df11_stack.c"

#define ASSET(name) extern const uint8_t name##_data[], name##_end[]
#define ASSET_SIZE(name) ((uintptr_t)name##_end - (uintptr_t)name##_data)
ASSET(shape);
ASSET(measured);
ASSET(registers);
ASSET(standard);
ASSET(fast);
ASSET(short_reply);

typedef struct {
    const sx_model *table;
    size_t size;
    const char *name;
} Response;

enum { RF, REG, BAND1090, FAST1090, SHORT };
static Response models[5];
static uint8_t test_shape[4+8*10];
static sx_rank_workspace *work;
/* The short-reply aligner and adaptive long-frame fit run at different
 * stages. Neither keeps useful data in its scratch between calls. */
static union {
    adaptive_scratch adaptive;
    stack_work align;
} *extra;
static repeat_bank *repeats;
static stack_data *short_sum;
static Report publish;
static unsigned drops;

uint32_t modes_crc(const uint8_t *word, size_t length) {
    return sx_crc(word,length);
}

static Response response(const uint8_t *start, const uint8_t *end, const char *name) {
    return (Response){(const sx_model *)start,(uintptr_t)end-(uintptr_t)start,name};
}

/* assets.cmake inserts each measured middle row into the RF model at
 * build time. On boards without PSRAM these two copies must stay in flash. */
_Static_assert(offsetof(sx_model,expected[0][3])==1296 &&
               sizeof(((sx_model *)0)->expected[0])==1792 &&
               sizeof(((sx_model *)0)->expected[0][3])==256,"model layout");

/* The normal preamble template includes the five known DF17 bits. The bench
 * fixture has a different DF, so use only the first ten samples for it. */
static void make_test_shape(void) {
    memcpy(test_shape,shape_data,4);
    test_shape[0] = 10;
    for (int phase = 0; phase < 8; phase++) {
        const int8_t *src = (const int8_t *)shape_data+4+phase*shape_data[0];
        int8_t *dst = (int8_t *)test_shape+4+phase*10;
        int sum = 0, scale = 1, correction = 0;
        for (int i = 0; i < 10; i++) sum += src[i];
        for (int i = 0; i < 10; i++) {
            int amplitude = abs(10*src[i]-sum);
            if (amplitude > scale) scale = amplitude;
        }
        for (int i = 0; i < 10; i++) {
            dst[i] = lrint(48.0*(10*src[i]-sum)/scale);
            correction += dst[i];
        }
        dst[9] -= correction;
    }
}

/* A 112-bit reply fills about twenty 6 us bins. A 56-bit reply fills ten.
 * Count bins that carry both power and modulation: a strong narrow spike
 * can raise the average power, and a steady carrier can have the right
 * duration, but neither contains a train of half-microsecond pulses. */
ReplyShape decoder_candidate(const Capture *c) {
    enum { BIN=8, BINS=SAMPLES/BIN };
    int level[BINS], peak=0, active=0;
    bool changing[BINS];
    for (int b=0; b<BINS; b++) {
        const uint8_t *p=c->raw+b*BIN;
        int sum=p[0], variation=0;
        for (int i=1; i<BIN; i++) {
            sum+=p[i];
            variation+=abs((int)p[i]-p[i-1]);
        }
        level[b]=sum;
        changing[b]=variation>=2*(BIN-1); /* One dB per step on average. */
    }
    int before=(level[0]+level[1])/2;
    int after=(level[BINS-2]+level[BINS-1])/2;
    int floor=before<after ? before : after;
    for (int b=0; b<BINS; b++) {
        int rise=floor-level[b];
        if (rise>peak) peak=rise;
    }
    /* The relative threshold excludes the tail of a strong spike. Keep
     * the absolute threshold low enough for a reply near the noise floor. */
    int threshold=peak/3;
    if (threshold<4*BIN) threshold=4*BIN;
    for (int b=0; b<BINS; b++)
        if (changing[b] && floor-level[b]>=threshold) active++;
    if (active<7) return NO_REPLY;
    if (active<14) {
        int score;
        return sx_short_gate(c->raw,SAMPLES,750000,0,SAMPLES,&score)>=0 ? SHORT_REPLY : NO_REPLY;
    }
    candidate_t hit[2];
    if (sx_preambles_model(c->raw,SAMPLES,shape_data,ASSET_SIZE(shape),hit,2,4,3500) ||
        sx_preambles_model(c->raw,SAMPLES,test_shape,sizeof(test_shape),hit,2,4,3500)) return LONG_REPLY;
    return NO_REPLY;
}

/* A completed Result is always checked independently of the search that
 * proposed it. The same checks protect the host replay and the OLED. */
static bool accept(Result *r, int rank, const char *method, int df) {
    size_t length = df == 11 ? 7 : 14;
    if (rank <= 0 || r->word[0]>>3 != df || modes_crc(r->word,length)) return false;
    if (df == 2 && memcmp(r->word+1,"TEST",4)) return false;
    r->rank = rank;
    r->method = method;
    r->length = length;
    return true;
}

/* Tries and hits per model, whole-reply fit and deferred stage, for the
 * "perf" command: which searches actually pay for their time in the field. */
enum { HIT_WHOLE = 5, HIT_FAMILY = 6, HIT_HINT = 7, HIT_IDLE = 8, HIT_SLOTS = HIT_IDLE+7 };
/* 64-bit time: a 32-bit microsecond total wraps after 72 minutes. */
static uint32_t hit_tries[HIT_SLOTS], hit_found[HIT_SLOTS];
static uint64_t hit_us[HIT_SLOTS];
#ifdef DECODER_PROFILE
#define HIT_START() uint32_t hit_t0 = radio_clock_us()
#define HIT_TIME(slot) (hit_us[slot] += radio_clock_us()-hit_t0)
#else
#define HIT_START() do {} while (0)
#define HIT_TIME(slot) do {} while (0)
#endif
static void count_hit(int slot, bool found) { hit_tries[slot]++; hit_found[slot] += found; }

/* DECODER_LEAN (the T-Echo build) keeps only the searches that found frames
 * in the field. Over 47 minutes the measured RF and register-update models
 * and the history, residual and repeat passes found nothing in 2,000+ tries
 * each, while costing most of the decode time on a 64 MHz core. */
#ifdef DECODER_LEAN
enum { LEAN = 1 };
#else
enum { LEAN = 0 };
#endif

void decoder_hits(char *out, size_t capacity) {
    static const char *names[HIT_SLOTS] = {"rf","reg","1090","fast","short","whole","family","hint",
        "d_whole","d_1090","d_rf","d_header","d_residual","d_repeat","d_done"};
    size_t used = snprintf(out,capacity,"SXHITS");
    for (int i = 0; i < HIT_SLOTS && used < capacity; i++)
        if (hit_tries[i]) used += snprintf(out+used,capacity-used," %s=%lu/%lu/%lums",names[i],
                                           (unsigned long)hit_found[i],(unsigned long)hit_tries[i],
                                           (unsigned long)(hit_us[i]/1000u));
    if (used < capacity) snprintf(out+used,capacity-used,"\n");
}

/* Which hypothesis decoded each 1090 MHz frame, for "perf": a timing among
 * the 24 ranked ones (1-4, 5-8, 9-16, 17-24), the eight list alternatives,
 * or the ranked path search on timing 1..6. Field counts decide how deep
 * the search needs to go on the T-Echo. */
enum { RANK_SLOTS = 11 };
static uint32_t rank_found[RANK_SLOTS];

static int rank_slot(int rank) {
    if (rank >= 1000) { int t = rank/1000; return t > 6 ? 10 : 4+t; }
    if (rank > 24) return 4;
    return rank <= 4 ? 0 : rank <= 8 ? 1 : rank <= 16 ? 2 : 3;
}

void decoder_ranks(char *out, size_t capacity) {
    static const char *names[RANK_SLOTS] = {"p1-4","p5-8","p9-16","p17-24","alt",
        "t1","t2","t3","t4","t5","t6+"};
    size_t used = snprintf(out,capacity,"SXRANK 1090");
    for (int i = 0; i < RANK_SLOTS && used < capacity; i++)
        used += snprintf(out+used,capacity-used," %s=%lu",names[i],(unsigned long)rank_found[i]);
    if (used < capacity) snprintf(out+used,capacity-used,"\n");
}

static bool try_model(Result *r, int which) {
    Response m = models[which];
    HIT_START();
    int rank = sx_decode_latch(r->capture.raw,SAMPLES,r->anchor,m.table,m.size,
                               work,sizeof(*work),r->word);
    bool ok = accept(r,rank,m.name,17);
    HIT_TIME(which);
    count_hit(which,ok);
    if (ok && which == BAND1090) rank_found[rank_slot(rank)]++;
    return ok;
}

bool decoder_self_test(void) {
    Result r = {0};
    candidate_t candidates[12];
    memcpy(r.capture.raw,garden_raw,SAMPLES);
    int n = sx_preambles_model(garden_raw,SAMPLES,shape_data,ASSET_SIZE(shape),candidates,12,4,3500);
    bool passed = false;
    for (int i = 0; i < n && !passed; i++) {
        r.anchor = candidates[i].sample;
        passed = try_model(&r,RF) && !memcmp(r.word,garden_word,sizeof(garden_word));
    }
    memset(hit_tries,0,sizeof(hit_tries)); memset(hit_found,0,sizeof(hit_found)); memset(hit_us,0,sizeof(hit_us));
    return passed;
}

/* Fixed-work timing for A/B comparisons that do not depend on traffic.
 * Decode the built-in garden reply once cleanly, then with its payload
 * damaged so every timing and the whole list search run and fail, as for
 * an undecodable burst. Run from the decoder's own task: it uses `work`. */
void decoder_timing(unsigned reps, uint32_t (*clock_us)(void), uint32_t *good_us, uint32_t *bad_us) {
    candidate_t candidates[12];
    int n = sx_preambles_model(garden_raw,SAMPLES,shape_data,ASSET_SIZE(shape),candidates,12,4,3500);
    Result r = {0};
    uint32_t tries[HIT_SLOTS], found[HIT_SLOTS]; uint64_t spent[HIT_SLOTS];  /* Keep field counts clean. */
    memcpy(tries,hit_tries,sizeof(tries)); memcpy(found,hit_found,sizeof(found)); memcpy(spent,hit_us,sizeof(spent));
    *good_us = *bad_us = 0;
    for (unsigned rep = 0; rep < reps; rep++) {
        memcpy(r.capture.raw,garden_raw,SAMPLES);
        uint32_t t = clock_us();
        for (int i = 0; i < n; i++) {
            r.anchor = candidates[i].sample;
            if (try_model(&r,RF)) break;
        }
        *good_us += clock_us()-t;
        /* Swap a run of payload samples well inside the reply. */
        for (int k = 0; k < 24; k += 2) {
            int a = candidates[0].sample+80+k;
            if (a+1 < SAMPLES) { uint8_t v = r.capture.raw[a]; r.capture.raw[a] = r.capture.raw[a+1]; r.capture.raw[a+1] = v; }
        }
        t = clock_us();
        for (int i = 0; i < n; i++) {
            r.anchor = candidates[i].sample;
            if (try_model(&r,RF)) break;
        }
        *bad_us += clock_us()-t;
    }
    memcpy(hit_tries,tries,sizeof(tries)); memcpy(hit_found,found,sizeof(found)); memcpy(hit_us,spent,sizeof(spent));
}

static void position(Result *r, candidate_t p) {
    r->anchor = p.sample;
    r->score = p.score;
}

/* A long reply may be hard enough that fitting it would hold up newer
 * captures. Keep its original timestamp and come back when the queue drains. */
#ifndef MAX_PENDING
#define MAX_PENDING 96
#endif
enum FitStage { FIT_WHOLE, FIT_1090, FIT_MEASURED, FIT_HEADER, FIT_RESIDUAL, FIT_REPEAT, FIT_DONE };
typedef struct {
    Result r;
    enum FitStage stage;
    bool strong;
} Pending;
static Pending *pending;
static unsigned head, count;

typedef struct {
    int64_t when;
    uint32_t block;
    uint8_t bits[27];
} Track;

static Track known[32], missed[40];
static unsigned next_known, next_miss;
static Result family[16];
static unsigned family_slot;
static uint8_t address_hint[7];
static int64_t hint_ms = -60001, short_ms = -2001, short_logged = -30001;
static unsigned short_count, short_checked;
static struct { Capture capture; int anchor, score; } short_group[24];

static void remember(const Result *r) {
    Track *t = &known[next_known++ % 32];
    t->when = r->capture.last_ms;
    t->block = r->capture.block;
    memcpy(t->bits,r->word,4);
    for (int i = 0; i < 40; i++)
        if (missed[i].block == t->block) missed[i].block = 0;
}

static bool recent(const Track *t, const Capture *c, int limit) {
    int64_t age = c->first_ms-t->when;
    return t->block && t->block < c->block && age >= 40 && age <= limit;
}

static int distance_from_header(const uint8_t *profile, const uint8_t *header) {
    int wrong = 0, total = 0;
    for (int i = 0; i < 27; i++) {
        int bit = i+5, weight = abs(profile[i]-128);
        total += weight;
        if ((profile[i]>128) != !!(header[bit/8] & (128>>(bit%8)))) wrong += weight;
    }
    return total >= 160 ? 1024*wrong/total : 1024;
}

typedef struct {
    uint8_t bits[4];
    int distance;
    bool verified;
    uint32_t source[3];
} Header;

static int plausible_headers(const Capture *c, const uint8_t *profile, Header headers[2]) {
    int n = 0;
    for (int i = 0; i < 32; i++) {
        if (!recent(&known[i],c,60000)) continue;
        int d = distance_from_header(profile,known[i].bits);
        if (d > 327) continue;
        int j = 0;
        while (j < n && memcmp(headers[j].bits,known[i].bits,4)) j++;
        if (j < n) {
            if (known[i].block > headers[j].source[0]) headers[j].source[0] = known[i].block;
            continue;
        }
        j = 0;
        while (j < n && (d > headers[j].distance ||
               (d == headers[j].distance && memcmp(known[i].bits,headers[j].bits,4)>0))) j++;
        if (j == 2) continue;
        if (n && j == 0) headers[1] = headers[0];
        memcpy(headers[j].bits,known[i].bits,4);
        headers[j].distance = d;
        headers[j].verified = true;
        headers[j].source[0] = known[i].block;
        if (n < 2) n++;
    }
    if (n == 2) return n;
    uint8_t bank[40][27], guesses[2][7];
    uint32_t blocks[40];
    int rows = 0;
    for (int i = 0; i < 40; i++) {
        Track *t = &missed[(next_miss+i)%40];
        if (recent(t,c,12000)) {
            blocks[rows] = t->block;
            memcpy(bank[rows++],t->bits,27);
        }
    }
    int guesses_found = sx_header_guesses(bank[0],rows,profile,guesses[0]);
    for (int i = 0; i < guesses_found && n < 2; i++) {
        if (n && !memcmp(headers[0].bits,guesses[i],4)) continue;
        memcpy(headers[n].bits,guesses[i],4);
        for (int j=0; j<3; j++) headers[n].source[j] = blocks[guesses[i][4+j]];
        headers[n++].verified = false;
    }
    return n;
}

static bool looks_like_status(const uint8_t *p) {
    int type = 0, reserved = 0, wrong_type = 0, wrong_reserved = 0;
    for (int i = 0; i < 40; i++) {
        int value = p[27+i]-128, weight = abs(value);
        if (i < 8) {
            type += weight;
            if ((value>0) != !!(0xe1 & (128>>i))) wrong_type += weight;
        } else {
            reserved += weight;
            if (value > 0) wrong_reserved += weight;
        }
    }
    return type>=32 && reserved>=128 && 3*wrong_type<=type &&
           3*wrong_reserved<=reserved && 4*(wrong_type+wrong_reserved)<=type+reserved;
}

/* An address heard earlier can constrain 24 bits of a weak burst. Require
 * the rest of the word, including parity, to agree. Discard competing words. */
static bool try_history(Result *r) {
    const int order[] = {BAND1090, RF, REG};
    uint8_t profiles[3][67], combined[67];
    int n = 0;
    for (int i = 0; i < 3; i++) {
        Response m = models[order[i]];
        if (sx_status_profile(r->capture.raw,SAMPLES,r->anchor,m.table,m.size,
                              work,sizeof(*work),profiles[n])>0) n++;
    }
    if (n < 2) return false;
    for (int i = 0; i < 67; i++) {
        int a = profiles[0][i], b = profiles[1][i];
        if (n == 2) combined[i] = (a+b)/2;
        else {
            int c = profiles[2][i], lo = a < b ? a : b, hi = a > b ? a : b;
            combined[i] = c < lo ? lo : c > hi ? hi : c;
        }
    }
    Header headers[2];
    int nh = plausible_headers(&r->capture,combined,headers);
    bool status = looks_like_status(combined);
    uint8_t first[14];
    int first_rank = 0;
    const char *method = "DF17 history";
    for (int mode = 0; mode < 2; mode++) {
        if (mode && (first_rank || !status)) break;
        for (int h = mode ? -1 : 0; h < nh; h++) {
            if (mode && h >= 0 && !headers[h].verified) continue;
            const uint8_t *bits = h < 0 ? NULL : headers[h].bits;
            for (int i = 0; i < (mode ? 1 : 3); i++) {
                Response m = models[order[i]];
                int rank = (mode ? sx_decode_status : sx_decode_header)(r->capture.raw,
                    SAMPLES,r->anchor,m.table,m.size,work,sizeof(*work),bits,h<0?0:4,r->word);
                if (rank <= 0) continue;
                if (first_rank && memcmp(first,r->word,14)) return false;
                if (!first_rank) {
                    memcpy(first,r->word,14);
                    first_rank = rank;
                    if (h>=0) {
                        r->support_count = headers[h].verified ? 1 : 3;
                        memcpy(r->support,headers[h].source,r->support_count*sizeof(*r->support));
                    }
                    if (mode) method = "DF17 status";
                }
            }
        }
    }
    if (first_rank) {
        memcpy(r->word,first,14);
        return accept(r,first_rank,method,17);
    }
    Track *t = &missed[next_miss++ % 40];
    t->when = r->capture.last_ms;
    t->block = r->capture.block;
    memcpy(t->bits,combined,27);
    return false;
}

/* Short all-call replies carry the transmitter's address. Several aligned
 * replies must agree independently before that address can help a long one. */
static void collect_short(const Capture *c) {
    int score;
    int at = sx_short_gate(c->raw,SAMPLES,750000,0,SAMPLES,&score);
    if (at < 0) return;
    if (c->last_ms-short_ms > 2000 || short_count == 24) {
        memset(short_sum,0,sizeof(*short_sum));
        short_count = short_checked = 0;
    }
    Response m = models[SHORT];
    if (sx_stack_add(c->raw,SAMPLES,at,m.table,m.size,short_sum,sizeof(*short_sum),
                     &extra->align,sizeof(extra->align)) > 0) {
        short_group[short_count].capture = *c;
        short_group[short_count].anchor = at;
        short_group[short_count++].score = score;
        short_ms = c->last_ms;
    }
}

static void confirm_family(void) {
    for (int i = 0; i < 16; i++) {
        Result *r = &family[i];
        if (!r->length || llabs(r->capture.last_ms-hint_ms)>60000 ||
            memcmp(r->word+1,address_hint+1,3)) continue;
        publish(r);
        for (unsigned j = 0; j < count; j++) {
            Pending *p = &pending[(head+j)%MAX_PENDING];
            if (p->r.capture.block == r->capture.block) p->stage = FIT_DONE;
        }
        r->length = 0;
    }
}

static void check_short(int64_t now) {
    if (short_count < 5 || short_count == short_checked || now-short_ms < 40) return;
    short_checked = short_count;
    Response m = models[SHORT];
    uint8_t words[6][14], raw[160], *winner = NULL;
    int votes[6] = {0}, used = 0;
    for (int phase = 0; phase < 6; phase++) {
        if (sx_stack_phase(short_sum,sizeof(*short_sum),m.table,m.size,phase,raw,160)!=160) return;
        uint8_t word[14];
        if (sx_decode11(raw,160,30,m.table,m.size,work,sizeof(*work),word)<=0) continue;
        if (used && memcmp(words[0]+1,word+1,3)) return;
        int i = 0;
        while (i < used && memcmp(words[i],word,7)) i++;
        if (i == used) memcpy(words[used++],word,7);
        votes[i]++;
    }
    for (int i = 0; i < used; i++) {
        if (votes[i] < 2 || modes_crc(words[i],7)) continue;
        if (winner) return;
        winner = words[i];
    }
    if (!winner) return;
    bool show = short_ms-short_logged >= 30000 || memcmp(address_hint,winner,7);
    memcpy(address_hint,winner,7);
    hint_ms = short_ms;
    if (show) {
        Result r = {.capture=short_group[short_count-1].capture,.evidence_count=short_count};
        memcpy(r.word,winner,7);
        if (accept(&r,1,"DF11 stack",11)) {
            publish(&r);
            for (unsigned i = 0; i < short_count; i++) {
                r.evidence_index = i+1;
                r.capture = short_group[i].capture;
                r.anchor = short_group[i].anchor;
                r.score = short_group[i].score;
                publish(&r);
            }
        }
        short_logged = short_ms;
    }
    confirm_family();
}

static bool try_family_search(Result *r, candidate_t *positions, int n, bool hint);
static bool try_family(Result *r, candidate_t *positions, int n, bool hint) {
    HIT_START();
    unsigned before = family_slot;
    bool ok = try_family_search(r,positions,n,hint);
    HIT_TIME(HIT_FAMILY);
    count_hit(HIT_FAMILY,family_slot != before);
    return ok;
}

static bool try_family_search(Result *r, candidate_t *positions, int n, bool hint) {
    Result found = {0};
    Response a = models[BAND1090], b = models[RF];
    for (int i = 0; i < n; i++) {
        position(r,positions[i]);
        int rank = sx_decode_family(r->capture.raw,SAMPLES,r->anchor,a.table,a.size,b.table,b.size,
                                    work,sizeof(*work),r->word);
        if (!accept(r,rank,"DF11-confirmed",17)) continue;
        if (found.length && memcmp(found.word,r->word,14)) return false;
        if (!found.length || r->score > found.score) found = *r;
    }
    if (!found.length) return false;
    family[family_slot++%16] = found;
    if (hint && !memcmp(found.word+1,address_hint+1,3)) {
        confirm_family();
        return true;
    }
    return false;
}

/* How far the reply body rises above the quieter side of it, in 1/128 dB
 * per sample summed over 128 samples. -1 when the reply runs off the edge. */
static int burst_rise(const Result *r) {
    int at = r->anchor;
    if (at < 12 || at+173 > SAMPLES) return -1;
    const uint8_t *raw = r->capture.raw;
    int before = 0, after = 0, body = 0;
    for (int i = 0; i < 8; i++) {
        before += raw[at-12+i];
        after += raw[at+165+i];
    }
    for (int i = 16; i < 144; i++) body += raw[at+i];
    return 16*(before<after ? before : after)-body;
}

/* tried_whole: the fresh pass already ran the whole-reply fit here. */
/* Weakest rise worth a whole-reply fit. In the T-Echo field recording
 * techo-20261202a, bursts rising 14..16 took a quarter of the fits and
 * decoded none, so lean starts at 16. */
static volatile int whole_rise = (LEAN ? 16 : 14)*128;
/* Weakest rise for the lean fresh-pass 1090 fit. In techo-20261202a the
 * 1090 fit found nothing in 4,400 bursts rising under 19 (70% of its tries), and the 11 frames it found rising
 * 19..21 the whole-reply fit finds as well, so lean starts at 22: the same
 * 619 frames there with 23% less decode time than 17. Both cut-offs are
 * console settings ("rise") so the field can compare them without a reflash. */
static volatile int fit_rise = 22*128;
/* Weakest rise lean defers for an idle-time 1090 retry. Replaying
 * techo-20261202a with the fit from 22, deferring from 17 found 42 frames in
 * 1,342 retries and from 26 found 30 in 282: bursts rising 17..21 get their
 * only 1090 fit there. Also a console setting, for a field A/B. */
static volatile int defer_rise = 17*128;
/* Weakest deferred burst lean also tries with heard addresses (try_history)
 * after its 1090 retry. Replaying techo-20261202a with the queue drained
 * after each capture, from 26 it found 18 more frames in 249 tries (about
 * 2.5 ms each on the host), from 20 31 in 752, from 17 33 in 1,295. Whether
 * the T-Echo has that idle time depends on traffic, so it is a console
 * setting too; 64 turns it off. */
static volatile int history_rise = 26*128;
#define WHOLE_RISE whole_rise
#define FIT_RISE fit_rise

void decoder_set_rises(int fit, int whole, int deferred, int history) {
    if (fit >= 0) fit_rise = fit*128;
    if (whole >= 0) whole_rise = whole*128;
    if (deferred >= 0) defer_rise = deferred*128;
    if (history >= 0) history_rise = history*128;
}
void decoder_rises(int *fit, int *whole, int *deferred, int *history) {
    *fit = fit_rise/128; *whole = whole_rise/128; *deferred = defer_rise/128; *history = history_rise/128;
}

static void defer(Result *r, bool tried_whole) {
    int rise = burst_rise(r);
    if (rise < (LEAN ? defer_rise : 6*128)) return;
    if (count == MAX_PENDING) {
        head = (head+1)%MAX_PENDING;
        count--;
        drops++;
    }
    Pending *p = &pending[(head+count++)%MAX_PENDING];
    p->r = *r;
    p->strong = rise >= 14*128;
    p->stage = p->strong ? (tried_whole || rise < WHOLE_RISE ? FIT_1090 : FIT_WHOLE) :
               rise >= 12*128 ? FIT_HEADER : FIT_REPEAT;
}

unsigned decoder_evictions(void) {
    return drops;
}

#include "demod/whole_reply.c"

static bool idle_step(int64_t now_ms);
bool decoder_idle(int64_t now_ms) {
    PROF_START();
    bool worked = idle_step(now_ms);
    if (worked) PROF_MARK(P_IDLE);
    return worked;
}

static bool idle_step(int64_t now_ms) {
    check_short(now_ms);
    if (!count) return false;
    Pending *p = &pending[head];
    Result *r = &p->r;
    Response m = models[REG];
    int rank = 0;
    bool ok = false;
    enum FitStage stage = p->stage;
    if (stage != FIT_DONE) p->stage++;
    if (LEAN && stage == FIT_1090) p->stage = burst_rise(r) >= history_rise ? FIT_HEADER : FIT_DONE;
    if (LEAN && stage == FIT_HEADER) p->stage = FIT_DONE;
    HIT_START();
    switch (stage) {
    case FIT_WHOLE:
        /* Retry a strong burst while it is still near the head of the queue.
         * We get here only between fresh captures. The adaptive and history
         * passes can still use the original trace if this fit fails. */
        r->support_count = 0;
        rank = fit_whole_reply(r->capture.raw,r->anchor,r->word);
        ok = accept(r,rank,"whole-reply timing",17);
        if (ok) remember(r);
        break;
    case FIT_1090:
    case FIT_MEASURED:
        m = models[stage==FIT_1090 ? BAND1090 : RF];
        rank = sx_decode_adaptive(r->capture.raw,SAMPLES,r->anchor,m.table,m.size,work,
                                  sizeof(*work),&extra->adaptive,sizeof(extra->adaptive),r->word);
        ok = accept(r,rank,"per-burst response",17);
        if (ok) remember(r);
        break;
    case FIT_HEADER:
        ok = try_history(r);
        if (!LEAN && !p->strong) p->stage = FIT_REPEAT;
        break;
    case FIT_RESIDUAL:
        r->support_count = 0;
        rank = sx_decode_residual(r->capture.raw,SAMPLES,r->anchor,m.table,m.size,
                                  work,sizeof(*work),r->word);
        ok = accept(r,rank,"paired residual",17);
        break;
    case FIT_REPEAT: {
        r->support_count = 0;
        uint32_t support[6];
        rank = sx_repeat_add(r->capture.raw,SAMPLES,r->anchor,m.table,m.size,work,sizeof(*work),
                             repeats,sizeof(*repeats),r->capture.block,r->capture.last_ms,r->word,support);
        ok = accept(r,rank,"repeated DF17",17);
        if (ok && support[0]<=5) {
            r->support_count = support[0];
            memcpy(r->support,support+1,r->support_count*sizeof(*support));
        }
        break;
    }
    case FIT_DONE:
        break;
    }
    HIT_TIME(HIT_IDLE+stage);
    count_hit(HIT_IDLE+stage,ok);
    if (ok) {
        for (int i = 0; i < 16; i++)
            if (family[i].capture.block == r->capture.block) family[i].length = 0;
        publish(r);
    }
    if (ok || p->stage == FIT_DONE) {
        head = (head+1)%MAX_PENDING;
        count--;
    }
    return true;
}

/* Bench test words (DF2) come only from a test transmitter on the bench.
 * Looking for them costs about a quarter of decode time on the T-Echo, so
 * that build starts with them off ("bench on" turns them back on). */
#ifndef DECODER_BENCH_DEFAULT
#define DECODER_BENCH_DEFAULT 1
#endif
static bool bench_words = DECODER_BENCH_DEFAULT;
void decoder_set_bench(bool on) { bench_words = on; }
bool decoder_bench(void) { return bench_words; }

void decoder_capture(const Capture *c) {
    static uint32_t previous_hz;
    if (previous_hz!=c->dial_hz) {
        /* A repeat or an address hint belongs to the channel that heard it.
         * Raw captures are tagged by the radio before entering the queue. */
        drops+=count;
        head=count=short_count=short_checked=next_known=next_miss=family_slot=0;
        short_ms=-2001;
        hint_ms=-60001;
        short_logged=-30001;
        memset(known,0,sizeof(known));
        memset(missed,0,sizeof(missed));
        memset(family,0,sizeof(family));
        memset(address_hint,0,sizeof(address_hint));
        memset(repeats,0,sizeof(*repeats));
        memset(short_sum,0,sizeof(*short_sum));
        previous_hz=c->dial_hz;
    }
    Result r = {.capture=*c};
    candidate_t positions[12], best = {0}, fixture[3];
    PROF_START();
    int n = sx_preambles_model(c->raw,SAMPLES,shape_data,ASSET_SIZE(shape),positions,12,4,3500);
#ifdef DECODER_PROFILE
    prof_captures++; prof_positions+=n;
#endif
    PROF_MARK(P_PREAMBLE);
    bool hint = c->last_ms >= hint_ms && c->last_ms-hint_ms <= 60000;
    collect_short(c);
    /* On the strongest preamble, try the responses measured at 1090 MHz
     * first. A good match here saves several full-frame trellis searches. */
    for (int i = 0; i < n; i++)
        if (positions[i].score > best.score) best = positions[i];
    /* A strong burst that the two 1090 MHz responses miss is most often a
     * timing error that the whole-reply fit fixes. Do that fit now: on a busy
     * T-Echo the queue rarely empties, so a deferred fit seldom gets its turn. */
    bool tried_whole = false;
    if (n) {
        position(&r,best);
        /* T-Echo field counts: 1090 MHz costs 4 decoder-seconds per frame
         * and whole-reply 6.5. Tried after those two, fast RSSI found 0 of
         * 2,789 in an hour (and the DF11 family search 1 of 2,789), using 30%
         * of decode time, so lean skips both. */
        int rise = burst_rise(&r);
        bool found = (!LEAN || rise >= FIT_RISE) && try_model(&r,BAND1090);
        found = found || (!LEAN && try_model(&r,FAST1090));
        if (!found && rise >= WHOLE_RISE) {
            tried_whole = true;
            HIT_START();
            found = accept(&r,fit_whole_reply(c->raw,r.anchor,r.word),"whole-reply timing",17);
            HIT_TIME(HIT_WHOLE);
            count_hit(HIT_WHOLE,found);
        }
        found = found || (!LEAN && (try_model(&r,RF) || try_model(&r,REG)));
        PROF_MARK(P_BEST);
        if (found) goto independent;
    }
    for (int i = 0; i < n; i++) {
        if (positions[i].sample == best.sample) continue;
        position(&r,positions[i]);
        if ((!LEAN && (try_model(&r,RF) || try_model(&r,REG))) || try_model(&r,BAND1090)) {
            PROF_MARK(P_OTHERS);
            goto independent;
        }
    }
    PROF_MARK(P_OTHERS);
    if (hint) {
        Response m = models[REG];
        HIT_START();
        for (int i = 0; i < n; i++) {
            position(&r,positions[i]);
            int rank = sx_decode_tracked(c->raw,SAMPLES,r.anchor,m.table,m.size,work,
                                         sizeof(*work),r.word,address_hint,7);
            if (accept(&r,rank,"DF11-assisted",17)) {
                HIT_TIME(HIT_HINT); count_hit(HIT_HINT,true);
                PROF_MARK(P_HINT); goto done;
            }
        }
        HIT_TIME(HIT_HINT); count_hit(HIT_HINT,false);
        PROF_MARK(P_HINT);
    }
    bool family_hit = !LEAN && n && try_family(&r,positions,n,hint);
    PROF_MARK(P_FAMILY);
    if (family_hit) return;
    int nf = bench_words ? sx_preambles_model(c->raw,SAMPLES,test_shape,sizeof(test_shape),fixture,3,4,3500) : 0;
    Response m = models[BAND1090];
    for (int i = 0; i < nf; i++) {
        position(&r,fixture[i]);
        int rank = sx_decode_test(c->raw,SAMPLES,r.anchor,m.table,m.size,work,sizeof(*work),r.word);
        if (accept(&r,rank,"TEST",2)) { PROF_MARK(P_TEST); goto done; }
    }
    PROF_MARK(P_TEST);
    position(&r,best);
    r.length = 0;
    if (n) defer(&r,tried_whole);
    goto done;
independent:
    remember(&r);
done:
    publish(&r);
}

#ifdef ESP_PLATFORM
bool decoder_workspace_internal(void) { return esp_ptr_internal(work); }
#endif

bool decoder_init(Report report) {
    publish = report;
    models[RF] = response(measured_data,measured_end,"measured RF");
    models[REG] = response(registers_data,registers_end,"register updates");
    models[SHORT] = response(short_reply_data,short_reply_end,"short replies");
    models[BAND1090] = response(standard_data,standard_end,"1090 MHz RF");
    models[FAST1090] = response(fast_data,fast_end,"1090 MHz fast RSSI");
    make_test_shape();
#ifdef ESP_PLATFORM
    /* Ordinary calloc prefers PSRAM for a block this large. Every trellis
     * search uses this workspace, so ask for fast internal RAM first. */
    work = heap_caps_calloc(1,sizeof(*work),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    if (!work)
#endif
    work = calloc(1,sizeof(*work));
    extra = calloc(1,sizeof(*extra));
    repeats = calloc(1,sizeof(*repeats));
    short_sum = calloc(1,sizeof(*short_sum));
    pending = calloc(MAX_PENDING,sizeof(*pending));
    return work && extra && repeats && short_sum && pending;
}
