#ifndef LILYGO_RECEIVER_H
#define LILYGO_RECEIVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { SAMPLES = 256, HISTORY = 84, AVERAGE = 80 };

typedef struct {
    uint32_t block, dial_hz;
    int64_t first_ms, last_ms; /* Last armed poll and first completed poll. */
    uint8_t floor, threshold, raw[SAMPLES];
} Capture;

typedef struct {
    Capture capture;
    uint8_t word[14];
    unsigned length;           /* Zero means an undecoded power recording. */
    int anchor, score, rank;
    const char *method;
    unsigned evidence_index, evidence_count; /* One-based for a DF11 support trace. */
    unsigned support_count;
    uint32_t support[5];
} Result;

typedef void (*Report)(const Result *result);

/* When the input queue backs up, reserve space for plausible short or long
 * replies. Call after decoder_init. */
typedef enum { NO_REPLY, SHORT_REPLY, LONG_REPLY } ReplyShape;
ReplyShape decoder_candidate(const Capture *capture);

/* One decoder owns its scratch, tracks and pending captures. Call these from
 * the same task. A second task can queue radio captures at any time. */
bool decoder_init(Report report);
#ifdef ESP_PLATFORM
/* Read after initialization to check which RAM the allocator supplied. */
bool decoder_workspace_internal(void);
#endif
bool decoder_self_test(void);
void decoder_capture(const Capture *capture);
bool decoder_idle(int64_t now_ms);
unsigned decoder_evictions(void);
/* SXPROF line with time per decoder stage; empty unless built with DECODER_PROFILE. */
void decoder_profile(char *out, size_t capacity);
/* "SXHITS name=found/tried ..." for each decode method used so far. */
void decoder_hits(char *out, size_t capacity);
void decoder_ranks(char *out, size_t capacity);
/* Fixed-work decode timing; call from the decoder task only. */
void decoder_timing(unsigned reps, uint32_t (*clock_us)(void), uint32_t *good_us, uint32_t *bad_us);
/* Weakest burst rise (in steps of 128) the 1090 fit (lean only) and the
 * whole-reply fit accept; a negative value keeps the current one. */
void decoder_set_rises(int fit, int whole, int deferred, int history);
void decoder_rises(int *fit, int *whole, int *deferred, int *history);
void decoder_set_bench(bool on);   /* Look for DF2 bench test words. */
bool decoder_bench(void);
uint32_t modes_crc(const uint8_t *word, size_t length);

char *receiver_decimal(int64_t value, char buffer[22]);
void observation(char *line, size_t capacity, const Result *r, uint32_t boot,
                 int64_t now, unsigned test_count, unsigned deferred_drops);
/* Writes "*<hex>;\n" for an aircraft word and returns its length, else 0. */
size_t avr_line(char *line, size_t capacity, const Result *r);

#endif
