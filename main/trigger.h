#ifndef LILYGO_TRIGGER_H
#define LILYGO_TRIGGER_H
/* The radio starts a recording when the 60 us average rises above the floor
 * by `margin` half-dB codes (2.5 dB by default). "trigger auto" lets the
 * margin climb while the decoder queue overflows and drift back when quiet.
 * It is experimental: a higher level crosses later in each reply, and on a
 * T-Echo at the 7 dB cap nothing decoded. "trigger <n>" fixes the level. */
#include <stdbool.h>
#include <stdint.h>

enum {
    TRIGGER_MIN = 5,         /* 2.5 dB, the original fixed setting. */
    TRIGGER_MAX = 14,        /* 7 dB, still 5 dB below the weakest decode. */
    TRIGGER_RAISE_MS = 1000, /* At most one 0.5 dB step up per second... */
    TRIGGER_LOWER_MS = 10000, /* ...and one step down per ten quiet seconds. */
    TRIGGER_UNCHANGED = 0xffff /* For a pending-request mailbox. */
};

typedef struct {
    uint8_t margin;
    bool automatic;
    int64_t raised, quiet_since;
} Trigger;

void trigger_init(Trigger *t);
/* Call for every completed capture. `pressure` is true when the capture was
 * filtered or dropped because the decoder queue was backing up. Returns the
 * margin to use for the next arm. */
uint8_t trigger_update(Trigger *t, int64_t now, bool pressure);
/* Fix the margin (half-dB codes, clamped) or return to automatic with 0. */
void trigger_set(Trigger *t, unsigned margin, int64_t now);
uint8_t trigger_level(uint8_t floor, uint8_t margin);
#endif
