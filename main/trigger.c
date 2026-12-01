#include "trigger.h"

void trigger_init(Trigger *t) {
    /* Fixed by default. On a T-Echo indoors, automatic mode sat at the 7 dB
     * cap and decoded nothing in 10 minutes, against 16 frames at 2.5 dB: a
     * later crossing moves the reply within the capture away from where the
     * decoder looks for the preamble. Keep it as a bench option only. */
    t->margin = TRIGGER_MIN;
    t->automatic = false;
    t->raised = t->quiet_since = 0;
}

uint8_t trigger_update(Trigger *t, int64_t now, bool pressure) {
    if (!t->automatic) return t->margin;
    if (pressure) {
        t->quiet_since = now;
        if (t->margin < TRIGGER_MAX && now-t->raised >= TRIGGER_RAISE_MS) {
            t->margin++;
            t->raised = now;
        }
    } else if (t->margin > TRIGGER_MIN && now-t->quiet_since >= TRIGGER_LOWER_MS) {
        t->margin--;
        t->quiet_since = now;
    }
    return t->margin;
}

void trigger_set(Trigger *t, unsigned margin, int64_t now) {
    t->automatic = margin == 0;
    if (t->automatic) margin = TRIGGER_MIN;
    if (margin < TRIGGER_MIN) margin = TRIGGER_MIN;
    if (margin > 40) margin = 40;
    t->margin = (uint8_t)margin;
    t->raised = t->quiet_since = now;
}

uint8_t trigger_level(uint8_t floor, uint8_t margin) {
    return floor > margin ? (uint8_t)(floor-margin) : 1;
}
