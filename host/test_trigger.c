#include "trigger.h"
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr,"line %d: %s\n",__LINE__,#expr); exit(1); } } while (0)

int main(void) {
    Trigger t;
    trigger_init(&t);
    CHECK(t.margin==TRIGGER_MIN && !t.automatic);
    CHECK(trigger_update(&t,1000,true)==TRIGGER_MIN);  /* Fixed by default. */
    trigger_set(&t,0,0);
    /* Pressure raises at most one step per second. */
    CHECK(trigger_update(&t,1000,true)==TRIGGER_MIN+1);
    CHECK(trigger_update(&t,1500,true)==TRIGGER_MIN+1);
    CHECK(trigger_update(&t,2000,true)==TRIGGER_MIN+2);
    /* Never past the cap, however long the overload lasts. */
    for (int64_t ms=3000; ms<60000; ms+=100) trigger_update(&t,ms,true);
    CHECK(t.margin==TRIGGER_MAX);
    /* Quiet captures lower it one step per ten seconds. */
    CHECK(trigger_update(&t,65000,false)==TRIGGER_MAX);
    CHECK(trigger_update(&t,70000,false)==TRIGGER_MAX-1);
    CHECK(trigger_update(&t,75000,false)==TRIGGER_MAX-1);
    CHECK(trigger_update(&t,80000,false)==TRIGGER_MAX-2);
    /* A busy moment restarts the quiet timer. */
    trigger_update(&t,85000,true);
    CHECK(trigger_update(&t,94000,false)==TRIGGER_MAX-1);
    for (int64_t ms=100000; ms<400000; ms+=1000) trigger_update(&t,ms,false);
    CHECK(t.margin==TRIGGER_MIN);
    /* A fixed margin ignores pressure until automatic is restored. */
    trigger_set(&t,10,0);
    CHECK(!t.automatic && trigger_update(&t,5000,true)==10);
    trigger_set(&t,0,0);
    CHECK(t.automatic && t.margin==TRIGGER_MIN);
    trigger_set(&t,2,0);
    CHECK(t.margin==TRIGGER_MIN);
    CHECK(trigger_level(194,5)==189 && trigger_level(3,5)==1);
    puts("trigger ok");
    return 0;
}
