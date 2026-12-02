#include "receiver.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr,"line %d: %s\n",__LINE__,#expr); exit(1); } } while (0)

int main(void) {
    static const uint8_t df17[14]={0x8d,0x4b,0xaa,0x79,0x58,0x0d,0xb4,0x91,0x3f,0xe0,0xa3,0xbe,0x30,0x6b};
    Result r={0};
    char line[40];
    memcpy(r.word,df17,14); r.length=14;
    CHECK(avr_line(line,sizeof(line),&r)==31);
    CHECK(!strcmp(line,"*8d4baa79580db4913fe0a3be306b;\n"));
    r.length=7; r.word[0]=0x5d;
    CHECK(avr_line(line,sizeof(line),&r)==17 && !strcmp(line,"*5d4baa79580db4;\n"));
    r.evidence_index=1;               /* Supporting evidence is not a reply. */
    CHECK(avr_line(line,sizeof(line),&r)==0);
    r.evidence_index=0; r.length=14; r.word[0]=0x10; /* DF2 bench TEST word. */
    CHECK(avr_line(line,sizeof(line),&r)==0);
    r.length=0;                       /* Undecoded power recording. */
    CHECK(avr_line(line,sizeof(line),&r)==0);
    memcpy(r.word,df17,14); r.length=14;
    CHECK(avr_line(line,16,&r)==0);   /* Too small to hold a long reply. */
    puts("avr ok");
    return 0;
}
