/* Embedded DF17 decoding of timed unmodified-SX1262 power samples.
 * Rank time hypotheses against the 13 us known preamble/DF prefix, decode
 * 112 bits with a 64-state trellis, then check the unmodified Mode S CRC.
 */
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifndef SX_SERVICE_RX
#define SX_SERVICE_RX() ((void)0)
#endif

/* Packed 16-bit helpers for the branch metrics. Cortex-M4 (the T-Echo's
 * nRF52840) has single-cycle DSP instructions for these; elsewhere the
 * portable versions compute exactly the same results, so host replays
 * exercise the same arithmetic. Lane 0 is the low half (lower address). */
#if defined(__ARM_FEATURE_DSP) && defined(__GNUC__) && !defined(__aarch64__)
static inline uint32_t sx_ssub16(uint32_t a,uint32_t b){uint32_t r;__asm__("ssub16 %0,%1,%2":"=r"(r):"r"(a),"r"(b));return r;}
static inline uint32_t sx_pkhbt(uint32_t a,uint32_t b){uint32_t r;__asm__("pkhbt %0,%1,%2,lsl #16":"=r"(r):"r"(a),"r"(b));return r;}
static inline uint32_t sx_pkhtb(uint32_t a,uint32_t b){uint32_t r;__asm__("pkhtb %0,%1,%2,asr #16":"=r"(r):"r"(a),"r"(b));return r;}
static inline int32_t sx_smuad(uint32_t a,uint32_t b){int32_t r;__asm__("smuad %0,%1,%2":"=r"(r):"r"(a),"r"(b));return r;}
static inline int32_t sx_smulbb(uint32_t a,uint32_t b){int32_t r;__asm__("smulbb %0,%1,%2":"=r"(r):"r"(a),"r"(b));return r;}
static inline int32_t sx_smultt(uint32_t a,uint32_t b){int32_t r;__asm__("smultt %0,%1,%2":"=r"(r):"r"(a),"r"(b));return r;}
static inline int32_t sx_smlabb(uint32_t a,uint32_t b,int32_t c){int32_t r;__asm__("smlabb %0,%1,%2,%3":"=r"(r):"r"(a),"r"(b),"r"(c));return r;}
static inline int32_t sx_smlatt(uint32_t a,uint32_t b,int32_t c){int32_t r;__asm__("smlatt %0,%1,%2,%3":"=r"(r):"r"(a),"r"(b),"r"(c));return r;}
#else
static inline int32_t sx_lo(uint32_t a){return (int16_t)(a&0xffff);}
static inline int32_t sx_hi(uint32_t a){return (int16_t)(a>>16);}
static inline uint32_t sx_ssub16(uint32_t a,uint32_t b){
    return ((uint32_t)(uint16_t)(sx_lo(a)-sx_lo(b)))|((uint32_t)(uint16_t)(sx_hi(a)-sx_hi(b))<<16);}
static inline uint32_t sx_pkhbt(uint32_t a,uint32_t b){return (a&0xffff)|(b<<16);}
static inline uint32_t sx_pkhtb(uint32_t a,uint32_t b){return (a&0xffff0000u)|((b>>16)&0xffff);}
static inline int32_t sx_smuad(uint32_t a,uint32_t b){return sx_lo(a)*sx_lo(b)+sx_hi(a)*sx_hi(b);}
static inline int32_t sx_smulbb(uint32_t a,uint32_t b){return sx_lo(a)*sx_lo(b);}
static inline int32_t sx_smultt(uint32_t a,uint32_t b){return sx_hi(a)*sx_hi(b);}
static inline int32_t sx_smlabb(uint32_t a,uint32_t b,int32_t c){return c+sx_lo(a)*sx_lo(b);}
static inline int32_t sx_smlatt(uint32_t a,uint32_t b,int32_t c){return c+sx_hi(a)*sx_hi(b);}
#endif
static inline uint32_t sx_pack(int lo,int hi){return (uint32_t)(uint16_t)lo|((uint32_t)(uint16_t)hi<<16);}
static inline uint32_t sx_load2(const int16_t *p){uint32_t v;memcpy(&v,p,4);return v;}

#define SX_BITS 112
#define SX_PHASES 20
#define SX_TEMPLATES 72
#define SX_LEGACY_FETCHES 155
#define SX_MAX_FETCHES 216
#define SX_TOP 24
#define SX_INF 500000000

typedef struct {
    uint16_t score;
    uint8_t at, model, floor;
    int gain;
} sx_trial;

typedef struct {
    int32_t costs[2][64];
    uint8_t decisions[SX_BITS][64];
    uint8_t df, known_n, residual_pair, known_mask[91], known_value[91];
    int16_t obs[SX_MAX_FETCHES];
    sx_trial chosen[SX_TOP];
} sx_workspace;

typedef struct {
    char magic[8];
    uint16_t templates,fetches,phases,prelen;
    uint16_t ratio[256];
    int16_t expected[SX_PHASES][7][128];
    int16_t pre[13*SX_PHASES];
    int16_t ticks[];
} sx_model;

size_t sx_workspace_size(void) { return sizeof(sx_workspace); }
size_t sx_model_size(void) { return sizeof(sx_model)+2*SX_TEMPLATES*SX_LEGACY_FETCHES; }

static int ratio_at(const sx_model *m, int baseline, int code) {
    int k=128+baseline-code;
    if (k<0) k=0;
    if (k>255) k=255;
    return m->ratio[k];
}

static int quiet(const uint8_t *p) {
    uint8_t v[13];
    for (int n=0;n<13;n++) {
        int j=n;
        while (j && v[j-1]>p[n]) {v[j]=v[j-1];j--;}
        v[j]=p[n];
    }
    return v[6];
}

static void insert(sx_trial *q,int *len,sx_trial trial) {
    if (*len==SX_TOP && q[*len-1].score<=trial.score) return;
    int k=*len<SX_TOP ? (*len)++ : SX_TOP-1;
    while (k && q[k-1].score>trial.score) {q[k]=q[k-1];k--;}
    q[k]=trial;
}

/* Mode S CRC-24 (generator 0xfff409), one table lookup per byte. Every
 * list-decoding pop checks a candidate word, so this runs hundreds of
 * times per capture. The table is the bitwise form applied to each byte value. */
static const uint32_t sx_crc_table[256]={
    0x000000,0xfff409,0x001c1b,0xffe812,0x003836,0xffcc3f,0x00242d,0xffd024,
    0x00706c,0xff8465,0x006c77,0xff987e,0x00485a,0xffbc53,0x005441,0xffa048,
    0x00e0d8,0xff14d1,0x00fcc3,0xff08ca,0x00d8ee,0xff2ce7,0x00c4f5,0xff30fc,
    0x0090b4,0xff64bd,0x008caf,0xff78a6,0x00a882,0xff5c8b,0x00b499,0xff4090,
    0x01c1b0,0xfe35b9,0x01ddab,0xfe29a2,0x01f986,0xfe0d8f,0x01e59d,0xfe1194,
    0x01b1dc,0xfe45d5,0x01adc7,0xfe59ce,0x0189ea,0xfe7de3,0x0195f1,0xfe61f8,
    0x012168,0xfed561,0x013d73,0xfec97a,0x01195e,0xfeed57,0x010545,0xfef14c,
    0x015104,0xfea50d,0x014d1f,0xfeb916,0x016932,0xfe9d3b,0x017529,0xfe8120,
    0x038360,0xfc7769,0x039f7b,0xfc6b72,0x03bb56,0xfc4f5f,0x03a74d,0xfc5344,
    0x03f30c,0xfc0705,0x03ef17,0xfc1b1e,0x03cb3a,0xfc3f33,0x03d721,0xfc2328,
    0x0363b8,0xfc97b1,0x037fa3,0xfc8baa,0x035b8e,0xfcaf87,0x034795,0xfcb39c,
    0x0313d4,0xfce7dd,0x030fcf,0xfcfbc6,0x032be2,0xfcdfeb,0x0337f9,0xfcc3f0,
    0x0242d0,0xfdb6d9,0x025ecb,0xfdaac2,0x027ae6,0xfd8eef,0x0266fd,0xfd92f4,
    0x0232bc,0xfdc6b5,0x022ea7,0xfddaae,0x020a8a,0xfdfe83,0x021691,0xfde298,
    0x02a208,0xfd5601,0x02be13,0xfd4a1a,0x029a3e,0xfd6e37,0x028625,0xfd722c,
    0x02d264,0xfd266d,0x02ce7f,0xfd3a76,0x02ea52,0xfd1e5b,0x02f649,0xfd0240,
    0x0706c0,0xf8f2c9,0x071adb,0xf8eed2,0x073ef6,0xf8caff,0x0722ed,0xf8d6e4,
    0x0776ac,0xf882a5,0x076ab7,0xf89ebe,0x074e9a,0xf8ba93,0x075281,0xf8a688,
    0x07e618,0xf81211,0x07fa03,0xf80e0a,0x07de2e,0xf82a27,0x07c235,0xf8363c,
    0x079674,0xf8627d,0x078a6f,0xf87e66,0x07ae42,0xf85a4b,0x07b259,0xf84650,
    0x06c770,0xf93379,0x06db6b,0xf92f62,0x06ff46,0xf90b4f,0x06e35d,0xf91754,
    0x06b71c,0xf94315,0x06ab07,0xf95f0e,0x068f2a,0xf97b23,0x069331,0xf96738,
    0x0627a8,0xf9d3a1,0x063bb3,0xf9cfba,0x061f9e,0xf9eb97,0x060385,0xf9f78c,
    0x0657c4,0xf9a3cd,0x064bdf,0xf9bfd6,0x066ff2,0xf99bfb,0x0673e9,0xf987e0,
    0x0485a0,0xfb71a9,0x0499bb,0xfb6db2,0x04bd96,0xfb499f,0x04a18d,0xfb5584,
    0x04f5cc,0xfb01c5,0x04e9d7,0xfb1dde,0x04cdfa,0xfb39f3,0x04d1e1,0xfb25e8,
    0x046578,0xfb9171,0x047963,0xfb8d6a,0x045d4e,0xfba947,0x044155,0xfbb55c,
    0x041514,0xfbe11d,0x04090f,0xfbfd06,0x042d22,0xfbd92b,0x043139,0xfbc530,
    0x054410,0xfab019,0x05580b,0xfaac02,0x057c26,0xfa882f,0x05603d,0xfa9434,
    0x05347c,0xfac075,0x052867,0xfadc6e,0x050c4a,0xfaf843,0x051051,0xfae458,
    0x05a4c8,0xfa50c1,0x05b8d3,0xfa4cda,0x059cfe,0xfa68f7,0x0580e5,0xfa74ec,
    0x05d4a4,0xfa20ad,0x05c8bf,0xfa3cb6,0x05ec92,0xfa189b,0x05f089,0xfa0480,
};
static uint32_t sx_crc(const uint8_t *frame,int length) {
    uint32_t s=0;
    for (int j=0;j<length;j++) s=((s<<8)&0xffffff)^sx_crc_table[((s>>16)^frame[j])&0xff];
    return s;
}

static int check_frame(const uint8_t *frame,int bits) {
    if (bits==112) return (frame[0]>>3)==17 && sx_crc(frame,14)==0;
    /* DF11 replies carry an interrogator identifier in the low parity bits.
     * The host records the actual overlay and confirms an isolated hit by RF
     * comparison or repetition before attributing it to an aircraft. */
    uint32_t parity=((uint32_t)frame[4]<<16)|((uint32_t)frame[5]<<8)|frame[6];
    return (frame[0]>>3)==11 && (sx_crc(frame,4)^parity)<80;
}

static int check_selected_format(const uint8_t *frame,int bits,int df) {
    if(df==2)
        return bits==112 && (frame[0]>>3)==2 && frame[1]=='T' && frame[2]=='E' &&
               frame[3]=='S' && frame[4]=='T' && sx_crc(frame,14)==0;
    return check_frame(frame,bits);
}


#define SX_ALTERNATIVES 8
typedef struct {
    int32_t cost;
    uint8_t frame[14];
} sx_alternative;
typedef struct {
    sx_workspace base;
    int32_t delta[SX_BITS][64];
    sx_alternative selected[SX_ALTERNATIVES];
    int count;
} sx_list_workspace;

size_t sx_list_workspace_size(void) { return sizeof(sx_list_workspace); }

static void traceback(const sx_workspace *w,int state,int change,uint8_t *frame,int bits) {
    for(int k=0;k<14;k++)frame[k]=0;
    for(int n=bits-1;n>=0;n--){
        int bit=n+3;
        if(bit<bits) frame[bit>>3]|=(state&1)<<(7-(bit&7));
        state=(state>>1)+32*(w->decisions[n][state]^(n==change));
    }
    frame[0]|=(state&7)<<5;
}

/* Retain at most eight distinct paths across every frame timing. No CRC
 * enters selection or ranking. A deviation follows the second predecessor
 * at one trellis state and then its maximum-likelihood predecessor chain. */
static int retain_rejects(const sx_list_workspace *w,int cost) {
    return cost>=SX_INF || (w->count==SX_ALTERNATIVES && cost>=w->selected[w->count-1].cost);
}
static void retain_frame(sx_list_workspace *w,const uint8_t *frame,int cost);
static void retain(sx_list_workspace *w,int final,int change,int cost) {
    if(retain_rejects(w,cost)) return;
    uint8_t frame[14];
    traceback(&w->base,final,change,frame,112);
    retain_frame(w,frame,cost);
}

/* A deviation at bit `change` shares every later state and output bit with
 * the best path, so only the bits below it need a fresh traceback. `state`
 * is the best path's state at that bit; `best` is its decoded word. This
 * gives exactly the word traceback(final,change) would. */
static void retain_deviation(sx_list_workspace *w,const uint8_t *best,int change,int state,int cost) {
    if(retain_rejects(w,cost)) return;
    uint8_t frame[14];
    for(int k=0;k<14;k++)frame[k]=best[k];
    state=(state>>1)+32*(w->base.decisions[change][state]^1);
    for(int n=change-1;n>=0;n--){
        int bit=n+3;
        if(bit<112){  /* The last three trellis steps carry no frame bit. */
            int mask=1<<(7-(bit&7));
            if(state&1) frame[bit>>3]|=mask; else frame[bit>>3]&=~mask;
        }
        state=(state>>1)+32*w->base.decisions[n][state];
    }
    frame[0]=(frame[0]&0x1f)|((state&7)<<5);
    retain_frame(w,frame,cost);
}

static void retain_frame(sx_list_workspace *w,const uint8_t *frame,int cost) {
    int at=0;
    while(at<w->count){
        int same=1;
        for(int k=0;k<14;k++)if(frame[k]!=w->selected[at].frame[k]){same=0;break;}
        if(same)break;
        at++;
    }
    if(at<w->count && w->selected[at].cost<=cost)return;
    if(at==w->count){
        if(w->count<SX_ALTERNATIVES)w->count++;
        else at--;
    }
    while(at>0 && w->selected[at-1].cost>cost){
        w->selected[at].cost=w->selected[at-1].cost;
        for(int k=0;k<14;k++)w->selected[at].frame[k]=w->selected[at-1].frame[k];
        at--;
    }
    w->selected[at].cost=cost;
    for(int k=0;k<14;k++)w->selected[at].frame[k]=frame[k];
}

static void alternate_paths(sx_list_workspace *w,int final) {
    int state=final,best=w->base.costs[0][final];
    uint8_t word[14];
    traceback(&w->base,final,-1,word,112);
    for(int n=111;n>=0;n--){
        int delta=w->delta[n][state];
        retain_deviation(w,word,n,state,best+delta);
        state=(state>>1)+32*w->base.decisions[n][state];
    }
    for(int k=0;k<64;k++)
        if(k!=final)retain(w,k,-1,w->base.costs[0][k]);
}

/* Both microcontrollers spend much of their decoding time in the trellis.
 * Keep the bus and register timing loops outside this optimization scope. */
#if (defined(__XTENSA__) || defined(NRF52840_XXAA)) && defined(__GNUC__)
#pragma GCC push_options
#pragma GCC optimize ("O3")
#endif

/* Alternate likelihood for the uniformly spaced power readings. For
 * consecutive samples include one quarter of the previous prediction error.
 * Across a bit boundary the previous seven-bit context has one unknown
 * oldest bit. Average its two predictions before computing the residual. */
static void paired_residual_costs(const sx_model *model, const sx_workspace *work,
                                  const int16_t *ticks, int bit, int bits, int edge,
                                  int begin, int end, int32_t *cost) {
    const int start = (8+bit)*SX_PHASES;
    const int prior_edge = bit-1 < 3 ? bit-1 : bit-1 < bits-3 ? 3 : bit-1-bits+7;
    memset(cost, 0, 128*sizeof(*cost));
    for (int k=begin; k<end; k++) {
        const int16_t *current = model->expected[ticks[k]-start][edge];
        int before = ticks[k-1]-start;
        int same = before >= 0;
        const int16_t *prior = same ? model->expected[before][edge]
                                   : model->expected[before+SX_PHASES][prior_edge];
        for (int state=0; state<128; state++) {
            int prev = same ? prior[state] : (prior[state>>1]+prior[(state>>1)|64])/2;
            int delta = work->obs[k]-current[state] + (work->obs[k-1]-prev)/4;
            cost[state] += delta*delta;
        }
    }
}

static int decode_one(const uint8_t *raw,const sx_model *m,sx_workspace *w,
                      const sx_trial *q,uint8_t *frame,sx_list_workspace *alternatives,int bits) {
    const int16_t *ticks=m->ticks+q->model*m->fetches;
    int j=0;
    for (int k=0;k<m->fetches;k++) {
        int x=64*(ratio_at(m,q->floor,raw[q->at+k])-256)/q->gain;
        if (x>900) x=900;
        if (x < -220) x=-220;
        w->obs[k]=(int16_t)x;
    }
    for (int s=0;s<64;s++) w->costs[0][s]=0;
    while (j<m->fetches && ticks[j]<8*SX_PHASES) j++;
    for (int n=0;n<bits;n++) {
        if ((n&15)==0) SX_SERVICE_RX();
        int edge=n<3?n:n<bits-3?3:n-bits+7;
        int start=(8+n)*SX_PHASES;
        int begin=j;
        while (j<m->fetches && ticks[j]<start+SX_PHASES) j++;
        const int32_t *old=w->costs[n&1];
        int32_t *next=w->costs[(n+1)&1];
        int32_t branch[128];
        if (w->residual_pair && n>=3 && begin<j && begin>0 &&
            ticks[begin-1]>=start-SX_PHASES && ticks[begin-1]>=8*SX_PHASES) {
            paired_residual_costs(m,w,ticks,n,bits,edge,begin,j,branch);
        } else if(begin==j) {
            memset(branch,0,sizeof(branch));
        } else {
            /* Most bits hold one to three readings. Keep each state's sum in a
             * register across them instead of storing branch[] once per
             * reading: on the 64 MHz T-Echo this loop is most of the decode. */
            const int count=j-begin;
            const int16_t *e0=m->expected[ticks[begin]-start][edge];
            const int o0=w->obs[begin];
            /* Two states per step with packed 16-bit lanes. Observations lie in
             * [-220,900] and expected values in [13,136], so every difference
             * fits a lane and the sums of squares fit 32 bits. */
            const uint32_t p0=sx_pack(o0,o0);
            if(count==1) {
                for(int s=0;s<128;s+=2) {
                    uint32_t d=sx_ssub16(p0,sx_load2(e0+s));
                    branch[s]=sx_smulbb(d,d); branch[s+1]=sx_smultt(d,d);
                }
            } else if(count==2) {
                const int16_t *e1=m->expected[ticks[begin+1]-start][edge];
                const uint32_t p1=sx_pack(w->obs[begin+1],w->obs[begin+1]);
                for(int s=0;s<128;s+=2) {
                    uint32_t d0=sx_ssub16(p0,sx_load2(e0+s)), d1=sx_ssub16(p1,sx_load2(e1+s));
                    uint32_t lo=sx_pkhbt(d0,d1), hi=sx_pkhtb(d1,d0);
                    branch[s]=sx_smuad(lo,lo); branch[s+1]=sx_smuad(hi,hi);
                }
            } else {
                const int16_t *e1=m->expected[ticks[begin+1]-start][edge];
                const int16_t *e2=m->expected[ticks[begin+2]-start][edge];
                const uint32_t p1=sx_pack(w->obs[begin+1],w->obs[begin+1]);
                const uint32_t p2=sx_pack(w->obs[begin+2],w->obs[begin+2]);
                for(int s=0;s<128;s+=2) {
                    uint32_t d0=sx_ssub16(p0,sx_load2(e0+s)), d1=sx_ssub16(p1,sx_load2(e1+s));
                    uint32_t d2=sx_ssub16(p2,sx_load2(e2+s));
                    uint32_t lo=sx_pkhbt(d0,d1), hi=sx_pkhtb(d1,d0);
                    branch[s]=sx_smlabb(d2,d2,sx_smuad(lo,lo));
                    branch[s+1]=sx_smlatt(d2,d2,sx_smuad(hi,hi));
                }
                for(int k=begin+3;k<j;k++) {
                    const int16_t *expected=m->expected[ticks[k]-start][edge];
                    const uint32_t p=sx_pack(w->obs[k],w->obs[k]);
                    for(int s=0;s<128;s+=2) {
                        uint32_t d=sx_ssub16(p,sx_load2(expected+s));
                        branch[s]=sx_smlabb(d,d,branch[s]); branch[s+1]=sx_smlatt(d,d,branch[s+1]);
                    }
                }
            }
        }
        uint8_t *decided=w->decisions[n];
        if(n>=w->known_n && alternatives) {
            /* The list decoder's common case: the same paired add-compare-
             * select as below, also recording each state's survivor margin. */
            int32_t *delta=alternatives->delta[n];
            for (int half=0;half<32;half++) {
                const int lo=old[half], hi=old[32+half];
                const int s0=2*half, s1=s0+1;
                int a=lo+branch[s0], b=hi+branch[s0+64];
                delta[s0]=a>b?a-b:b-a; decided[s0]=(uint8_t)(b<a); next[s0]=b<a?b:a;
                a=lo+branch[s1]; b=hi+branch[s1+64];
                delta[s1]=a>b?a-b:b-a; decided[s1]=(uint8_t)(b<a); next[s1]=b<a?b:a;
            }
        } else if(n<w->known_n || alternatives) {
            for (int state=0;state<64;state++) {
                int a=old[state>>1]+branch[state],b=old[32+(state>>1)]+branch[state+64];
                if(n<w->known_n){
                    int mask=w->known_mask[n],value=w->known_value[n];
                    if((state&mask)!=value)a=SX_INF;
                    if(((state+64)&mask)!=value)b=SX_INF;
                }
                if(alternatives)alternatives->delta[n][state]=a>b?a-b:b-a;
                decided[state]=(uint8_t)(b<a);
                next[state]=b<a?b:a;
            }
        } else {
            /* Past the known header bits, without alternatives: the plain
             * add-compare-select, two states per pass sharing one parent pair. */
            for (int half=0;half<32;half++) {
                const int lo=old[half], hi=old[32+half];
                const int s0=2*half, s1=s0+1;
                int a=lo+branch[s0], b=hi+branch[s0+64];
                decided[s0]=(uint8_t)(b<a); next[s0]=b<a?b:a;
                a=lo+branch[s1]; b=hi+branch[s1+64];
                decided[s1]=(uint8_t)(b<a); next[s1]=b<a?b:a;
            }
        }
    }
    int state=0;
    for (int s=1;s<64;s++) if(w->costs[0][s]<w->costs[0][state]) state=s;
    traceback(w,state,-1,frame,bits);
    if(check_selected_format(frame,bits,w->df))return 1;
    if(alternatives)alternate_paths(alternatives,state);
    return 0;
}

static int same_ticks(const int16_t *left, const int16_t *right, int n) {
    for(int k=0;k<n;k++) if(left[k]!=right[k]) return 0;
    return 1;
}

/* Most of the 72 stored timing grids repeat an earlier one moved by whole
 * samples: from its first reading at or after the preamble start, grid 23
 * reads the same ticks as grid 0 does one sample later. Two trials that start
 * those ticks at the same sample compute the same observations, quiet level,
 * gain, preamble error and trellis. `origin` names the first grid with each
 * tick sequence (itself when none); `first` is a grid's first tick >= 0. */
typedef struct {
    const sx_model *model;
    uint8_t origin[SX_TEMPLATES], first[SX_TEMPLATES];
} sx_origins;

static int first_tick(const sx_model *m, int grid) {
    const int16_t *ticks = m->ticks+grid*m->fetches;
    int first = 0;
    while (first < m->fetches && ticks[first] < 0) first++;
    return first;
}

/* The T-Echo decodes with few models and has little RAM: 148 bytes each. */
#ifdef DECODER_LEAN
#define SX_ORIGIN_MODELS 4
#else
#define SX_ORIGIN_MODELS 8
#endif
static const sx_origins *grid_origins(const sx_model *m) {
    static sx_origins cache[SX_ORIGIN_MODELS];
    static unsigned next;
    for (unsigned i = 0; i < SX_ORIGIN_MODELS; i++) if (cache[i].model == m) return &cache[i];
    sx_origins *o = &cache[next++ % SX_ORIGIN_MODELS];
    for (int g = 0; g < SX_TEMPLATES; g++) {
        const int16_t *ticks = m->ticks+g*m->fetches;
        int first = first_tick(m, g);
        o->first[g] = (uint8_t)first;
        o->origin[g] = (uint8_t)g;
        for (int i = 0; i < g; i++) {
            int start = o->first[i], n = m->fetches-(first > start ? first : start);
            if (same_ticks(ticks+first, m->ticks+i*m->fetches+start, n)) { o->origin[g] = (uint8_t)i; break; }
        }
    }
    o->model = m;
    return o;
}

/* Whether trial (at, grid) repeats one of its origin grid already scored in
 * the window [low, high]: the same samples, ticks and bounds. */
static int shifted_repeat(const sx_model *m, const sx_origins *o, int grid, int at,
                          int low, int high, size_t n) {
    int origin = o->origin[grid];
    if (origin == grid) return 0;
    int moved = at+o->first[grid]-o->first[origin];
    return moved >= low && moved <= high && moved >= 0 && (size_t)(moved+m->fetches) <= n;
}

/* The ranked path search needs each timing's full trellis (decisions and
 * margins). Lean decoding runs it straight after that timing's list decode
 * instead of decoding the timing a second time later; ranked_header sets
 * this for the duration of one call. */
static int (*rank_inline)(void *ctx, uint8_t *frame);
static void *rank_inline_ctx;
static int rank_inline_timings;

static int tried_timing(const sx_model *m, const sx_trial *trials, int index) {
    const sx_trial *q = &trials[index];
    const int16_t *ticks = m->ticks+q->model*m->fetches;
    for(int i=index-1;i>=0 && trials[i].score==q->score;i--) {
        if(trials[i].at==q->at && same_ticks(ticks,m->ticks+trials[i].model*m->fetches,m->fetches)) return 1;
    }
    return 0;
}

/* `raw` includes a complete frame and at least 13 post-frame readings.
 * A positive return value is the one-based rank of the CRC-valid hypothesis. */
static int decode_window_header(const uint8_t *raw,size_t n,int anchor,const void *model,size_t model_len,
              void *workspace,size_t work_len,uint8_t *frame,sx_list_workspace *alternatives,int bits,int distinct,
              const uint8_t *header, int df, int status_layout, int residual_pair) {
    const sx_model *m=model;
    sx_workspace *w=workspace;
    if (model_len<sizeof(*m)||work_len<sizeof(*w)||n<120||anchor<0||anchor>240||
        m->magic[0]!='S'||m->magic[1]!='X'||m->magic[6]!='C'||m->magic[7]!='1'||
        m->magic[2]!='D'||m->magic[3]!='F'||m->magic[4]!='1'||m->magic[5]!=(bits==112?'7':'1')||
        m->templates!=SX_TEMPLATES||m->fetches<(bits==112?110:69)||m->fetches>SX_MAX_FETCHES||
        model_len!=sizeof(*m)+2u*SX_TEMPLATES*m->fetches||m->phases!=SX_PHASES||
        m->prelen!=13*SX_PHASES) return -1;
    const int count_known=header?32:5;
    w->df=(uint8_t)df;
    w->residual_pair=(uint8_t)residual_pair;
    w->known_n=(status_layout?88:count_known)+3;
    for(int t=0;t<w->known_n;t++){
        int mask=0,value=0;
        for(int k=0;k<7;k++){
            int pos=t-3+k;
            int bit;
            if(pos>=0 && pos<count_known){
                bit=header?(header[pos/8]>>(7-pos%8))&1:(df>>(4-pos))&1;
            } else if(status_layout && pos>=32 && pos<40) {
                bit=(0xe1>>(39-pos))&1;  /* TC28, subtype 1 */
            } else if(status_layout && pos>=56 && pos<88) {
                bit=0;  /* Optional zero-filled reserved field in the recorded layout. */
            } else continue;
            mask|=1<<(6-k);
            value|=bit<<(6-k);
        }
        w->known_mask[t]=mask;
        w->known_value[t]=value;
    }
    const sx_origins *origins=distinct?grid_origins(m):NULL;
    /* Several timing grids place the body in exactly the same samples.
     * The nine possible starts around this anchor then have the same gain
     * and quiet level. Only the preamble fit depends on the grid phase. */
    int cached_body=-1, cached_stop=-1, gains[9], floors[9];
    int count=0;
    for (int ph=0;ph<SX_TEMPLATES;ph++) {
        if ((ph&3)==0) SX_SERVICE_RX();
        const int16_t *ticks=m->ticks+ph*m->fetches;
        int first=0,body=0,stop=0,pre_end=0;
        for (int k=1;k<m->fetches;k++) if(ticks[k]<ticks[k-1]) return -1;
        /* Distinct timings skip a grid that repeats an earlier one at the same
         * start, and a moved copy at a start already scored below. */
        if(distinct && origins->origin[ph]!=ph && origins->first[ph]==origins->first[origins->origin[ph]]) continue;
        while (first<m->fetches && ticks[first]<0) first++;
        /* The saved prefix includes five DF17 bits. A bench word shares
         * the actual eight-microsecond preamble only. */
        int prefix_ticks=(df==2?8:13)*SX_PHASES;
        while (pre_end<m->fetches && ticks[pre_end]<prefix_ticks) pre_end++;
        while (body<m->fetches && ticks[body]<8*SX_PHASES) body++;
        while (stop<m->fetches && ticks[stop]<(bits+8)*SX_PHASES) stop++;
        if (body>=stop || pre_end<=first) continue;
        int low=anchor>4?anchor-4:0;
        bool reuse=body==cached_body && stop==cached_stop;
        for(int at=low;at<=anchor+4;at++) {
            if((size_t)(at+stop+13)>n || (size_t)(at+m->fetches)>n) continue;
            int slot=at-low;
            if (!reuse) {
                int floor=quiet(raw+at+stop), sum=0;
                for (int k=body;k<stop;k++) sum+=ratio_at(m,floor,raw[at+k]);
                floors[slot]=floor;
                gains[slot]=sum/(stop-body)-256;
            }
            int floor=floors[slot], gain=gains[slot];
            if(gain<=51) continue;
            if(distinct && shifted_repeat(m,origins,ph,at,low,anchor+4,n)) continue;
            int32_t error=0;
            for(int k=first;k<pre_end;k++) {
                int x=64*(ratio_at(m,floor,raw[at+k])-256)/gain-m->pre[ticks[k]];
                if (x>4096) x=4096;
                if (x < -4096) x=-4096;
                error+=x*x;
            }
            /* The maximum summed error fits in signed 32 bits. */
            int score=(int)error/(pre_end-first);
            if(score<65535) {
                sx_trial q={(uint16_t)score,(uint8_t)at,(uint8_t)ph,(uint8_t)floor,gain};
                insert(w->chosen,&count,q);
            }
        }
        cached_body=body;
        cached_stop=stop;
    }
    if(!frame)return count; /* Timing preparation for the two-response decoder. */
    if(alternatives)alternatives->count=0;
    for(int i=0;i<count;i++) {
        const sx_trial *q=&w->chosen[i];
        /* Preserve the timing rank, all alternatives and the final unchecked output. */
        if(!distinct && i+1<count && tried_timing(m,w->chosen,i)) continue;
        if(decode_one(raw,m,w,q,frame,alternatives,bits))return i+1;
        if(rank_inline && i<rank_inline_timings){
            int rank=rank_inline(rank_inline_ctx,frame);
            if(rank)return 1000*(i+1)+rank;
        }
    }
    if(alternatives)for(int i=0;i<alternatives->count;i++){
        if(check_selected_format(alternatives->selected[i].frame,112,df)){
            for(int k=0;k<14;k++)frame[k]=alternatives->selected[i].frame[k];
            return SX_TOP+i+1;
        }
    }
    return 0;
}

static int decode_window_mode(const uint8_t *raw,size_t n,int anchor,const void *model,size_t model_len,
              void *workspace,size_t work_len,uint8_t *frame,sx_list_workspace *alternatives,int bits,int distinct) {
    return decode_window_header(raw,n,anchor,model,model_len,workspace,work_len,
                                frame,alternatives,bits,distinct,NULL,bits==112?17:11,0,0);
}

int sx_decode(const uint8_t *raw,size_t n,int anchor,const void *model,size_t model_len,
              void *workspace,size_t work_len,uint8_t *frame) {
    return decode_window_mode(raw,n,anchor,model,model_len,workspace,work_len,frame,NULL,112,0);
}
int sx_decode_list(const uint8_t *raw,size_t n,int anchor,const void *model,size_t model_len,
                   void *workspace,size_t work_len,uint8_t *frame) {
    if(work_len<sizeof(sx_list_workspace))return -1;
    return decode_window_mode(raw,n,anchor,model,model_len,workspace,work_len,frame,workspace,112,0);
}


int sx_decode11(const uint8_t *raw,size_t n,int anchor,const void *model,size_t model_len,
                void *workspace,size_t work_len,uint8_t *frame) {
    return decode_window_mode(raw,n,anchor,model,model_len,workspace,work_len,frame,NULL,56,0);
}

#include "ranked.c"
#include "family.c"

#include "history.c"

#if (defined(__XTENSA__) || defined(NRF52840_XXAA)) && defined(__GNUC__)
#pragma GCC pop_options
#endif
