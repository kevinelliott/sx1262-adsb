/* Bounded serial list Viterbi for 112-bit Mode S. The path order depends
 * exclusively on measurement cost. CRC is consulted after each traceback.
 * Included by sequence.c so host replay and MicroPython share all metrics. */
#define SX_RANK_LIMIT 128
#define SX_RANK_TIMINGS 6
/* Lean runs the path search inline on the first eight timings. On the T-Echo
 * recording techo-20261202a (fresh pass only) 6 found 625 frames, 8 found 628
 * in 3% less time (frames found sooner skip the whole-reply fit), 12 found
 * 630 in 14% more. */
#define SX_RANK_INLINE 8
typedef struct {
    uint32_t flips[4];
    int cost, parent_cost;
    /* No search below needs a state at or above `high`, so the traceback
     * resumes at high-1 from top_state. syndrome is the CRC of the frame
     * bits above that point; the bits below are added as they are read. */
    uint32_t syndrome;
    uint8_t end, branch, low, high, top_state;
} sx_path;
typedef struct {
    sx_list_workspace list;
    /* At most eight first paths, then each of SX_RANK_LIMIT pops adds three.
     * The heap never holds more than 8+2*SX_RANK_LIMIT paths. A smaller
     * workspace fits one 48 KB block of ESP32-S3 internal RAM. */
    sx_path heap[8+2*SX_RANK_LIMIT+4];
    int used;
} sx_rank_workspace;

size_t sx_rank_workspace_size(void){return sizeof(sx_rank_workspace);}

static int path_bit(const sx_path *p,int i){return (p->flips[i>>5]>>(i&31))&1;}
static void toggle_path(sx_path *p,int i){p->flips[i>>5]^=1u<<(i&31);}

static void push_path(sx_rank_workspace *w,sx_path x){
    int i=w->used++;
    while(i){
        int parent=(i-1)/2;
        if(w->heap[parent].cost<=x.cost)break;
        w->heap[i]=w->heap[parent];i=parent;
    }
    w->heap[i]=x;
}

static sx_path pop_path(sx_rank_workspace *w){
    sx_path first=w->heap[0],last=w->heap[--w->used];
    int i=0;
    while(2*i+1<w->used){
        int child=2*i+1;
        if(child+1<w->used && w->heap[child+1].cost<w->heap[child].cost)child++;
        if(last.cost<=w->heap[child].cost)break;
        w->heap[i]=w->heap[child];i=child;
    }
    w->heap[i]=last;
    return first;
}

/* The three child ranges reuse the survivor states from the word traceback.
 * Undoing the current deviation only changes states below its bit. All
 * siblings above that bit share the saved suffix, including in cost ties. */
/* CRC-24 of a 112-bit frame holding only bit k (MSB first), as sx_crc
 * computes it. The CRC is linear, so a frame's CRC is the XOR of its bits'. */
static const uint32_t sx_bit_syndrome[112]={
    0x16c19e,0x0b60cf,0xfa4a63,0x82df35,0xbe959e,0x5f4acf,0xd05f63,0x97d5b5,
    0xb410de,0x5a086f,0xd2fe33,0x96851d,0xb4b88a,0x5a5c45,0xd2d426,0x696a13,
    0xcb4f0d,0x9a5d82,0x4d2ec1,0xd96d64,0x6cb6b2,0x365b59,0xe4d7a8,0x726bd4,
    0x3935ea,0x1c9af5,0xf1b77e,0x78dbbf,0xc397db,0x9e31e9,0xb0e2f0,0x587178,
    0x2c38bc,0x161c5e,0x0b0e2f,0xfa7d13,0x82c48d,0xbe9842,0x5f4c21,0xd05c14,
    0x682e0a,0x341705,0xe5f186,0x72f8c3,0xc68665,0x9cb936,0x4e5c9b,0xd8d449,
    0x939020,0x49c810,0x24e408,0x127204,0x093902,0x049c81,0xfdb444,0x7eda22,
    0x3f6d11,0xe04c8c,0x702646,0x381323,0xe3f395,0x8e03ce,0x4701e7,0xdc7af7,
    0x91c77f,0xb719bb,0xa476d9,0xadc168,0x56e0b4,0x2b705a,0x15b82d,0xf52612,
    0x7a9309,0xc2b380,0x6159c0,0x30ace0,0x185670,0x0c2b38,0x06159c,0x030ace,
    0x018567,0xff38b7,0x80665f,0xbfc92b,0xa01e91,0xaff54c,0x57faa6,0x2bfd53,
    0xea04ad,0x8af852,0x457c29,0xdd4410,0x6ea208,0x375104,0x1ba882,0x0dd441,
    0xf91024,0x7c8812,0x3e4409,0xe0d800,0x706c00,0x383600,0x1c1b00,0x0e0d80,
    0x0706c0,0x038360,0x01c1b0,0x00e0d8,0x00706c,0x003836,0x001c1b,0xfff409
};

static void enqueue_deviation(sx_rank_workspace *w,sx_path parent,int low,int high,
                              const uint8_t states[112],uint32_t syndrome){
    int best=SX_INF,where=-1;
    for(int n=high-1;n>=low;n--){
        int delta=w->list.delta[n][states[n]];
        if(delta<best){best=delta;where=n;}
    }
    if(where<0 || best>=SX_INF-parent.cost)return;
    toggle_path(&parent,where);
    parent.parent_cost=parent.cost;parent.cost+=best;
    parent.branch=where;parent.low=low;parent.high=high;
    parent.top_state=states[high-1];parent.syndrome=syndrome;
    push_path(w,parent);
}

/* The frame of a path, read from the end of the trellis. */
static void path_frame(const sx_rank_workspace *w,const sx_path *x,uint8_t *frame){
    int state=x->end;
    for(int j=0;j<14;j++)frame[j]=0;
    for(int n=111;n>=0;n--){
        int bit=n+3;
        if(bit<112)frame[bit>>3]|=(state&1)<<(7-(bit&7));
        state=(state>>1)+32*(w->list.base.decisions[n][state]^path_bit(x,n));
    }
    frame[0]|=(state&7)<<5;
}

static int ranked_timing(sx_rank_workspace *w,uint8_t *frame){
    w->used=0;
    /* Three nuisance bits outside each end of the actual transmission have
     * identical RF costs. Use one representation per real bit sequence. */
    for(int s=0;s<64;s+=8)if(w->list.base.costs[0][s]<SX_INF){
        sx_path first={{0,0,0,0},w->list.base.costs[0][s],0,0,(uint8_t)s,112,0,112,(uint8_t)s};
        push_path(w,first);
    }
    for(int k=1;k<=SX_RANK_LIMIT && w->used;k++){
        if ((k&7)==1) SX_SERVICE_RX();
        sx_path x=pop_path(w);int state=x.top_state;
        uint8_t states[112];
        /* The traceback of the full frame, from x.high-1 down. above_branch
         * is the CRC of the bits at and above x.branch, shared by the paths
         * that differ from x only below it. */
        uint32_t syndrome=x.syndrome,above_branch=x.syndrome;
        for(int n=x.high-1;n>=0;n--){
            if(n+1==x.branch)above_branch=syndrome;
            states[n]=(uint8_t)state;
            int bit=n+3;
            if(bit<112)syndrome^=sx_bit_syndrome[bit]&(0u-(uint32_t)(state&1));
            state=(state>>1)+32*(w->list.base.decisions[n][state]^path_bit(&x,n));
        }
        /* The final state supplies the first three frame bits. Only a
         * frame whose CRC is zero is built and checked in full. */
        for(int b=0;b<3;b++)syndrome^=sx_bit_syndrome[b]&(0u-(uint32_t)((state>>(2-b))&1));
        if(syndrome==0){
            path_frame(w,&x,frame);
            if(check_selected_format(frame,112,w->list.base.df))return k;
        }
        enqueue_deviation(w,x,3,x.branch,states,above_branch);
        if(x.branch<112){
            uint32_t own=x.syndrome;
            toggle_path(&x,x.branch);x.cost=x.parent_cost;
            state=states[x.branch];
            for(int n=x.branch;n>x.low;n--){
                state=(state>>1)+32*(w->list.base.decisions[n][state]^path_bit(&x,n));
                states[n-1]=(uint8_t)state;
            }
            enqueue_deviation(w,x,x.low,x.branch,states,above_branch);
            enqueue_deviation(w,x,x.branch+1,x.high,states,own);
        }
    }
    return 0;
}

#ifdef DECODER_LEAN
static int ranked_inline(void *ctx,uint8_t *frame){return ranked_timing(ctx,frame);}
#endif

/* 1..32 retains the ordinary meaning on distinct timing hypotheses.
 * Larger values are 1000 * one-based timing rank + one-based path rank. */
static int ranked_header(const uint8_t *raw,size_t n,int anchor,const void *model,size_t len,
                     void *workspace,size_t size,uint8_t *frame,const uint8_t *header,int df,int status_layout,int residual_pair){
    if(size<sizeof(sx_rank_workspace) || ((uintptr_t)workspace&3u))return -1;
    sx_rank_workspace *w=workspace;
    for(int i=0;i<SX_TOP;i++)w->list.base.chosen[i].gain=0;
#ifdef DECODER_LEAN
    rank_inline=ranked_inline;rank_inline_ctx=w;rank_inline_timings=SX_RANK_INLINE;
#endif
    int prior=decode_window_header(raw,n,anchor,model,len,&w->list,sizeof(w->list),frame,&w->list,112,1,header,df,status_layout,residual_pair);
    rank_inline=NULL;
    if(prior)return prior;
#ifdef DECODER_LEAN
    return 0;  /* The path search already ran on each timing above. */
#endif
    for(int t=0;t<SX_RANK_TIMINGS && w->list.base.chosen[t].gain>0;t++){
        w->list.count=0;
        decode_one(raw,model,&w->list.base,&w->list.base.chosen[t],frame,&w->list,112);
        int rank=ranked_timing(w,frame);
        if(rank)return 1000*(t+1)+rank;
    }
    return 0;
}

int sx_decode_ranked(const uint8_t *raw,size_t n,int anchor,const void *model,size_t len,
                     void *workspace,size_t size,uint8_t *frame){
    return ranked_header(raw,n,anchor,model,len,workspace,size,frame,NULL,17,0,0);
}

int sx_decode_test(const uint8_t *raw,size_t n,int anchor,const void *model,size_t len,
                   void *workspace,size_t size,uint8_t *frame){
    return ranked_header(raw,n,anchor,model,len,workspace,size,frame,NULL,2,0,0);
}

/* An independently decoded short reply supplies the CA and ICAO bits only.
 * The 56 message and 24 parity bits are always received from the waveform. */
int sx_decode_tracked(const uint8_t *raw,size_t n,int anchor,const void *model,size_t len,
                      void *workspace,size_t size,uint8_t *frame,const uint8_t *df11,size_t prefixlen){
    if(prefixlen!=7 || df11[0]>>3!=11 || sx_crc(df11,7)!=0)return -1;
    uint8_t header[4]={(17<<3)|(df11[0]&7),df11[1],df11[2],df11[3]};
    int rank=ranked_header(raw,n,anchor,model,len,workspace,size,frame,header,17,0,0);
    if(rank>0)for(int i=0;i<4;i++)if(frame[i]!=header[i])return 0;
    return rank;
}

/* A full-length power rise pays for the deeper list on battery. Inputs
 * here are register updates at 0.75 us, with an 8 us preamble and a
 * 112 us body. The near and far quiet periods must both support the rise. */
int sx_decode_latch(const uint8_t *raw,size_t n,int anchor,const void *model,size_t len,
                    void *workspace,size_t size,uint8_t *frame){
    if(anchor>=12 && (size_t)anchor+173<=n){
        int before=0,after=0,body=0;
        for(int i=0;i<8;i++){
            before+=raw[anchor-12+i];
            after+=raw[anchor+165+i];
        }
        for(int i=16;i<144;i++)body+=raw[anchor+i];
        int quiet=before<after?before:after;
        if(16*quiet-body>=14*128)
            return sx_decode_ranked(raw,n,anchor,model,len,workspace,size,frame);
    }
    return sx_decode_list(raw,n,anchor,model,len,workspace,size,frame);
}


/* The field app schedules this final retry after its ordinary fits.
 * It uses 0.75 us register updates and retains the same DF17 parity gate. */
int sx_decode_residual(const uint8_t *raw,size_t n,int at,const void *model,size_t len,
                       void *workspace,size_t size,uint8_t *frame) {
    return ranked_header(raw,n,at,model,len,workspace,size,frame,NULL,17,0,1);
}
