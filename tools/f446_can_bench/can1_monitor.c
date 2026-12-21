/* F446 CAN1受信モニタ兼CAN2ミラー。レジスタ直書き、HSE 16 MHz直結、両CAN 1 Mbit/s。
 * 既定ビルド: CAN1は通常モード（ACKのみ返す）で送信コードなし。CAN1の受信フレームをそのままCAN2へ転送し、
 *             CAN2へ500 msごとに状態フレーム(ID 0x7F0)を送る。
 * -DSELFTEST   : CAN1を内部ループバック+サイレント（ピンは劣性のまま）にし、試験フレームを自己受信してCAN2へ転送する。
 * -DENABLE_SCAN: 受信モニタに、SWDでctl=1を書いたときだけRS06のType 0問い合わせ(モータID 0x7F、ホスト0x5A、データ0。2026-12-12のベンチ設定)をCAN1へ1回送る
 *                コードを追加する。**利用者の個別承認なしに実機バスで使わない。**
 * 試験専用。製品FWへ転記しない。 */
#include <stdint.h>
#define R(a) (*(volatile uint32_t*)(a))
#define RCC 0x40023800u
#define CAN1 0x40006400u
#define CAN2 0x40006800u
#define GPIOB 0x40020400u
struct m_t { uint32_t magic, rx, mirrored, dropped, last_id, esr1, esr2, ctl, scan_sent, host, loops, fovr; };
volatile struct m_t m __attribute__((section(".dbgsec")));

static void gpio_can(void){
    R(RCC+0x30)|=1u<<1; R(RCC+0x40)|=(1u<<25)|(1u<<26);
    uint32_t mo=R(GPIOB+0x00); mo&=~((3u<<16)|(3u<<18)|(3u<<24)|(3u<<26)); mo|=(2u<<16)|(2u<<18)|(2u<<24)|(2u<<26); R(GPIOB+0x00)=mo;
    uint32_t af=R(GPIOB+0x24); af&=~((0xFu<<0)|(0xFu<<4)|(0xFu<<16)|(0xFu<<20)); af|=(9u<<0)|(9u<<4)|(9u<<16)|(9u<<20); R(GPIOB+0x24)=af;
    uint32_t pu=R(GPIOB+0x0C); pu&=~((3u<<16)|(3u<<24)); pu|=(1u<<16)|(1u<<24); R(GPIOB+0x0C)=pu;   /* RXにプルアップ */
}
static void can_start(uint32_t base,uint32_t extra_btr){
    R(base+0x00)=0x41u; while(!(R(base+0x04)&1u));
    R(base+0x1C)=(1u<<20)|(12u<<16)|extra_btr;
}
static void can_run(uint32_t base){ R(base+0x00)=0x40u; while(R(base+0x04)&1u); }
static void filters(void){
    R(CAN1+0x200)=(14u<<8)|1u;                           /* FINIT、CAN2SB=14 */
    R(CAN1+0x204)=0; R(CAN1+0x20C)=(1u<<0)|(1u<<14);     /* FM1R=マスク、FS1R=32bit(バンク0,14) */
    R(CAN1+0x214)=0;                                     /* FFA1R=FIFO0 */
    R(CAN1+0x240)=0; R(CAN1+0x244)=0; R(CAN1+0x2B0)=0; R(CAN1+0x2B4)=0;
    R(CAN1+0x21C)=(1u<<0)|(1u<<14);                      /* FA1R */
    R(CAN1+0x200)&=~1u;
}
static int mirror(uint32_t rir,uint32_t rdt,uint32_t rdl,uint32_t rdh){
    uint32_t tsr=R(CAN2+0x08);
    for(int i=0;i<3;i++) if(tsr&(1u<<(26+i))){
        uint32_t b=CAN2+0x180+0x10u*i;
        R(b+4)=rdt&0xFu; R(b+8)=rdl; R(b+0xC)=rdh;
        R(b)=(rir&~1u)|1u;
        return 1;
    }
    return 0;
}
static void tx2(uint32_t id,uint32_t a,uint32_t b){
    uint32_t tsr=R(CAN2+0x08);
    for(int i=0;i<3;i++) if(tsr&(1u<<(26+i))){ uint32_t bb=CAN2+0x180+0x10u*i; R(bb+4)=8; R(bb+8)=a; R(bb+0xC)=b; R(bb)=(id<<21)|1u; return; }
}
#ifdef ENABLE_SCAN
/* 2026-12-12のベンチで使われたRS06のモータID。製品仕様の1〜4とは別。範囲は-DSCAN_FIRST/-DSCAN_LASTで変更可 */
#ifndef SCAN_FIRST
#define SCAN_FIRST 0x7Fu
#endif
#ifndef SCAN_LAST
#define SCAN_LAST 0x7Fu
#endif
static void scan_once(void){
    for(uint32_t id=SCAN_FIRST;id<=SCAN_LAST;id++){
        uint32_t t=200000; while(!(R(CAN1+0x08)&(1u<<26))){ if(--t==0){ R(CAN1+0x08)=1u<<7; break; } }
        R(CAN1+0x184)=8; R(CAN1+0x188)=0; R(CAN1+0x18C)=0;
        R(CAN1+0x180)=((0u<<24)|(m.host<<8)|id)<<3 | (1u<<2) | 1u;     /* Type0、拡張ID、送信要求 */
        m.scan_sent++;
        for(volatile uint32_t w=0;w<320000;w++);                       /* 約20 ms空ける */
    }
}
#endif
void reset_handler(void){
    m.magic=0x4D4F4E31u; m.rx=m.mirrored=m.dropped=m.last_id=m.ctl=m.scan_sent=m.loops=m.fovr=0; m.host=0x5Au;
    R(RCC+0x00)|=1u<<16; while(!(R(RCC+0x00)&(1u<<17)));
    R(RCC+0x08)=1u; while((R(RCC+0x08)&0xCu)!=0x4u);
    gpio_can();
#ifdef SELFTEST
    can_start(CAN1,(1u<<31)|(1u<<30));                   /* SILM+LBKM: 内部ループバック、ピンは劣性 */
#else
    can_start(CAN1,0);
#endif
    can_start(CAN2,0);
    filters();
    can_run(CAN1); can_run(CAN2);
    R(0xE000E014)=7999999u; R(0xE000E018)=0; R(0xE000E010)=5u;     /* 500 ms */
    uint32_t last=0; (void)last;
    for(;;){
        while(R(CAN1+0x0C)&3u){
            uint32_t rir=R(CAN1+0x1B0),rdt=R(CAN1+0x1B4),rdl=R(CAN1+0x1B8),rdh=R(CAN1+0x1BC);
            R(CAN1+0x0C)=1u<<5;
            m.rx++; m.last_id=(rir&4u)?(rir>>3):(rir>>21);
            if(mirror(rir,rdt,rdl,rdh)) m.mirrored++; else m.dropped++;
        }
        if(R(CAN1+0x0C)&(1u<<4)){ m.fovr++; R(CAN1+0x0C)=1u<<4; }
        m.esr1=R(CAN1+0x18); m.esr2=R(CAN2+0x18);
#ifdef ENABLE_SCAN
        if(m.ctl==1){ scan_once(); m.ctl=0; }
#endif
#ifdef SELFTEST
        static uint32_t k;
        if(R(0xE000E010)&(1u<<16)){
            uint32_t t=R(CAN1+0x08);
            if(t&(1u<<26)){ R(CAN1+0x184)=8; R(CAN1+0x188)=k; R(CAN1+0x18C)=0xC1C1C1C1u;
                            R(CAN1+0x180)=((2u<<24)|(0xFDu<<8)|1u)<<3|(1u<<2)|1u; k++; }   /* Type2風の試験ID */
            tx2(0x7F0,m.rx,(m.dropped<<16)|((m.esr1>>16)&0xFFFFu)|(m.esr1&0xFF000000u));
            m.loops++;
        }
#else
        if(R(0xE000E010)&(1u<<16)){
            /* 状態: [rx数][dropped<<16 | CAN1 ESR上位(TEC/REC) | BOFF/EPVF/EWGFビット] */
            tx2(0x7F0,m.rx,((m.dropped&0xFFu)<<24)|((m.esr1>>16)&0xFFFFu)<<8|(m.esr1&7u));
            m.loops++;
        }
#endif
    }
}
extern uint32_t _estack;
__attribute__((section(".isr_vector"),used)) void (*const vectors[])(void)={ (void(*)(void))&_estack, reset_handler };
