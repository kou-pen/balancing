/* F446基板単体のCAN2確認用。レジスタ直書き、HSE 16 MHz直結（-DPLL168で本番と同じ168 MHz構成）、1 Mbit/s通常モード。
 * 100 msごとに標準ID 0x123を送信し、受信を数える。結果はdbg[]をSWDで読む。
 * 試験専用。製品FWへ転記しない。モーター・電源は接続しない。 */
#include <stdint.h>
#define R(a) (*(volatile uint32_t*)(a))
#define RCC 0x40023800u
#define CAN1 0x40006400u
#define CAN2 0x40006800u
#define GPIOB 0x40020400u
/* dbg: 0=送信要求数 1=TXOK数 2=未完了で取消した数 3=ESR 4=受信数 5=最終受信ID 6=最終DL 7=最終DH 8=MSR 9=TSR 10=生存カウンタ */
volatile uint32_t dbg[12] __attribute__((section(".dbgsec")));

static void rx_poll(void){
    while(R(CAN2+0x0C)&3u){
        dbg[5]=R(CAN2+0x1B0)>>21; dbg[6]=R(CAN2+0x1B8); dbg[7]=R(CAN2+0x1BC);
        R(CAN2+0x0C)=1u<<5; dbg[4]++;
    }
}
static void tx(uint32_t cnt){
    uint32_t tsr=R(CAN2+0x08);
    if(!(tsr&(1u<<26))){ R(CAN2+0x08)=1u<<7; dbg[2]++; }   /* 前回が未送達なら取消 */
    if(tsr&2u) dbg[1]++;                                     /* 前回TXOK0 */
    R(CAN2+0x08)=(1u<<0)|(1u<<1)|(1u<<2)|(1u<<3);           /* RQCP0/TXOK0クリア */
    R(CAN2+0x180)=0x123u<<21;
    R(CAN2+0x184)=8; R(CAN2+0x188)=cnt; R(CAN2+0x18C)=0xA5A5A5A5u;
    R(CAN2+0x180)|=1u; dbg[0]++;
    dbg[3]=R(CAN2+0x18); dbg[8]=R(CAN2+0x04); dbg[9]=tsr;
}
void reset_handler(void){
    R(RCC+0x00)|=1u<<16; while(!(R(RCC+0x00)&(1u<<17)));      /* HSE */
#ifdef PLL168
    /* 本番と同じ構成: HSE16/M16*N336/P2=168 MHz、AHB/1、APB1/4(42)、APB2/2(84)、Flash 5WS */
    R(0x40023C00)=(1u<<8)|(1u<<9)|(1u<<10)|5u;
    R(RCC+0x04)=0x27405410u;
    R(RCC+0x08)=(5u<<10)|(4u<<13);
    R(RCC+0x00)|=1u<<24; while(!(R(RCC+0x00)&(1u<<25)));
    R(RCC+0x08)=(5u<<10)|(4u<<13)|2u; while((R(RCC+0x08)&0xCu)!=0x8u);
#define CAN_BTR ((1u<<20)|(10u<<16)|2u)   /* 42 MHz/3=14 MHz、14 tq、サンプル85.7% */
#define TICK_RELOAD 8399999u   /* SysTickは24ビット。50 msを2回で100 ms */
#define TICKS_PER_TX 2u
#else
    R(RCC+0x08)=1u;  while((R(RCC+0x08)&0xCu)!=0x4u);          /* SW=HSE、分周なし */
#define CAN_BTR ((1u<<20)|(12u<<16))      /* 16 tq、サンプル87.5% */
#define TICK_RELOAD 1599999u
#define TICKS_PER_TX 1u
#endif
    R(RCC+0x30)|=1u<<1;                                        /* GPIOB */
    R(RCC+0x40)|=(1u<<25)|(1u<<26);                            /* CAN1(必須)/CAN2 */
    R(GPIOB+0x00)=(R(GPIOB+0x00)&~((3u<<24)|(3u<<26)))|(2u<<24)|(2u<<26);
    R(GPIOB+0x24)=(R(GPIOB+0x24)&~((0xFu<<16)|(0xFu<<20)))|(9u<<16)|(9u<<20);
    R(GPIOB+0x0C)=(R(GPIOB+0x0C)&~(3u<<24))|(1u<<24);          /* PB12 RXにプルアップ */
    R(CAN2+0x00)=0x41u; while(!(R(CAN2+0x04)&1u));             /* INRQ+ABOM、スリープ解除 */
    R(CAN2+0x1C)=CAN_BTR;
    /* フィルタ: CAN2はバンク14〜27。全受信、FIFO0 */
    R(CAN1+0x200)|=1u;
    R(CAN1+0x200)=(R(CAN1+0x200)&~(0x3Fu<<8))|(14u<<8)|1u;
    R(CAN1+0x20C)|=1u<<14; R(CAN1+0x204)&=~(1u<<14); R(CAN1+0x214)&=~(1u<<14);
    R(CAN1+0x2B0)=0; R(CAN1+0x2B4)=0;
    R(CAN1+0x21C)|=1u<<14; R(CAN1+0x200)&=~1u;
    R(CAN2+0x00)=0x40u; while(R(CAN2+0x04)&1u);               /* 通常モードへ */
    R(0xE000E014)=TICK_RELOAD; R(0xE000E018)=0; R(0xE000E010)=5u;
    uint32_t cnt=0;
    for(;;){
        for(uint32_t k=0;k<TICKS_PER_TX;k++) while(!(R(0xE000E010)&(1u<<16))) rx_poll();
        rx_poll(); tx(cnt++); dbg[10]=cnt;
    }
}
extern uint32_t _estack;
__attribute__((section(".isr_vector"),used)) void (*const vectors[])(void)={ (void(*)(void))&_estack, reset_handler };
