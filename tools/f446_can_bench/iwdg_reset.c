/* F446基板単体のIWDG期限・リセット原因の確認用。レジスタ直書き、HSE 16 MHz直結、CAN2 1 Mbit/s。
 * 起動ごとにID 0x321へ [起動回数 u32][RCC_CSR u32] を送り、IWDG(PR=/4、RLR=4095)を起動して更新しない。
 * 起動回数が10以上ならID 0x322を100 msごとに送りながらIWDGを更新し続ける。
 * 起動回数はRAM(魔法数付き)に保持する。試験専用。製品FWへ転記しない。 */
#include <stdint.h>
#define R(a) (*(volatile uint32_t*)(a))
#define RCC 0x40023800u
#define CAN1 0x40006400u
#define CAN2 0x40006800u
#define GPIOB 0x40020400u
#define IWDG 0x40003000u
#define MAGIC 0xC0FFEE01u
struct st_t { uint32_t magic, boot, csr_now, csr_log[16]; } __attribute__((aligned(4)));
volatile struct st_t st __attribute__((section(".dbgsec")));

static void can_init(void){
    R(RCC+0x30)|=1u<<1; R(RCC+0x40)|=(1u<<25)|(1u<<26);
    R(GPIOB+0x00)=(R(GPIOB+0x00)&~((3u<<24)|(3u<<26)))|(2u<<24)|(2u<<26);
    R(GPIOB+0x24)=(R(GPIOB+0x24)&~((0xFu<<16)|(0xFu<<20)))|(9u<<16)|(9u<<20);
    R(GPIOB+0x0C)=(R(GPIOB+0x0C)&~(3u<<24))|(1u<<24);
    R(CAN2+0x00)=0x41u; while(!(R(CAN2+0x04)&1u));
    R(CAN2+0x1C)=(1u<<20)|(12u<<16);
    R(CAN1+0x200)|=1u; R(CAN1+0x200)=(R(CAN1+0x200)&~(0x3Fu<<8))|(14u<<8)|1u;
    R(CAN1+0x20C)|=1u<<14; R(CAN1+0x204)&=~(1u<<14); R(CAN1+0x214)&=~(1u<<14);
    R(CAN1+0x2B0)=0; R(CAN1+0x2B4)=0; R(CAN1+0x21C)|=1u<<14; R(CAN1+0x200)&=~1u;
    R(CAN2+0x00)=0x40u; while(R(CAN2+0x04)&1u);
}
static void tx(uint32_t id,uint32_t a,uint32_t b){
    uint32_t t=100000; while(!(R(CAN2+0x08)&(1u<<26))){ if(--t==0){ R(CAN2+0x08)=1u<<7; break; } }
    R(CAN2+0x08)=15u;
    R(CAN2+0x180)=id<<21; R(CAN2+0x184)=8; R(CAN2+0x188)=a; R(CAN2+0x18C)=b; R(CAN2+0x180)|=1u;
}
void reset_handler(void){
    uint32_t csr=R(RCC+0x74);
    R(RCC+0x74)|=1u<<24;                                    /* RMVF: フラグを消す */
    if(st.magic!=MAGIC){ st.magic=MAGIC; st.boot=0; for(int i=0;i<16;i++) st.csr_log[i]=0; }
    uint32_t b=st.boot; st.csr_now=csr; if(b<16) st.csr_log[b]=csr; st.boot=b+1;
    R(RCC+0x00)|=1u<<16; while(!(R(RCC+0x00)&(1u<<17)));
    R(RCC+0x08)=1u; while((R(RCC+0x08)&0xCu)!=0x4u);
    can_init();
    tx(0x321,b,csr);
    R(0xE000E014)=1599999u; R(0xE000E018)=0; R(0xE000E010)=5u;
    R(IWDG+0x00)=0xCCCCu; R(IWDG+0x00)=0x5555u; R(IWDG+0x04)=0; R(IWDG+0x08)=4095u;
    while(R(IWDG+0x0C)&3u);                                  /* PVU/RVU待ち */
    R(IWDG+0x00)=0xAAAAu;                                    /* 初回リロード(RLR反映) */
    if(b<10) for(;;);                                        /* 更新せずに放置 → リセットを待つ */
    uint32_t n=0;
    for(;;){
        while(!(R(0xE000E010)&(1u<<16)));
        R(IWDG+0x00)=0xAAAAu;
        tx(0x322,n++,b);
    }
}
extern uint32_t _estack;
__attribute__((section(".isr_vector"),used)) void (*const vectors[])(void)={ (void(*)(void))&_estack, reset_handler };
