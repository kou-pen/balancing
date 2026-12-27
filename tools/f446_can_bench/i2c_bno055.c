/* F446基板単体のI2C1/BNO055確認用。レジスタ直書き、HSE 16 MHz直結、I2C標準モード100 kHz。
 * 起動後にチップIDを読み、NDOFモードに設定して、100 msごとに加速度・ジャイロ・オイラー角・状態を取得する。
 * 結果は`res`をSWDで読む。試験専用。製品FWへ転記しない。 */
#include <stdint.h>
#define R(a) (*(volatile uint32_t*)(a))
#define RCC 0x40023800u
#define I2C1 0x40005400u
#define GPIOB 0x40020400u
struct res_t {
    uint8_t id[8];      /* 0x00..0x07: CHIP,ACC,MAG,GYR,SW_REV_L/H,BL_REV,PAGE */
    uint8_t dat[24];    /* 0x08..0x1F: ACC,MAG,GYR,EUL */
    uint8_t st[8];      /* 0x34..0x3A: TEMP,CALIB,ST_RESULT,INT_STA,CLK,SYS_STATUS,SYS_ERR */
    uint32_t info[12];  /* 8=失敗行 9=SR1 10=SR2 11=CR1。0=使用アドレス 1=成功数 2=失敗数 3=最終SR1 4=初期SCL/SDA 5=ID読出し段階の結果 6=モード書込結果 7=ループ */
};
volatile struct res_t res __attribute__((section(".dbgsec")));

#define SNAP() do{ res.info[8]=__LINE__; res.info[9]=R(I2C1+0x14); res.info[10]=R(I2C1+0x18); res.info[11]=R(I2C1+0x00); }while(0)
#define WAIT(cond) do{ uint32_t t_=200000; while(!(cond)){ if(--t_==0){ SNAP(); return -1; } } }while(0)
static void i2c_init(void){
    R(I2C1+0x00)=(1u<<15); R(I2C1+0x00)=0;                       /* SWRST */
    R(I2C1+0x04)=16; R(I2C1+0x1C)=80; R(I2C1+0x20)=17; R(I2C1+0x00)=1u;
}
static int fail(void){ R(I2C1+0x00)|=(1u<<9); R(I2C1+0x14)=0; return -1; }  /* STOP、SR1クリア */
static int start_addr(uint8_t a7,int rd){
    R(I2C1+0x00)|=(1u<<8);
    WAIT(R(I2C1+0x14)&1u);
    R(I2C1+0x10)=(uint32_t)((a7<<1)|(rd?1:0));
    uint32_t t=200000;
    while(!(R(I2C1+0x14)&((1u<<1)|(1u<<10)))){ if(--t==0){ SNAP(); return fail(); } }
    if(R(I2C1+0x14)&(1u<<10)){ res.info[3]=R(I2C1+0x14); SNAP(); return fail(); }
    (void)R(I2C1+0x18);   /* ADDRクリア */
    return 0;
}
static int rd(uint8_t a7,uint8_t reg,volatile uint8_t*buf,int n){
    uint32_t t=200000; while(R(I2C1+0x18)&2u){ if(--t==0){ res.info[6]|=0x100; i2c_init(); break; } }
    R(I2C1+0x00)|=(1u<<10);                                    /* ACK */
    if(start_addr(a7,0)) return -1;
    WAIT(R(I2C1+0x14)&(1u<<7)); R(I2C1+0x10)=reg; WAIT(R(I2C1+0x14)&(1u<<2));
    if(start_addr(a7,1)) return -1;
    for(int i=0;i<n;i++){
        if(i==n-1){ R(I2C1+0x00)&=~(1u<<10); R(I2C1+0x00)|=(1u<<9); }
        WAIT(R(I2C1+0x14)&(1u<<6)); buf[i]=(uint8_t)R(I2C1+0x10);
    }
    return 0;
}
static int wr(uint8_t a7,uint8_t reg,uint8_t v){
    if(start_addr(a7,0)) return -1;
    WAIT(R(I2C1+0x14)&(1u<<7)); R(I2C1+0x10)=reg;
    WAIT(R(I2C1+0x14)&(1u<<7)); R(I2C1+0x10)=v;
    WAIT(R(I2C1+0x14)&(1u<<2)); R(I2C1+0x00)|=(1u<<9);
    return 0;
}
static void wait_ms50(uint32_t n){ for(uint32_t i=0;i<n;i++) while(!(R(0xE000E010)&(1u<<16))); }
void reset_handler(void){
    R(RCC+0x00)|=1u<<16; while(!(R(RCC+0x00)&(1u<<17)));
    R(RCC+0x08)=1u; while((R(RCC+0x08)&0xCu)!=0x4u);
    R(RCC+0x30)|=1u<<1; R(RCC+0x40)|=1u<<21;
    R(0xE000E014)=799999u; R(0xE000E018)=0; R(0xE000E010)=5u;    /* 50 ms */
    for(int i=0;i<12;i++) res.info[i]=0;
    res.info[4]=(R(GPIOB+0x10)>>6)&3u;                              /* 初期レベル: bit0=SCL bit1=SDA */
    R(GPIOB+0x04)|=(1u<<6)|(1u<<7);
    R(GPIOB+0x00)=(R(GPIOB+0x00)&~((3u<<12)|(3u<<14)))|(2u<<12)|(2u<<14);
    R(GPIOB+0x20)=(R(GPIOB+0x20)&~((0xFu<<24)|(0xFu<<28)))|(4u<<24)|(4u<<28);
    i2c_init();
    res.info[10]=R(I2C1+0x18);                                      /* 初期SR2 */
    wait_ms50(20);                                                  /* 1 s待機(BNO055起動) */
    uint8_t a=0x28;
    if(rd(a,0x00,res.id,8)){ a=0x29; if(rd(a,0x00,res.id,8)) a=0; }
    res.info[0]=a; res.info[5]=a?1u:0xFFu;
    if(a){
        res.info[6]|=(uint32_t)wr(a,0x3D,0x0C)&1u;                      /* NDOF */
        wait_ms50(4);
    }
    for(;;){
        if(a){
            int e=rd(a,0x08,res.dat,24); e|=rd(a,0x34,res.st,7);
            if(e) res.info[2]++; else res.info[1]++;
        }
        res.info[7]++;
        wait_ms50(2);
    }
}
extern uint32_t _estack;
__attribute__((section(".isr_vector"),used)) void (*const vectors[])(void)={ (void(*)(void))&_estack, reset_handler };
