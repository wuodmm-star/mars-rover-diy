// STM32F103C8T6，24 MHz。没有上过真板，第一次通电用限流电源。
#include "core.h"
#include "pins.h"
#include <math.h>
#define IN(p) (R(p##_PORT+8)>>p##_BIT&1)
#define R(a) (*(volatile uint32_t*)(a))
#define RCC 0x40021000u
#define PA 0x40010800u
#define PB 0x40010C00u
#define PC 0x40011000u
#define T2 0x40000000u
#define T3 0x40000400u
#define T4 0x40000800u
#define ADC 0x40012400u
#define DMA 0x40020000u
#define U1 0x40013800u
#define TOP 1200
static Core c; static volatile uint32_t ms; static volatile uint8_t rb[64]; static volatile uint32_t rh; static volatile uint16_t ad[4];
void SysTick_Handler(void){ ms++; }
void USART1_IRQHandler(void){ uint32_t s=R(U1); uint8_t d=R(U1+4); if(s&0x20) rb[rh++&63]=d; }
static int mv(int i){ return ad[i]*3300/4095; }
static int vref(int ma){ int v=50+ma*2/5; int n=v*TOP/3000; return n>TOP?TOP:n; }   // VREF = PWM 平均值 x 100k/110k
int main(void){
  R(RCC)|=1<<16; int n=100000; while(!(R(RCC)&(1<<17)) && --n);   // 等晶振，约 0.1 秒
  R(RCC+4)=n ? 1<<16|1<<18 : 4<<18;                                 // 晶振 8 MHz x3；不起振就用内部 8 MHz/2 x6，同样 24 MHz
  R(RCC)|=1<<24; while(!(R(RCC)&(1<<25)));
  R(RCC+4)|=2; while((R(RCC+4)&12)!=8);
  R(RCC+0x14)|=1; R(RCC+0x18)|=1|4|8|16|1<<9|1<<14; R(RCC+0x1C)|=7;
  R(0x40010004)=2u<<24|1<<8;                       // 关 JTAG 留 SWD；TIM2 用 PA15/PB3
  R(PA+0xC)=PA_ODR; R(PA)=PA_CRL; R(PA+4)=PA_CRH; R(PB+0xC)=PB_ODR; R(PB)=PB_CRL; R(PB+4)=PB_CRH; R(PC+0xC)=PC_ODR; R(PC)=PC_CRL; R(PC+4)=PC_CRH;
  for(volatile int i=0;i<2000;i++);
  int a=128+(IN(ADDR0)?0:1)+(IN(ADDR1)?0:2); core_init(&c,a);
  uint32_t e[2]={T2,T4}; for(int i=0;i<2;i++){ R(e[i]+8)=3; R(e[i]+0x18)=0x6161; R(e[i]+0x2C)=0xFFFF; R(e[i])=1; }
  R(T3+0x2C)=TOP-1; R(T3+0x18)=0x6868; R(T3+0x1C)=0x6868; R(T3+0x20)=0x1111; R(T3+4)=0x20; R(T3+0x14)=1; R(T3)=0x81;
  R(DMA+0x10)=ADC+0x4C; R(DMA+0x14)=(uint32_t)ad; R(DMA+0xC)=4; R(DMA+8)=0x5A1;
  R(ADC+0x10)=0x249249; R(ADC+0x2C)=3<<20; R(ADC+0x34)=ADC_SEQ; R(ADC+4)=1<<8;
  R(ADC+8)=1; for(volatile int i=0;i<200;i++); R(ADC+8)|=8; while(R(ADC+8)&8); R(ADC+8)|=4; while(R(ADC+8)&4);
  R(ADC+8)=1|1<<8|4u<<17|1<<20;
  R(U1+8)=208; R(U1+0xC)=0x202C; R(0xE000E100+4)=1<<(37-32);
  R(0xE000E014)=24000-1; R(0xE000E018)=0; R(0xE000E010)=7;
  R(0x40003000)=0x5555; R(0x40003004)=2; R(0x40003008)=250; R(0x40003000)=0xCCCC;   // 看门狗约 100 ms
  uint32_t t=0,rt=0; uint16_t last[2]={0,0}; int ti=0; uint32_t f=0; 
  const uint32_t cnt[2]={ENC1_TIM+0x24,ENC2_TIM+0x24}, en[2]={EN1_CCR,EN2_CCR}, vp[2]={VPWM1_CCR,VPWM2_CCR}, php[2]={PH1_PORT,PH2_PORT};
  const int sg[2]={ENC1_SIGN,ENC2_SIGN}, phb[2]={PH1_BIT,PH2_BIT};
  for(;;){
    R(0x40003000)=0xAAAA;
    if(!c.txn && rt!=rh){ core_rx(&c,rb[rt++&63],ms); if(c.txn){ ti=0; R(PA+4)=(R(PA+4)&~0xF0u)|0x90; } }     // 说话时才占用发送线
    if(c.txn){ if(ti<c.txn){ if(R(U1)&0x80) R(U1+4)=c.tx[ti++]; } else if(R(U1)&0x40){ R(PA+4)=(R(PA+4)&~0xF0u)|0x80; c.txn=0; rt=rh; } }
    if(t==ms) continue;
    t++;
    c.vbat_mv+=(mv(0)*115/15-c.vbat_mv)/16;
    if(t%64==0){ int v=ad[1]; if(v<1) v=1; if(v>4094) v=4094; c.temp_dc=(int)(10*(1/(1/298.15f+logf((float)v/(4095-v))/3950)-273.15f)); }
    c.estop=!(IN(ESTOP1)&&IN(ESTOP2)&&IN(ESTOP3)); int flt[2]={!IN(FAULT1),!IN(FAULT2)};      // 三根线都是高电平才允许动；断线等于急停
    for(int k=0;k<2;k++){ uint16_t n=R(cnt[k]); c.m[k].enc+=sg[k]*(int16_t)(n-last[k]); last[k]=n;
      int on=R(en[k]), i=(mv(2+k)-50)*5/2; if(on<170||i<0) i=0;                     // 通电时间太短时采不准，记 0
      c.m[k].cur_ma+=(i-c.m[k].cur_ma)/8; c.m[k].fault=flt[k]; }
    core_tick(&c,t);
    for(int k=0;k<2;k++){ int p=core_pwm(&c,k,TOP); R(php[k]+0x10)= p>=0? 1u<<phb[k] : 1u<<(16+phb[k]); R(en[k])=p<0?-p:p; R(vp[k])=vref(c.m[k].limit_ma); }
    f++; int bad=c.estop||c.m[0].fault||c.m[1].fault; R(LED_PORT+0x10)=(bad?(f/100&1):(c.alive?1:(f/1000&1)))?1u<<(16+LED_BIT):1u<<LED_BIT;
  } }
extern uint32_t _sd,_ed,_sl,_sb,_eb,_top;
void Reset_Handler(void){ uint32_t*s=&_sl; for(uint32_t*d=&_sd;d<&_ed;) *d++=*s++; for(uint32_t*d=&_sb;d<&_eb;) *d++=0; main(); for(;;); }
void Def(void){ for(;;); }                          // 出错就停在这里，看门狗会复位
__attribute__((section(".v"),used)) void*const vec[16+43]={&_top,Reset_Handler,Def,Def,Def,Def,Def,0,0,0,0,Def,Def,0,Def,SysTick_Handler,[16+37]=USART1_IRQHandler};
