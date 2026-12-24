#include "core.h"
#include <string.h>
#define GAP_MS 8          // 字节间隔超过它就当作新的一包
#define DEAD_MS 1000      // 这么久没有收到发给自己的有效指令就停车
#define VMOTOR_MV 12600   // 电机是 12V 的，电池更高时按比例压低
int core_size(void){ return sizeof(Core); }
static uint16_t crc16(const uint8_t*p,int n){ uint16_t c=0; while(n--){ c^=(uint16_t)*p++<<8; for(int i=0;i<8;i++) c=(c&0x8000)?(c<<1)^0x1021:c<<1; } return c; }
// 写指令返回数据字节数，读指令返回 -1，不认识返回 -2
static int len(uint8_t c){ switch(c){
  case 16:case 17:case 18:case 19:case 21:case 24:case 25:case 30:case 31:case 48:case 49:case 55:case 56:case 63:case 64:case 82:case 83:case 90: return -1;
  case 20:case 95: return 0;  case 32:case 33: return 2;
  case 22:case 23:case 34:case 35:case 36:case 94: return 4;
  case 52:case 53: return 6;  case 37:case 38:case 39: return 8;
  case 40:case 54: return 12; case 28:case 29:case 50: return 16; }
  return -2; }
static uint32_t g4(const uint8_t*p){ return (uint32_t)p[0]<<24|(uint32_t)p[1]<<16|(uint32_t)p[2]<<8|p[3]; }
static int16_t g2(const uint8_t*p){ return (int16_t)(p[0]<<8|p[1]); }
static void p1(Core*c,uint8_t v){ c->tx[c->txn++]=v; }
static void p2(Core*c,uint16_t v){ p1(c,v>>8); p1(c,v); }
static void p4(Core*c,uint32_t v){ p2(c,v>>16); p2(c,v); }
void core_init(Core*c,uint8_t a){ memset(c,0,sizeof*c); c->addr=a; c->vbat_mv=14800; for(int k=0;k<2;k++){ c->m[k].qpps=3760; c->m[k].p=2; c->m[k].i=10; c->m[k].limit_ma=6000; } }
static void drive(Core*c,int k,int mode,int32_t t,uint32_t acc){ Motor*m=&c->m[k];
  if(m->mode!=mode){ m->cur = mode==2? (float)m->speed : (float)m->out; m->integ=0; }
  m->mode=mode; m->target=t; m->accel=acc>0x7fffffff?0x7fffffff:(int32_t)acc; }
static void handle(Core*c){ uint8_t cmd=c->buf[1]; const uint8_t*d=c->buf+2; int L=len(cmd); c->txn=0;
  if(L>=0){ // 写
    int k=cmd&1; Motor*m;
    switch(cmd){
    case 20: for(int j=0;j<2;j++){ int32_t e=c->m[j].enc; c->m[j].enc=0; for(int q=0;q<32;q++) c->m[j].hist[q]-=e; } break;
    case 22: case 23: { m=&c->m[k]; int32_t df=(int32_t)g4(d)-m->enc; m->enc+=df; for(int q=0;q<32;q++) m->hist[q]+=df; } break;
    case 28: case 29: m=&c->m[k]; m->d=g4(d)/65536.f; m->p=g4(d+4)/65536.f; m->i=g4(d+8)/65536.f; m->qpps=g4(d+12); m->integ=0; break;
    case 32: case 33: drive(c,k,1,g2(d),0); break;
    case 34: drive(c,0,1,g2(d),0); drive(c,1,1,g2(d+2),0); break;
    case 35: drive(c,0,2,(int32_t)g4(d),0); break;  case 36: drive(c,1,2,(int32_t)g4(d),0); break;
    case 37: drive(c,0,2,(int32_t)g4(d),0); drive(c,1,2,(int32_t)g4(d+4),0); break;
    case 38: case 39: drive(c,k,2,(int32_t)g4(d+4),g4(d)); break;
    case 40: drive(c,0,2,(int32_t)g4(d+4),g4(d)); drive(c,1,2,(int32_t)g4(d+8),g4(d)); break;
    case 50: drive(c,0,2,(int32_t)g4(d+4),g4(d)); drive(c,1,2,(int32_t)g4(d+12),g4(d+8)); break;
    case 52: case 53: drive(c,k,1,g2(d),g4(d+2)); break;
    case 54: drive(c,0,1,g2(d),g4(d+2)); drive(c,1,1,g2(d+6),g4(d+8)); break;
    }   // 94/95 存取参数：只应答，不保存；官方程序每次启动都会重新下发参数
    p1(c,0xFF); return; }
  int k=cmd&1; Motor*m=&c->m[k];
  switch(cmd){
  case 16: case 17: p4(c,m->enc); p1(c,m->speed<0?2:0); break;
  case 18: case 19: case 30: case 31: p4(c,m->speed); p1(c,m->speed<0?1:0); break;
  case 21: { const char*s="Rover drive v0.1\n"; while(*s) p1(c,*s++); p1(c,0); } break;
  case 24: p2(c,c->vbat_mv/100); break;  case 25: p2(c,33); break;
  case 48: p2(c,c->m[0].out); p2(c,c->m[1].out); break;
  case 49: p2(c,c->m[0].cur_ma/10); p2(c,c->m[1].cur_ma/10); break;
  case 55: case 56: m=&c->m[cmd==56]; p4(c,m->p*65536.f); p4(c,m->i*65536.f); p4(c,m->d*65536.f); p4(c,m->qpps); break;
  case 63: case 64: for(int j=0;j<7;j++) p4(c,0); break;
  case 82: case 83: p2(c,c->temp_dc); break;
  case 90: p4(c,(c->estop?1:0)|(c->temp_dc>850?2:0)|(c->m[0].fault?0x10:0)|(c->m[1].fault?0x20:0)); break; }
  // 校验包含收到的地址和指令
  uint8_t t[84]; t[0]=c->buf[0]; t[1]=cmd; memcpy(t+2,c->tx,c->txn); p2(c,crc16(t,c->txn+2)); }
void core_rx(Core*c,uint8_t b,uint32_t now){
  if(c->n && now-c->last_ms>GAP_MS) c->n=0;
  c->last_ms=now;
  if(c->n==0 && (b<0x80||b>0x87)) return;
  if(c->n<(int)sizeof c->buf) c->buf[c->n++]=b;
  if(c->n<2) return;
  int L=len(c->buf[1]);
  if(L==-2){ c->n=sizeof c->buf; return; }          // 不认识：等总线安静
  if(c->n<(L<0?2:L+4)) return;
  int mine=c->buf[0]==c->addr;                       // 别的板的包也按长度跳过，避免错位
  if(L>=0) mine = mine && crc16(c->buf,L+2)==(uint16_t)g2(c->buf+L+2);
  if(mine){ handle(c); c->alive=1; c->alive_ms=now; }
  c->n=0; }
void core_tick(Core*c,uint32_t now){ c->now=now;
  if(c->alive && now-c->alive_ms>DEAD_MS){ c->alive=0; for(int k=0;k<2;k++) c->m[k].mode=0; }
  for(int k=0;k<2;k++){ Motor*m=&c->m[k];
    m->speed=(m->enc-m->hist[m->hi])*1000/32; m->hist[m->hi]=m->enc; m->hi=(m->hi+1)&31;
    // 发热估算：电流平方的 60 秒平均，热了就降低电流上限
    float a=m->cur_ma/1000.f; m->heat+=(a*a-m->heat)/60000.f;
    if(m->heat>5) m->limit_ma=1500; else if(m->heat>2) { if(m->limit_ma!=1500) m->limit_ma=4000; } else m->limit_ma=6000;
    if(c->temp_dc>750) m->limit_ma=1500;
    if(c->estop||m->mode==0||c->temp_dc>850){ if(c->estop) m->mode=0; m->out=0; m->cur=0; m->integ=0; continue; }
    float step=m->accel? m->accel/1000.f : 1e9f, t=(float)m->target;
    if(m->cur<t){ m->cur+=step; if(m->cur>t) m->cur=t; } else { m->cur-=step; if(m->cur<t) m->cur=t; }
    float o;
    if(m->mode==1) o=m->cur;
    else if(m->target==0 && m->cur==0) { o=0; m->integ=0; }
    else { float e=m->cur-m->speed, ff=m->qpps? m->cur*32767.f/m->qpps:0, in=m->integ+m->i*e/1000.f;
      o=ff+m->p*e+in; if((o<32767||e<0)&&(o>-32767||e>0)) m->integ=in; }
    if(o>32767) o=32767;
    if(o<-32767) o=-32767;
    m->out=(int)o; } }
// 实际送到桥上的占空比再乘 min(1, 12.6V/电池电压)
int core_pwm(Core*c,int k,int top){ int32_t o=c->m[k].out; if(c->vbat_mv>VMOTOR_MV) o=(int32_t)((int64_t)o*VMOTOR_MV/c->vbat_mv); return (int)((int64_t)o*top/32767); }
