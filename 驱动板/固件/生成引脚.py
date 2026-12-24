"""由 tools/pinmap.json 生成 pins.h，保证程序和电路图用同一张引脚表。"""
import json
m=json.load(open('../tools/pinmap.json'));P={'PA':0,'PB':1,'PC':2}
crl=[[8]*16 for _ in range(3)];odr=[0,0,0]            # 默认：输入上拉/下拉
def s(p,mode,up=0): i=P[p[:2]];n=int(p[2:]);crl[i][n]=mode;odr[i]|=up<<n
for q in range(16): crl[0][q]=crl[1][q]=crl[2][q]=4 if q in() else 8
for p in('PA8','PA9','PA10','PA11','PA12','PA13','PA15'): s(p,8,1)
for i in range(16): s(f'PB{i}',8,1)
s('PB2',4);odr[1]&=~4
o=['// 自动生成，不要手改：python 生成引脚.py','#pragma once']
def pin(n,v): p=m[n];o.append(f'#define {v}_PORT {0x40010800+0x400*P[p[:2]]:#x}u\n#define {v}_BIT {int(p[2:])}')
for n in('PH1','PH2'): s(m[n],2);odr[P[m[n][:2]]]&=~(1<<int(m[n][2:]));pin(n,n)
for n in('FAULT1','FAULT2','ADDR0','ADDR1'): s(m[n],8,1);pin(n,n)
for n in('ESTOP1','ESTOP2','ESTOP3'): s(m[n],8);odr[P[m[n][:2]]]&=~(1<<int(m[n][2:]));pin(n,n)   # 下拉：断线 = 急停
s(m['LED_N'],6,1);pin('LED_N','LED')
T3={'PA6':0,'PA7':1,'PB0':2,'PB1':3}
for n in('EN1','EN2','VPWM1','VPWM2'): s(m[n],9);odr[P[m[n][:2]]]&=~(1<<int(m[n][2:]));o.append(f'#define {n}_CCR {0x40000434+4*T3[m[n]]:#x}u')
adc=[int(m[n][2:]) for n in('VBAT_ADC','NTC','SO1F','SO2F')]
for c in adc: s(f'PA{c}',0);odr[0]&=~(1<<c)
o.append('#define ADC_SEQ '+'|'.join(f'{c}u<<{5*i}' for i,c in enumerate(adc)))
E={('PB6','PB7'):(0x40000800,1),('PB7','PB6'):(0x40000800,-1),('PA15','PB3'):(0x40000000,1),('PB3','PA15'):(0x40000000,-1)}
for k in'12': t,sg=E[(m[f'E{k}A'],m[f'E{k}B'])];o.append(f'#define ENC{k}_TIM {t:#x}u\n#define ENC{k}_SIGN ({sg})')
for i,n in enumerate('ABC'):
    if n=='C': 
        for q in range(16):
            if f'PC{q}'!=m['LED_N']: crl[2][q]=4
    v=lambda a:sum(x<<(4*j) for j,x in enumerate(a));o.append(f'#define P{n}_CRL {v(crl[i][:8]):#010x}u\n#define P{n}_CRH {v(crl[i][8:]):#010x}u\n#define P{n}_ODR {odr[i]:#06x}u')
used=[v for v in m.values()];assert len(used)==len(set(used)),'引脚重复'
open('pins.h','w',encoding='utf8').write('\n'.join(o)+'\n')
