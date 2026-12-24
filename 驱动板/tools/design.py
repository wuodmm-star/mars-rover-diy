"""双路电机驱动小板：电路唯一来源。外形和插针与官方底板上的 RoboClaw 2x7A 插座一致，一车三块。
每路：DRV8701E 栅极驱动 + 4 个 N 管，采样电阻 20 毫欧。
限流 I = (VREF - 0.05) / (20 x 0.02)；VREF 最高 3.3 V，所以硬件上限约 8.1 A；程序平时设 4 A，上限 6 A。
单片机由 U1 的 3.3 V 输出供电（最多 30 mA），主频定 24 MHz。
"""
R4="Resistor_SMD:R_0402_1005Metric"; C4="Capacitor_SMD:C_0402_1005Metric"; C6="Capacitor_SMD:C_0603_1608Metric"; C8="Capacitor_SMD:C_0805_2012Metric"
import json,os
PINMAP=json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),"pinmap.json")))   # 信号 -> 单片机引脚，按走线交叉最少排的
PARTS=[]
def P(ref,sym,value,fp,pins,mpn=""): PARTS.append(dict(ref=ref,sym=sym,value=value,fp=fp,pins=pins,mpn=mpn))
_r=[0];_c=[0]
def R(v,a,b,fp=R4,mpn=""): _r[0]+=1; P(f"R{_r[0]}","Device:R",v,fp,{"1":a,"2":b},mpn)
def C(v,a,b="GND",fp=C4,mpn=""): _c[0]+=1; P(f"C{_c[0]}","Device:C",v,fp,{"1":a,"2":b},mpn)
WP="Connector_Wire:SolderWire-1.5sqmm_1x01_D1.7mm_OD3.9mm"
# 接官方底板的 6 芯端子（J16/J17/J18 一一对应）
for i,n in enumerate(("M1A","M1B","VM","GND","M2A","M2B")): P(f"W{i+1}","Connector_Generic:Conn_01x01",n,WP,{"1":n},"焊线孔 16AWG")
# 官方插座，针号同底板封装 roboclaw_mount
P("J1","Connector_Generic:Conn_01x25","RC_SOCKET","rover_drive:roboclaw_mount",{"7":"E1A_IN","8":"E1B_IN","9":"E2A_IN","10":"E2B_IN","21":"UART_RX_IN","22":"UART_TX","23":"ESTOP1_IN","24":"ESTOP2_IN","25":"ESTOP3_IN"},"2.54 排针，朝下")
P("D1","Device:D_TVS","SMBJ20A","Diode_SMD:D_SMB",{"1":"VM","2":"GND"},"SMBJ20A")
P("C101","Device:C_Polarized","100u 35V","Capacitor_SMD:CP_Elec_8x10.5",{"1":"VM","2":"GND"}); P("C102","Device:C_Polarized","100u 35V","Capacitor_SMD:CP_Elec_8x10.5",{"1":"VM","2":"GND"})
for k in(1,2):
    u=f"U{k}"
    P(u,"rover_drive:DRV8701E","DRV8701E","Package_DFN_QFN:VQFN-24-1EP_4x4mm_P0.5mm_EP2.45x2.45mm_ThermalVias",
      {"VM":"VM","VCP":f"VCP{k}","CPH":f"CPH{k}","CPL":f"CPL{k}","GND":"GND","VREF":f"VREF{k}","AVDD":f"AVDD{k}","DVDD":"3V3" if k==1 else "DVDD2",
       "nFAULT":f"FAULT{k}","SO":f"SO{k}","IDRIVE":f"IDRV{k}","nSLEEP":f"WAKE{k}","EN":f"EN{k}","PH":f"PH{k}",
       "GH1":f"GH{k}A","SH1":f"M{k}A","GL1":f"GL{k}A","SN":"GND","SP":f"SP{k}","GL2":f"GL{k}B","SH2":f"M{k}B","GH2":f"GH{k}B"},"DRV8701ERGER")
    for j,(side,g,d,s) in enumerate((("H",f"GH{k}A","VM",f"M{k}A"),("L",f"GL{k}A",f"M{k}A",f"SP{k}"),("H",f"GH{k}B","VM",f"M{k}B"),("L",f"GL{k}B",f"M{k}B",f"SP{k}"))):
        P(f"Q{(k-1)*4+j+1}","Transistor_FET:BSC026N08NS5","JMSL0406AGQ","Package_TO_SOT_SMD:TDSON-8-1",{"G":g,"D":d,"S":s},"JMSL0406AGQ-13 (C7527407)")
    R("20m 2W",f"SP{k}","GND","Resistor_SMD:R_2512_6332Metric","2512 20 mohm 2 W 1%")
    C("100n 50V","VM");C("10u 35V","VM","GND","Capacitor_SMD:C_1210_3225Metric");C("10u 35V","VM","GND","Capacitor_SMD:C_1210_3225Metric")
    C("1u 25V",f"VCP{k}","VM",C6);C("100n 50V",f"CPH{k}",f"CPL{k}",C6);C("1u 16V",f"AVDD{k}","GND",C6);C("1u 16V","3V3" if k==1 else "DVDD2","GND",C6)
    R("200k",f"IDRV{k}","GND")                       # 栅极 25/50 mA，约 0.2 us 开关
    R("10k",f"VPWM{k}",f"VREF{k}");C("1u 16V",f"VREF{k}","GND",C6);R("100k",f"VREF{k}","GND") # 上电时限流为 0；满幅 = 3.0 V -> 7.4 A
    R("1k",f"SO{k}",f"SO{k}F");C("1n",f"SO{k}F")
    R("100k","VM",f"WAKE{k}","Resistor_SMD:R_1206_3216Metric");R("33k",f"WAKE{k}","GND")   # 上电自动唤醒；芯片内部约 115k 下拉。EN/PH 芯片内部有下拉，nFAULT 用单片机内部上拉
R("100k","VM","VBAT_ADC");R("15k","VBAT_ADC","GND");C("100n","VBAT_ADC")
R("10k","3V3","NTC");P("TH1","Device:Thermistor_NTC","10k NTC","Resistor_SMD:R_0603_1608Metric",{"1":"NTC","2":"GND"},"B3950");C("100n","NTC")
# 单片机
P("U3","MCU_ST_STM32F1:STM32F103C8Tx","STM32F103C8T6","Package_QFP:LQFP-48_7x7mm_P0.5mm",{
 "VDD":"3V3","VDDA":"3V3","VBAT":"3V3","VSS":"GND","VSSA":"GND","NRST":"NRST","BOOT0":"BOOT0","PB2":"GND",
 "PD0":"OSC_IN","PD1":"OSC_OUT","PA9":"UART_TX","PA10":"UART_RX","PA13":"SWDIO","PA14":"SWCLK",**{p:n for n,p in PINMAP.items()}},"STM32F103C8T6")
for _ in range(4): C("100n","3V3")
C("4.7u 10V","3V3","GND",C6);C("100n","NRST");R("10k","BOOT0","GND")
P("Y1","Device:Crystal_GND24","8MHz 10pF","Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",{"1":"OSC_IN","3":"OSC_OUT","2":"GND","4":"GND"},"8 MHz CL 10 pF");C("12p","OSC_IN");C("12p","OSC_OUT")
for n in("E1A","E1B","E2A","E2B"): R("4.7k",n+"_IN","3V3");R("1k",n+"_IN",n);C("1n",n)
R("470","UART_RX_IN","UART_RX")
for k in(1,2,3): R("1k",f"ESTOP{k}_IN",f"ESTOP{k}")
# 地址：都不焊 = 128，焊 JP1 = +1，焊 JP2 = +2（单片机内部上拉）
P("JP1","Jumper:SolderJumper_2_Open","+1","Jumper:SolderJumper-2_P1.3mm_Open_Pad1.0x1.5mm",{"1":"ADDR0","2":"GND"});P("JP2","Jumper:SolderJumper_2_Open","+2","Jumper:SolderJumper-2_P1.3mm_Open_Pad1.0x1.5mm",{"1":"ADDR1","2":"GND"})
P("D2","Device:LED","GREEN","LED_SMD:LED_0603_1608Metric",{"2":"LED_A","1":"LED_N"});R("1k","3V3","LED_A")
P("J2","Connector_Generic:Conn_01x05","SWD","Connector_PinHeader_1.27mm:PinHeader_1x05_P1.27mm_Vertical",{"1":"3V3","2":"SWDIO","3":"SWCLK","4":"NRST","5":"GND"},"烧程序用，可不焊")
FLAGS=["VM","GND","3V3"]
FLAGS=["VM","GND"]
