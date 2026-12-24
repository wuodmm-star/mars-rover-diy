// 与硬件无关的部分：通信协议、速度控制、保护。可以在电脑上编译测试。
#pragma once
#include <stdint.h>
typedef struct { int32_t enc; int32_t hist[32]; int hi; int32_t speed;       // speed: 脉冲/秒
  int mode;            /* 0 停 1 占空比 2 速度 */
  int32_t target, accel; float cur, integ; float p, i, d; uint32_t qpps; int out; // out: -32767..32767
  int cur_ma; float heat; int limit_ma; int fault; } Motor;
typedef struct { uint8_t addr, buf[48]; int n; uint32_t last_ms, alive_ms, now; int alive;
  Motor m[2]; int vbat_mv, temp_dc, estop; uint8_t tx[80]; int txn; } Core;
void core_init(Core*c, uint8_t addr);
void core_rx(Core*c, uint8_t b, uint32_t now_ms);   // 收到一个字节；有回复时 c->txn > 0
void core_tick(Core*c, uint32_t now_ms);            // 每毫秒一次
int  core_size(void);
int  core_pwm(Core*c,int k,int top);
