/**
 ******************************************************************************
 * @file    host_proto.h
 * @brief   上位机通信协议（串口 CSV）
 *
 * 数据帧（下位机 → 上位机）：
 *   tgt,act,pwm,err,pitch,roll,gx,gy,gz\n
 *   例：1000,998,62,2,1.23,-0.45,0.2,0.1,-0.3
 *
 * 命令帧（上位机 → 下位机）：
 *   T,1000            设置目标速度（pps）
 *   P,0.02,0.002,0    设置 PID 参数
 *   S                 急停（目标速度 = 0）
 *   C                 重置 PID（清零积分/输出）
 ******************************************************************************
 */
#ifndef __HOST_PROTO_H
#define __HOST_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 发送周期（毫秒），建议 20~50 */
#define HOST_TX_PERIOD_MS   50U

/**
 * @brief  初始化串口接收（启动中断）
 */
void Host_Init(void);

/**
 * @brief  发送一帧数据（由定时器或主循环按 HOST_TX_PERIOD_MS 调用）
 */
void Host_SendFrame(void);

/**
 * @brief  处理收到的命令（主循环里轮询调用）
 */
void Host_Poll(void);

#ifdef __cplusplus
}
#endif

#endif /* __HOST_PROTO_H */
