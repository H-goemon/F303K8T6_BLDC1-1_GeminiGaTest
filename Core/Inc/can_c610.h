/**
  ******************************************************************************
  * @file    can_c610.h
  * @brief   M2006 用 ESC「RoboMaster C610」互換の CAN 通信
  *
  * C610 使用説明書(DJI, 2018.01 V1.0) の CAN 通信プロトコルに準拠:
  *   共通     : 1 Mbps / 標準フレーム / DLC = 8 / 上位バイトが先
  *   受信指令 : 0x200 (ESC ID 1〜4), 0x1FF (ESC ID 5〜8)
  *              1台あたり2バイト。-10000〜+10000 = トルク電流 -10〜+10 A
  *   送信返信 : 0x200 + ESC ID を 1 kHz で送信
  *              [0:1] ロータ機械角 0〜8191 (= 0〜360度)
  *              [2:3] ロータ回転数 [rpm]（減速前。出力軸はこの 1/36）
  *              [4:5] 実トルク電流（指令と同じ 1000 = 1 A で送る）
  *              [6:7] 0
  *
  * 説明書に規定がないため、このファームウェアで独自に決めた動作:
  *   - 指令が can_cmd_timeout_ms 途切れたら 0 A にする
  *   - 角度が確定するまで（起動後の校正中 約13秒）は返信を送らない
  *
  * ESC ID などの設定は Core/Src/foc_params.c の g_foc_params で行ってください。
  ******************************************************************************
  */

#ifndef CAN_C610_H
#define CAN_C610_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef struct {
    uint8_t  esc_id;        /* 起動時に確定した ESC ID (1〜8) */
    uint8_t  started;       /* 1: CANバスに参加済み */
    uint8_t  cmd_alive;     /* 1: 指令を受信できている（タイムアウトしていない） */
    uint8_t  id_conflict;   /* 1: 同じ ESC ID の機器をバス上で検出（UARTの r で解除） */
    int16_t  cmd_raw;       /* 最後に受信した自分宛ての指令値 */
    uint32_t last_cmd_ms;   /* 最後に指令を受信した時刻 */
    uint32_t rx_count;      /* 指令フレームの受信数 */
    uint32_t tx_count;      /* 返信フレームの送信数 */
    uint32_t timeout_count; /* 指令が途切れた回数 */
} can_c610_t;

/* デバッガの Live Expressions から観測可能なCAN状態変数 */
extern volatile can_c610_t g_can_c610;

/**
  * @brief  受信フィルタを設定して CAN を開始する（FOC_Init の後に1回呼ぶ）
  *         バスが未接続でも停止せず、UARTだけで運転できる
  */
void CAN_C610_Init(void);

/**
  * @brief  1 ms ごとの処理: 指令の途切れ監視と返信の送信（SysTick_Handler から呼ぶ）
  *         UARTのログ送信がメインループを約30 ms占有しても周期が乱れないよう割り込みで行う
  */
void CAN_C610_Tick1ms(void);

/**
  * @brief  バス異常で開始できなかった場合の再開処理（main.c の while(1) で呼ぶ）
  */
void CAN_C610_BackgroundTask(void);

/**
  * @brief  UART表示用の状態文字列（off / dup / ok / none）
  */
const char *CAN_C610_StatusName(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_C610_H */
