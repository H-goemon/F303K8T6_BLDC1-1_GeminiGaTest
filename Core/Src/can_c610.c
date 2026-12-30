/**
  ******************************************************************************
  * @file    can_c610.c
  * @brief   M2006 用 ESC「RoboMaster C610」互換の CAN 通信（仕様は can_c610.h）
  *
  * 割り込み優先度: FOC_ISR(0) > CAN受信・UART受信(5) > SysTick(15)
  *   -> CANの処理が 20 kHz の電流制御を遅らせることはない
  ******************************************************************************
  */

#include "can_c610.h"
#include "can.h"
#include "foc.h"
#include <math.h>

#define C610_CMD_ID_LOW     0x200U          /* ESC ID 1〜4 への指令 */
#define C610_CMD_ID_HIGH    0x1FFU          /* ESC ID 5〜8 への指令 */
#define C610_FB_ID_BASE     0x200U          /* 返信 = 0x200 + ESC ID */
#define C610_COUNT_PER_A    (1000.0f)       /* 10000 = 10 A */
#define C610_ANGLE_COUNTS   (8192.0f)       /* 1回転 */
#define TWO_PI_F            (6.28318530718f)

volatile can_c610_t g_can_c610;

static uint32_t s_fb_id;        /* 自分の返信ID */
static uint32_t s_cmd_ofs;      /* 指令フレーム内の自分のバイト位置 */
static uint8_t  s_configured = 0U;

/* 四捨五入して int16 の範囲に収める */
static int16_t to_i16(float x)
{
    if (x >= 32767.0f)  return 32767;
    if (x <= -32767.0f) return -32767;
    return (int16_t)(x + ((x >= 0.0f) ? 0.5f : -0.5f));
}

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFU);
}

/* バスへ参加し、受信割り込みを有効にする。
 * CANH/CANL の短絡などでバスが空かないと HAL_CAN_Start は 10 ms でタイムアウトする。
 * その場合も Error_Handler には落とさず、バスが復帰したら再開できる状態へ戻す */
static void can_start(void)
{
    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        hcan.State = HAL_CAN_STATE_READY;
        return;
    }
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) == HAL_OK) {
        g_can_c610.started = 1U;
    }
}

void CAN_C610_Init(void)
{
    uint32_t id = g_foc_params.can_esc_id;
    if (id < 1U || id > 8U) {
        return;     /* 設定ミス: 他のESC宛ての指令で回らないよう、CANは使わない（can=off） */
    }
    g_can_c610.esc_id = (uint8_t)id;
    s_fb_id   = C610_FB_ID_BASE + id;
    s_cmd_ofs = ((id - 1U) & 3U) * 2U;

    /* CubeMXの初期値(自動再送なし)では、他のESCの返信と送信が重なって調停に負けるたびに
     * 返信が失われるため、自動再送を有効にする */
    hcan.Init.AutoRetransmission = ENABLE;
    if (HAL_CAN_Init(&hcan) != HAL_OK) {
        return;
    }

    /* 受信するのは「自分宛ての指令」と「自分と同じIDの返信（ID重複の検出用）」の2つだけ。
     * 32ビットIDリスト: IDは上位11ビット、IDE=0・RTR=0（標準データフレーム） */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank           = 0U;
    filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = ((id <= 4U) ? C610_CMD_ID_LOW : C610_CMD_ID_HIGH) << 5;
    filter.FilterIdLow          = 0U;
    filter.FilterMaskIdHigh     = s_fb_id << 5;
    filter.FilterMaskIdLow      = 0U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = CAN_FILTER_ENABLE;
    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) {
        return;
    }
    s_configured = 1U;
    can_start();
}

void CAN_C610_BackgroundTask(void)
{
    /* 起動時にバスへ参加できなかった場合、ハードウェアが参加を完了(INAK=0)したら再開する */
    if (s_configured != 0U && g_can_c610.started == 0U &&
        (hcan.Instance->MSR & CAN_MSR_INAK) == 0U) {
        can_start();
    }
}

/* 指令の受信（CAN_RX0_IRQHandler -> HAL_CAN_IRQHandler から呼ばれる） */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t d[8];
    if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &hdr, d) != HAL_OK) {
        return;
    }

    if (hdr.StdId == s_fb_id) {
        /* 自分が送った返信は受信されないので、これは同じIDの別の機器。
         * C610 と同じく出力を止める（2台が同じ指令で動くのを防ぐ） */
        g_can_c610.id_conflict = 1U;
        if (g_foc.cmd_source == FOC_CMD_SRC_CAN) {
            FOC_SetCurrentRef(0.0f, 0.0f);
        }
        return;
    }
    if (hdr.DLC != 8U) {
        return;
    }

    int16_t raw = (int16_t)(((uint16_t)d[s_cmd_ofs] << 8) | d[s_cmd_ofs + 1U]);
    g_can_c610.cmd_raw     = raw;
    g_can_c610.last_cmd_ms = HAL_GetTick();
    g_can_c610.cmd_alive   = 1U;
    g_can_c610.rx_count++;

    /* 校正中・停止中・異常中・UART操作中は、受信だけして出力には使わない */
    if (g_foc.cmd_source == FOC_CMD_SRC_CAN &&
        g_foc.state == FOC_STATE_CURRENT_CTRL &&
        g_can_c610.id_conflict == 0U) {
        float iq = (float)raw / C610_COUNT_PER_A;
        FOC_SetCurrentRef(0.0f, (g_foc_params.can_invert != 0U) ? -iq : iq);
    }
}

void CAN_C610_Tick1ms(void)
{
    if (g_can_c610.started == 0U) {
        return;
    }
    uint32_t now = HAL_GetTick();

    /* 途切れの判定とゼロ指令の間に新しい指令が割り込むと、それを消してしまう。
     * 角度の sin/cos も同じ瞬間の組で読む必要があるため、まとめて割り込みを止める */
    __disable_irq();
    if (g_can_c610.cmd_alive != 0U &&
        (now - g_can_c610.last_cmd_ms) > g_foc_params.can_cmd_timeout_ms) {
        g_can_c610.cmd_alive = 0U;
        g_can_c610.timeout_count++;
        if (g_foc.cmd_source == FOC_CMD_SRC_CAN) {
            g_foc.iq_ref = 0.0f;
        }
    }
    float   sin_m = g_foc.sin_m;
    float   cos_m = g_foc.cos_m;
    float   iq    = g_foc.iq;
    float   w_e   = g_foc.omega_e;
    uint8_t valid = g_foc.calibrated;
    __enable_irq();

    /* 校正前は角度も回転方向も未確定なので送らない（返信の開始 = 運転可能の合図になる） */
    if (valid == 0U) {
        return;
    }
    /* 前回の返信がまだ送れていない（相手がいない・バス混雑）なら、古い値を溜めない */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) < 3U) {
        return;
    }

    if (g_foc_params.can_invert != 0U) {
        sin_m = -sin_m;
        iq    = -iq;
        w_e   = -w_e;
    }
    /* atan2f は -π〜π。1回転ぶん足して正にしてから 0〜8191 に折り返す */
    float    turns = atan2f(sin_m, cos_m) / TWO_PI_F;
    uint16_t angle = (uint16_t)((uint32_t)((turns + 1.0f) * C610_ANGLE_COUNTS) & 0x1FFFU);
    float    rpm   = w_e * (60.0f / TWO_PI_F) / g_foc_params.elec_cycles_per_rev;

    uint8_t d[8] = {0};
    put_be16(&d[0], angle);
    put_be16(&d[2], (uint16_t)to_i16(rpm));
    put_be16(&d[4], (uint16_t)to_i16(iq * C610_COUNT_PER_A));

    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox;
    hdr.StdId = s_fb_id;
    hdr.IDE   = CAN_ID_STD;
    hdr.RTR   = CAN_RTR_DATA;
    hdr.DLC   = 8U;
    hdr.TransmitGlobalTime = DISABLE;
    if (HAL_CAN_AddTxMessage(&hcan, &hdr, d, &mailbox) == HAL_OK) {
        g_can_c610.tx_count++;
    }
}

const char *CAN_C610_StatusName(void)
{
    if (g_can_c610.started == 0U)     return "off";
    if (g_can_c610.id_conflict != 0U) return "dup";
    return (g_can_c610.cmd_alive != 0U) ? "ok" : "none";
}
