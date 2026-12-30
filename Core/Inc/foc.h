/**
  ******************************************************************************
  * @file    foc.h
  * @brief   STM32F303K8T6用 20 kHz ベクトル制御（FOC）ヘッダ
  *
  * ハードウェア接続（BLDCMD1-1 / F303K8T6.kicad_sch 準拠）:
  *   PWM出力  : PA8  (TIM1_CH1) -> W-Hi
  *              PA9  (TIM1_CH2) -> V-Hi
  *              PA10 (TIM1_CH3) -> U-Hi
  *              ※ 相補PWMとデッドタイム(185 ns)は基板側ハードウェアで生成
  *   電流検出 : PA4  (ADC2_IN1) -> W-HoleCurr (ACS37041KLHBLT-030B3, 44 mV/A)
  *              PA5  (ADC2_IN2) -> V-HoleCurr
  *              PA6  (ADC2_IN3) -> U-HoleCurr
  *   角度検出 : PA0  (ADC1_IN1) -> sin角 アナログ入力 (0〜3.3 V)
  *              PA1  (ADC1_IN2) -> cos角 アナログ入力 (0〜3.3 V)
  *   トリガ   : TIM1_CH4 (PWM Mode 2・GPIO未出力) の立ち上がりで
  *              ADC1 / ADC2 Injected Group を同時起動し、
  *              PWMオフ区間(ローサイドON)の真ん中でサンプリングする
  *
  * パラメータの変更は Core/Src/foc_params.c の g_foc_params で行ってください。
  ******************************************************************************
  */

#ifndef FOC_H
#define FOC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_params.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 *  ハードウェア固定定数（タイマ・ADC構成と直結するため原則変更不要）
 * ============================================================================ */
#define FOC_ADC_FULL_SCALE          (4095.0f)   /* 12ビットADC 最大カウント値 */

/* TIM1 センターアラインモード1 @ 60 MHz, ARR = 1499 -> PWM周波数 20 kHz (Ts = 50 us) */
#define FOC_TIM1_ARR                (1499U)
#define FOC_PWM_FREQ_HZ             (20000.0f)
#define FOC_TS_SEC                  (1.0f / FOC_PWM_FREQ_HZ)

/* ADC2（3ch: W, V, U）@ 60 MHz, 19.5 + 12.5 = 32 cycles/ch -> 合計 96 cycles (1.60 us)
 * 変換区間の中央が CNT == ARR (1499) に重なるよう、トリガ位置を ARR - 48 = 1451 に設定 */
#define FOC_ADC_TRIG_CCR4           (1451U)

/* ============================================================================
 *  型定義
 * ============================================================================ */
typedef enum {
    FOC_STATE_IDLE = 0,          /* 停止（全相 50% Duty / 0 V 出力） */
    FOC_STATE_CALIB_CURRENT,     /* 電流センサのゼロ点オフセット計測中 */
    FOC_STATE_CALIB_ANGLE_SWEEP, /* sin/cos の最小・最大値と回転方向の計測中 */
    FOC_STATE_CALIB_OFFSET,      /* 電気角原点の計測中（正転・逆転 各1機械周） */
    FOC_STATE_CURRENT_CTRL,      /* クローズドループ電流制御運転中 */
    FOC_STATE_FAULT              /* 異常停止（ラッチ） */
} foc_state_t;

typedef enum {
    FOC_FAULT_NONE          = 0U,
    FOC_FAULT_OVERCURRENT   = (1U << 0), /* 瞬間過電流検出 */
    FOC_FAULT_CURR_OFFSET   = (1U << 1), /* 電流センサゼロ点異常 */
    FOC_FAULT_ANGLE_RANGE   = (1U << 2), /* 角度センサ信号振幅不足 */
    FOC_FAULT_ANGLE_MISMATCH = (1U << 3), /* センサ角が指令に追従しない（極対数設定違い・脱調・結線） */
    FOC_FAULT_ANGLE_LOST    = (1U << 4)  /* 運転中に角度センサ信号が消失（断線・短絡） */
} foc_fault_t;

/* 電流指令をどこから受け取るか */
typedef enum {
    FOC_CMD_SRC_CAN = 0,    /* CAN（起動時の既定値） */
    FOC_CMD_SRC_UART        /* UARTデバッグ（i / s で切り替わり、r でCANへ戻る） */
} foc_cmd_src_t;

typedef struct {
    /* 動作状態・異常フラグ */
    foc_state_t state;
    foc_cmd_src_t cmd_source; /* 電流指令の受け取り元 */
    uint8_t     calibrated;  /* 1: 電流・角度キャリブレーション完了（閉ループ運転可） */
    uint32_t    fault_flags;
    uint32_t    isr_count;

    /* パラメータから事前計算した係数（ISR高速化用） */
    float curr_a_per_count;  /* ADCカウント -> 電流[A] 変換係数 */
    float inv_vbus;          /* 1.0 / vbus_v */
    float duty_min;          /* 1.0 - duty_max */
    float duty_max;          /* duty_max */
    float v_max;             /* 線形SVPWM時の最大相電圧振幅[V] */

    /* ADC生値（20 kHz ISRごとに更新） */
    uint16_t raw_sin;
    uint16_t raw_cos;
    uint16_t raw_iu;
    uint16_t raw_iv;
    uint16_t raw_iw;

    /* 電流センサ ゼロ点オフセット [ADC count] */
    float curr_off_u;
    float curr_off_v;
    float curr_off_w;

    /* 角度センサ 正規化・原点オフセット */
    float sin_min;
    float sin_max;
    float cos_min;
    float cos_max;
    float sin_mid;
    float cos_mid;
    float sin_inv_amp;
    float cos_inv_amp;
    float sensor_dir;        /* 回転方向符号（+1.0 または -1.0） */
    float theta_offset;      /* 電気角ゼロ点オフセット [rad] */
    float sin_offset;        /* sinf(theta_offset) */
    float cos_offset;        /* cosf(theta_offset) */
    float angle_norm_sq;     /* 正規化後の振幅の2乗（正常なら約1、断線検出用） */
    uint32_t angle_lost_ticks; /* 振幅異常の継続回数 */
    float sin_m;             /* ロータ機械角の sin（回転方向補正済み。CANの角度返信に使用） */
    float cos_m;             /* ロータ機械角の cos */
    float sin_s;             /* 原点補正前の sin(電気角) */
    float cos_s;             /* 原点補正前の cos(電気角) */
    float sin_e;             /* 正規化・補正済み sin(電気角) */
    float cos_e;             /* 正規化・補正済み cos(電気角) */
    float prev_sin_e;        /* 1周期前の sin(電気角)（速度推定用） */
    float prev_cos_e;        /* 1周期前の cos(電気角)（速度推定用） */
    float omega_e;           /* 推定電気角速度 [rad/s]（LPF済み） */
    float theta_e;           /* 電気角 [rad]（バックグラウンドで表示用に算出） */

    /* 計測電流 [A] */
    float iu;
    float iv;
    float iw;
    float i_alpha;
    float i_beta;
    float id;
    float iq;

    /* 電流指令値 [A] */
    float id_ref;
    float iq_ref;

    /* PI制御 積分器 [V] */
    float int_d;
    float int_q;

    /* 電圧指令値 [V]・PWM Duty比 [0..1] */
    float vd;
    float vq;
    float du;
    float dv;
    float dw;

    /* キャリブレーション内部状態 */
    uint32_t cal_counter;
    uint32_t curr_sum_u;
    uint32_t curr_sum_v;
    uint32_t curr_sum_w;
    float    ol_angle_rad;
    float    sweep_sin_filt;
    float    sweep_cos_filt;
    uint8_t  cal_phase;         /* 原点計測の段階（0:正転 1:折り返し 2:逆転） */
    float    cal_travel_rad;    /* 段階内で進めた電気角 [rad] */
    float    offset_sum_sin;
    float    offset_sum_cos;
    float    offset_fwd_sin;    /* 正転時の原点（単位ベクトル） */
    float    offset_fwd_cos;
    float    offset_bwd_sin;    /* 逆転時の原点（単位ベクトル） */
    float    offset_bwd_cos;
    float    coherence_fwd;     /* センサ角と指令角の一致度 [0..1] */
    float    coherence_bwd;
    float    sweep_sin_1;
    float    sweep_cos_1;
    float    sweep_sin_2;
    float    sweep_cos_2;
    uint8_t  sweep_quarter_captured;

    /* 異常発生時のスナップショット（原因切り分け用） */
    foc_state_t fault_prev_state;
    uint16_t    fault_raw_iu;
    uint16_t    fault_raw_iv;
    uint16_t    fault_raw_iw;
    float       fault_iu;
    float       fault_iv;
    float       fault_iw;
    uint8_t     fault_printed;

    /* 実行負荷計測（DWTサイクルカウンタ） */
    uint32_t    isr_cycles;
    uint32_t    isr_cycles_max;
    uint32_t    pwm_late_count;  /* PWM更新が谷(CNT=0)に間に合わなかった回数 */
} foc_t;

/* デバッガの Live Expressions から観測可能なFOC状態変数 */
extern volatile foc_t g_foc;

/* ============================================================================
 *  公開関数
 * ============================================================================ */

/**
  * @brief  ADC1/ADC2 Injected Group と TIM1_CH4 同期トリガを設定し、
  *         ADCキャリブレーション後にPWM・20 kHz制御割り込みを開始して
  *         起動時キャリブレーションを実行する（main.c の USER CODE BEGIN 2 で呼ぶ）
  */
void FOC_Init(void);

/**
  * @brief  20 kHz FOC制御割り込み本体（ADC1_2_IRQHandler から直接呼ぶ）
  */
void FOC_ISR(void);

/**
  * @brief  USART2 受信割り込み本体（USART2_IRQHandler から直接呼ぶ）
  */
void FOC_UART_ISR(void);

/**
  * @brief  PWMを即座に 0 V 出力（全相ローサイドON）へ固定する
  *         Error_Handler / HardFault など、CPUが停止する直前に呼ぶ
  */
void FOC_OutputsSafeOff(void);

/**
  * @brief  バックグラウンド処理（UART運転/停止コマンド受信と状態ログ出力）
  *         main.c の while(1) ループ内で繰り返し呼ぶ
  */
void FOC_BackgroundTask(void);

/**
  * @brief  d/q軸電流指令値 [A] を設定する（current_limit_a でクランプ）
  */
void FOC_SetCurrentRef(float id_ref_a, float iq_ref_a);

/**
  * @brief  キャリブレーション（電流ゼロ点 -> 角度正規化 -> 原点合わせ）を開始する
  */
void FOC_StartCalibration(void);

/**
  * @brief  モータ出力を停止し、IDLE状態にする（異常フラグもクリア）
  */
void FOC_Stop(void);

/**
  * @brief  クローズドループ電流制御を開始する（Fault中・未キャリブレーション時は移行しない）
  */
void FOC_EnableCurrentControl(void);

#ifdef __cplusplus
}
#endif

#endif /* FOC_H */
