/**
  ******************************************************************************
  * @file    foc_params.h
  * @brief   FOC制御パラメータ定義（変更しやすいよう1か所に集約）
  *
  * 運用方法:
  *   - 初期値の変更は Core/Src/foc_params.c の g_foc_params を編集してください。
  *   - デバッガの Live Expressions から g_foc_params の各メンバを
  *     直接書き換えて調整することもできます。
  ******************************************************************************
  */

#ifndef FOC_PARAMS_H
#define FOC_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
  * @brief  FOC制御パラメータ構造体
  */
typedef struct {
    /* --- 電源・センサ定数 --- */
    float    vbus_v;                /* DCバス電圧 [V] */
    float    adc_vref_v;            /* ADC基準電圧 [V] */
    float    curr_sens_v_per_a;     /* 電流センサ感度 [V/A] (ACS37041-030B3 = 0.044) */

    /* --- モータ定数 (DJI M2006 P36 参考値) --- */
    float    motor_r_ohm;           /* 相抵抗 [Ω] */
    float    motor_l_h;             /* 相インダクタンス [H] */
    float    elec_cycles_per_rev;   /* センサ機械角1回転あたりの電気角周期数（極対数） */

    /* --- 電流制御・制限 --- */
    float    kp;                    /* 電流PI制御 比例ゲイン [V/A] */
    float    ki;                    /* 電流PI制御 積分ゲイン [V/(A・s)] */
    float    current_limit_a;       /* 指令電流の上限 [A] (連続定格保護) */
    float    overcurrent_trip_a;    /* 過電流トリップ閾値 [A] (瞬間保護) */
    float    angle_delay_comp_s;    /* 角度遅延補償時間 [s] (PWM遅れ 1.0*Ts=50us + センサ遅延) */

    /* --- PWM・SVPWM --- */
    float    duty_max;              /* 最大Duty比 (最小Duty比は 1.0 - duty_max) */

    /* --- 起動時キャリブレーション --- */
    uint32_t curr_cal_settle_ticks; /* 電流ゼロ点計測前の安定待ち回数 [20kHz tick] */
    uint32_t curr_cal_samples;      /* 電流ゼロ点平均化サンプル数 */
    float    curr_offset_min_cnt;   /* 電流ゼロ点 妥当性チェック下限 [ADC count] */
    float    curr_offset_max_cnt;   /* 電流ゼロ点 妥当性チェック上限 [ADC count] */

    float    align_voltage_v;       /* キャリブレーション時の印加電圧 [V] */
    float    sweep_speed_rad_s;     /* 角度スイープ時の電気角速度 [rad/s] */
    float    sweep_elec_rev;        /* 角度スイープ時の電気角回転数 [周] */
    float    offset_turn_elec_rev;  /* 原点計測で正転→逆転に折り返す際の読み捨て量 [電気周] */
    float    angle_min_coherence;   /* センサ角と指令角の一致度 下限 [0..1] */
    float    angle_min_amp_cnt;     /* sin/cos最小許容振幅(片側) [ADC count] */

    /* --- CAN通信（RoboMaster C610 互換） --- */
    uint8_t  can_esc_id;            /* ESC ID (1〜8)。起動時に1回だけ読み込む */
    uint8_t  can_invert;            /* 1: CANの指令・角度・回転数・電流の正方向をまとめて反転 */
    uint32_t can_cmd_timeout_ms;    /* 指令がこの時間を超えて途切れたら 0 A にする [ms] */

    /* --- 動作モード設定 --- */
    uint8_t  auto_start_ctrl;       /* 1: キャリブレーション完了後に自動でRUN(Iq=0)へ遷移 */
    uint32_t telemetry_period_ms;   /* UARTテレメトリ出力周期 [ms] (0で出力停止) */
} foc_params_t;

/* パラメータ実体（Core/Src/foc_params.c で定義） */
extern volatile foc_params_t g_foc_params;

#ifdef __cplusplus
}
#endif

#endif /* FOC_PARAMS_H */
