/**
  ******************************************************************************
  * @file    foc.c
  * @brief   STM32F303K8T6用 20 kHz ベクトル制御（FOC）実装
  *
  * パラメータの変更は Core/Src/foc_params.c の g_foc_params を編集してください。
  ******************************************************************************
  */

#include "foc.h"
#include "can_c610.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* CubeMX が main.c で生成したペリフェラルハンドル */
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc2;
extern TIM_HandleTypeDef  htim1;
extern UART_HandleTypeDef huart2;

/* FOC状態変数（SWD Live Expressions から確認可能） */
volatile foc_t g_foc;

/* 数学定数 */
#define TWO_PI_F        (6.28318530718f)
#define HALF_PI_F       (1.57079632679f)
#define PI_F            (3.14159265359f)
#define INV_SQRT3_F     (0.57735026919f)
#define SQRT3_BY_2_F    (0.86602540378f)
#define TWO_THIRDS_F    (0.66666666667f)

/* UART CLI 状態（バックグラウンド処理専用） */
#define UART_RX_BUF_SIZE    32
#define UART_CMD_TIMEOUT_MS 80U     /* 改行なし送信でも確定させる無通信待ち時間 [ms] */
#define UART_RING_SIZE      64U     /* 受信リングバッファ長（2のべき乗） */
static char     s_rx_buf[UART_RX_BUF_SIZE];
static uint8_t  s_rx_len = 0U;
static uint8_t  s_rx_line_ready = 0U;
static uint8_t  s_rx_line_bad = 0U;     /* 受信エラーを含む行（実行せず破棄する） */
static uint32_t s_rx_last_ms = 0U;

/* USART2受信割り込み -> バックグラウンド の受け渡し（書き込み: ISR / 読み出し: BG） */
static volatile uint8_t  s_ring[UART_RING_SIZE];
static volatile uint32_t s_ring_head = 0U;
static volatile uint32_t s_ring_tail = 0U;
static volatile uint8_t  s_ring_error = 0U;
static uint32_t s_last_telemetry_ms = 0U;
static uint32_t s_elec_cycles_per_rev = 1U;

/* 運転中の角度センサ断線検出: 正規化振幅が 0.5〜1.5 倍を外れた状態が 1 ms 続いたら異常 */
#define ANGLE_NORM_SQ_MIN   (0.25f)
#define ANGLE_NORM_SQ_MAX   (2.25f)
#define ANGLE_LOST_TICKS    (20U)

static void foc_init_fail(const char *step);

/* ============================================================================
 *  インライン補助関数（20 kHz ISR 内で高速に実行）
 * ============================================================================ */

static inline float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* 角度を [-π, π] に折り返す */
static inline float wrap_pi(float angle)
{
    while (angle > PI_F)  angle -= TWO_PI_F;
    while (angle < -PI_F) angle += TWO_PI_F;
    return angle;
}

static inline void foc_mechanical_to_electrical_sincos(float sin_m, float cos_m,
                                                        float *sin_e, float *cos_e)
{
    float sin_h = 0.0f;
    float cos_h = 1.0f;

    for (uint32_t i = 0U; i < s_elec_cycles_per_rev; i++) {
        float next_sin = sin_h * cos_m + cos_h * sin_m;
        float next_cos = cos_h * cos_m - sin_h * sin_m;
        sin_h = next_sin;
        cos_h = next_cos;
    }

    *sin_e = sin_h;
    *cos_e = cos_h;
}

/* g_foc_params から ISR 用の事前計算係数を更新する */
static void foc_refresh_derived_params(void)
{
    float vbus = g_foc_params.vbus_v;
    float dmax = clampf(g_foc_params.duty_max, 0.55f, 0.98f);
    float sens = g_foc_params.curr_sens_v_per_a;
    float elec_cycles = g_foc_params.elec_cycles_per_rev;

    if (vbus < 1.0f) vbus = 1.0f;
    if (sens < 1e-4f) sens = 0.044f;
    if (!(elec_cycles >= 1.0f && elec_cycles <= 32.0f) ||
        elec_cycles != (float)(uint32_t)elec_cycles) {
        foc_init_fail("angle cycles");
    }

    g_foc.curr_a_per_count = (g_foc_params.adc_vref_v / FOC_ADC_FULL_SCALE) / sens;
    g_foc.inv_vbus         = 1.0f / vbus;
    g_foc.duty_max         = dmax;
    g_foc.duty_min         = 1.0f - dmax;
    /* Dutyクランプ時の線形SVPWM最大相電圧振幅 */
    g_foc.v_max            = (vbus * INV_SQRT3_F) * (2.0f * dmax - 1.0f);
    s_elec_cycles_per_rev  = (uint32_t)elec_cycles;
}

/**
  * @brief  3相 Duty比 [0..1] を TIM1 の CCR レジスタへ反映する
  *         回路図ピン割り当て:
  *           TIM1_CH1 (PA8)  -> W相
  *           TIM1_CH2 (PA9)  -> V相
  *           TIM1_CH3 (PA10) -> U相
  */
static inline void foc_apply_duty(float du, float dv, float dw)
{
    du = clampf(du, g_foc.duty_min, g_foc.duty_max);
    dv = clampf(dv, g_foc.duty_min, g_foc.duty_max);
    dw = clampf(dw, g_foc.duty_min, g_foc.duty_max);

    g_foc.du = du;
    g_foc.dv = dv;
    g_foc.dw = dw;

    const float arr_plus_1 = (float)(FOC_TIM1_ARR + 1U);
    uint32_t ccr_u = (uint32_t)(du * arr_plus_1);
    uint32_t ccr_v = (uint32_t)(dv * arr_plus_1);
    uint32_t ccr_w = (uint32_t)(dw * arr_plus_1);

    /* 書き込み途中に更新イベントが来ると新旧のDutyが混ざった電圧が1周期出てしまうため、
     * 3相分を書き終えるまでプリロード転送を止める */
    TIM1->CR1 |= TIM_CR1_UDIS;
    TIM1->CCR1 = ccr_w;  /* W-Hi (PA8)  */
    TIM1->CCR2 = ccr_v;  /* V-Hi (PA9)  */
    TIM1->CCR3 = ccr_u;  /* U-Hi (PA10) */
    TIM1->CR1 &= ~TIM_CR1_UDIS;
}

/**
  * @brief  線間電圧ゼロ（全相 50% Duty）を出力する
  *         ゲートドライバが常時Enableの基板における安全な停止状態
  */
static inline void foc_set_zero_voltage(void)
{
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    foc_apply_duty(0.5f, 0.5f, 0.5f);
}

/**
  * @brief  min-max ゼロ相注入方式の空間ベクトル変調（SVPWM）
  *         7セグメント・センターアラインSVPWMと数学的に等価
  */
static inline void foc_svpwm(float v_alpha, float v_beta)
{
    /* 逆クラーク変換 */
    float vu = v_alpha;
    float vv = -0.5f * v_alpha + SQRT3_BY_2_F * v_beta;
    float vw = -0.5f * v_alpha - SQRT3_BY_2_F * v_beta;

    /* 最大値・最小値からゼロ相成分を算出して重畳 */
    float v_min = vu;
    float v_max = vu;
    if (vv < v_min) v_min = vv;
    if (vw < v_min) v_min = vw;
    if (vv > v_max) v_max = vv;
    if (vw > v_max) v_max = vw;

    float v_zero   = -0.5f * (v_min + v_max);
    float inv_vbus = g_foc.inv_vbus;

    float du = 0.5f + (vu + v_zero) * inv_vbus;
    float dv = 0.5f + (vv + v_zero) * inv_vbus;
    float dw = 0.5f + (vw + v_zero) * inv_vbus;

    foc_apply_duty(du, dv, dw);
}

/**
  * @brief  d/q軸電圧指令を円形制限した上で逆パーク変換＋SVPWMを実行する
  */
static inline void foc_apply_dq_voltage(float vd, float vq, float sin_e, float cos_e)
{
    float v_mag_sq = vd * vd + vq * vq;
    float v_max = g_foc.v_max;
    if (v_mag_sq > v_max * v_max) {
        /* 電圧ベクトルの位相を保ったまま振幅を v_max に制限 */
        float scale = v_max / sqrtf(v_mag_sq);
        vd *= scale;
        vq *= scale;
    }

    g_foc.vd = vd;
    g_foc.vq = vq;

    /* 逆パーク変換 */
    float v_alpha = vd * cos_e - vq * sin_e;
    float v_beta  = vd * sin_e + vq * cos_e;

    foc_svpwm(v_alpha, v_beta);
}

/**
  * @brief  sin/cos のADC生値を単位円に正規化し、回転方向と原点オフセットを
  *         加法定理で直接補正する（ISR内で atan2f / sinf / cosf を使わない）
  */
static inline void foc_update_elec_sincos(void)
{
    float s = ((float)g_foc.raw_sin - g_foc.sin_mid) * g_foc.sin_inv_amp;
    float c = ((float)g_foc.raw_cos - g_foc.cos_mid) * g_foc.cos_inv_amp;

    float norm_sq = s * s + c * c;
    g_foc.angle_norm_sq = norm_sq;
    if (norm_sq > 1e-6f) {
        float inv_norm = 1.0f / sqrtf(norm_sq);
        s *= inv_norm;
        c *= inv_norm;
    } else {
        s = 0.0f;
        c = 1.0f;
    }

    /* 回転方向を補正して、ロータ機械角から電気角へ変換 */
    s *= g_foc.sensor_dir;
    float sin_m = s;
    float cos_m = c;
    g_foc.sin_m = sin_m;
    g_foc.cos_m = cos_m;
    foc_mechanical_to_electrical_sincos(sin_m, cos_m, &s, &c);
    g_foc.sin_s = s;    /* オフセット補正前（原点キャリブレーションで使用） */
    g_foc.cos_s = c;

    /* 電気角オフセット θ_offset を差し引く加法定理:
     *   sin(θ - off) = s * cos(off) - c * sin(off)
     *   cos(θ - off) = c * cos(off) + s * sin(off) */
    float sin_e = s * g_foc.cos_offset - c * g_foc.sin_offset;
    float cos_e = c * g_foc.cos_offset + s * g_foc.sin_offset;

    /* 1制御周期あたりの回転角 Δθ を推定する。
     * M2006 は電気角 3 kHz 以上（Δθ ≈ 1 rad）まで回るため sinΔθ ≈ Δθ では2割近く
     * 小さく出る。半角公式 tan(Δθ/2) = sinΔθ / (1 + cosΔθ) から求める。
     * 90度/周期を超える変化は回転ではなくノイズとみなして無視する。 */
    float d_sin = sin_e * g_foc.prev_cos_e - cos_e * g_foc.prev_sin_e;
    float d_cos = cos_e * g_foc.prev_cos_e + sin_e * g_foc.prev_sin_e;
    if (d_cos > 0.0f) {
        float t  = d_sin / (1.0f + d_cos);
        float t2 = t * t;
        float d_theta = 2.0f * t * (1.0f - t2 * (0.33333333f - t2 * 0.2f));
        /* 1次LPFで速度推定値を平滑化（カットオフ 約64 Hz @ 20 kHz） */
        g_foc.omega_e += 0.02f * (d_theta * FOC_PWM_FREQ_HZ - g_foc.omega_e);
    }

    g_foc.prev_sin_e = sin_e;
    g_foc.prev_cos_e = cos_e;
    g_foc.sin_e      = sin_e;
    g_foc.cos_e      = cos_e;
}

static inline void foc_reset_pi(void)
{
    g_foc.int_d = 0.0f;
    g_foc.int_q = 0.0f;
}

static inline void foc_enter_fault(uint32_t fault_bit)
{
    if (g_foc.state != FOC_STATE_FAULT) {
        g_foc.fault_prev_state = g_foc.state;
        g_foc.fault_raw_iu     = g_foc.raw_iu;
        g_foc.fault_raw_iv     = g_foc.raw_iv;
        g_foc.fault_raw_iw     = g_foc.raw_iw;
        g_foc.fault_iu         = g_foc.iu;
        g_foc.fault_iv         = g_foc.iv;
        g_foc.fault_iw         = g_foc.iw;
        g_foc.fault_printed    = 0U;
    }
    g_foc.fault_flags |= fault_bit;
    g_foc.state = FOC_STATE_FAULT;
    foc_reset_pi();
    foc_set_zero_voltage();
}

/* ============================================================================
 *  ペリフェラル初期化（FOC_Init から1回のみ実行）
 * ============================================================================ */

static void uart_print(const char *msg);

static void foc_init_fail(const char *step)
{
    char buf[64];
    /* 停止前にPWMを0 Vへ（ISRがDutyを上書きしないよう割り込みも止める） */
    __disable_irq();
    FOC_OutputsSafeOff();
    snprintf(buf, sizeof(buf), "FOC ERR: %s\r\n", step);
    uart_print(buf);
    Error_Handler();
}

static void foc_configure_peripherals(void)
{
    ADC_InjectionConfTypeDef sConfigInj = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    /* 設定中はADC割り込みを禁止 */
    NVIC_DisableIRQ(ADC1_2_IRQn);

    /* 複数チャンネルの Injected スキャンを使うため ScanConvMode を有効化
     * （CubeMXのデフォルトは ADC_SCAN_DISABLE のため Rank 2 以降で HAL_ERROR になる） */
    hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        foc_init_fail("ADC1 init");
    }
    hadc2.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc2.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&hadc2) != HAL_OK) {
        foc_init_fail("ADC2 init");
    }

    /* ADC1 / ADC2 のシングルエンド自己キャリブレーションを実行 */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
        foc_init_fail("ADC1 cal");
    }
    if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) {
        foc_init_fail("ADC2 cal");
    }

    /* ------------------------------------------------------------------------
     * ADC1 Injected Group: 2チャンネル（PA0=sin, PA1=cos）
     * TIM1_CH4 の立ち上がりで起動。ADC2 より先に完了するため割り込みは無効。
     * ------------------------------------------------------------------------ */
    sConfigInj.InjectedChannel               = ADC_CHANNEL_1;   /* PA0: sin角 */
    sConfigInj.InjectedRank                  = ADC_INJECTED_RANK_1;
    sConfigInj.InjectedSamplingTime          = ADC_SAMPLETIME_19CYCLES_5;
    sConfigInj.InjectedSingleDiff            = ADC_SINGLE_ENDED;
    sConfigInj.InjectedOffsetNumber          = ADC_OFFSET_NONE;
    sConfigInj.InjectedOffset                = 0;
    sConfigInj.InjectedNbrOfConversion       = 2;
    sConfigInj.InjectedDiscontinuousConvMode = DISABLE;
    sConfigInj.AutoInjectedConv              = DISABLE;
    sConfigInj.QueueInjectedContext          = DISABLE;
    sConfigInj.ExternalTrigInjecConv         = ADC_EXTERNALTRIGINJECCONV_T1_CC4;
    sConfigInj.ExternalTrigInjecConvEdge     = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInj) != HAL_OK) {
        foc_init_fail("ADC1 inj1");
    }

    sConfigInj.InjectedChannel               = ADC_CHANNEL_2;   /* PA1: cos角 */
    sConfigInj.InjectedRank                  = ADC_INJECTED_RANK_2;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInj) != HAL_OK) {
        foc_init_fail("ADC1 inj2");
    }

    /* ------------------------------------------------------------------------
     * ADC2 Injected Group: 3チャンネル（PA4=W, PA5=V, PA6=U）
     * ADC1 と同時に起動し、全3ch変換完了（JEOS）で FOC ISR を発生させる。
     * ------------------------------------------------------------------------ */
    sConfigInj.InjectedChannel               = ADC_CHANNEL_1;   /* PA4: W相電流 */
    sConfigInj.InjectedRank                  = ADC_INJECTED_RANK_1;
    sConfigInj.InjectedNbrOfConversion       = 3;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInj) != HAL_OK) {
        foc_init_fail("ADC2 inj1");
    }

    sConfigInj.InjectedChannel               = ADC_CHANNEL_2;   /* PA5: V相電流 */
    sConfigInj.InjectedRank                  = ADC_INJECTED_RANK_2;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInj) != HAL_OK) {
        foc_init_fail("ADC2 inj2");
    }

    sConfigInj.InjectedChannel               = ADC_CHANNEL_3;   /* PA6: U相電流 */
    sConfigInj.InjectedRank                  = ADC_INJECTED_RANK_3;
    if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInj) != HAL_OK) {
        foc_init_fail("ADC2 inj3");
    }

    /* ------------------------------------------------------------------------
     * TIM1_CH4 内部ADCトリガ設定（GPIOピンには出力しない。PA11 は CAN_RX として使用）
     * PWM Mode 2: カウントアップ時に CCR4 を通過する瞬間に LOW->HIGH となり、
     * 変換区間が PWMオフ区間の中央（CNT == ARR）に来る。
     * ------------------------------------------------------------------------ */
    sConfigOC.OCMode       = TIM_OCMODE_PWM2;
    sConfigOC.Pulse        = FOC_ADC_TRIG_CCR4;
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) {
        foc_init_fail("TIM1 CH4");
    }

    /* PWM開始前に安全な 50% Duty（0 V 出力）をセットし、更新イベントで即座に反映する
     * （しないと最初の半周期は MX_TIM1_Init の W=50% / U,V=0% のまま電圧が出る） */
    foc_set_zero_voltage();
    TIM1->EGR = TIM_EGR_UG;

    /* デバッガでCPUを止めた瞬間のDutyが出続けてモータに直流が流れるのを防ぐ:
     * コア停止中は TIM1 も止め、出力を LOW（全相ローサイドON = 0 V）に固定する */
    __HAL_DBGMCU_FREEZE_TIM1();
    TIM1->BDTR |= TIM_BDTR_OSSI;

    /* ADC1（割り込みなし）と ADC2（JEOSのみ割り込み）をハードウェアトリガ待機状態へ */
    if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) {
        foc_init_fail("ADC1 start");
    }

    /* JEOC（1chごと）ではなく JEOS（全3ch終了で1回）のみ有効化する */
    if (HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK) {
        foc_init_fail("ADC2 start");
    }

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
    __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
    __HAL_ADC_DISABLE_IT(&hadc2, ADC_IT_JEOC);
    __HAL_ADC_ENABLE_IT(&hadc2, ADC_IT_JEOS);

    NVIC_SetPriority(ADC1_2_IRQn, 0);
    NVIC_EnableIRQ(ADC1_2_IRQn);

    /* TIM1 PWM（CH1〜CH3）と内部トリガ（CH4）を開始 */
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) {
        foc_init_fail("TIM1 start");
    }
}

/* USART2 受信割り込みを有効化する。電流制御ISR(優先度0)より低い優先度にすること */
static void foc_configure_uart_rx(void)
{
    /* UARTの指令はCANより優先されるため、未接続のRX(PA15)が浮いてノイズを
     * コマンドと誤認しないようプルアップする（CubeMXの設定はプルなし） */
    MODIFY_REG(GPIOA->PUPDR, GPIO_PUPDR_PUPDR15, GPIO_PUPDR_PUPDR15_0);

    USART2->ICR = (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF);
    USART2->RQR = USART_RQR_RXFRQ;
    USART2->CR1 |= USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 5);
    NVIC_EnableIRQ(USART2_IRQn);
}

/* ============================================================================
 *  公開関数
 * ============================================================================ */

void FOC_Init(void)
{
    memset((void *)&g_foc, 0, sizeof(g_foc));

    g_foc.state        = FOC_STATE_IDLE;
    g_foc.curr_off_u   = 2048.0f;
    g_foc.curr_off_v   = 2048.0f;
    g_foc.curr_off_w   = 2048.0f;

    /* キャリブレーション完了までの仮の正規化値（0〜3.3 V -> 0〜4095） */
    g_foc.sin_mid      = 2048.0f;
    g_foc.cos_mid      = 2048.0f;
    g_foc.sin_inv_amp  = 1.0f / 2048.0f;
    g_foc.cos_inv_amp  = 1.0f / 2048.0f;
    g_foc.sensor_dir   = 1.0f;
    g_foc.theta_offset = 0.0f;
    g_foc.sin_offset   = 0.0f;
    g_foc.cos_offset   = 1.0f;
    g_foc.prev_sin_e   = 0.0f;
    g_foc.prev_cos_e   = 1.0f;
    g_foc.omega_e      = 0.0f;

    /* DWTサイクルカウンタ有効化（FOC_ISRの実行時間計測用） */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uart_print("FOC init start\r\n");
    foc_refresh_derived_params();
    foc_configure_peripherals();
    foc_configure_uart_rx();
    uart_print("FOC init OK\r\n");

    /* 起動時に自動でキャリブレーションを開始 */
    FOC_StartCalibration();
}

void FOC_StartCalibration(void)
{
    foc_refresh_derived_params();
    __disable_irq();
    g_foc.calibrated   = 0U;
    g_foc.fault_flags  = FOC_FAULT_NONE;
    g_foc.id_ref       = 0.0f;
    g_foc.iq_ref       = 0.0f;
    g_foc.cal_counter  = 0U;
    g_foc.curr_sum_u   = 0U;
    g_foc.curr_sum_v   = 0U;
    g_foc.curr_sum_w   = 0U;
    g_foc.sin_min      = 4095.0f;
    g_foc.sin_max      = 0.0f;
    g_foc.cos_min      = 4095.0f;
    g_foc.cos_max      = 0.0f;
    g_foc.coherence_fwd = 0.0f;
    g_foc.coherence_bwd = 0.0f;
    g_foc.sweep_quarter_captured = 0U;
    g_foc.omega_e       = 0.0f;
    foc_reset_pi();
    foc_set_zero_voltage();
    g_foc.state        = FOC_STATE_CALIB_CURRENT;
    __enable_irq();
}

void FOC_SetCurrentRef(float id_ref_a, float iq_ref_a)
{
    float lim = g_foc_params.current_limit_a;
    if (lim < 0.0f) lim = 0.0f;
    /* NaN は clampf を素通りするため、ここで 0 A に落とす */
    if (!isfinite(id_ref_a)) id_ref_a = 0.0f;
    if (!isfinite(iq_ref_a)) iq_ref_a = 0.0f;
    g_foc.id_ref = clampf(id_ref_a, -lim, lim);
    g_foc.iq_ref = clampf(iq_ref_a, -lim, lim);
}

void FOC_Stop(void)
{
    __disable_irq();
    g_foc.id_ref      = 0.0f;
    g_foc.iq_ref      = 0.0f;
    g_foc.fault_flags = FOC_FAULT_NONE;
    foc_reset_pi();
    foc_set_zero_voltage();
    g_foc.state       = FOC_STATE_IDLE;
    __enable_irq();
}

void FOC_EnableCurrentControl(void)
{
    /* 原点が未確定のまま閉ループに入ると誤った位相で通電してしまうため拒否する */
    if (g_foc.fault_flags != FOC_FAULT_NONE || g_foc.calibrated == 0U) {
        return;
    }
    __disable_irq();
    foc_reset_pi();
    g_foc.angle_lost_ticks = 0U;
    g_foc.state = FOC_STATE_CURRENT_CTRL;
    __enable_irq();
}

void FOC_OutputsSafeOff(void)
{
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) == 0U) {
        return;     /* TIM1 初期化前（PWM未出力） */
    }
    TIM1->CR1 &= ~TIM_CR1_UDIS;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
    TIM1->EGR  = TIM_EGR_UG;    /* プリロードを即時反映 */
}

/* ============================================================================
 *  20 kHz FOC 割り込みハンドラ本体
 * ============================================================================ */

void FOC_ISR(void)
{
    uint32_t dwt_start = DWT->CYCCNT;

    /* ADC2 の JEOS（全3ch変換終了）フラグを確認してクリア */
    if ((ADC2->ISR & ADC_ISR_JEOS) == 0U) {
        ADC2->ISR = (ADC_ISR_JEOC | ADC_ISR_JEOS);
        return;
    }
    ADC2->ISR = (ADC_ISR_JEOC | ADC_ISR_JEOS);
    ADC1->ISR = (ADC_ISR_JEOC | ADC_ISR_JEOS);

    g_foc.isr_count++;

    /* 同時サンプリングされた ADC 生値を読み取る */
    uint16_t raw_sin = (uint16_t)(ADC1->JDR1 & 0xFFFFU);  /* PA0: sin角 */
    uint16_t raw_cos = (uint16_t)(ADC1->JDR2 & 0xFFFFU);  /* PA1: cos角 */
    uint16_t raw_iw  = (uint16_t)(ADC2->JDR1 & 0xFFFFU);  /* PA4: W相電流 */
    uint16_t raw_iv  = (uint16_t)(ADC2->JDR2 & 0xFFFFU);  /* PA5: V相電流 */
    uint16_t raw_iu  = (uint16_t)(ADC2->JDR3 & 0xFFFFU);  /* PA6: U相電流 */

    g_foc.raw_sin = raw_sin;
    g_foc.raw_cos = raw_cos;
    g_foc.raw_iu  = raw_iu;
    g_foc.raw_iv  = raw_iv;
    g_foc.raw_iw  = raw_iw;

    /* 3相電流 [A] へ換算（正方向 = モータへ流入） */
    float a_per_cnt = g_foc.curr_a_per_count;
    float iu = ((float)raw_iu - g_foc.curr_off_u) * a_per_cnt;
    float iv = ((float)raw_iv - g_foc.curr_off_v) * a_per_cnt;
    float iw = ((float)raw_iw - g_foc.curr_off_w) * a_per_cnt;

    g_foc.iu = iu;
    g_foc.iv = iv;
    g_foc.iw = iw;

    /* 瞬間過電流保護（トリップ時は即座に 50% Duty / 0 V 出力へラッチ） */
    if ((g_foc.state != FOC_STATE_CALIB_CURRENT) &&
        (g_foc.state != FOC_STATE_FAULT)) {
        float oc = g_foc_params.overcurrent_trip_a;
        if ((fabsf(iu) > oc) || (fabsf(iv) > oc) || (fabsf(iw) > oc)) {
            foc_enter_fault(FOC_FAULT_OVERCURRENT);
            return;
        }
    }

    /* 正規化・補正済みの sin(電気角), cos(電気角) を更新 */
    foc_update_elec_sincos();

    /* 3相全センサを用いた振幅不変クラーク変換（コモンモードドリフト除去）とパーク変換。
     * 停止中に最後の運転電流が表示され続けないよう、全状態で更新する */
    float i_alpha = TWO_THIRDS_F * (iu - 0.5f * iv - 0.5f * iw);
    float i_beta  = INV_SQRT3_F  * (iv - iw);
    float sin_e   = g_foc.sin_e;
    float cos_e   = g_foc.cos_e;
    float id      =  i_alpha * cos_e + i_beta * sin_e;
    float iq      = -i_alpha * sin_e + i_beta * cos_e;

    g_foc.i_alpha = i_alpha;
    g_foc.i_beta  = i_beta;
    g_foc.id      = id;
    g_foc.iq      = iq;

    /* 状態遷移マシン */
    switch (g_foc.state) {

    case FOC_STATE_IDLE:
    case FOC_STATE_FAULT:
        foc_set_zero_voltage();
        break;

    case FOC_STATE_CALIB_CURRENT: {
        /* 全相50% Duty（無通電）で電流センサのゼロ点オフセットを平均計測 */
        foc_set_zero_voltage();
        uint32_t cnt = g_foc.cal_counter++;
        if (cnt < g_foc_params.curr_cal_settle_ticks) {
            break;
        }
        g_foc.curr_sum_u += raw_iu;
        g_foc.curr_sum_v += raw_iv;
        g_foc.curr_sum_w += raw_iw;

        uint32_t samples = g_foc_params.curr_cal_samples;
        if (samples < 1U) samples = 1U;
        if ((cnt - g_foc_params.curr_cal_settle_ticks + 1U) >= samples) {
            float inv_n = 1.0f / (float)samples;
            float ou = (float)g_foc.curr_sum_u * inv_n;
            float ov = (float)g_foc.curr_sum_v * inv_n;
            float ow = (float)g_foc.curr_sum_w * inv_n;

            float off_min = g_foc_params.curr_offset_min_cnt;
            float off_max = g_foc_params.curr_offset_max_cnt;
            if (ou < off_min || ou > off_max ||
                ov < off_min || ov > off_max ||
                ow < off_min || ow > off_max) {
                foc_enter_fault(FOC_FAULT_CURR_OFFSET);
                break;
            }

            g_foc.curr_off_u = ou;
            g_foc.curr_off_v = ov;
            g_foc.curr_off_w = ow;

            /* 続いて sin/cos の最小・最大値と回転方向の計測へ遷移 */
            g_foc.cal_counter            = 0U;
            g_foc.ol_angle_rad           = 0.0f;
            g_foc.sin_min                = 4095.0f;
            g_foc.sin_max                = 0.0f;
            g_foc.cos_min                = 4095.0f;
            g_foc.cos_max                = 0.0f;
            g_foc.sweep_sin_filt         = (float)raw_sin;
            g_foc.sweep_cos_filt         = (float)raw_cos;
            g_foc.sweep_quarter_captured = 0U;
            g_foc.state                  = FOC_STATE_CALIB_ANGLE_SWEEP;
        }
        break;
    }

    case FOC_STATE_CALIB_ANGLE_SWEEP: {
        /* 低電圧オープンループでゆっくり回転させ、sin/cos の min/max と方向を取得 */
        float total_angle = TWO_PI_F * g_foc_params.sweep_elec_rev;
        g_foc.ol_angle_rad += g_foc_params.sweep_speed_rad_s * FOC_TS_SEC;

        float angle = g_foc.ol_angle_rad;
        foc_apply_dq_voltage(g_foc_params.align_voltage_v, 0.0f, sinf(angle), cosf(angle));

        /* 単発ノイズで min/max が膨らまないよう LPF をかけてから記録 */
        g_foc.sweep_sin_filt += 0.05f * ((float)raw_sin - g_foc.sweep_sin_filt);
        g_foc.sweep_cos_filt += 0.05f * ((float)raw_cos - g_foc.sweep_cos_filt);

        float cycles_per_rev = (float)s_elec_cycles_per_rev;
        /* 最初の 1/4 機械周はロータ追従待ちとしてスキップ */
        if (angle > cycles_per_rev * HALF_PI_F) {
            float fs = g_foc.sweep_sin_filt;
            float fc = g_foc.sweep_cos_filt;
            if (fs < g_foc.sin_min) g_foc.sin_min = fs;
            if (fs > g_foc.sin_max) g_foc.sin_max = fs;
            if (fc < g_foc.cos_min) g_foc.cos_min = fc;
            if (fc > g_foc.cos_max) g_foc.cos_max = fc;

            /* 90度機械角離れた2点でセンサの回転方向を判定する */
            if (g_foc.sweep_quarter_captured == 0U &&
                angle >= cycles_per_rev * PI_F) {
                g_foc.sweep_sin_1 = fs;
                g_foc.sweep_cos_1 = fc;
                g_foc.sweep_quarter_captured = 1U;
            } else if (g_foc.sweep_quarter_captured == 1U &&
                       angle >= cycles_per_rev * (PI_F + HALF_PI_F)) {
                g_foc.sweep_sin_2 = fs;
                g_foc.sweep_cos_2 = fc;
                g_foc.sweep_quarter_captured = 2U;
            }
        }

        if (angle >= total_angle) {
            float sin_amp = 0.5f * (g_foc.sin_max - g_foc.sin_min);
            float cos_amp = 0.5f * (g_foc.cos_max - g_foc.cos_min);
            float min_amp = g_foc_params.angle_min_amp_cnt;
            if (sin_amp < min_amp || cos_amp < min_amp) {
                foc_enter_fault(FOC_FAULT_ANGLE_RANGE);
                break;
            }

            g_foc.sin_mid     = 0.5f * (g_foc.sin_max + g_foc.sin_min);
            g_foc.cos_mid     = 0.5f * (g_foc.cos_max + g_foc.cos_min);
            g_foc.sin_inv_amp = 1.0f / sin_amp;
            g_foc.cos_inv_amp = 1.0f / cos_amp;

            /* 計測した中心・振幅を用いてセンサの回転方向符号を判定 */
            float a1 = atan2f((g_foc.sweep_sin_1 - g_foc.sin_mid) * g_foc.sin_inv_amp,
                              (g_foc.sweep_cos_1 - g_foc.cos_mid) * g_foc.cos_inv_amp);
            float a2 = atan2f((g_foc.sweep_sin_2 - g_foc.sin_mid) * g_foc.sin_inv_amp,
                              (g_foc.sweep_cos_2 - g_foc.cos_mid) * g_foc.cos_inv_amp);
            float d_ang = wrap_pi(a2 - a1);
            g_foc.sensor_dir = (d_ang >= 0.0f) ? 1.0f : -1.0f;

            /* 回転を止めずに、そのまま電気角原点の計測へ遷移 */
            g_foc.cal_counter    = 0U;
            g_foc.cal_phase      = 0U;
            g_foc.cal_travel_rad = 0.0f;
            g_foc.offset_sum_sin = 0.0f;
            g_foc.offset_sum_cos = 0.0f;
            g_foc.ol_angle_rad   = wrap_pi(angle);
            g_foc.state          = FOC_STATE_CALIB_OFFSET;
        }
        break;
    }

    case FOC_STATE_CALIB_OFFSET: {
        /* 電気角原点の計測: 正転1機械周 -> 折り返し -> 逆転1機械周 と回しながら、
         * 「センサ電気角 - 指令電気角」を平均する。
         *  - 摩擦によるロータの遅れは正転と逆転で符号が逆になり、平均で打ち消される
         *  - 極対数倍に拡大されるセンサの歪みも、1機械周の平均で打ち消される
         * （1点に引き込む方式は、直前の角度が180度ずれているとトルクが出ず失敗する） */
        uint8_t phase  = g_foc.cal_phase;       /* 0: 正転計測, 1: 折り返し, 2: 逆転計測 */
        float   d_ang  = g_foc_params.sweep_speed_rad_s * FOC_TS_SEC;
        float   ol     = wrap_pi(g_foc.ol_angle_rad + ((phase == 0U) ? d_ang : -d_ang));
        float   sin_ol = sinf(ol);
        float   cos_ol = cosf(ol);

        g_foc.ol_angle_rad    = ol;
        g_foc.cal_travel_rad += d_ang;
        foc_apply_dq_voltage(g_foc_params.align_voltage_v, 0.0f, sin_ol, cos_ol);

        if (phase == 1U) {
            if (g_foc.cal_travel_rad >= TWO_PI_F * g_foc_params.offset_turn_elec_rev) {
                g_foc.cal_phase      = 2U;
                g_foc.cal_travel_rad = 0.0f;
            }
            break;
        }

        g_foc.offset_sum_sin += g_foc.sin_s * cos_ol - g_foc.cos_s * sin_ol;
        g_foc.offset_sum_cos += g_foc.cos_s * cos_ol + g_foc.sin_s * sin_ol;
        g_foc.cal_counter++;
        if (g_foc.cal_travel_rad < TWO_PI_F * (float)s_elec_cycles_per_rev) {
            break;
        }

        /* 1機械周ぶん終了: 平均ベクトルの長さ（一致度）は、センサ角が指令に正しく
         * 追従していれば 1 に近く、極対数の設定違いや脱調があると 0 に近づく */
        float sum_s = g_foc.offset_sum_sin;
        float sum_c = g_foc.offset_sum_cos;
        float mag   = sqrtf(sum_s * sum_s + sum_c * sum_c);
        float coh   = mag / (float)g_foc.cal_counter;
        if (phase == 0U) {
            g_foc.coherence_fwd = coh;
        } else {
            g_foc.coherence_bwd = coh;
        }
        if (mag < 1.0f || coh < g_foc_params.angle_min_coherence) {
            foc_enter_fault(FOC_FAULT_ANGLE_MISMATCH);
            break;
        }
        sum_s /= mag;
        sum_c /= mag;

        if (phase == 0U) {
            g_foc.offset_fwd_sin = sum_s;
            g_foc.offset_fwd_cos = sum_c;
            g_foc.offset_sum_sin = 0.0f;
            g_foc.offset_sum_cos = 0.0f;
            g_foc.cal_counter    = 0U;
            g_foc.cal_travel_rad = 0.0f;
            g_foc.cal_phase      = 1U;
            break;
        }

        /* 正転・逆転の単位ベクトルを合成。長さは 2cos(片側の遅れ角) で、
         * 1 未満（遅れ60度超）は摩擦に負けて追従できていないとみなす */
        g_foc.offset_bwd_sin = sum_s;
        g_foc.offset_bwd_cos = sum_c;
        sum_s += g_foc.offset_fwd_sin;
        sum_c += g_foc.offset_fwd_cos;
        if (sum_s * sum_s + sum_c * sum_c < 1.0f) {
            foc_enter_fault(FOC_FAULT_ANGLE_MISMATCH);
            break;
        }

        float off = atan2f(sum_s, sum_c);
        g_foc.theta_offset = off;
        g_foc.sin_offset   = sinf(off);
        g_foc.cos_offset   = cosf(off);
        /* 原点が飛んだぶんを速度と誤認しないよう、前回値も新しい原点で作り直す */
        g_foc.prev_sin_e   = g_foc.sin_s * g_foc.cos_offset - g_foc.cos_s * g_foc.sin_offset;
        g_foc.prev_cos_e   = g_foc.cos_s * g_foc.cos_offset + g_foc.sin_s * g_foc.sin_offset;
        g_foc.omega_e      = 0.0f;

        foc_reset_pi();
        foc_set_zero_voltage();
        g_foc.id_ref           = 0.0f;
        g_foc.iq_ref           = 0.0f;
        g_foc.angle_lost_ticks = 0U;
        g_foc.calibrated       = 1U;
        g_foc.state = g_foc_params.auto_start_ctrl ? FOC_STATE_CURRENT_CTRL : FOC_STATE_IDLE;
        break;
    }

    case FOC_STATE_CURRENT_CTRL: {
        /* 角度センサの断線・短絡検出（誤った角度での通電を続けない） */
        float norm_sq = g_foc.angle_norm_sq;
        if (norm_sq < ANGLE_NORM_SQ_MIN || norm_sq > ANGLE_NORM_SQ_MAX) {
            if (++g_foc.angle_lost_ticks >= ANGLE_LOST_TICKS) {
                foc_enter_fault(FOC_FAULT_ANGLE_LOST);
                break;
            }
        } else {
            g_foc.angle_lost_ticks = 0U;
        }

        /* PI電流制御（円形電圧飽和時のアンチワインドアップ付き） */
        float err_d = g_foc.id_ref - id;
        float err_q = g_foc.iq_ref - iq;

        float kp    = g_foc_params.kp;
        float ki_ts = g_foc_params.ki * FOC_TS_SEC;
        float v_max = g_foc.v_max;

        float int_d_next = g_foc.int_d + ki_ts * err_d;
        float int_q_next = g_foc.int_q + ki_ts * err_q;

        float vd_unsat = kp * err_d + int_d_next;
        float vq_unsat = kp * err_q + int_q_next;

        float v_mag_sq = vd_unsat * vd_unsat + vq_unsat * vq_unsat;
        float vd = vd_unsat;
        float vq = vq_unsat;

        if (v_mag_sq > v_max * v_max) {
            /* 電圧ベクトルを v_max に制限し、削った電圧を積分器へ戻す（逆算方式）。
             * 飽和中に積分を止めるだけだと、積分値が v_max の外に残ったまま固まり、
             * 指令と逆向きの電流が流れ続けることがある */
            float inv_mag = v_max / sqrtf(v_mag_sq);
            vd = vd_unsat * inv_mag;
            vq = vq_unsat * inv_mag;
            float k_aw = (kp > 1e-6f) ? clampf(ki_ts / kp, 0.0f, 1.0f) : 1.0f;
            int_d_next += k_aw * (vd - vd_unsat);
            int_q_next += k_aw * (vq - vq_unsat);
        }
        g_foc.int_d = int_d_next;
        g_foc.int_q = int_q_next;

        /* 逆パーク変換はPWM反映遅れ・センサ遅れを補償するため角度を ωe*τ だけ進める */
        float d_ang = clampf(g_foc.omega_e * g_foc_params.angle_delay_comp_s, -1.2f, 1.2f);
        float d2    = d_ang * d_ang;
        /* 高速テイラー近似（±1.2 rad 以内で誤差 0.3度以下） */
        float sd    = d_ang * (1.0f - d2 * (0.16666667f - d2 * 0.00833333f));
        float cd    = 1.0f - d2 * (0.5f - d2 * 0.04166667f);
        float sin_v = sin_e * cd + cos_e * sd;
        float cos_v = cos_e * cd - sin_e * sd;

        /* 逆パーク変換＋SVPWM出力 */
        foc_apply_dq_voltage(vd, vq, sin_v, cos_v);

        /* アップカウント中 = 谷(CNT=0)の更新に間に合わず、反映が半周期遅れている */
        if ((TIM1->CR1 & TIM_CR1_DIR) == 0U) {
            g_foc.pwm_late_count++;
        }
        break;
    }

    default:
        foc_set_zero_voltage();
        break;
    }

    uint32_t elapsed = DWT->CYCCNT - dwt_start;
    g_foc.isr_cycles = elapsed;
    if (elapsed > g_foc.isr_cycles_max) {
        g_foc.isr_cycles_max = elapsed;
    }
}

/* ============================================================================
 *  バックグラウンド処理: 運転・停止コマンド受信 と 状態ログ出力（USART2）
 * ============================================================================ */

/* USART2 受信割り込み本体: リングバッファへ格納するだけ。
 * snprintf やログ送信の最中でも取りこぼさないよう割り込みで受ける
 * （38400 bps では 260 us 以内に読まないと次の文字に上書きされる） */
void FOC_UART_ISR(void)
{
    uint32_t isr = USART2->ISR;
    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U) {
        USART2->ICR = (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF);
        s_ring_error = 1U;
    }
    if ((isr & USART_ISR_RXNE) != 0U) {
        uint8_t  ch   = (uint8_t)(USART2->RDR & 0xFFU);
        uint32_t head = s_ring_head;
        uint32_t next = (head + 1U) & (UART_RING_SIZE - 1U);
        if (next == s_ring_tail) {
            s_ring_error = 1U;      /* バッファ満杯: この文字は失われる */
        } else {
            s_ring[head] = ch;
            s_ring_head  = next;
        }
    }
}

/* リングバッファから1行ぶんを組み立てる（次の行はリングに残しておく） */
static void uart_assemble_line(void)
{
    if (s_ring_error != 0U) {
        s_ring_error  = 0U;
        s_rx_line_bad = 1U;
        s_rx_last_ms  = HAL_GetTick();
    }
    while (s_rx_line_ready == 0U && s_ring_tail != s_ring_head) {
        uint32_t tail = s_ring_tail;
        char ch = (char)s_ring[tail];
        s_ring_tail  = (tail + 1U) & (UART_RING_SIZE - 1U);
        s_rx_last_ms = HAL_GetTick();

        if (ch == '\r' || ch == '\n') {
            if (s_rx_len > 0U || s_rx_line_bad != 0U) {
                s_rx_line_ready = 1U;
            }
        } else if (s_rx_len < (UART_RX_BUF_SIZE - 1U)) {
            s_rx_buf[s_rx_len++] = ch;
        } else {
            s_rx_line_bad = 1U;     /* 長すぎる行を途中で切って実行しない */
        }
    }
}

static void uart_print(const char *msg)
{
    uint32_t start_ms = HAL_GetTick();
    while (*msg != '\0') {
        while ((USART2->ISR & USART_ISR_TXE) == 0U) {
            if ((HAL_GetTick() - start_ms) > 100U) {
                return;
            }
        }
        USART2->TDR = (uint8_t)(*msg++);
    }
}

static const char *state_name(foc_state_t st)
{
    switch (st) {
    case FOC_STATE_IDLE:              return "IDLE";
    case FOC_STATE_CALIB_CURRENT:     return "CAL_CURR";
    case FOC_STATE_CALIB_ANGLE_SWEEP: return "CAL_SWEEP";
    case FOC_STATE_CALIB_OFFSET:      return "CAL_OFFSET";
    case FOC_STATE_CURRENT_CTRL:      return "RUN";
    case FOC_STATE_FAULT:             return "FAULT";
    default:                          return "?";
    }
}

/* 運転コマンドを受け付けられない理由を返す */
static void print_ng_state(void)
{
    char out[64];
    snprintf(out, sizeof(out), "NG state=%s cal=%u\r\n",
             state_name(g_foc.state), (unsigned int)g_foc.calibrated);
    uart_print(out);
}

/**
  * @brief  最小限の運転・停止コマンドを処理する
  *           i <A> : 指定電流[A]で回す（例: "i 2", "i -2", "i 0"）
  *           s     : 止める（IDLE・全相50% Duty）。異常ラッチも解除する
  *           c     : 再キャリブレーション（IDLE / FAULT のときのみ）
  *           r     : CANの指令に戻す
  *         i と s を受け付けた後は、r を送るまでCANの指令では動かない
  */
static void process_cli_line(char *line)
{
    char out[64];

    switch (line[0]) {
    case 'i':
    case 'I': {
        char *end = NULL;
        float iq = strtof(&line[1], &end);
        bool  ok = (end != &line[1]) && isfinite(iq);
        while (*end == ' ' || *end == '\t') {
            end++;
        }
        if (!ok || *end != '\0') {
            uart_print("NG: i <A>\r\n");
            break;
        }
        /* 先にUARTへ切り替え、CAN受信割り込みに指令を上書きされないようにする */
        foc_cmd_src_t prev_source = g_foc.cmd_source;
        g_foc.cmd_source = FOC_CMD_SRC_UART;
        if (g_foc.state == FOC_STATE_IDLE) {
            FOC_EnableCurrentControl();
        }
        if (g_foc.state != FOC_STATE_CURRENT_CTRL) {
            g_foc.cmd_source = prev_source;
            print_ng_state();
            break;
        }
        FOC_SetCurrentRef(0.0f, iq);
        snprintf(out, sizeof(out), "OK Iq_ref=%ldmA\r\n", (long)(g_foc.iq_ref * 1000.0f));
        uart_print(out);
        break;
    }
    case 's':
    case 'S':
        g_foc.cmd_source = FOC_CMD_SRC_UART;
        FOC_Stop();
        uart_print("OK STOP (r: CAN)\r\n");
        break;

    case 'r':
    case 'R':
        /* 次のCAN指令が届くまでは 0 A。異常中は先に s で解除が必要 */
        FOC_SetCurrentRef(0.0f, 0.0f);
        if (g_foc.state == FOC_STATE_IDLE) {
            FOC_EnableCurrentControl();
        }
        if (g_foc.state != FOC_STATE_CURRENT_CTRL) {
            print_ng_state();
            break;
        }
        g_can_c610.id_conflict = 0U;
        g_foc.cmd_source = FOC_CMD_SRC_CAN;
        uart_print("OK CAN\r\n");
        break;

    case 'c':
    case 'C':
        if (g_foc.state != FOC_STATE_IDLE && g_foc.state != FOC_STATE_FAULT) {
            print_ng_state();
            break;
        }
        FOC_StartCalibration();
        uart_print("OK CAL\r\n");
        break;

    default:
        uart_print("Cmd: i <A> | s | c | r\r\n");
        break;
    }
}

void FOC_BackgroundTask(void)
{
    /* Live Expressions 等で g_foc_params を変更した場合も反映させる */
    foc_refresh_derived_params();

    /* 受信済みの文字から1行を組み立てる */
    uart_assemble_line();

    /* 改行受信時、または改行なし送信の無通信タイムアウトでコマンドを実行 */
    uint32_t now = HAL_GetTick();
    if (s_rx_line_ready != 0U ||
        ((s_rx_len > 0U || s_rx_line_bad != 0U) && (now - s_rx_last_ms) >= UART_CMD_TIMEOUT_MS)) {
        bool bad = (s_rx_line_bad != 0U);
        s_rx_buf[s_rx_len] = '\0';
        s_rx_line_ready = 0U;
        s_rx_line_bad = 0U;
        s_rx_len = 0U;
        if (bad) {
            /* 文字が欠けた行は実行しない（"i 0.5" が "i 05" = 5 A に化けるのを防ぐ） */
            uart_print("NG RX error\r\n");
        } else {
            process_cli_line(s_rx_buf);
        }
    }

    /* 表示用の電気角をバックグラウンドで計算（ISR負荷を抑える） */
    g_foc.theta_e = atan2f(g_foc.sin_e, g_foc.cos_e);

    /* キャリブレーション完了直後に結果を1行だけ表示 */
    static uint8_t s_prev_calibrated = 0U;
    uint8_t calibrated = g_foc.calibrated;
    if (calibrated != 0U && s_prev_calibrated == 0U) {
        /* lag: 摩擦によるロータの遅れ（正転と逆転の原点差の半分）[電気角度] */
        float lag = 0.5f * atan2f(g_foc.offset_bwd_sin * g_foc.offset_fwd_cos
                                  - g_foc.offset_bwd_cos * g_foc.offset_fwd_sin,
                                  g_foc.offset_bwd_cos * g_foc.offset_fwd_cos
                                  + g_foc.offset_bwd_sin * g_foc.offset_fwd_sin);
        char cmsg[160];
        snprintf(cmsg, sizeof(cmsg),
                 "CAL OK off=%u/%u/%u sin=%u..%u cos=%u..%u dir=%+d off_deg=%d lag=%d coh=%u/%u%%\r\n",
                 (unsigned int)g_foc.curr_off_u,
                 (unsigned int)g_foc.curr_off_v,
                 (unsigned int)g_foc.curr_off_w,
                 (unsigned int)g_foc.sin_min,
                 (unsigned int)g_foc.sin_max,
                 (unsigned int)g_foc.cos_min,
                 (unsigned int)g_foc.cos_max,
                 (int)g_foc.sensor_dir,
                 (int)(g_foc.theta_offset * (180.0f / PI_F)),
                 (int)(lag * (180.0f / PI_F)),
                 (unsigned int)(g_foc.coherence_fwd * 100.0f),
                 (unsigned int)(g_foc.coherence_bwd * 100.0f));
        uart_print(cmsg);
    }
    s_prev_calibrated = calibrated;

    /* 定期テレメトリ出力（telemetry_period_ms == 0 なら停止） */
    uint32_t period_ms = g_foc_params.telemetry_period_ms;
    if (period_ms > 0U && (now - s_last_telemetry_ms) >= period_ms) {
        s_last_telemetry_ms = now;
        char msg[200];
        if (g_foc.state == FOC_STATE_FAULT) {
            /* 異常中は流れて見逃さないよう、毎回スナップショットを表示する */
            snprintf(msg, sizeof(msg),
                     "[FAULT f=%lu prev=%s] I=%ld/%ld/%ldmA raw=%u/%u/%u off=%u/%u/%u sin=%u..%u cos=%u..%u coh=%u/%u%%\r\n",
                     (unsigned long)g_foc.fault_flags,
                     state_name(g_foc.fault_prev_state),
                     (long)(g_foc.fault_iu * 1000.0f),
                     (long)(g_foc.fault_iv * 1000.0f),
                     (long)(g_foc.fault_iw * 1000.0f),
                     (unsigned int)g_foc.fault_raw_iu,
                     (unsigned int)g_foc.fault_raw_iv,
                     (unsigned int)g_foc.fault_raw_iw,
                     (unsigned int)g_foc.curr_off_u,
                     (unsigned int)g_foc.curr_off_v,
                     (unsigned int)g_foc.curr_off_w,
                     (unsigned int)g_foc.sin_min,
                     (unsigned int)g_foc.sin_max,
                     (unsigned int)g_foc.cos_min,
                     (unsigned int)g_foc.cos_max,
                     (unsigned int)(g_foc.coherence_fwd * 100.0f),
                     (unsigned int)(g_foc.coherence_bwd * 100.0f));
        } else {
            static uint32_t s_prev_isr_cnt = 0U;
            static uint32_t s_prev_tick_ms = 0U;
            uint32_t dt_ms = now - s_prev_tick_ms;
            uint32_t isr_hz = (dt_ms > 0U) ? ((g_foc.isr_count - s_prev_isr_cnt) * 1000U / dt_ms) : 0U;
            static uint32_t s_prev_can_rx = 0U;
            static uint32_t s_prev_can_tx = 0U;
            uint32_t can_rx = g_can_c610.rx_count;
            uint32_t can_tx = g_can_c610.tx_count;
            uint32_t can_rx_hz = (dt_ms > 0U) ? ((can_rx - s_prev_can_rx) * 1000U / dt_ms) : 0U;
            uint32_t can_tx_hz = (dt_ms > 0U) ? ((can_tx - s_prev_can_tx) * 1000U / dt_ms) : 0U;
            s_prev_can_rx = can_rx;
            s_prev_can_tx = can_tx;
            s_prev_isr_cnt = g_foc.isr_count;
            s_prev_tick_ms = now;
            uint32_t isr_us = g_foc.isr_cycles / 60U;

            int deg = (int)(g_foc.theta_e * (180.0f / PI_F));
            snprintf(msg, sizeof(msg),
                     "[%s] Iq=%ld/%ld Id=%ld/%ld Vq=%ld Vd=%ld w=%ld ang=%d us=%lu hz=%lu late=%lu src=%s can=%s rx=%lu tx=%lu\r\n",
                     state_name(g_foc.state),
                     (long)(g_foc.iq * 1000.0f), (long)(g_foc.iq_ref * 1000.0f),
                     (long)(g_foc.id * 1000.0f), (long)(g_foc.id_ref * 1000.0f),
                     (long)(g_foc.vq * 1000.0f),
                     (long)(g_foc.vd * 1000.0f),
                     (long)g_foc.omega_e,
                     deg,
                     (unsigned long)isr_us,
                     (unsigned long)isr_hz,
                     (unsigned long)g_foc.pwm_late_count,
                     (g_foc.cmd_source == FOC_CMD_SRC_CAN) ? "CAN" : "UART",
                     CAN_C610_StatusName(),
                     (unsigned long)can_rx_hz,
                     (unsigned long)can_tx_hz);
        }
        uart_print(msg);
    }
}
