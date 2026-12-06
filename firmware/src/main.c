/* main.c — Rebobinadeira de filme, RP2040 + FreeRTOS (Pico SDK) */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "pid.h"
#include "malhas.h"
#include "oled.h"

/* ---- Pinagem (igual à PCB) ---- */
#define PINO_DIR     0
#define PINO_STEP    1
#define PINO_EN      6      /* ativo em nível baixo */
#define PINO_SERVO   13
#define PINO_ESTOP   15     /* NF para GND, pull-up: 1 = PARADA */
#define PINO_ENC_A   18
#define PINO_B2      20
#define PINO_B3      21
#define PINO_B1      22
#define PINO_ADC     26     /* ADC0 */

/* ---- Calibração (valores obtidos na bancada) ---- */
#define ADC_BAIXO        1704.0f
#define ADC_MEIO         2226.0f
#define ADC_ALTO         3143.0f
#define PULSO_CONTATO_US 1500
#define PULSO_SOLTO_US   1440
#define FAIXA_FREIO_US   45.0f

/* ---- Parâmetros de controle ---- */
#define TC_MS            20        /* período da malha                      */
#define KP_FREIO         0.50f
#define KI_FREIO         0.40f
#define KD_FREIO         0.10f
#define TAU_D_FREIO      0.02f
#define B_REF            0.656f    /* b_eq com rolo de entrada Ø150          */
#define B_PARADO         0.6f
#define KP_VEL           0.5f
#define KI_VEL           2.0f
#define V_PRETENSAO      10.0f     /* mm/s */
#define V_MIN            10.0f     /* mm/s */
#define TELEMETRIA_MS    100

/* ---- Estados ---- */
typedef enum { PRONTO, PRE_TENSAO, RODANDO, PARANDO, CONCLUIDO, ALARME, EMERGENCIA } estado_t;
static const char *NOME_ESTADO[] = { "PRONTO", "PRE-TENSAO", "RODANDO", "PARANDO",
                                     "CONCLUIDO", "ALARME", "EMERGENCIA" };

typedef enum { EV_B1_CURTO, EV_B1_LONGO, EV_B2, EV_B3 } evento_t;

/* Retrato do sistema para tela e telemetria (protegido por mutex) */
typedef struct {
    estado_t estado;
    const char *alarme;
    float p, b, v_enc, v_alvo, f, L_mm, alvo_mm, v_usuario, d_est, escala, adc, sp;
} retrato_t;

static retrato_t         g_ret;
static SemaphoreHandle_t g_mutex;
static QueueHandle_t     g_fila_ev;
static volatile bool     g_emergencia = false;
static volatile bool     g_modo_cal = false;     /* B3 apertado ao ligar */
/* Calibração em RAM: começa nos #define e pode ser trocada pelo modo calibração */
static freio_t g_freio = { PULSO_CONTATO_US, PULSO_SOLTO_US, FAIXA_FREIO_US };
static float   g_adc_baixo = ADC_BAIXO, g_adc_meio = ADC_MEIO, g_adc_alto = ADC_ALTO;
/* Controladores e ajustes que os comandos da serial podem mudar em tempo real */
static freio_ctrl_t freio;
static vel_ctrl_t   vel;
static volatile float    g_v_usuario = 100.0f;   /* mm/s */
static volatile float    g_alvo_mm   = 10000.0f; /* mm   */
static volatile uint32_t g_tel_ms    = TELEMETRIA_MS;
static volatile float    g_degrau    = 0.0f;     /* ensaio: amplitude do degrau de setpoint */
static volatile float    g_b_manual  = -1.0f;    /* ensaio: freio manual (<0 = automático) */
static volatile float    g_t_pre     = 30.0f; 
static volatile int      g_campo     = 0;        /* campo editado por B2/B3: 0 = velocidade, 1 = alvo */
/* Textos que a calibração mostra no display */
static const char *volatile g_cal_l1 = "", *volatile g_cal_l2 = "", *volatile g_cal_l3 = "", *volatile g_cal_erro = "";
static volatile int      g_cal_val   = 0;        /* valor mostrado: ADC ou pulso */
static volatile bool     g_cal_pulso = false;    /* true = g_cal_val é pulso do servo */
static volatile bool     g_pausa_tela = false;   /* comando i2c usa o barramento */
static char g_i2c_achados[48] = "ainda nao verificado";   /* resultado da busca no I2C */
static volatile float    g_motor_teste = 0.0f;   /* teste: passos/s forçados em PRONTO (0 = desligado) */
static volatile int      g_servo_teste = 0;      /* teste: pulso do servo forçado em us (0 = desligado) */
static volatile bool     g_pot_novo = false;     /* calibração do pot mudou por comando */

/* ---- Encoder (IRQ) ---- */
#define ENC_BUF 8
static volatile uint32_t enc_t[ENC_BUF];
static volatile uint32_t enc_n = 0;          /* total de pulsos válidos */

static void isr_gpio(uint gpio, uint32_t eventos)
{
    if (gpio != PINO_ENC_A || !(eventos & GPIO_IRQ_EDGE_RISE)) return;
    const uint32_t agora = time_us_32();
    if (enc_n > 0 && (agora - enc_t[(enc_n - 1) % ENC_BUF]) < 500u)
        return;                               /* < 500 us = ruído */
    enc_t[enc_n % ENC_BUF] = agora;
    enc_n++;
}

/* Copia os carimbos em ordem cronológica. Devolve quantos. */
static int enc_retrato(uint32_t *dst, uint32_t *total)
{
    uint32_t s = save_and_disable_interrupts();
    const uint32_t n = enc_n;
    const int k = (n < ENC_BUF) ? (int)n : ENC_BUF;
    for (int i = 0; i < k; i++)
        dst[i] = enc_t[(n - k + i) % ENC_BUF];
    restore_interrupts(s);
    *total = n;
    return k;
}

/* ---- Motor de passo (PWM + contagem exata) ---- */
static uint     step_slice;
static volatile uint32_t passos = 0;
static volatile bool     step_ativo = false;
static float    step_f_atual = 0.0f;

static void isr_pwm_wrap(void)
{
    /* Cada wrap do PWM = um pulso de STEP: conta passos em hardware/IRQ */
    if (pwm_get_irq_status_mask() & (1u << step_slice)) {
        pwm_clear_irq(step_slice);
        if (step_ativo) passos++;
    }
}

static void step_init(void)
{
    gpio_init(PINO_DIR);  gpio_set_dir(PINO_DIR, GPIO_OUT);  gpio_put(PINO_DIR, 0);
    gpio_init(PINO_EN);   gpio_set_dir(PINO_EN, GPIO_OUT);   gpio_put(PINO_EN, 1); /* desabilitado */
    gpio_set_function(PINO_STEP, GPIO_FUNC_PWM);
    step_slice = pwm_gpio_to_slice_num(PINO_STEP);
    pwm_set_chan_level(step_slice, pwm_gpio_to_channel(PINO_STEP), 0);
    pwm_clear_irq(step_slice);
    pwm_set_irq_enabled(step_slice, true);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, isr_pwm_wrap);
    irq_set_enabled(PWM_IRQ_WRAP, true);
    pwm_set_enabled(step_slice, true);
}

/* f em passos/s. f_pwm = f_clk / (div * (wrap+1)); div em passos de 1/16, até 255,94 */
static void step_freq(float f)
{
    const uint ch = pwm_gpio_to_channel(PINO_STEP);
    if (f < 8.0f) {                         /* abaixo de ~7,5 Hz o PWM não alcança */
        if (step_ativo) { pwm_set_chan_level(step_slice, ch, 0); step_ativo = false; }
        step_f_atual = 0.0f;
        return;
    }
    if (step_ativo && fabsf(f - step_f_atual) <= 0.005f * step_f_atual)
        return;                             /* só reprograma se mudou > 0,5 % */

    const float clk = (float)clock_get_hz(clk_sys);
    float div = clk / (f * 65536.0f);
    div = ceilf(div * 16.0f) / 16.0f;
    if (div < 1.0f) div = 1.0f;
    if (div > 255.9375f) div = 255.9375f;
    uint32_t wrap = (uint32_t)(clk / (div * f)) - 1u;
    if (wrap > 65535u) wrap = 65535u;

    pwm_set_clkdiv(step_slice, div);
    pwm_set_wrap(step_slice, (uint16_t)wrap);
    pwm_set_chan_level(step_slice, ch, (uint16_t)((wrap + 1u) / 2u));  /* 50 % */
    step_ativo = true;
    step_f_atual = f;
}

static float step_voltas(void) { return (float)passos / PASSOS_POR_VOLTA; }
static void  step_habilita(bool on) { gpio_put(PINO_EN, on ? 0 : 1); }

/* ---- Servo (50 Hz, 1 tick = 1 us) ---- */
static uint servo_slice;
static int  servo_ultimo = -1;

static void servo_init(void)
{
    gpio_set_function(PINO_SERVO, GPIO_FUNC_PWM);
    servo_slice = pwm_gpio_to_slice_num(PINO_SERVO);
    pwm_set_clkdiv(servo_slice, (float)clock_get_hz(clk_sys) / 1e6f);
    pwm_set_wrap(servo_slice, 19999);                 /* 20 ms */
    pwm_set_enabled(servo_slice, true);
}

static void servo_pulso(int us)
{
    if (us == servo_ultimo) return;                   /* só reescreve se mudou */
    pwm_set_gpio_level(PINO_SERVO, (uint16_t)us);
    servo_ultimo = us;
}

/* ---- ADC ---- */
static float adc_media16(void)
{
    uint32_t s = 0;
    for (int i = 0; i < 16; i++) s += adc_read();
    return (float)s / 16.0f;
}

/* ---- Utilidades ---- */
static void publica(const retrato_t *r)
{
    if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        g_ret = *r;
        xSemaphoreGive(g_mutex);
    }
}

/* ---- Tarefa de segurança ---- */
static void tarefa_seguranca(void *arg)
{
    (void)arg;
    TickType_t ult = xTaskGetTickCount();
    for (;;) {
        if (gpio_get(PINO_ESTOP)) {                    /* NF aberto ou fio rompido */
            g_emergencia = true;
            step_freq(0.0f);
            step_habilita(false);                       /* A4988 desabilitado */
            servo_pulso(freio_pulso_us(&g_freio, 1.0f)); /* freio no máximo  */
        }
        xTaskDelayUntil(&ult, pdMS_TO_TICKS(10));
    }
}

/* ---- Calibração guiada (B3 ao ligar) ---- */
static bool espera_b1(void)
{
    evento_t ev;
    while (xQueueReceive(g_fila_ev, &ev, 0) == pdTRUE)
        if (ev == EV_B1_CURTO) return true;
    return false;
}

static float media_adc_meio_segundo(void)
{
    float s = 0.0f;
    for (int i = 0; i < 25; i++) { s += adc_media16(); vTaskDelay(pdMS_TO_TICKS(20)); }
    return s / 25.0f;
}

static void calibracao(void)
{
    const char *passo[3] = { "BAIXO (batente de baixo)", "CIMA (batente de cima)",
                             "MEIO (use o gabarito)" };
    float v[3] = {0};
    vTaskDelay(pdMS_TO_TICKS(1500));            /* tempo para abrir o monitor serial */
    xQueueReset(g_fila_ev);                      /* descarta apertos de botão antigos */
    printf("\n=== CALIBRACAO ===\n");

    static const char *marca[3] = { "na marca BAIXO (-18 gr)", "na marca CIMA (+18 gr)", "na marca MEIO (0 gr)" };
    g_cal_pulso = false; g_cal_erro = "";
    for (int k = 0; k < 3; ) {
        printf("Leve o braco ao %s e aperte B1.\n", passo[k]);
        g_cal_l1 = "Segure o braco"; g_cal_l2 = marca[k]; g_cal_l3 = "e aperte B1";
        int n = 0;
        while (!espera_b1()) {
            const float a = adc_media16();
            g_cal_val = (int)a;
            if (++n % 10 == 0) printf("  ADC = %.0f\n", a);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        g_cal_erro = "";
        v[k] = media_adc_meio_segundo();
        printf("  -> %.0f\n", v[k]);
        if (k == 1 && fabsf(v[1] - v[0]) <= 200.0f) {
            printf("ERRO: |cima - baixo| = %.0f (precisa > 200). Recomecando.\n", fabsf(v[1] - v[0]));
            g_cal_erro = "ERRO: curso pequeno";
            k = 0; continue;
        }
        if (k == 2) {
            const float lo = fminf(v[0], v[1]), hi = fmaxf(v[0], v[1]);
            if (v[2] < lo + 60.0f || v[2] > hi - 60.0f) {
                printf("ERRO: meio fora da faixa (precisa estar a > 60 de cada batente). Repita.\n");
                g_cal_erro = "ERRO: meio fora";
                continue;
            }
        }
        k++;
    }

    int pulso = 1500, contato = 0;
    for (int etapa = 0; etapa < 2; ) {
        printf(etapa == 0 ? "B3 aproxima a sapata, B2 afasta (10 us por toque; segure para repetir). Aperte B1 quando ENCOSTAR.\n"
                          : "Afaste a sapata ~3 mm com B2 e aperte B1 (posicao SOLTO).\n");
        printf("  pulso = %d us\n", pulso);
        g_cal_pulso = true;
        g_cal_l1 = "B3 aproxima  B2 afasta";
        g_cal_l2 = (etapa == 0) ? "B1 quando a sapata" : "Afaste a sapata ~3 mm";
        g_cal_l3 = (etapa == 0) ? "ENCOSTAR no tambor" : "e aperte B1";
        g_cal_val = pulso;
        servo_pulso(pulso);
        bool ok = false;
        int aviso = 0;
        while (!ok) {
            evento_t ev;
            /* com a emergência aberta, a tarefa de segurança trava o servo no freio máximo */
            if (gpio_get(PINO_ESTOP)) {
                g_cal_erro = "EMERGENCIA ABERTA!";
                if (++aviso % 50 == 1)
                    printf("ATENCAO: botao de emergencia aberto (GP15=1). O servo fica travado ate fechar o botao.\n");
            } else if (aviso) { g_cal_erro = ""; aviso = 0; servo_pulso(pulso); }
            if (xQueueReceive(g_fila_ev, &ev, pdMS_TO_TICKS(20)) == pdTRUE) {
                /* B3 aumenta o pulso (aproxima a sapata do tambor), B2 diminui (afasta) */
                if (ev == EV_B2 && pulso > 900)  pulso -= 10;
                if (ev == EV_B3 && pulso < 2100) pulso += 10;
                if (ev == EV_B2 || ev == EV_B3) { servo_pulso(pulso); g_cal_val = pulso; printf("  pulso = %d us\n", pulso); }
                if (ev == EV_B1_CURTO) ok = true;
            }
        }
        if (etapa == 0) { contato = pulso; etapa++; }
        else if (abs(contato - pulso) < 15) {
            printf("ERRO: |contato - solto| = %d (precisa >= 15). Repita.\n", abs(contato - pulso));
            g_cal_erro = "ERRO: afaste mais";
        } else {
            g_freio.pulso_contato_us = contato;
            g_freio.pulso_solto_us = pulso;
            etapa++;
        }
    }
    g_adc_baixo = v[0]; g_adc_alto = v[1]; g_adc_meio = v[2];

    printf("\nCalibrado! Copie estas linhas para o topo do main.c e recompile:\n");
    printf("#define ADC_BAIXO        %.1ff\n", g_adc_baixo);
    printf("#define ADC_MEIO         %.1ff\n", g_adc_meio);
    printf("#define ADC_ALTO         %.1ff\n", g_adc_alto);
    printf("#define PULSO_CONTATO_US %d\n", g_freio.pulso_contato_us);
    printf("#define PULSO_SOLTO_US   %d\n\n", g_freio.pulso_solto_us);
    g_modo_cal = false;                          /* libera a telemetria */
}

/* Mensagem de ajuda impressa a cada mudança de estado */
static void explica_estado(estado_t e, const char *alarme)
{
    switch (e) {
    case PRONTO:     printf("# PRONTO: B1 curto inicia. B2/B3 mudam a velocidade. Digite ? para ver parametros\n"); break;
    case PRE_TENSAO: printf("# PRE-TENSAO: motor devagar, freio apertando ate o braco chegar ao meio (p >= 0)\n"); break;
    case RODANDO:    printf("# RODANDO: B1 curto para com rampa\n"); break;
    case PARANDO:    printf("# PARANDO: desacelerando\n"); break;
    case CONCLUIDO:  printf("# CONCLUIDO: B1 curto volta a PRONTO\n"); break;
    case ALARME:
        if (!strcmp(alarme, "SEM TENSAO"))
            printf("# Causa: na pre-tensao o braco nao chegou ao meio (p >= 0) a tempo. Calibrado (cal)? Filme passado?\n"
                   "#        Motor enrolando no sentido certo? Sapata alcanca o tambor (b subiu ate 1)? Tempo: tpre X\n");
        else if (!strcmp(alarme, "TENSAO ALTA"))
            printf("# Causa: braco no alto (p >= 0,95). Freio nao alivia o suficiente ou sentido invertido\n");
        else if (!strcmp(alarme, "FIM/RUPTURA"))
            printf("# Causa: braco caido (p <= -0,95) com motor girando. Filme rompeu ou acabou\n");
        else if (!strcmp(alarme, "ENCODER MUDO"))
            printf("# Causa: motor girando e nenhum pulso do encoder. Sensor, disco ou filme patinando\n");
        printf("# Segure B1 por 1 s para voltar a PRONTO\n");
        break;
    case EMERGENCIA: printf("# EMERGENCIA: motor desligado, freio no maximo. Solte o botao e segure B1 por 1 s\n"); break;
    }
}

/* ---- Tarefa de controle ---- */
static void tarefa_controle(void *arg)
{
    (void)arg;
    pot_t pot = { g_adc_baixo, g_adc_meio, g_adc_alto, 0.3f, 0.0f, false };
    bool manual = false;

    retrato_t r = { .estado = PRONTO, .alarme = "", .alvo_mm = 10000.0f, .v_usuario = 100.0f };
    estado_t ant = (estado_t)-1;
    float t_estado = 0, t_alta = 0, t_baixa = 0, t_mudo = 0, t_f0 = 0;
    float b = B_PARADO;
    uint32_t pulsos0 = 0;

    uint64_t t_ant = time_us_64();
    TickType_t ult = xTaskGetTickCount();

    for (;;) {
        xTaskDelayUntil(&ult, pdMS_TO_TICKS(TC_MS));

        /* calibração pedida pelo comando "cal" (ou B3 ao ligar) */
        if (g_modo_cal) {
            step_freq(0.0f); step_habilita(false);      /* motor parado e solto */
            calibracao();
            pot.adc_baixo = g_adc_baixo; pot.adc_meio = g_adc_meio; pot.adc_alto = g_adc_alto;
            pot.iniciado = false;
            r.estado = PRONTO; r.alarme = "";
            t_ant = time_us_64();
            ult = xTaskGetTickCount();                  /* não tenta "recuperar" ciclos perdidos */
            continue;
        }

        if (g_pot_novo) {                           /* calibração do pot feita por comando */
            pot.adc_baixo = g_adc_baixo; pot.adc_meio = g_adc_meio; pot.adc_alto = g_adc_alto;
            pot.iniciado = false; g_pot_novo = false;
        }

        /* dt MEDIDO; amostra descartada se houve travamento (> 0,2 s) */
        const uint64_t t_now = time_us_64();
        const float dt = (float)(t_now - t_ant) * 1e-6f;
        t_ant = t_now;
        if (dt <= 0.0f || dt > 0.2f) continue;

        /* ---- sensores ---- */
        const float adc_cru = adc_media16();
        const float p = pot_atualiza(&pot, adc_cru);
        uint32_t ts[ENC_BUF], total;
        const int nts = enc_retrato(ts, &total);
        const float v_enc = vel_por_periodo(ts, nts, time_us_32());
        const float L = (float)(total - pulsos0) * MM_POR_PULSO;
        const float voltas = step_voltas();

        /* ---- eventos de botão ---- */
        evento_t ev; bool b1c = false, b1l = false;
        while (xQueueReceive(g_fila_ev, &ev, 0) == pdTRUE) {
            if (ev == EV_B1_CURTO) b1c = true;
            if (ev == EV_B1_LONGO) b1l = true;
            if (r.estado == PRONTO && (ev == EV_B2 || ev == EV_B3)) {
                const float sinal = (ev == EV_B3) ? 1.0f : -1.0f;
                if (g_campo == 0) {                              /* velocidade, 10 em 10 mm/s */
                    float v = g_v_usuario + 10.0f * sinal;
                    g_v_usuario = v < 20.0f ? 20.0f : (v > 250.0f ? 250.0f : v);
                } else {                                         /* alvo, 1 em 1 m */
                    float a = g_alvo_mm + 1000.0f * sinal;
                    g_alvo_mm = a < 1000.0f ? 1000.0f : (a > 999000.0f ? 999000.0f : a);
                }
            }
            if (r.estado == PRONTO && ev == EV_B1_LONGO) g_campo = !g_campo;  /* troca o campo */
        }
        r.v_usuario = g_v_usuario;
        r.alvo_mm = g_alvo_mm;

        /* ---- emergência tem prioridade sobre tudo ---- */
        if (g_emergencia) r.estado = EMERGENCIA;

        if (r.estado != ant) {
            t_estado = 0; ant = r.estado;
            if (r.estado == ALARME) printf("# estado: ALARME %s\n", r.alarme);
            else                    printf("# estado: %s\n", NOME_ESTADO[r.estado]);
            explica_estado(r.estado, r.alarme);
        }
        /* em emergência, lembra a cada 3 s o que falta para sair */
        if (r.estado == EMERGENCIA && ((int)(t_estado / 3.0f)) != ((int)((t_estado + dt) / 3.0f)))
            printf(gpio_get(PINO_ESTOP)
                   ? "# EMERGENCIA: GP15 continua em 1 (botao apertado, J9 aberto ou botao NA). Veja o comando diag\n"
                   : "# EMERGENCIA: botao ok. Segure B1 por 1 s para voltar a PRONTO\n");
        t_estado += dt;

        float v_alvo = 0.0f, f = 0.0f;

        switch (r.estado) {
        case PRONTO:
            step_habilita(true);                 /* segura o rolo de saída */
            b = B_PARADO;
            if (b1c) {
                pulsos0 = total; vel_zera(&vel, 0.0f, voltas);
                b = 0.3f; r.alarme = ""; r.estado = PRE_TENSAO;
            }
            break;

        case PRE_TENSAO:                         /* sem PID: rampa do freio */
            v_alvo = V_PRETENSAO;
            f = vel_passo(&vel, v_alvo, v_enc, L, voltas, dt);
            if (p < 0.0f) b += (p < -0.5f ? 0.15f : 0.05f) * dt;  /* aperta até o braço chegar ao meio */
            if (b > 1.0f) b = 1.0f;
            if (p >= 0.0f) { freio_ctrl_reinicia(&freio, b, p); r.estado = RODANDO; }
            else if (t_estado > g_t_pre) { r.alarme = "SEM TENSAO"; r.estado = ALARME; }
            break;

        case RODANDO:
        case PARANDO: {
            const float restante = r.alvo_mm - L;
            if (r.estado == RODANDO) {
                if (restante <= 0.0f || b1c) r.estado = PARANDO;
                v_alvo = vel_aproximacao(r.v_usuario, restante, vel.desac, V_MIN) * fator_tensao(p);
            }
            if (r.estado == PARANDO) v_alvo = 0.0f;

            if (g_b_manual >= 0.0f) {                  /* ensaio: freio em malha aberta */
                b = g_b_manual; manual = true;
            } else {
                if (manual) { freio_ctrl_reinicia(&freio, b, p); manual = false; }
                /* ensaio de degrau: setpoint alterna +A / -A a cada 5 s */
                freio.sp = (g_degrau > 0.0f)
                         ? ((((int)(t_estado / 5.0f)) % 2) ? -g_degrau : g_degrau) : 0.0f;
                b = freio_ctrl_passo(&freio, p, dt);
            }
            f = vel_passo(&vel, v_alvo, v_enc, L, voltas, dt);

            /* alarmes por persistência */
            t_alta  = (p >= 0.95f) ? t_alta + dt : 0.0f;
            t_baixa = (p <= -0.95f && f > 200.0f) ? t_baixa + dt : 0.0f;
            t_mudo  = (f > 200.0f && v_enc == 0.0f) ? t_mudo + dt : 0.0f;
            if (t_alta  > 0.3f) { r.alarme = "TENSAO ALTA"; r.estado = ALARME; }
            if (t_baixa > 1.5f) { r.alarme = "FIM/RUPTURA"; r.estado = ALARME; }
            if (t_mudo  > 2.0f) { r.alarme = "ENCODER MUDO"; r.estado = ALARME; }

            if (r.estado == PARANDO) {
                t_f0 = (f == 0.0f) ? t_f0 + dt : 0.0f;
                if (t_f0 > 1.0f) r.estado = CONCLUIDO;
            }
            if (r.estado == ALARME) { f = 0.0f; b = 1.0f; vel_zera(&vel, L, voltas); }
            break;
        }

        case CONCLUIDO:                          /* freio fica no último valor do PID */
            if (b1c) r.estado = PRONTO;
            break;

        case ALARME:
            b = 1.0f;
            if (b1l) r.estado = PRONTO;
            break;

        case EMERGENCIA:
            b = 1.0f;
            if (!gpio_get(PINO_ESTOP) && b1l) {  /* botão solto + segurar B1 */
                g_emergencia = false;
                vel_zera(&vel, L, voltas);
                r.estado = PRONTO;
            }
            break;
        }

        /* ---- testes de hardware (comandos motor e servo) ---- */
        if (r.estado == PRONTO && g_motor_teste > 0.0f) { step_habilita(true); f = g_motor_teste; }

        /* ---- atuadores (a tarefa de segurança pode sobrescrever) ---- */
        if (!g_emergencia) {
            step_freq(f);
            servo_pulso(g_servo_teste > 0 ? g_servo_teste : freio_pulso_us(&g_freio, b));
        }

        r.adc = adc_cru; r.p = p; r.b = b; r.v_enc = v_enc; r.v_alvo = v_alvo; r.f = f;
        r.L_mm = L; r.d_est = vel.d_est; r.escala = freio.escala; r.sp = freio.sp;
        publica(&r);
    }
}

/* ---- Botões ---- */
static void envia_evento(evento_t e)
{
    static const char *nome[] = { "B1 curto", "B1 longo", "B2", "B3" };
    printf("# botao: %s\n", nome[e]);
    xQueueSend(g_fila_ev, &e, 0);
}

static void tarefa_botoes(void *arg)
{
    (void)arg;
    const uint pinos[3] = { PINO_B1, PINO_B2, PINO_B3 };
    uint8_t hist[3] = {0}; bool est[3] = {0}; uint32_t t_press[3] = {0}; bool longo_env = false;
    TickType_t ult = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&ult, pdMS_TO_TICKS(20));
        for (int i = 0; i < 3; i++) {
            hist[i] = (uint8_t)((hist[i] << 1) | (!gpio_get(pinos[i])));  /* 1 = apertado */
            const bool novo = (hist[i] & 7) == 7 ? true : ((hist[i] & 7) == 0 ? false : est[i]);
            if (novo && !est[i]) { t_press[i] = 0; longo_env = false;
                                   if (i > 0) { evento_t e = (i == 1) ? EV_B2 : EV_B3;
                                                envia_evento(e); } }
            if (novo) {
                t_press[i] += 20;
                if (i == 0 && !longo_env && t_press[i] >= 800) {
                    evento_t e = EV_B1_LONGO; envia_evento(e); longo_env = true; }
                if (i > 0 && t_press[i] >= 800 && (t_press[i] - 800) % 160 == 0) {
                    evento_t e = (i == 1) ? EV_B2 : EV_B3; envia_evento(e); }
            }
            if (!novo && est[i] && i == 0 && !longo_env) {
                evento_t e = EV_B1_CURTO; envia_evento(e); }
            est[i] = novo;
        }
    }
}

/* ---- Telemetria (USB) ---- */
static void tarefa_telemetria(void *arg)
{
    (void)arg;
    while (g_modo_cal) vTaskDelay(pdMS_TO_TICKS(100));   /* não mistura com a calibração */
    printf("t_ms;estado;adc;sp;p;b;v_enc;v_alvo;f;L_mm;D_est;escala\n");
    TickType_t ult = xTaskGetTickCount();
    for (;;) {
        if (g_tel_ms == 0 || g_modo_cal) {               /* tel 0 = pausa; calma na calibração */
            vTaskDelay(pdMS_TO_TICKS(100)); ult = xTaskGetTickCount(); continue;
        }
        xTaskDelayUntil(&ult, pdMS_TO_TICKS(g_tel_ms));
        retrato_t r;
        if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) != pdTRUE) continue;
        r = g_ret;
        xSemaphoreGive(g_mutex);
        static uint32_t ult_diag = 0;
        const uint32_t agora_ms = to_ms_since_boot(get_absolute_time());
        if (agora_ms - ult_diag >= 3000) {      /* diagnóstico automático, sem precisar digitar */
            ult_diag = agora_ms;
            printf("# DIAG: emergencia GP15=%d (%s) | B1=%s B2=%s B3=%s | OLED %s 0x%02X | I2C achou: %s\n",
                   gpio_get(PINO_ESTOP), gpio_get(PINO_ESTOP) ? "ABERTO" : "ok",
                   gpio_get(PINO_B1) ? "solto" : "APERTADO", gpio_get(PINO_B2) ? "solto" : "APERTADO",
                   gpio_get(PINO_B3) ? "solto" : "APERTADO",
                   oled_ok ? "ok" : "NAO responde", oled_addr, g_i2c_achados);
        }
        printf("%lu;%s;%.0f;%.2f;%.3f;%.3f;%.1f;%.1f;%.0f;%.0f;%.1f;%.2f\n",
               (unsigned long)to_ms_since_boot(get_absolute_time()), NOME_ESTADO[r.estado],
               r.adc, r.sp, r.p, r.b, r.v_enc, r.v_alvo, r.f, r.L_mm, r.d_est, r.escala);
    }
}

/* ---- Tela (OLED) ---- */
static const char *DICA[] = {            /* última linha, por estado */
    "B1:inicia  B1 longo:campo", "Pre-tensao...", "B1: parar com rampa", "Parando...",
    "B1: novo trabalho", "Segure B1 p/ voltar", "Solte botao, segure B1" };

static void desenha_trabalho(const retrato_t *r)
{
    char l[32];
    oled_faixa(0);
    if (r->estado == ALARME) snprintf(l, sizeof l, "ALARME %s", r->alarme);
    else                     snprintf(l, sizeof l, "%s", NOME_ESTADO[r->estado]);
    oled_texto(0, 0, l, true);

    const bool editando = (r->estado == PRONTO);
    snprintf(l, sizeof l, "%cAlvo%6.1fm %cVel%4.0fmm/s",
             (editando && g_campo == 1) ? '>' : ' ', r->alvo_mm / 1000.0f,
             (editando && g_campo == 0) ? '>' : ' ', r->v_usuario);
    oled_texto(0, 1, l, false);
    snprintf(l, sizeof l, "L %7.2f / %6.2f m", r->L_mm / 1000.0f, r->alvo_mm / 1000.0f);
    oled_texto(0, 2, l, false);
    snprintf(l, sizeof l, "v%6.1f  alvo%6.1f mm/s", r->v_enc, r->v_alvo);
    oled_texto(0, 3, l, false);
    snprintf(l, sizeof l, "p %+5.2f   freio %3.0f%%", r->p, r->b * 100.0f);
    oled_texto(0, 4, l, false);
    snprintf(l, sizeof l, "D %4.0f mm  esc %4.2f", r->d_est, r->escala);
    oled_texto(0, 5, l, false);
    oled_barra(6, r->alvo_mm > 0.0f ? r->L_mm / r->alvo_mm : 0.0f);
    oled_texto(0, 7, DICA[r->estado], false);
}

static void desenha_calibracao(void)
{
    char l[32];
    oled_faixa(0);
    oled_texto(0, 0, "CALIBRACAO", true);
    oled_texto(0, 2, g_cal_l1, false);
    oled_texto(0, 3, g_cal_l2, false);
    oled_texto(0, 4, g_cal_l3, false);
    oled_texto(0, 5, g_cal_erro, false);
    if (g_cal_pulso) snprintf(l, sizeof l, "Pulso servo: %d us", g_cal_val);
    else             snprintf(l, sizeof l, "ADC do pot: %d", g_cal_val);
    oled_texto(0, 6, l, false);
    oled_texto(0, 7, "B1 ok   B2 -   B3 +", false);
}

static void tarefa_tela(void *arg)
{
    (void)arg;
    oled_init();                                 /* também liga o I2C0 em GP16/GP17 */
    {   /* procura dispositivos no barramento uma vez, para o diagnóstico automático */
        int n = 0, pos = 0;
        for (uint8_t a = 0x08; a < 0x78 && pos < 40; a++) {
            uint8_t d;
            if (i2c_read_timeout_us(OLED_I2C, a, &d, 1, false, 3000) >= 0) {
                pos += snprintf(g_i2c_achados + pos, sizeof g_i2c_achados - pos, "0x%02X ", a); n++;
            }
        }
        if (n == 0) snprintf(g_i2c_achados, sizeof g_i2c_achados, "NENHUM (fiacao do display?)");
        else if (n == 1 && g_i2c_achados[3] == 'D') { oled_addr = 0x3D; }   /* display em 0x3D: usa sozinho */
        oled_init();
    }
    oled_limpa();
    oled_texto(6, 2, "Rebobinadeira", false);
    oled_texto(4, 4, "RP2040 + FreeRTOS", false);
    for (int p = 0; p < OLED_PAGINAS; p++) { oled_envia_pagina(p); vTaskDelay(1); }
    vTaskDelay(pdMS_TO_TICKS(1500));

    TickType_t ult = xTaskGetTickCount();
    uint32_t tentativa = 0;
    for (;;) {
        xTaskDelayUntil(&ult, pdMS_TO_TICKS(200));
        if (g_pausa_tela) continue;
        if (!oled_ok) {                          /* display ausente: tenta de novo a cada ~2 s */
            if (++tentativa % 10 == 0) oled_init();
            continue;
        }
        oled_limpa();
        if (g_modo_cal) {
            desenha_calibracao();
        } else {
            retrato_t r;
            if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) != pdTRUE) continue;
            r = g_ret;
            xSemaphoreGive(g_mutex);
            desenha_trabalho(&r);
        }
        /* uma página por vez, cedendo a CPU entre elas */
        for (int p = 0; p < OLED_PAGINAS; p++) { oled_envia_pagina(p); vTaskDelay(1); }
    }
}

/* ---- Comandos pela serial (ajuste de ganhos) ---- */
static void mostra_parametros(void)
{
    printf("# freio: kp=%.3f ki=%.3f kd=%.3f td=%.3f | esc=%d bref=%.3f escmin=%.3f expo=%.2f (escala atual %.2f)\n",
           freio.kp0, freio.ki0, freio.kd0, freio.pid.tau_d, freio.escalonar ? 1 : 0,
           freio.b_ref, freio.escala_min, freio.expoente, freio.escala);
    printf("# velocidade: kpv=%.3f kiv=%.3f | v=%.0f mm/s alvo=%.2f m | tel=%lu ms | degrau=%.2f | b=%s%.2f\n",
           vel.pi.kp, vel.pi.ki, g_v_usuario, g_alvo_mm / 1000.0f, (unsigned long)g_tel_ms,
           g_degrau, g_b_manual < 0.0f ? "auto " : "", g_b_manual < 0.0f ? 0.0f : g_b_manual);
    printf("# pre-tensao: tpre=%.0f s\n", g_t_pre);
}

static void mostra_defines(void)
{
    printf("#define KP_FREIO         %.3ff\n#define KI_FREIO         %.3ff\n", freio.kp0, freio.ki0);
    printf("#define KD_FREIO         %.3ff\n#define TAU_D_FREIO      %.3ff\n", freio.kd0, freio.pid.tau_d);
    printf("#define B_REF            %.3ff\n", freio.b_ref);
    printf("#define KP_VEL           %.3ff\n#define KI_VEL           %.3ff\n", vel.pi.kp, vel.pi.ki);
}

static void executa_comando(char *linha)
{
    char *nome = strtok(linha, " \t");
    if (!nome) return;
    char *arg = strtok(NULL, " \t");
    char *fim = NULL;
    const float x = arg ? strtof(arg, &fim) : 0.0f;
    const bool tem = arg && fim != arg;

    if (!strcmp(nome, "?") || !strcmp(nome, "ver")) { mostra_parametros(); return; }
    if (!strcmp(nome, "defines")) { mostra_defines(); return; }
    if (!strcmp(nome, "diag")) {
        const bool est = gpio_get(PINO_ESTOP);
        printf("# GP15 emergencia = %d (%s)\n", est, est ? "ABERTO -> emergencia" : "fechado, ok");
        printf("# B1 (GP22) = %s | B2 (GP20) = %s | B3 (GP21) = %s\n",
               gpio_get(PINO_B1) ? "solto" : "APERTADO", gpio_get(PINO_B2) ? "solto" : "APERTADO",
               gpio_get(PINO_B3) ? "solto" : "APERTADO");
        printf("# ADC pot = %.0f (calibracao: baixo %.0f, meio %.0f, alto %.0f)\n",
               adc_media16(), g_adc_baixo, g_adc_meio, g_adc_alto);
        printf("# encoder: %lu pulsos | servo: contato %d us, solto %d us\n",
               (unsigned long)enc_n, g_freio.pulso_contato_us, g_freio.pulso_solto_us);
        printf("# OLED: %s no endereco 0x%02X\n", oled_ok ? "respondendo" : "NAO responde", oled_addr);
        return;
    }
    if (!strcmp(nome, "i2c")) {                 /* procura dispositivos no I2C0 (GP16/GP17) */
        g_pausa_tela = true;
        vTaskDelay(pdMS_TO_TICKS(400));         /* espera a tela largar o barramento */
        int n = 0;
        for (uint8_t a = 0x08; a < 0x78; a++) {
            uint8_t d;
            if (i2c_read_timeout_us(OLED_I2C, a, &d, 1, false, 3000) >= 0) {
                printf("# I2C: dispositivo encontrado em 0x%02X\n", a); n++;
            }
        }
        if (n == 0) printf("# I2C: nenhum dispositivo. Confira SDA (GP16), SCL (GP17), 3V3 e GND do display\n");
        g_pausa_tela = false;
        return;
    }
    /* ---- calibração pelo Serial Monitor, sem usar B2/B3 ---- */
    if (!strcmp(nome, "pbaixo") || !strcmp(nome, "pmeio") || !strcmp(nome, "pcima")) {
        printf("# lendo o potenciometro por 0,5 s, segure o braco parado...\n");
        const float m = media_adc_meio_segundo();
        if (nome[1] == 'b') g_adc_baixo = m; else if (nome[1] == 'm') g_adc_meio = m; else g_adc_alto = m;
        printf("# %s = %.0f   (baixo %.0f | meio %.0f | cima %.0f)\n", nome, m, g_adc_baixo, g_adc_meio, g_adc_alto);
        g_pot_novo = true;
        return;
    }
    if (!strcmp(nome, "calib")) {
        printf("#define ADC_BAIXO        %.1ff\n#define ADC_MEIO         %.1ff\n#define ADC_ALTO         %.1ff\n",
               g_adc_baixo, g_adc_meio, g_adc_alto);
        printf("#define PULSO_CONTATO_US %d\n#define PULSO_SOLTO_US   %d\n",
               g_freio.pulso_contato_us, g_freio.pulso_solto_us);
        return;
    }
    if (!strcmp(nome, "cal")) { printf("# Entrando na calibracao...\n"); g_modo_cal = true; return; }
    if (!tem) { printf("# comando sem valor ou desconhecido: %s  (digite ? para ver os parametros)\n", nome); return; }

    if      (!strcmp(nome, "kp"))     freio.kp0 = x;
    else if (!strcmp(nome, "ki"))     freio.ki0 = x;
    else if (!strcmp(nome, "kd"))     freio.kd0 = x;
    else if (!strcmp(nome, "td"))     freio.pid.tau_d = x;
    else if (!strcmp(nome, "esc"))    freio.escalonar = (x != 0.0f);
    else if (!strcmp(nome, "bref"))   freio.b_ref = x;
    else if (!strcmp(nome, "escmin")) freio.escala_min = x;
    else if (!strcmp(nome, "expo"))   freio.expoente = x;
    else if (!strcmp(nome, "kpv"))    vel.pi.kp = x;
    else if (!strcmp(nome, "kiv"))    vel.pi.ki = x;
    else if (!strcmp(nome, "v"))      g_v_usuario = x < 5.0f ? 5.0f : (x > 250.0f ? 250.0f : x);
    else if (!strcmp(nome, "alvo"))   g_alvo_mm = x * 1000.0f;
    else if (!strcmp(nome, "tel"))    g_tel_ms = (x <= 0.0f) ? 0u : (x < 20.0f ? 20u : (uint32_t)x);
    else if (!strcmp(nome, "degrau")) g_degrau = x < 0.0f ? 0.0f : (x > 0.5f ? 0.5f : x);
    else if (!strcmp(nome, "b"))      g_b_manual = x > 1.0f ? 1.0f : x;
    else if (!strcmp(nome, "oled"))   { oled_addr = (uint8_t)x; oled_ok = false; printf("# OLED: tentando 0x%02X\n", oled_addr); return; }
    else if (!strcmp(nome, "motor"))  { g_motor_teste = x < 0.0f ? 0.0f : (x > 3000.0f ? 3000.0f : x);
                                        printf(g_motor_teste > 0.0f ? "# TESTE: motor a %.0f passos/s (so em PRONTO). motor 0 para\n"
                                                                    : "# TESTE: motor parado\n", g_motor_teste); return; }
    else if (!strcmp(nome, "servo"))  { g_servo_teste = (x < 500.0f || x > 2500.0f) ? 0 : (int)x;
                                        if (g_servo_teste) printf("# TESTE: servo em %d us. servo 0 volta ao normal\n", g_servo_teste);
                                        else printf("# TESTE: servo de volta ao controle normal\n"); return; }
    else if (!strcmp(nome, "contato")) { g_freio.pulso_contato_us = (int)x;
                                         printf("# contato = %d us (solto = %d us)\n", g_freio.pulso_contato_us, g_freio.pulso_solto_us); return; }
    else if (!strcmp(nome, "solto"))   { g_freio.pulso_solto_us = (int)x;
                                         printf("# solto = %d us (contato = %d us)\n", g_freio.pulso_solto_us, g_freio.pulso_contato_us); return; }
    else if (!strcmp(nome, "tpre"))   g_t_pre = x < 2.0f ? 2.0f : (x > 120.0f ? 120.0f : x);
    else { printf("# comando desconhecido: %s\n", nome); return; }
    mostra_parametros();
}

static void tarefa_comandos(void *arg)
{
    (void)arg;
    char linha[48];
    int n = 0, ocioso = 0;
    for (;;) {
        const int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) {
            vTaskDelay(pdMS_TO_TICKS(20));
            /* sem "Enter" (Line ending = None): executa após 0,3 s sem novas letras */
            if (n > 0 && ++ocioso >= 15) {
                linha[n] = '\0'; n = 0; ocioso = 0;
                printf("# recebido: '%s'\n", linha); executa_comando(linha);
            }
            continue;
        }
        ocioso = 0;
        if (c == '\r' || c == '\n') {
            if (n > 0) { linha[n] = '\0'; n = 0; printf("# recebido: '%s'\n", linha); executa_comando(linha); }
        } else if (n < (int)sizeof linha - 1) {
            linha[n++] = (char)c;
        }
    }
}

/* ---- Ganchos do FreeRTOS ---- */
void vApplicationMallocFailedHook(void) { panic("malloc FreeRTOS"); }
void vApplicationStackOverflowHook(TaskHandle_t t, char *nome) { (void)t; panic("pilha: %s", nome); }

/* ---- main ---- */
int main(void)
{
    stdio_init_all();

    adc_init(); adc_gpio_init(PINO_ADC); adc_select_input(0);
    const uint entradas[] = { PINO_ESTOP, PINO_ENC_A, PINO_B1, PINO_B2, PINO_B3 };
    for (unsigned i = 0; i < sizeof entradas / sizeof entradas[0]; i++) {
        gpio_init(entradas[i]); gpio_set_dir(entradas[i], GPIO_IN); gpio_pull_up(entradas[i]);
    }
    gpio_set_irq_enabled_with_callback(PINO_ENC_A, GPIO_IRQ_EDGE_RISE, true, &isr_gpio);
    sleep_ms(50);                                   /* pull-ups estabilizam */
    g_modo_cal = !gpio_get(PINO_B3);                /* B3 apertado = calibração */
    step_init();
    servo_init();

    freio_ctrl_config(&freio, KP_FREIO, KI_FREIO, KD_FREIO, TAU_D_FREIO, B_REF);
    vel_config(&vel, KP_VEL, KI_VEL);

    g_mutex   = xSemaphoreCreateMutex();
    g_fila_ev = xQueueCreate(16, sizeof(evento_t));

    xTaskCreate(tarefa_seguranca,  "seg",   512,  NULL, 5, NULL);
    xTaskCreate(tarefa_controle,   "ctrl",  2048, NULL, 4, NULL);
    xTaskCreate(tarefa_botoes,     "bot",   512,  NULL, 3, NULL);
    xTaskCreate(tarefa_telemetria, "tel",   1024, NULL, 1, NULL);
    xTaskCreate(tarefa_tela,       "tela",  1024, NULL, 1, NULL);
    xTaskCreate(tarefa_comandos,   "cmd",   1024, NULL, 2, NULL);

    vTaskStartScheduler();
    for (;;) {}
}
