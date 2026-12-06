/* malhas.h — as duas malhas da rebobinadeira, sem acesso a hardware. */
#ifndef MALHAS_H
#define MALHAS_H

#include <stdint.h>
#include <stdbool.h>
#include "pid.h"

#define PI_F            3.14159265f
#define MM_POR_PULSO    (PI_F * 30.0f / 20.0f)   /* 4,712 mm por pulso    */
#define PASSOS_POR_VOLTA 3200.0f                  /* 200 passos x 1/16     */

/* ---------- Medição do braço (potenciômetro) ---------- */
typedef struct {
    float adc_baixo, adc_meio, adc_alto;   /* da calibração              */
    float alfa;                            /* filtro exponencial (0,3)   */
    float filtrado;
    bool  iniciado;
} pot_t;

/* adc_medio = média de 16 leituras (0..4095). Devolve p em [-1, +1]. */
float pot_atualiza(pot_t *pt, float adc_medio);

/* ---------- Atuação do freio (servo) ---------- */
typedef struct {
    int   pulso_contato_us;   /* sapata encostando, força zero   */
    int   pulso_solto_us;     /* sapata afastada                 */
    float faixa_us;           /* 45 us ~ 4 graus                 */
} freio_t;

/* b em [0,1] -> largura de pulso em us */
int freio_pulso_us(const freio_t *f, float b);

/* ---------- Malha 1: PID do freio com ganho escalonado ---------- */
typedef struct {
    pid_ctrl_t pid;
    float kp0, ki0, kd0;     /* ganhos base (rolo cheio)                   */
    float b_ref;             /* b_eq do rolo de referência (Ø150 -> ~0,66) */
    float expoente;          /* n ~ 3  (G ~ R/J ~ 1/R^3 com rolo cheio)    */
    float escala_min;        /* ~1/8                                       */
    float tau_esc;           /* filtro da estimativa de b_eq, s (~2 s)     */
    bool  escalonar;
    float sp;                /* setpoint do braço (0 = meio; degrau no ensaio) */
    float b_eq_filt, escala; /* estado                                     */
} freio_ctrl_t;

void  freio_ctrl_config(freio_ctrl_t *f, float kp, float ki, float kd,
                        float tau_d, float b_ref);
void  freio_ctrl_reinicia(freio_ctrl_t *f, float b_atual, float p);
float freio_ctrl_passo(freio_ctrl_t *f, float p, float dt);

/* ---------- Velocidade do encoder, por período ---------- */
/* t_us: n carimbos de tempo em ordem cronológica (mais antigo primeiro). */
float vel_por_periodo(const uint32_t *t_us, int n, uint32_t agora_us);

/* ---------- Malha de velocidade ---------- */
typedef struct {
    /* parâmetros */
    float acel, desac;          /* mm/s^2 da rampa (40 / 25)               */
    float d_nucleo, d_max;      /* mm                                       */
    float janela_mm;            /* 100 mm entre atualizações de D_est      */
    float alfa_d;               /* 0,3                                      */

    /* estado */
    float v_rampa;              /* setpoint com rampa, mm/s                 */
    float d_est;                /* diâmetro estimado do rolo de saída, mm  */
    float l_ref_mm, voltas_ref; /* início da janela de estimativa          */
    pid_ctrl_t pi;              /* PI de correção, saída em mm/s (±30)     */
} vel_ctrl_t;

void  vel_config(vel_ctrl_t *v, float kp, float ki);
void  vel_zera(vel_ctrl_t *v, float l_mm, float voltas);

/* Devolve a frequência de passos (passos/s) para o STEP. */
float vel_passo(vel_ctrl_t *v, float v_alvo, float v_enc,
                float l_mm, float voltas_motor, float dt);

/* Velocidade-alvo na aproximação do comprimento final. */
float vel_aproximacao(float v_usuario, float restante_mm,
                      float desac, float v_min);

/* Redução por braço alto: 1,0 até p=0,6, cai linear até 0,2 em p=0,95. */
float fator_tensao(float p);

#endif
