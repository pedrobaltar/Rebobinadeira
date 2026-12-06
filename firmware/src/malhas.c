#include <math.h>
#include "malhas.h"

static inline float limita(float x, float a, float b)
{
    return x < a ? a : (x > b ? b : x);
}

/* ---- Potenciômetro ---- */

float pot_atualiza(pot_t *pt, float adc_medio)
{
    /* filtro exponencial: y += alfa*(x - y)  (tau ~ dt*(1-alfa)/alfa) */
    if (!pt->iniciado) { pt->filtrado = adc_medio; pt->iniciado = true; }
    pt->filtrado += pt->alfa * (adc_medio - pt->filtrado);

    /* interpolação por trechos: baixo -> -1, meio -> 0, alto -> +1. */
    const float x = pt->filtrado;
    float p;
    const bool crescente = pt->adc_alto > pt->adc_baixo;
    const bool lado_cima = crescente ? (x >= pt->adc_meio) : (x <= pt->adc_meio);
    if (lado_cima)
        p = (x - pt->adc_meio) / (pt->adc_alto - pt->adc_meio);
    else
        p = (x - pt->adc_meio) / (pt->adc_meio - pt->adc_baixo);
    return limita(p, -1.0f, 1.0f);
}

/* ---- Freio ---- */

int freio_pulso_us(const freio_t *f, float b)
{
    const int sentido = (f->pulso_contato_us >= f->pulso_solto_us) ? 1 : -1;
    b = limita(b, 0.0f, 1.0f);
    return f->pulso_contato_us + (int)lroundf(sentido * b * f->faixa_us);
}

/* ---- PID do freio escalonado ---- */

void freio_ctrl_config(freio_ctrl_t *f, float kp, float ki, float kd,
                       float tau_d, float b_ref)
{
    f->kp0 = kp;  f->ki0 = ki;  f->kd0 = kd;
    f->b_ref = b_ref;
    f->expoente = 3.0f;
    f->escala_min = 0.125f;
    f->tau_esc = 2.0f;
    f->escalonar = true;
    f->b_eq_filt = b_ref;
    f->escala = 1.0f;
    f->sp = 0.0f;
    pid_config(&f->pid, kp, ki, kd, tau_d, 0.0f, 1.0f);
}

void freio_ctrl_reinicia(freio_ctrl_t *f, float b_atual, float p)
{
    pid_reinicia(&f->pid, b_atual, p);   /* sem degrau na troca de estado */
    f->b_eq_filt = b_atual;
}

float freio_ctrl_passo(freio_ctrl_t *f, float p, float dt)
{
    if (f->escalonar && dt > 0.0f) {
        /* em regime P e D ~ 0, então ff + i ~ b_eq */
        const float b_eq = f->pid.ff + f->pid.i;
        f->b_eq_filt += dt / (f->tau_esc + dt) * (b_eq - f->b_eq_filt);
        float r = f->b_eq_filt / f->b_ref;
        if (r < 0.0f) r = 0.0f;
        f->escala = limita(powf(r, f->expoente), f->escala_min, 1.0f);
    } else {
        f->escala = 1.0f;
    }
    /* trocar ki não dá degrau: o integrador guarda a SOMA de ki*e*dt */
    f->pid.kp = f->kp0 * f->escala;
    f->pid.ki = f->ki0 * f->escala;
    f->pid.kd = f->kd0 * f->escala;

    /* setpoint 0 = braço no meio; e = -p  -> braço alto solta o freio */
    return pid_passo(&f->pid, f->sp, p, dt);
}

/* ---- Velocidade por período ---- */

float vel_por_periodo(const uint32_t *t, int n, uint32_t agora)
{
    if (n < 2) return 0.0f;

    const uint32_t desde_ultimo = agora - t[n - 1];        /* aritmética modular */
    if (desde_ultimo > 1500000u) return 0.0f;              /* 1,5 s sem pulso    */

    /* média dos últimos (até) 4 intervalos */
    int k = n - 1;
    if (k > 4) k = 4;
    const float periodo_medio = (float)(t[n - 1] - t[n - 1 - k]) / (float)k;

    /* se já passou mais que o período médio, a velocidade só pode ter caído */
    const float periodo = ((float)desde_ultimo > periodo_medio)
                          ? (float)desde_ultimo : periodo_medio;

    return MM_POR_PULSO / (periodo * 1e-6f);                /* mm/s */
}

/* ---- Malha de velocidade ---- */

void vel_config(vel_ctrl_t *v, float kp, float ki)
{
    v->acel = 40.0f;
    v->desac = 25.0f;
    v->d_nucleo = 50.0f;      /* confirmar o tubete (d_nucleo_mm) */
    v->d_max = 200.0f;        /* ajuste ao maior rolo de saída    */
    v->janela_mm = 100.0f;
    v->alfa_d = 0.3f;
    pid_config(&v->pi, kp, ki, 0.0f, 0.01f, -30.0f, 30.0f);
    vel_zera(v, 0.0f, 0.0f);
}

void vel_zera(vel_ctrl_t *v, float l_mm, float voltas)
{
    v->v_rampa = 0.0f;
    v->d_est = v->d_nucleo;
    v->l_ref_mm = l_mm;
    v->voltas_ref = voltas;
    pid_zera(&v->pi);
}

float vel_passo(vel_ctrl_t *v, float v_alvo, float v_enc,
                float l_mm, float voltas, float dt)
{
    /* 1) rampa do setpoint */
    const float dv = v_alvo - v->v_rampa;
    v->v_rampa += limita(dv, -v->desac * dt, v->acel * dt);
    if (v->v_rampa < 0.0f) v->v_rampa = 0.0f;

    /* 2) estimativa do diâmetro: D = dL / (pi * dVoltas) a cada 100 mm */
    const float dl = l_mm - v->l_ref_mm;
    if (dl >= v->janela_mm) {
        const float dvoltas = voltas - v->voltas_ref;
        if (dvoltas > 1e-3f) {
            const float d_novo = dl / (PI_F * dvoltas);
            v->d_est += v->alfa_d * (d_novo - v->d_est);
            v->d_est = limita(v->d_est, 0.8f * v->d_nucleo, v->d_max);
        }
        v->l_ref_mm = l_mm;
        v->voltas_ref = voltas;
    }

    /* 3) PI em mm/s (independe do diâmetro), correção limitada a ±30 mm/s */
    float corr = 0.0f;
    if (v->v_rampa > 0.0f)
        corr = pid_passo(&v->pi, v->v_rampa, v_enc, dt);
    else
        pid_zera(&v->pi);

    const float v_motor = v->v_rampa + corr;
    if (v_motor <= 0.0f) return 0.0f;

    /* 4) feed-forward: mm/s -> voltas/s -> passos/s */
    return v_motor / (PI_F * v->d_est) * PASSOS_POR_VOLTA;
}

float vel_aproximacao(float v_usuario, float restante_mm,
                      float desac, float v_min)
{
    if (restante_mm <= 0.0f) return 0.0f;
    float v = sqrtf(2.0f * desac * restante_mm);   /* Torricelli: v^2 = 2 a d */
    if (v > v_usuario) v = v_usuario;
    if (v < v_min) v = v_min;
    return v;
}

float fator_tensao(float p)
{
    if (p <= 0.6f) return 1.0f;
    if (p >= 0.95f) return 0.2f;
    return 1.0f - 0.8f * (p - 0.6f) / (0.95f - 0.6f);
}
