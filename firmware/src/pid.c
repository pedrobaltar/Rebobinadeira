#include "pid.h"

static inline float limita(float x, float a, float b)
{
    return x < a ? a : (x > b ? b : x);
}

void pid_config(pid_ctrl_t *c, float kp, float ki, float kd,
                float tau_d, float lo, float hi)
{
    c->kp = kp;  c->ki = ki;  c->kd = kd;
    c->tau_d = tau_d;
    c->lo = lo;  c->hi = hi;
    c->ff = 0.0f;
    pid_zera(c);
}

void pid_zera(pid_ctrl_t *c)
{
    c->i = 0.0f;
    c->d = 0.0f;
    c->y_prev = 0.0f;
    c->iniciado = false;
}

void pid_reinicia(pid_ctrl_t *c, float u_atual, float y_atual)
{
    /* Guarda tudo no integrador: P e D são recalculados no passo seguinte. */
    c->i = limita(u_atual - c->ff, c->lo - c->ff, c->hi - c->ff);
    c->d = 0.0f;
    c->y_prev = y_atual;
    c->iniciado = true;
}

float pid_passo(pid_ctrl_t *c, float sp, float y, float dt)
{
    if (dt <= 0.0f)
        return limita(c->ff + c->i + c->d, c->lo, c->hi);

    if (!c->iniciado) {          /* evita derivada gigante na 1ª amostra */
        c->y_prev = y;
        c->d = 0.0f;
        c->iniciado = true;
    }

    const float e = sp - y;

    /* Derivada sobre a medição, filtro de 1ª ordem (Euler para trás) */
    c->d = (c->tau_d * c->d - c->kd * (y - c->y_prev)) / (c->tau_d + dt);
    c->y_prev = y;

    const float p = c->kp * e;

    /* Integração condicional (anti-windup): */
    const float i_novo = c->i + c->ki * e * dt;
    const float u_teste = c->ff + p + i_novo + c->d;
    const bool satura_alto  = (u_teste > c->hi) && (e > 0.0f);
    const bool satura_baixo = (u_teste < c->lo) && (e < 0.0f);
    if (!satura_alto && !satura_baixo)
        c->i = i_novo;

    /* Integrador nunca sai de [lo-ff, hi-ff] */
    c->i = limita(c->i, c->lo - c->ff, c->hi - c->ff);

    return limita(c->ff + p + c->i + c->d, c->lo, c->hi);
}
