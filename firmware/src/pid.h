/* pid.h — PID discreto para a rebobinadeira (RP2040, Pico SDK) */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
    /* parâmetros */
    float kp, ki, kd;   /* ganhos                                    */
    float tau_d;        /* constante de tempo do filtro da derivada  */
    float lo, hi;       /* limites da saída                          */
    float ff;           /* feed-forward somado à saída               */

    /* estado */
    float i;            /* termo integral acumulado                  */
    float d;            /* termo derivativo filtrado                 */
    float y_prev;       /* medição anterior                          */
    bool  iniciado;
} pid_ctrl_t;

void  pid_config(pid_ctrl_t *c, float kp, float ki, float kd,
                 float tau_d, float lo, float hi);

/* Zera o estado. Na 1ª chamada de pid_passo a derivada parte de zero. */
void  pid_zera(pid_ctrl_t *c);

/* Reinício "sem degrau": a próxima saída será u_atual (se y não mudar). */
void  pid_reinicia(pid_ctrl_t *c, float u_atual, float y_atual);

/* Um passo do controlador. dt em segundos (use o dt MEDIDO). */
float pid_passo(pid_ctrl_t *c, float sp, float y, float dt);

#endif
