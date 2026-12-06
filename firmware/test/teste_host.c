/* teste_host.c — roda pid.c e malhas.c no PC contra modelos simples. */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "pid.h"
#include "malhas.h"

static float ruido(float amp) { return amp * (2.0f * rand() / (float)RAND_MAX - 1.0f); }

static int teste_freio(float G, const char *nome)
{
    pid_ctrl_t c;
    pid_config(&c, 0.25f, 0.4f, 0.10f, 0.02f, 0.0f, 1.0f);

    const float CONT_POR_P = 252.0f;   /* ~14 cont/grau x 18 graus */
    pot_t pot = { .adc_baixo = 2048 - 252, .adc_meio = 2048, .adc_alto = 2048 + 252,
                  .alfa = 0.3f };

    float p = 0.5f, pv = 0.0f;          /* braço começa alto e parado */
    float b = 0.3f;
    const float h = 0.0002f, Tc = 0.02f;
    pid_reinicia(&c, b, p);

    double soma2 = 0; int n = 0; float pmax = 0;
    for (int k = 0; k < (int)(60.0f / h); k++) {
        float t = k * h;
        float b_eq = 0.44f - 0.10f * (t / 60.0f);          /* rolo esvaziando */

        if (k % (int)(Tc / h) == 0) {
            float adc = 2048 + p * CONT_POR_P + ruido(2.0f);
            float pm = pot_atualiza(&pot, adc);
            b = pid_passo(&c, 0.0f, pm, Tc);
        }
        /* duplo integrador com batentes inelásticos */
        pv += G * (b - b_eq) * h;
        p  += pv * h;
        if (p > 1.0f)  { p = 1.0f;  if (pv > 0) pv = 0; }
        if (p < -1.0f) { p = -1.0f; if (pv < 0) pv = 0; }

        if (t > 10.0f) { soma2 += p * p; n++; if (fabsf(p) > pmax) pmax = fabsf(p); }
    }
    float prms = sqrtf(soma2 / n);
    int ok = prms < 0.10f && pmax < 0.5f;
    printf("Freio %-18s G=%6.0f  p_rms=%.3f  |p|max=%.3f  b_final=%.3f  %s\n",
           nome, G, prms, pmax, b, ok ? "OK" : "FALHOU");
    return ok;
}

/* Rolo de entrada esvaziando de Ø150 a Ø60 em 'dur' segundos. */
static int teste_freio_esvaziando(int escalonar, float Tc)
{
    freio_ctrl_t fc;
    freio_ctrl_config(&fc, 0.25f, 0.4f, 0.10f, 0.02f, 0.656f);
    fc.escalonar = escalonar;
    pot_t pot = { .adc_baixo = 2048 - 252, .adc_meio = 2048, .adc_alto = 2048 + 252, .alfa = 0.3f };

    const double r0 = 0.025, Jc = 1.449e-6;
    #define JR(R) (Jc + ((R)*(R)*(R)*(R) - r0*r0*r0*r0))
    const double R150 = 0.075, J150 = JR(R150);

    const float h = 0.0001f, dur = 120.0f;
    const int m = (int)(Tc / h + 0.5f), mservo = (int)(0.02f / h + 0.5f);
    float p = 0.0f, pv = 0.0f, b = 0.656f, bc = b;
    freio_ctrl_reinicia(&fc, b, p);
    double s2 = 0; int n = 0; float pmax = 0, Gmax = 0;
    for (int k = 0; k < (int)(dur / h); k++) {
        float t = k * h;
        double R = R150 - (R150 - 0.030) * (t / dur);
        float G = (float)(200.0 * (R / R150) * J150 / JR(R));
        float b_eq = 0.656f * (float)(R / R150);
        if (G > Gmax) Gmax = G;
        if (k % m == 0)
            bc = freio_ctrl_passo(&fc, pot_atualiza(&pot, 2048 + p * 252 + ruido(2.0f)), Tc);
        if (k % mservo == 0) b = bc;                 /* servo: quadro de 20 ms */
        pv += G * (b - b_eq) * h;  p += pv * h;
        if (p > 1.0f)  { p = 1.0f;  if (pv > 0) pv = 0; }
        if (p < -1.0f) { p = -1.0f; if (pv < 0) pv = 0; }
        s2 += p * p; n++; if (fabsf(p) > pmax) pmax = fabsf(p);
    }
    float prms = sqrtf(s2 / n);
    int ok = prms < 0.10f && pmax < 0.6f;
    printf("Freio esvaziando Ø150->Ø60 (G 200->%4.0f), malha %2.0f ms, %s: p_rms=%.3f |p|max=%.3f escala_final=%.2f  %s\n",
           Gmax, Tc * 1e3, escalonar ? "escalonado" : "ganho fixo", prms, pmax, fc.escala,
           ok ? "OK" : "FALHOU");
    return ok;
}

static int teste_velocidade(void)
{
    vel_ctrl_t v;
    vel_config(&v, 0.5f, 2.0f);
    vel_zera(&v, 0.0f, 0.0f);

    const float h = 0.0002f, Tc = 0.02f, esp_mm = 0.025f;  /* espessura do filme */
    float L = 0, voltas = 0, f = 0, D_real = 50.0f;
    uint32_t ts[8]; int nts = 0; float prox_pulso = MM_POR_PULSO; int pulsos = 0;
    double erro2 = 0; int ne = 0;

    for (int k = 0; k < (int)(120.0f / h); k++) {
        float t = k * h;
        uint32_t agora = (uint32_t)(t * 1e6f);

        float vf = f / PASSOS_POR_VOLTA * PI_F * D_real;   /* mm/s */
        L += vf * h;
        voltas += f / PASSOS_POR_VOLTA * h;
        D_real = sqrtf(50.0f * 50.0f + 4.0f * L * esp_mm / PI_F);

        while (L >= prox_pulso) {                       /* encoder ideal */
            if (nts == 8) { for (int i = 0; i < 7; i++) ts[i] = ts[i + 1]; nts = 7; }
            ts[nts++] = agora; pulsos++; prox_pulso += MM_POR_PULSO;
        }
        if (k % (int)(Tc / h) == 0) {
            float venc = vel_por_periodo(ts, nts, agora);
            float Lenc = pulsos * MM_POR_PULSO;
            f = vel_passo(&v, 100.0f, venc, Lenc, voltas, Tc);
            if (f < 8.0f) f = 0;                          /* limite do PWM */
            if (t > 15.0f) { erro2 += (venc - 100.0f) * (venc - 100.0f); ne++; }
        }
    }
    float erms = sqrtf(erro2 / ne);
    int ok = erms < 3.0f && fabsf(v.d_est - D_real) < 3.0f;
    printf("Velocidade 100 mm/s: erro_rms=%.2f mm/s  D_real=%.1f  D_est=%.1f mm  %s\n",
           erms, D_real, v.d_est, ok ? "OK" : "FALHOU");
    return ok;
}

int main(void)
{
    srand(1);
    int ok = 1;
    ok &= teste_freio(200.0f,  "(rolo cheio)");
    teste_freio(1400.0f, "(quase vazio, fixo)");   /* esperado: instável no modelo linear */
    teste_freio_esvaziando(0, 0.02f);             /* referência: ganho fixo            */
    ok &= teste_freio_esvaziando(1, 0.02f);
    ok &= teste_freio_esvaziando(1, 0.005f);
    ok &= teste_velocidade();
    printf("vel_aproximacao(100, 50 mm) = %.1f mm/s\n", vel_aproximacao(100, 50, 25, 10));
    printf("fator_tensao(0.8) = %.2f\n", fator_tensao(0.8f));
    printf(ok ? "TODOS OK\n" : "HA FALHAS\n");
    return ok ? 0 : 1;
}
