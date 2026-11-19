#include "controller.h"

/* ---------------------------------------------------------------- float --- */
#ifndef ONLY_FIXED

static float fsat(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

void ctrl_f_init(ctrl_f_t *c, float kp, float kd, float v_cruise,
                 float d_stop, float d_slow)
{
    c->kp = kp; c->kd = kd; c->v_cruise = v_cruise;
    c->d_stop = d_stop; c->d_slow = d_slow;
    c->e_prev = 0.0f; c->last_dir = 1;
}

void ctrl_f_step(ctrl_f_t *c, const float ir[5], const float us[3], float out[2])
{
    /* --- line error: division-free weighted sum, normalised to [-1, 1] ---- */
    float sum = ir[0] + ir[1] + ir[2] + ir[3] + ir[4];
    float num = -2.0f * ir[0] - ir[1] + ir[3] + 2.0f * ir[4];
    float e;
    if (sum < 0.1f) {
        e = (float)c->last_dir;                 /* line lost: turn to last side */
    } else {
        e = fsat(num * 0.25f, 1.0f);
        if (e > 0.0f) c->last_dir = 1; else if (e < 0.0f) c->last_dir = -1;
    }
    float de = fsat(e - c->e_prev, 1.0f);
    c->e_prev = e;
    float steer = fsat(c->kp * e + c->kd * de, 1.0f);

    /* --- obstacle: nearest of the three beams sets a speed scale ---------- */
    float near = us[1];
    if (us[0] < near) near = us[0];
    if (us[2] < near) near = us[2];
    float w = 0.0f;                              /* 0 = clear ... 1 = at stop distance */
    if (near < c->d_slow) {
        w = (c->d_slow - near) / (c->d_slow - c->d_stop);
        if (w > 1.0f) w = 1.0f;
    }
    float v = c->v_cruise * (1.0f - w);
    steer = (1.0f - w) * steer;                  /* no steering while stopped */

    out[0] = fsat(v + steer, 1.0f);
    out[1] = fsat(v - steer, 1.0f);
}
#endif

/* ---------------------------------------------------------------- fixed --- */
#ifndef ONLY_FLOAT

static int32_t sat32(int32_t x, int32_t lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

/* (a*b) >> q with rounding. |a|,|b| <= 2^15 so the product fits int32. */
static int32_t mulq(int32_t a, int32_t b, uint8_t q)
{
    return (a * b + ((int32_t)1 << (q - 1))) >> q;
}

#ifndef CTRL_NO_INIT
/* Choose (mantissa, shift) so that gain = mantissa/2^q * 2^shift, mantissa < 2^q. */
static void split_gain(float g, uint8_t q, int16_t *m, uint8_t *s)
{
    int32_t one = (int32_t)1 << q;
    uint8_t sh = 0;
    while (g >= 1.0f && sh < 8) { g *= 0.5f; sh++; }
    int32_t mant = (int32_t)(g * (float)one + 0.5f);
    if (mant > one - 1) mant = one - 1;
    *m = (int16_t)mant; *s = sh;
}

static int16_t to_q(float x, uint8_t q)
{
    int32_t one = (int32_t)1 << q;
    int32_t v = (int32_t)(x * (float)one + (x >= 0 ? 0.5f : -0.5f));
    if (v > one - 1) v = one - 1;
    if (v < -(one - 1)) v = -(one - 1);
    return (int16_t)v;
}

void ctrl_q_init(ctrl_q_t *c, uint8_t q, const ctrl_f_t *g)
{
    c->q = q;
    split_gain(g->kp, q, &c->kp_m, &c->kp_s);
    split_gain(g->kd, q, &c->kd_m, &c->kd_s);
    split_gain(1.0f / (g->d_slow - g->d_stop), q, &c->inv_m, &c->inv_s);
    c->v_cruise = to_q(g->v_cruise, q);
    c->d_stop = to_q(g->d_stop, q);
    c->d_slow = to_q(g->d_slow, q);
    c->thr_lost = to_q(0.1f, q);
    c->e_prev = 0; c->last_dir = 1;
}
#endif

void ctrl_q_step(ctrl_q_t *c, const int16_t ir[5], const int16_t us[3], int16_t out[2])
{
    const uint8_t q = c->q;
    const int32_t one = (int32_t)1 << q;

    /* --- line error ------------------------------------------------------------ */
    int32_t sum = (int32_t)ir[0] + ir[1] + ir[2] + ir[3] + ir[4];
    int32_t num = -2 * (int32_t)ir[0] - ir[1] + ir[3] + 2 * (int32_t)ir[4];
    int32_t e;
    if (sum < c->thr_lost) {
        e = (c->last_dir > 0) ? one : -one;
    } else {
        e = sat32(num >> 2, one);                 /* num / 4 */
        if (e > 0) c->last_dir = 1; else if (e < 0) c->last_dir = -1;
    }
    int32_t de = sat32(e - c->e_prev, one);
    c->e_prev = e;
    int32_t steer = sat32((mulq(c->kp_m, e, q) * ((int32_t)1 << c->kp_s))
                        + (mulq(c->kd_m, de, q) * ((int32_t)1 << c->kd_s)), one);

    /* --- obstacle speed scale ----------------------------------------------------- */
    int32_t near = us[1];
    if (us[0] < near) near = us[0];
    if (us[2] < near) near = us[2];
    int32_t w = 0;
    if (near < c->d_slow) {
        w = mulq(c->d_slow - near, c->inv_m, q) * ((int32_t)1 << c->inv_s);
        if (w > one) w = one;
    }
    int32_t v = mulq(c->v_cruise, one - w, q);
    steer = mulq(one - w, steer, q);

    out[0] = (int16_t)sat32(v + steer, one - 1);
    out[1] = (int16_t)sat32(v - steer, one - 1);
}
#endif
