/* Line-following + obstacle-stop controller for a differential-drive robot.
 *
 * Two implementations of the SAME algorithm:
 *   ctrl_f_*  : float reference
 *   ctrl_q_*  : fixed-point, runtime word length q (1..15 fractional bits),
 *               int16 inputs/outputs, int32 intermediates, no division, no libm.
 *
 * Units are normalised so everything fits a signed Q-format in [-1, 1]:
 *   ir[i]  : reflectance 0..1               (i = 0 leftmost ... 4 rightmost)
 *   us[i]  : distance / 4 m, 0..1           (0 = left, 1 = front, 2 = right)
 *   out[i] : wheel command -1..1            (0 = left wheel, 1 = right wheel)
 *
 * Behaviour: PD line following; speed falls linearly from cruise to zero as the
 * nearest ultrasonic beam goes from d_slow to d_stop; resumes when clear.
 */
#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

typedef struct {
    float kp, kd;          /* line PD gains (effective, may exceed 1)          */
    float v_cruise;        /* cruise speed, 0..1                               */
    float d_stop, d_slow;  /* obstacle distances, normalised (distance / 4 m)  */
    float e_prev;          /* state: previous line error                       */
    int8_t last_dir;       /* state: side where the line was last seen         */
} ctrl_f_t;

typedef struct {
    int16_t kp_m, kd_m, inv_m;      /* gain mantissas in Q(q)                  */
    int16_t v_cruise, d_stop, d_slow, thr_lost;
    uint8_t kp_s, kd_s, inv_s;      /* left shifts: effective gain = m * 2^s   */
    uint8_t q;                      /* fractional bits                          */
    int32_t e_prev;                 /* int32: e can equal +one = 2^15 at q=15 */
    int8_t last_dir;
} ctrl_q_t;

#ifndef ONLY_FIXED
void ctrl_f_init(ctrl_f_t *c, float kp, float kd, float v_cruise,
                 float d_stop, float d_slow);
void ctrl_f_step(ctrl_f_t *c, const float ir[5], const float us[3], float out[2]);
#endif

#ifndef CTRL_NO_INIT
/* Host-side only: derive fixed-point constants from float gains. On a real MCU
 * these constants would be computed offline and stored in flash. */
void ctrl_q_init(ctrl_q_t *c, uint8_t q, const ctrl_f_t *gains);
#endif

#ifndef ONLY_FLOAT
void ctrl_q_step(ctrl_q_t *c, const int16_t ir[5], const int16_t us[3], int16_t out[2]);
#endif

#endif
