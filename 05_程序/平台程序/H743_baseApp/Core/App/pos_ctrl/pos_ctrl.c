/*=============================================================================
 * 位置运动规划+级联跟踪。规划及速度指令每1ms更新，随后下一拍速度PID
 * 使用该指令；微步直写DAC保持原调用顺序及输出互斥。
 * 目标/运动参数由主循环仅写对齐volatile float邮箱；规划状态仅ISR修改。
 * 启用S曲线的轴采用恒jerk七段位置轨迹，非静止重规划先连续制动，
 * 再生成新目标的静止到静止轨迹。
 *=============================================================================*/
#include "pos_ctrl.h"
#include "../fpga_io/fpga_io.h"
#include "../vel_ctrl/vel_ctrl.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define POS_PLAN_PHASES 11u /* 1段收加速度 + 最多3段制动 + 最多7段定位 */
#define POS_DT 0.001
#define POS_CTRL_CH0_TERMINAL_BRAKE_ACTIVE \
    (POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE && !POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE)
#define POS_CTRL_CH0_PROJECTED_BRAKE_ACTIVE \
    (POS_CTRL_CH0_TERMINAL_BRAKE_ACTIVE && POS_CTRL_CH0_CALIBRATED_BRAKE_ENABLE)
#define POS_CTRL_PROJECTED_BRAKE_ACTIVE \
    (POS_CTRL_CH0_PROJECTED_BRAKE_ACTIVE || POS_CTRL_CH2_SCURVE_CASCADE_ENABLE)

/* Mailboxes, planner, jerk limiter, microstep and statistics are per-axis. */
typedef struct {
    float kp, ki, kd;
    volatile float target, vmax, acc, dec, jerk;
    double ref_pos, ref_vel, ref_acc, goal;
    uint8_t reference_scurve;
    double phase_acc[POS_PLAN_PHASES], phase_jerk[POS_PLAN_PHASES], phase_left[POS_PLAN_PHASES];
    uint8_t phase_count, phase_idx;
    float planned_target, planned_vmax, planned_acc, planned_dec, planned_jerk;
    double cmd_vel, cmd_acc;
    uint16_t hold_count;
    uint32_t hold_warmup_ms;
    uint8_t hold_active;
    uint8_t terminal_brake_active;
    uint16_t terminal_release_remaining_ms;
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
    uint32_t terminal_encoder[POS_TERMINAL_CONFIRM_MS];
    uint8_t terminal_index, terminal_samples;
    uint16_t terminal_last_seq;
#endif
    uint16_t recovery_still_ms;
    double recovery_anchor_error;
    double recovery_filtered_error;
    float ref_pos_pub, ref_vel_pub;
    uint8_t zone, push;
    float dir, u, ang0;
    uint16_t fine_t;
    float out_v;
    uint8_t active_prev;
    uint16_t still_cnt;
    uint8_t in_pos;
    float hist[POS_CTRL_STAT_N];
    uint16_t hist_idx;
    uint32_t stops;
    PosDirect_State direct;
    float direct_entry_bias;
    double direct_progress_anchor;
    uint16_t direct_stall_ms;
} PosCtrl_State_t;

#define POS_CTRL_STATE_INITIALIZER { \
    .kp = POS_CTRL_DEF_KP, .ki = POS_CTRL_DEF_KI, .kd = POS_CTRL_DEF_KD, \
    .vmax = POS_CTRL_DEF_VMAX, .acc = POS_CTRL_DEF_ACC, \
    .dec = POS_CTRL_DEF_DEC, .jerk = POS_CTRL_DEF_JERK \
}
static PosCtrl_State_t s_axes[2] = {
    POS_CTRL_STATE_INITIALIZER, POS_CTRL_STATE_INITIALIZER
};

typedef struct {
    double window, encoder_count_deg, recovery_max_error, recovery_progress, recovery_filter_alpha;
    float hold_speed;
    uint32_t hold_warmup_ms;
    uint16_t hold_ms, recovery_ms, release_window_ms;
    uint8_t hold_enabled, recovery_enabled, deadband_enabled;
} PosCtrl_TerminalConfig;

static const PosCtrl_TerminalConfig s_terminal[2] = {
    {
        .window = POS_CTRL_CH0_TERMINAL_WINDOW,
        .encoder_count_deg = POS_CTRL_CH0_ENC_COUNT_DEG,
        .recovery_max_error = POS_CTRL_CH0_RECOVERY_MAX_ERROR,
        .recovery_progress = POS_CTRL_CH0_RECOVERY_PROGRESS,
        .recovery_filter_alpha = POS_CTRL_CH0_RECOVERY_FILTER_ALPHA,
        .hold_speed = POS_CTRL_CH0_HOLD_V_ENTER,
        .hold_warmup_ms = POS_CTRL_CH0_HOLD_WARMUP_MS,
        .hold_ms = POS_CTRL_CH0_HOLD_MS,
        .recovery_ms = POS_CTRL_CH0_RECOVERY_MS,
        .release_window_ms = POS_CTRL_CH0_TERMINAL_RELEASE_WINDOW_MS,
        .hold_enabled = POS_CTRL_CH0_HOLD_ENABLE && !POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE &&
                        !POS_CTRL_CH0_TERMINAL_I_DEADBAND_ACTIVE,
        .recovery_enabled = POS_CTRL_CH0_BIAS_RECOVERY_ENABLE && !POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE,
        .deadband_enabled = POS_CTRL_CH0_TERMINAL_I_DEADBAND_ACTIVE
    },
    {
        .window = POS_CTRL_CH2_TERMINAL_WINDOW,
        .encoder_count_deg = POS_CTRL_CH2_ENC_COUNT_DEG,
        .recovery_max_error = POS_CTRL_CH2_RECOVERY_MAX_ERROR,
        .recovery_progress = POS_CTRL_CH2_RECOVERY_PROGRESS,
        .recovery_filter_alpha = POS_CTRL_CH2_RECOVERY_FILTER_ALPHA,
        .hold_speed = POS_CTRL_CH2_HOLD_V_ENTER,
        .hold_warmup_ms = POS_CTRL_CH2_HOLD_WARMUP_MS,
        .hold_ms = POS_CTRL_CH2_HOLD_MS,
        .recovery_ms = POS_CTRL_CH2_RECOVERY_MS,
        .release_window_ms = POS_CTRL_CH2_TERMINAL_RELEASE_WINDOW_MS,
        .hold_enabled = POS_CTRL_CH2_HOLD_ENABLE && !POS_CTRL_CH2_TERMINAL_I_DEADBAND_ENABLE,
        .recovery_enabled = POS_CTRL_CH2_BIAS_RECOVERY_ENABLE,
        .deadband_enabled = POS_CTRL_CH2_TERMINAL_I_DEADBAND_ENABLE != 0u
    }
};

static PosCtrl_State_t *pos_state(uint8_t axis)
{
    if (axis == 0u) return &s_axes[0];
    if (axis == 2u) return &s_axes[1];
    return 0;
}

uint8_t PosCtrl_DirectAxis(uint8_t axis)
{
    return (POS_CTRL_CH0_DIRECT_ENABLE&&axis==0u)?1u:0u;
}

void PosCtrl_PrepareOutputAxis(uint8_t axis,uint8_t position_mode)
{
    PosCtrl_State_t *s=pos_state(axis);
    if (!VelCtrl_FeedbackFreshAxis(axis)) return;
    if (!position_mode) VelCtrl_SetIntegralDeadbandAxis(axis, 0.0f);
    if(s!=0&&PosCtrl_DirectAxis(axis)) {
        VelCtrl_Status_t v;VelCtrl_Config_t c;
        VelCtrl_GetStatusAxis(axis,&v);VelCtrl_GetConfigAxis(axis,&c);
        if(position_mode&&!s->active_prev)s->direct_entry_bias=v.out_v;
        /* Select ownership BEFORE velocity ISR: no stale PI DAC write on entry. */
        VelCtrl_SetOutputHoldAxis(axis,(position_mode&&(v.enabled||c.enable_pending))?1u:0u);
    }
}

int PosCtrl_SetDirectPidAxis(uint8_t axis,float kp,float ki,float kd)
{
    PosCtrl_State_t *s=pos_state(axis);VelCtrl_Status_t v;VelCtrl_Config_t c;
    if(s==0||!PosCtrl_DirectAxis(axis))return -1;
    VelCtrl_GetStatusAxis(axis,&v);VelCtrl_GetConfigAxis(axis,&c);
    if(v.enabled||c.enable_pending)return -1;
    return PosDirect_SetPid(&s->direct,kp,ki,kd);
}

void PosCtrl_GetDirectDiagnosticsAxis(uint8_t axis,PosDirect_State *state)
{
    PosCtrl_State_t *s=pos_state(axis);
    if(state==0)return;
    if(s!=0&&PosCtrl_DirectAxis(axis))*state=s->direct;
    else memset(state,0,sizeof(*state));
}

void PosCtrl_ClearDirectFaultAxis(uint8_t axis)
{
    PosCtrl_State_t *s=pos_state(axis);
    if(s!=0&&PosCtrl_DirectAxis(axis))s->direct.fault=0u;
}

static float wrap180(float e)
{
    while (e >= 180.0f) e -= 360.0f;
    while (e < -180.0f) e += 360.0f;
    return e;
}

static float wrap360(float a)
{
    while (a >= 360.0f) a -= 360.0f;
    while (a < 0.0f) a += 360.0f;
    return a;
}

static float enc_deg(const FPGA_IO_Enc_t *e)
{
    return (float)((double)e->position * 360.0 /
                   (double)((uint64_t)1 << POS_CTRL_ENC_BITS));
}

static double pos_encoder_error(double target, uint32_t position)
{
    double error = target - (double)position * 360.0 / POS_CTRL_ENC_MODULO;
    if (error >= 180.0) error -= 360.0;
    else if (error < -180.0) error += 360.0;
    return error;
}

static uint16_t pos_volt_to_code(float v)
{
    int c;
    if (!isfinite(v) || v == 0.0f) return 0x8000u;
    if (v > VEL_CTRL_OUT_V_LIMIT)  v = VEL_CTRL_OUT_V_LIMIT;
    if (v < -VEL_CTRL_OUT_V_LIMIT) v = -VEL_CTRL_OUT_V_LIMIT;
    c = (int)((v + VEL_CTRL_OUT_V_LIMIT) * (65535.0f / (2.0f * VEL_CTRL_OUT_V_LIMIT)));
    if (c < 0) c = 0;
    if (c > 65535) c = 65535;
    return (uint16_t)c;
}

/* 添加一个恒加速度段；最多为制动、加速、匀速、减速四段。 */
static void pos_plan_add(PosCtrl_State_t *s, double acceleration, double seconds)
{
    if (seconds > 0.0 && s->phase_count < POS_PLAN_PHASES) {
        s->phase_acc[s->phase_count] = acceleration;
        s->phase_left[s->phase_count] = seconds;
        s->phase_count++;
    }
}

/* 从当前规划位置/速度重规划。当前速度朝反向或来不及刹停时，先按
 * PDEC停下（允许必要的规划过冲），然后再到新目标；不瞬间反向。 */
static void pos_plan_build_legacy(PosCtrl_State_t *s, float vmax, float acc, float dec)
{
    double x = s->ref_pos;
    double v = s->ref_vel;
    double distance = s->goal - x;
    double direction = (distance >= 0.0) ? 1.0 : -1.0;
    double speed = direction * v;
    double peak, acc_distance, dec_distance;

    s->phase_count = 0u;
    s->phase_idx = 0u;
    if (speed < 0.0 || speed * speed / (2.0 * dec) > fabs(distance)) {
        double seconds = fabs(v) / dec;
        pos_plan_add(s, (v > 0.0) ? -dec : dec, seconds);
        x += 0.5 * v * seconds;
        v = 0.0;
    }
    distance = s->goal - x;
    direction = (distance >= 0.0) ? 1.0 : -1.0;
    distance = fabs(distance);
    speed = direction * v;

    /* 在线降低最大速度：先按减速度降到新上限，不能直接裁掉当前速度。 */
    if (speed > vmax) {
        double seconds = (speed - vmax) / dec;
        pos_plan_add(s, -direction * dec, seconds);
        distance -= (speed * speed - (double)vmax * vmax) / (2.0 * dec);
        speed = vmax;
    }
    if (distance < 0.0) distance = 0.0;  /* 浮点舍入保护 */
    peak = sqrt((2.0 * acc * dec * distance + dec * speed * speed) /
                ((double)acc + dec));
    if (peak > vmax) peak = vmax;
    if (peak < speed) peak = speed;
    acc_distance = (peak * peak - speed * speed) / (2.0 * acc);
    dec_distance = peak * peak / (2.0 * dec);
    pos_plan_add(s, direction * acc, (peak - speed) / acc);
    if (peak > 0.0 && distance > acc_distance + dec_distance) {
        pos_plan_add(s, 0.0, (distance - acc_distance - dec_distance) / peak);
    }
    pos_plan_add(s, -direction * dec, peak / dec);
    if (s->phase_count == 0u) {
        s->ref_pos = s->goal;
        s->ref_vel = s->ref_acc = 0.0;
    }
}

/* Exact constant-jerk integration. All planning state remains ISR-owned.
 * Public reference: Beckhoff NC 7-phase dynamics (position/velocity/acceleration
 * are generated together). This is an independent C implementation, not vendor code.
 * See 04_交付资料/商用控制器参考与CH0位置S曲线_20261103.md. */
static void pos_scurve_add(PosCtrl_State_t *s, double j, double t,
                           double *x, double *v, double *a)
{
    if (t <= 0.0) return;
    /* Construction is bounded: 1 unwind + 3 braking + 7 positioning phases. */
    s->phase_jerk[s->phase_count] = j;
    s->phase_left[s->phase_count++] = t;
    *x += *v * t + 0.5 * *a * t * t + j * t * t * t / 6.0;
    *v += *a * t + 0.5 * j * t * t;
    *a += j * t;
}

/* Time for one rest-to-peak ramp. Short moves omit the constant-a phase. */
static double pos_scurve_ramp_time(double speed, double limit, double jerk)
{
    double tj = sqrt(speed / jerk);
    if (tj <= limit / jerk) return 2.0 * tj;
    return speed / limit + limit / jerk;
}

static double pos_scurve_distance(double peak, double acc, double dec, double jerk)
{
    return 0.5 * peak * (pos_scurve_ramp_time(peak, acc, jerk) +
                         pos_scurve_ramp_time(peak, dec, jerk));
}

static void pos_scurve_ramp(PosCtrl_State_t *s, double direction, double speed,
                            double limit, double jerk, double *x, double *v, double *a)
{
    double tj = sqrt(speed / jerk), tc = 0.0;
    if (tj > limit / jerk) {
        tj = limit / jerk;
        tc = speed / limit - tj;
    }
    pos_scurve_add(s, direction * jerk, tj, x, v, a);
    pos_scurve_add(s, 0.0, tc, x, v, a);
    pos_scurve_add(s, -direction * jerk, tj, x, v, a);
}

static void pos_plan_build_scurve(PosCtrl_State_t *s, double vmax, double acc,
                                   double dec, double jerk)
{
    double x = s->ref_pos, v = s->ref_vel, a = s->ref_acc;
    double direction, distance, peak, cruise;
    unsigned i;
    s->phase_count = s->phase_idx = 0u;
    /* Retargeting is continuous, not time-optimal blending: unwind existing
     * acceleration then brake before starting a fresh rest-to-rest trajectory.
     * A shorter target may be passed while braking; never jump position or a. */
    if (a != 0.0) {
        pos_scurve_add(s, a > 0.0 ? -jerk : jerk, fabs(a) / jerk, &x, &v, &a);
        a = 0.0; /* arithmetic residue only; the integrated phase reaches zero */
    }
    if (fabs(v) > 1.e-12) {
        direction = v > 0.0 ? 1.0 : -1.0;
        pos_scurve_ramp(s, -direction, fabs(v), dec, jerk, &x, &v, &a);
        v = a = 0.0;
    }
    distance = fabs(s->goal - x);
    direction = s->goal >= x ? 1.0 : -1.0;
    peak = vmax;
    if (pos_scurve_distance(peak, acc, dec, jerk) > distance) {
        double low = 0.0, high = vmax;
        /* Fixed upper bound; no search in the per-cycle integrator. */
        for (i = 0u; i < 40u; ++i) {
            double mid = 0.5 * (low + high);
            if (pos_scurve_distance(mid, acc, dec, jerk) > distance) high = mid;
            else low = mid;
        }
        peak = 0.5 * (low + high);
    }
    if (distance > 1.e-12 && peak > 0.0) {
        cruise = (distance - pos_scurve_distance(peak, acc, dec, jerk)) / peak;
        pos_scurve_ramp(s, direction, peak, acc, jerk, &x, &v, &a);
        pos_scurve_add(s, 0.0, cruise > 0.0 ? cruise : 0.0, &x, &v, &a);
        pos_scurve_ramp(s, -direction, peak, dec, jerk, &x, &v, &a);
    }
    if (s->phase_count == 0u) {
        s->ref_pos = s->goal;
        s->ref_vel = s->ref_acc = 0.0;
    }
}

static void pos_plan_build(PosCtrl_State_t *s, float vmax, float acc, float dec, float jerk,
                           uint16_t release_window_ms)
{
    if (s->reference_scurve) pos_plan_build_scurve(s, vmax, acc, dec, jerk);
    else pos_plan_build_legacy(s, vmax, acc, dec);
    s->terminal_release_remaining_ms = s->phase_count ? release_window_ms : 0u;
}

/* 在1ms内可跨越段边界，位置和速度连续；终点仅消除积分舍入误差。 */
static void pos_plan_step(PosCtrl_State_t *s)
{
    double dt = POS_DT;
    while (dt > 0.0 && s->phase_idx < s->phase_count) {
        double left = s->phase_left[s->phase_idx];
        double t = (left < dt) ? left : dt;
        if (s->reference_scurve) {
            double a = s->ref_acc, j = s->phase_jerk[s->phase_idx];
            s->ref_pos += s->ref_vel * t + 0.5 * a * t * t + j * t * t * t / 6.0;
            s->ref_vel += a * t + 0.5 * j * t * t;
            s->ref_acc += j * t;
        } else {
            double a = s->phase_acc[s->phase_idx];
            s->ref_pos += s->ref_vel * t + 0.5 * a * t * t;
            s->ref_vel += a * t;
        }
        dt -= t;
        s->phase_left[s->phase_idx] -= t;
        if (s->phase_left[s->phase_idx] <= 0.0) s->phase_idx++;
    }
    if (s->phase_idx >= s->phase_count) {
        s->ref_pos = s->goal;
        s->ref_vel = s->ref_acc = 0.0;
    }
    /* 同时平移目标，保留跨0/360度的既定方向和连续距离。 */
    while (s->ref_pos >= 360.0) { s->ref_pos -= 360.0; s->goal -= 360.0; }
    while (s->ref_pos < 0.0) { s->ref_pos += 360.0; s->goal += 360.0; }
    s->ref_pos_pub = wrap360((float)s->ref_pos);
    s->ref_vel_pub = (float)s->ref_vel;
}

/* 从本拍加速度开始，以最大jerk逐拍降到0时，消耗的速度差为
 * dt * (a + max(a-Jdt,0) + ...)。反解此离散制动距离，提前收加速度，
 * 固定请求可单调到达且最终加速度为0；不能在撞到请求后硬裁速度。
 * double保留小于float ULP的1ms增量，避免低jerk/高速时状态停滞。 */
static double pos_command_acc_bound(double distance, double jerk)
{
    double da = jerk * POS_DT;
    double n;
    if (distance <= 0.0) return 0.0;
    n = floor(sqrt(0.25 + 2.0 * distance / (da * POS_DT)) - 0.5);
    return distance / ((n + 1.0) * POS_DT) + 0.5 * n * da;
}

/* 反向先平滑停到0且收尽加速度，再向新方向加速。在线降低上限或
 * 请求突变时，旧加速度必须按jerk收回，允许物理上必要的暂时超限；
 * 固定上限的制动包络同时约束两侧，避免追踪请求变化造成额外超速。 */
static double pos_command_step(double velocity, double *acceleration, double requested, float vmax, float acc,
                               float dec, float jerk)
{
    double delta, target_acc, limit, bound;
    double da = (double)jerk * POS_DT;
    double next;

    if (velocity * requested < 0.0 ||
        (velocity == 0.0 && *acceleration != 0.0)) {
        requested = 0.0;
    }
    delta = requested - velocity;
    /* 同向增速用PACC；减速及反向制动用PDEC。 */
    limit = (velocity * requested >= 0.0 &&
             fabs(requested) > fabs(velocity)) ? acc : dec;
    target_acc = pos_command_acc_bound(fabs(delta), jerk);
    if (target_acc > limit) target_acc = limit;
    if (delta < 0.0) target_acc = -target_acc;

    bound = pos_command_acc_bound((double)vmax - velocity, jerk);
    if (target_acc > bound) target_acc = bound;
    bound = -pos_command_acc_bound((double)vmax + velocity, jerk);
    if (target_acc < bound) target_acc = bound;

    if (target_acc > *acceleration + da) target_acc = *acceleration + da;
    if (target_acc < *acceleration - da) target_acc = *acceleration - da;
    next = velocity + target_acc * POS_DT;
    /* 仅清除积分舍入；加速度仍由本拍实际速度增量计算，不提前清零。 */
    if (fabs(next - requested) < 1.0e-13 && fabs(target_acc) <= da &&
        fabs((requested - velocity) / POS_DT - *acceleration) <= da * 1.000001) {
        next = requested;
        target_acc = (next - velocity) / POS_DT;
    }
    *acceleration = target_acc;
    return next;
}

/* Positive travel to zero speed/acceleration with maximum braking jerk and dec.
 * Includes nonzero initial acceleration; unlike v^2/(2*dec), this also covers
 * triangular jerk braking. Pure command kinematics, not a mechanical model. */
static double pos_braking_distance(double v, double a, double dec, double jerk)
{
    double b, t1, t2 = 0.0, t3, x = 0.0, t;
    if (v < 0.0) v = 0.0;
    if (a < 0.0 && v < a * a / (2.0 * jerk)) {
        /* Already too much negative a to stop without crossing v=0. Bound the
         * positive excursion while recovering a with +J; never sqrt a negative. */
        t = (-a - sqrt(a * a - 2.0 * jerk * v)) / jerk;
        return v * t + 0.5 * a * t * t + jerk * t * t * t / 6.0;
    }
    if (a < -dec) {
        /* Online reduction of PDEC: release an existing excessive deceleration
         * at +J before using the new limit; do not pretend a can jump. */
        t = (-dec - a) / jerk;
        x = v * t + 0.5 * a * t * t + jerk * t * t * t / 6.0;
        v += a * t + 0.5 * jerk * t * t;
        a = -dec;
    }
    b = sqrt(jerk * v + 0.5 * a * a);
    if (b > dec) {
        b = dec;
        t2 = (v + (a * a - 2.0 * b * b) / (2.0 * jerk)) / b;
    }
    t1 = (a + b) / jerk;
    t3 = b / jerk;
    x += v * t1 + 0.5 * a * t1 * t1 - jerk * t1 * t1 * t1 / 6.0;
    v += a * t1 - 0.5 * jerk * t1 * t1;
    x += v * t2 - 0.5 * b * t2 * t2;
    v -= b * t2;
    x += v * t3 - 0.5 * b * t3 * t3 + jerk * t3 * t3 * t3 / 6.0;
    return x > 0.0 ? x : 0.0;
}

static double pos_cascade_command(uint8_t axis, PosCtrl_State_t *s, double requested,
                                  double error, double measured_velocity,
                                  float vmax, float acc, float dec, float jerk, float hold_speed)
{
    double a = s->cmd_acc;
    double next = pos_command_step(s->cmd_vel, &a, requested, vmax, acc, dec, jerk);
    const int brake_envelope =
        (axis == 0u && POS_CTRL_CH0_BRAKE_ENVELOPE &&
         (!POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE || s->phase_idx < s->phase_count)) ||
        (axis == 2u && POS_CTRL_CH2_SCURVE_CASCADE_ENABLE);
    double direction = next > 0.0 ? 1.0 : next < 0.0 ? -1.0 : 0.0;
    if (brake_envelope && direction != 0.0) {
        double closing = direction * measured_velocity;
        double distance = direction * error;
        double travel, stop_speed = fabs(next), stop_acc = direction * a;
        if (closing < fabs(s->cmd_vel)) closing = fabs(s->cmd_vel);
        /* Position ISR -> next velocity ISR -> FPGA DAC refresh: reserve two
         * software ticks, plus one encoder count. No guessed motor time constant. */
        travel = 2.0 * POS_DT * closing + 360.0 / POS_CTRL_ENC_MODULO;
        /* A lagging speed loop may still be moving faster than its reduced
         * command. Do not credit it with command deceleration it has not achieved.
         * At low speed use command state only: 1ms encoder differentiation noise
         * must not block sub-arcsecond corrections. */
        if (direction * measured_velocity > stop_speed &&
            direction * measured_velocity > hold_speed) {
            stop_speed = direction * measured_velocity;
            if (stop_acc < 0.0) stop_acc = 0.0;
        }
        if (distance < travel + pos_braking_distance(stop_speed, stop_acc, dec, jerk)) {
            a = s->cmd_acc;
            next = pos_command_step(s->cmd_vel, &a, 0.0, vmax, acc, dec, jerk);
        }
    }
    s->cmd_acc = a;
    return next;
}

#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
static double pos_terminal_motion(PosCtrl_State_t *s, const FPGA_IO_Enc_t *enc,
                                  int consecutive_only)
{
    if (consecutive_only && s->terminal_samples != 0u &&
        (uint16_t)(enc->sample_seq - s->terminal_last_seq) != 1u) {
        s->terminal_index = s->terminal_samples = 0u;
    }
    s->terminal_last_seq = enc->sample_seq;
    const uint32_t previous = s->terminal_encoder[s->terminal_index];
    s->terminal_encoder[s->terminal_index] = enc->position;
    if (++s->terminal_index == POS_TERMINAL_CONFIRM_MS) s->terminal_index = 0u;
    if (s->terminal_samples < POS_TERMINAL_CONFIRM_MS) {
        ++s->terminal_samples;
        return 0.0;
    }
    const uint32_t delta = (enc->position - previous + POS_CTRL_ENC_MODULO / 2u) &
                           (POS_CTRL_ENC_MODULO - 1u);
    const int32_t signed_delta = (int32_t)delta - (int32_t)(POS_CTRL_ENC_MODULO / 2u);
    return signed_delta * (360.0 / POS_CTRL_ENC_MODULO) /
           (POS_DT * POS_TERMINAL_CONFIRM_MS);
}
#endif

static void pos_hold(PosCtrl_State_t *s, double error, float speed,
                     const PosCtrl_TerminalConfig *terminal)
{
    if (!terminal->hold_enabled || s->phase_idx < s->phase_count ||
        fabs(error) >= 0.75 * terminal->window ||
        speed > POS_CTRL_MICRO_V_ENTER) {
        s->hold_active = 0u;
        s->hold_count = 0u;
        s->hold_warmup_ms = 0u;
    } else if (!s->hold_active) {
        /* Keep continuous PI while the travel bias adapts to stationary load.
         * This eligibility timer does not delay the reference or arrival flag.
         * Saturate it; small feedback-brake overrides must not restart it. */
        if (s->hold_warmup_ms < terminal->hold_warmup_ms) {
            ++s->hold_warmup_ms;
            s->hold_count = 0u;
            return;
        }
        if (fabs(error) <= 0.5 * terminal->window && speed <= terminal->hold_speed &&
            fabs(s->cmd_vel) <= 0.005 && fabs(s->cmd_acc) <= 0.1) {
            if (s->hold_count < terminal->hold_ms) ++s->hold_count;
            if (s->hold_count >= terminal->hold_ms) s->hold_active = 1u;
        } else s->hold_count = 0u;
    }
}

/* Terminal recovery only unwinds an opposing I bias at a bounded extra rate.
 * Progress is checked on a 16ms first-order error estimate so a few raw
 * encoder jitter counts cannot keep restarting the stall timer. This estimate
 * is diagnostic gating only; it never replaces the position control error. */
static void pos_recovery(uint8_t axis, PosCtrl_State_t *s, double error,
                         float speed, const PosCtrl_TerminalConfig *terminal)
{
    int8_t direction = 0;
    if (!terminal->recovery_enabled) {
        VelCtrl_SetBiasRecoveryAxis(axis, 0);
        return;
    }
    s->recovery_filtered_error += terminal->recovery_filter_alpha * (error - s->recovery_filtered_error);
    if (s->phase_idx < s->phase_count || s->hold_active ||
        fabs(s->recovery_filtered_error) <= 0.5 * terminal->window ||
        fabs(error) > terminal->recovery_max_error ||
        speed > 0.05f || fabs(s->cmd_vel) > 0.1 || fabs(s->cmd_acc) > 0.1 ||
        PosRecovery_Progressed(s->recovery_anchor_error, s->recovery_filtered_error,
                              terminal->recovery_progress)) {
        s->recovery_still_ms = 0u;
        s->recovery_anchor_error = s->recovery_filtered_error;
    } else {
        /* Follow motion away without resetting the elapsed timer. Returning
         * towards the target can then cancel recovery from the latest extreme,
         * rather than having to regain an older, better position first. */
        if (fabs(s->recovery_filtered_error) > fabs(s->recovery_anchor_error))
            s->recovery_anchor_error = s->recovery_filtered_error;
        if (s->recovery_still_ms < terminal->recovery_ms) ++s->recovery_still_ms;
        if (s->recovery_still_ms >= terminal->recovery_ms) direction = error > 0.0 ? 1 : -1;
    }
    VelCtrl_SetBiasRecoveryAxis(axis, direction);
}

/* 终段状态复位（进入微步区时调用） */
static int pos_micro_enabled(uint8_t axis)
{
    return POS_CTRL_MICRO_ENABLE && (axis == 0u ? POS_CTRL_CH0_MICRO_ENABLE != 0u :
                                                 !POS_CTRL_CH2_SCURVE_CASCADE_ENABLE);
}

#if POS_CTRL_MICRO_ENABLE
static void pos_fine_reset(PosCtrl_State_t *s)
{
    s->push = 0u;
    s->fine_t = POS_CTRL_MICRO_REST_MS;
    s->dir = 0.0f;
    s->u = POS_CTRL_MICRO_U;
    s->ang0 = 0.0f;
}
#endif

static int pos_terminal_brake_enabled(uint8_t axis)
{
    if (axis == 2u) return POS_CTRL_CH2_SCURVE_CASCADE_ENABLE != 0u;
    return axis == 0u && POS_CTRL_CH0_TERMINAL_BRAKE_ACTIVE &&
           !PosCtrl_DirectAxis(axis) && (!POS_CTRL_MICRO_ENABLE || !POS_CTRL_CH0_MICRO_ENABLE);
}

void PosCtrl_InitAxis(uint8_t axis)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return;

    s->target = 0.0f;
    s->vmax = PosCtrl_DirectAxis(axis) ? POS_DIRECT_DEF_VMAX_DPS : POS_CTRL_DEF_VMAX;
    s->acc = POS_CTRL_DEF_ACC;
    s->dec = POS_CTRL_DEF_DEC;
    s->jerk = POS_CTRL_DEF_JERK;
    s->ref_pos = s->ref_vel = s->ref_acc = s->goal = 0.0;
    s->reference_scurve = axis == 0u ? POS_CTRL_CH0_SCURVE != 0u :
                                      POS_CTRL_CH2_SCURVE_CASCADE_ENABLE != 0u;
    s->phase_count = s->phase_idx = 0u;
    s->planned_target = 0.0f;
    s->planned_vmax = s->vmax;
    s->planned_acc = s->acc;
    s->planned_dec = s->dec;
    s->planned_jerk = s->jerk;
    s->cmd_vel = s->cmd_acc = 0.0f;
    s->terminal_brake_active = 0u;
    s->terminal_release_remaining_ms = 0u;
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
    s->terminal_index = s->terminal_samples = 0u;
#endif
    s->hold_active = 0u;
    s->hold_count = 0u;
    s->hold_warmup_ms = 0u;
    s->recovery_still_ms = 0u;
    s->recovery_anchor_error = 0.0;
    s->recovery_filtered_error = 0.0;
    VelCtrl_SetBiasRecoveryAxis(axis, 0);
    s->ref_pos_pub = s->ref_vel_pub = 0.0f;
    s->zone = 0u;                        /* 0=行程 */
    s->push = 0u;
    s->dir = 0.0f;
    s->u = POS_CTRL_MICRO_U;
    s->ang0 = 0.0f;
    s->fine_t = 0u;
    s->out_v = 0.0f;
    s->active_prev = 0u;
    s->kp = POS_CTRL_DEF_KP;
    s->ki = POS_CTRL_DEF_KI;
    s->kd = POS_CTRL_DEF_KD;
    s->still_cnt = 0u;
    s->in_pos = 0u;
    s->hist_idx = 0u;
    s->stops = 0u;
    PosDirect_Init(&s->direct);
    s->direct_entry_bias=0.0f;
    s->direct_progress_anchor=0.0;s->direct_stall_ms=0u;
    for (uint16_t i = 0u; i < POS_CTRL_STAT_N; ++i) {
        s->hist[i] = 0.0f;
    }
}

void PosCtrl_RebaseFeedbackAxis(uint8_t axis)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return;

    s->target = wrap360(enc_deg(FPGA_IO_ENC_Data(axis)));
    PosCtrl_1msIsrAxis(axis, 0u);
}

void PosCtrl_1msIsrAxis(uint8_t axis, uint8_t active)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return;
    /* Keep planner, arrival timer, arrival flag and the active DAC owner intact. */
    if (VelCtrl_FeedbackHeldAxis(axis)) return;
    s->terminal_brake_active = 0u;

    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(axis);
    const float angle = enc_deg(e);
    const float target = s->target; /* 同拍使用一致的邮箱快照 */
    const float vmax = s->vmax;
    const float acc = s->acc;
    const float dec = s->dec;
    const float jerk = s->jerk;
    const float err = wrap180(target - angle);
    const float aerr = (err >= 0.0f) ? err : -err;
    const int ch2_scurve_cascade = axis == 2u && POS_CTRL_CH2_SCURVE_CASCADE_ENABLE;
    const int terminal_cascade = (axis == 0u || ch2_scurve_cascade) &&
                                 !PosCtrl_DirectAxis(axis) && !pos_micro_enabled(axis);
    const PosCtrl_TerminalConfig *const terminal = &s_terminal[axis == 2u];
    const double terminal_window = terminal->window;
    const double precise_error = pos_encoder_error(target, e->position);
    VelCtrl_Status_t vc;
    float avel;
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
    double terminal_motion = 0.0;
#endif

    VelCtrl_GetStatusAxis(axis, &vc);
    /* Clear the next-cycle request on every path. The terminal cascade opts in. */
    VelCtrl_SetIntegralDeadbandAxis(axis, 0.0f);
    avel = (vc.vel_dps >= 0.0f) ? vc.vel_dps : -vc.vel_dps;
    /* 失活：清终段状态（DAC输出归vel_ctrl——其停机路径已归零） */
    if (active == 0u) {
        s->terminal_release_remaining_ms = 0u;
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
        s->terminal_index = s->terminal_samples = 0u;
#endif
        s->recovery_still_ms = 0u;
        VelCtrl_SetBiasRecoveryAxis(axis, 0);
        s->hold_active = 0u;
        s->hold_count = 0u;
        s->hold_warmup_ms = 0u;
        VelCtrl_SetIntegratorHoldAxis(axis, 0u);
        if (s->active_prev != 0u && !PosCtrl_DirectAxis(axis) && !ch2_scurve_cascade) {
            FPGA_IO_DAC_WriteIsr(axis, pos_volt_to_code(0.0f));
        }
        s->active_prev = 0u;
        s->ref_pos = s->goal = angle;
        s->ref_vel = s->ref_acc = 0.0;
        s->phase_count = s->phase_idx = 0u;
        s->cmd_vel = 0.0f;
        s->cmd_acc = 0.0f;
        s->ref_pos_pub = angle;
        s->ref_vel_pub = 0.0f;
        s->zone = 0u;
        s->push = 0u;
        s->dir = 0.0f;
        s->u = POS_CTRL_MICRO_U;
        s->ang0 = 0.0f;
        s->fine_t = 0u;
        s->out_v = 0.0f;
        s->still_cnt = 0u;
        s->in_pos = 0u;
        if(PosCtrl_DirectAxis(axis))PosDirect_Reset(&s->direct,0.0f);
        s->direct_stall_ms=0u;
        VelCtrl_SetOutputHoldAxis(axis, 0u);
        return;
    }
    if (s->active_prev == 0u) {
        if(PosCtrl_DirectAxis(axis))PosDirect_Reset(&s->direct,s->direct_entry_bias);
        s->direct_progress_anchor=(double)e->position*360.0/POS_CTRL_ENC_MODULO;
        s->direct_stall_ms=0u;
        s->recovery_still_ms = 0u;
        s->recovery_anchor_error = precise_error;
        s->recovery_filtered_error = precise_error;
        VelCtrl_SetBiasRecoveryAxis(axis, 0);
        s->hold_active = 0u;
        s->hold_count = 0u;
        s->hold_warmup_ms = 0u;
        VelCtrl_SetIntegratorHoldAxis(axis, 0u);
        s->ref_pos = angle;
        s->ref_vel = vc.vel_dps;
        s->ref_acc = 0.0;
        s->cmd_vel = vc.target_ramp;
        s->cmd_acc = 0.0f;
        s->goal = s->ref_pos + wrap180(target - angle);
        s->planned_target = target;
        s->planned_vmax = vmax;
        s->planned_acc = acc;
        s->planned_dec = dec;
        s->planned_jerk = jerk;
        pos_plan_build(s, vmax, acc, dec, jerk, terminal->release_window_ms);
        s->zone = 0u;
        /* CH2 cascade keeps the velocity PID and its load-supporting output
         * across the mode handover. There is no second DAC writer to clear. */
        if (!ch2_scurve_cascade) VelCtrl_ResetIntegratorAxis(axis);
    } else if (target != s->planned_target || vmax != s->planned_vmax ||
               acc != s->planned_acc || dec != s->planned_dec ||
               (s->reference_scurve && jerk != s->planned_jerk)) {
        s->recovery_still_ms = 0u;
        s->recovery_anchor_error = precise_error;
        s->recovery_filtered_error = precise_error;
        VelCtrl_SetBiasRecoveryAxis(axis, 0);
        s->hold_active = 0u;
        s->hold_count = 0u;
        s->hold_warmup_ms = 0u;
        VelCtrl_SetIntegratorHoldAxis(axis, 0u);
        if (target != s->planned_target) {
            /* 目标只在ISR改规划，保持规划位置/速度连续；单圈最短路径。 */
            s->goal = s->ref_pos + wrap180(target - (float)s->ref_pos);
            s->still_cnt = 0u;
            s->in_pos = 0u;
        }
        s->planned_target = target;
        s->planned_vmax = vmax;
        s->planned_acc = acc;
        s->planned_dec = dec;
        s->planned_jerk = jerk;
        pos_plan_build(s, vmax, acc, dec, jerk, terminal->release_window_ms);
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
        if (ch2_scurve_cascade) s->terminal_index = s->terminal_samples = 0u;
#endif
        s->zone = 0u;
        s->push = 0u;
    }
    s->active_prev = 1u;
    pos_plan_step(s);
    const int terminal_release_open = terminal->release_window_ms == 0u ||
                                      s->terminal_release_remaining_ms != 0u;
    if (terminal->deadband_enabled && terminal_cascade && s->phase_idx >= s->phase_count &&
        s->terminal_release_remaining_ms != 0u)
        --s->terminal_release_remaining_ms;
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
    if ((axis == 0u && POS_CTRL_CH0_PROJECTED_BRAKE_ACTIVE) || ch2_scurve_cascade) {
        const int feedback_valid = ch2_scurve_cascade ? FPGA_IO_ENC_FeedbackValid(e) :
            e->online && !(e->status & ((1u << 4) | (1u << 9)));
        if (s->phase_idx >= s->phase_count && !vc.watchdog && feedback_valid) {
            /* 序号在丢弃坏帧时可能连续，但这批位置不再连续覆盖20个1ms拍。 */
            if (FPGA_IO_ENC_SyncClosedLoop(axis) && VelCtrl_FeedbackSpanMsAxis(axis) != 1u)
                s->terminal_index = s->terminal_samples = 0u;
            terminal_motion = pos_terminal_motion(s, e, ch2_scurve_cascade);
        } else {
            s->terminal_index = s->terminal_samples = 0u;
        }
    }
#endif
    if (terminal_cascade) {
        pos_hold(s, precise_error, avel, terminal);
        VelCtrl_SetIntegratorHoldAxis(axis, s->hold_active);
    }
    if ((axis == 0u && !PosCtrl_DirectAxis(axis)) || terminal_cascade)
        pos_recovery(axis, s, precise_error, avel, terminal);

    /* 区选择（位置滞回+速度门控）：未降到低速前保持级联速度环，
     * 让速度环继续完成制动，避免微步直写阶段承接较大惯性。 */
#if POS_CTRL_MICRO_ENABLE
    if (!pos_micro_enabled(axis)) {
        /* The cascaded axis keeps its inner-loop load-supporting integral/output even
         * inside the final position band. Do not hand DAC ownership to pulses. */
        s->zone = 0u;
    } else if (s->zone == 0u && s->phase_idx >= s->phase_count &&
        aerr <= POS_CTRL_MICRO_ENTER && avel <= POS_CTRL_MICRO_V_ENTER &&
        s->cmd_vel == 0.0 && s->cmd_acc == 0.0) {
        s->zone = 1u;
        pos_fine_reset(s);
    } else if (s->zone == 1u && aerr > POS_CTRL_MICRO_EXIT) {
        s->zone = 0u;
    }
#else
    /* 编译期禁止微步时，强制保持行程级联区，速度环始终负责DAC输出。 */
    s->zone = 0u;
#endif

    if (PosCtrl_DirectAxis(axis)) {
        uint8_t fault=0u;
        double track=s->ref_pos-(double)e->position*360.0/POS_CTRL_ENC_MODULO;
        double progress=(double)e->position*360.0/POS_CTRL_ENC_MODULO-s->direct_progress_anchor;
        if(progress>=180.0)progress-=360.0;else if(progress< -180.0)progress+=360.0;
        if(track>=180.0)track-=360.0;
        else if(track< -180.0)track+=360.0;
        if(fabs(track)<=POS_DIRECT_STALL_ERROR_DEG||fabs(progress)>=POS_DIRECT_STALL_PROGRESS_DEG) {
            s->direct_stall_ms=0u;s->direct_progress_anchor=(double)e->position*360.0/POS_CTRL_ENC_MODULO;
        } else if(s->direct_stall_ms<POS_DIRECT_STALL_MS)++s->direct_stall_ms;
        if(!vc.enabled||vc.watchdog||!e->online||(e->status&((1u<<4)|(1u<<9))))fault=3u;
        else if(!isfinite(vc.vel_dps)||avel>POS_DIRECT_SPEED_TRIP_DPS)fault=2u;
        else if(s->direct_stall_ms>=POS_DIRECT_STALL_MS)fault=4u;
        else if(PosDirect_Step(&s->direct,track,(float)s->ref_vel-vc.vel_dps)!=0)fault=1u;
        if(fault) {
            VelCtrl_EnableAxis(axis,0u);
            s->direct.ready=0u;s->direct.fault=fault;
            s->direct.output=0.0f;s->out_v=0.0f;s->in_pos=0u;
            FPGA_IO_DAC_WriteIsr(axis,pos_volt_to_code(0.0f));
            return;
        }
        /* Reference trajectory feeds position PID directly. No second velocity
         * ramp, braking envelope, microstep, I-hold or bias-recovery stage. */
        s->cmd_vel=s->ref_vel;s->cmd_acc=s->ref_acc;
        VelCtrl_SetTargetFastAxis(axis,(float)s->ref_vel);
        s->out_v=s->direct.output;
        VelCtrl_PublishExternalOutputAxis(axis,s->out_v);
        FPGA_IO_DAC_WriteIsr(axis,pos_volt_to_code(FPGA_IO_DAC_Voltage(axis,s->out_v)));
    } else if (s->zone == 0u) {
        /* 行程段必须交还DAC给速度内环。此函数运行在VelCtrl_1msIsr之后，
         * 状态对下一拍生效；若仍保持hold=1，速度环不会写DAC，位置无法动。 */
        VelCtrl_SetOutputHoldAxis(axis, 0u);
        /* 规划速度前馈+规划位置误差修正；D仅阻尼速度偏差。
         * 若沿用-Kd×实际速度，会抵消正常规划匀速，无法按设定速度运行。 */
        float track_err = (axis == 0u || ch2_scurve_cascade) ?
                          (float)pos_encoder_error(s->ref_pos, e->position) :
                          wrap180(s->ref_pos_pub - angle);
        float w = s->ref_vel_pub + s->kp * track_err -
                  s->kd * (vc.vel_dps - s->ref_vel_pub);
        if (!(w >= -FLT_MAX && w <= FLT_MAX)) {
            VelCtrl_StopFaultAxis(axis);
            s->out_v = 0.0f;
            s->still_cnt = 0u;
            s->in_pos = 0u;
            return;
        }
        if (w > vmax) w = vmax;
        if (w < -vmax) w = -vmax;
        /* 微步候选区先经相同jerk限制平滑收速，速度/加速度均归零后
         * 才能在下一拍交给微步，禁止入口直接清掉尚在运动的指令。 */
#if POS_CTRL_MICRO_ENABLE
        if (pos_micro_enabled(axis) && s->phase_idx >= s->phase_count &&
            aerr <= POS_CTRL_MICRO_ENTER && avel <= POS_CTRL_MICRO_V_ENTER) {
            w = 0.0f;
        }
#endif
        if (axis == 0u || ch2_scurve_cascade) {
            /* Hold only freezes I growth. Keep position stiffness and velocity
             * damping active inside the hold band instead of overriding P to zero. */
#if POS_CTRL_CH0_TERMINAL_BRAKE_ACTIVE || POS_CTRL_CH2_SCURVE_CASCADE_ENABLE
            const double previous_velocity = s->cmd_vel;
            const double previous_acceleration = s->cmd_acc;
#endif
            s->cmd_vel = pos_cascade_command(axis, s, w, precise_error, vc.vel_dps,
                                            vmax, acc, dec, jerk, terminal->hold_speed);
#if POS_CTRL_CH0_TERMINAL_BRAKE_ACTIVE || POS_CTRL_CH2_SCURVE_CASCADE_ENABLE
            if (pos_terminal_brake_enabled(axis) &&
                s->phase_idx >= s->phase_count &&
                fabs(precise_error) <= terminal->recovery_max_error &&
                avel <= POS_CTRL_MICRO_V_ENTER &&
                fabs(s->cmd_vel) <= POS_CTRL_MICRO_V_ENTER) {
                double selected;
                int braking = axis == 0u && fabsf(w) <= POS_CTRL_MICRO_V_ENTER &&
                    PosTerminal_Select(precise_error, vc.vel_dps, s->cmd_vel, w,
                        vmax, terminal_window,
                        PosTerminal_FeedbackSpanSeconds(axis == 0u && VEL_CTRL_CH0_AVERAGE_ENABLE,
                                                        VEL_CTRL_CH0_AVERAGE_MS),
                        terminal->encoder_count_deg, &selected);
#if POS_CTRL_PROJECTED_BRAKE_ACTIVE
                const double terminal_speed = fabs(terminal_motion);
                if (!braking && terminal_speed >= POS_TERMINAL_MIN_TRAVEL_SPEED &&
                    terminal_speed <= POS_CTRL_MICRO_V_ENTER) {
                    /* If the nominal stop would pass the limit, do not wait for
                     * normal position feedback to request zero approach speed. */
                    const double requested = ch2_scurve_cascade && w * terminal_motion > 0.0 ? 0.0 : w;
                    const double physical_motion = e->direction_reversed ? -terminal_motion : terminal_motion;
                    const double delay = 2.0 * POS_DT +
                        (axis == 0u ? PosTerminal_BrakingAllowanceSeconds(physical_motion) : 0.0);
                    const double predicted_stop = pos_braking_distance(terminal_speed, 0.0, dec, jerk) +
                        terminal_speed * delay +
                        terminal->encoder_count_deg;
                    braking = PosTerminal_SelectProjected(precise_error, vc.vel_dps, terminal_motion,
                        s->cmd_vel, requested, terminal_window, predicted_stop, &selected);
                }
#endif
                if (braking) {
                    if (ch2_scurve_cascade) {
                        /* Re-shape from the previous tick, so the extra brake
                         * neither takes a second step nor bypasses jerk/accel. */
                        const double governed = s->cmd_vel;
                        s->cmd_vel = previous_velocity;
                        s->cmd_acc = previous_acceleration;
                        s->cmd_vel = pos_cascade_command(axis, s, selected, precise_error,
                                                         vc.vel_dps, vmax, acc, dec, jerk,
                                                         terminal->hold_speed);
                        braking = s->cmd_vel != governed;
                    } else {
                        /* Preserve the calibrated CH0 handover and rebase to
                         * the command actually sent on this axis. */
                        s->cmd_vel = selected;
                        s->cmd_acc = 0.0;
                    }
                }
                if (braking) {
                    s->terminal_brake_active = 1u;
                    s->hold_active = 0u;
                    s->hold_count = 0u;
                    /* Keep learned I/load bias; permit normal I unwinding. */
                    VelCtrl_SetIntegratorHoldAxis(axis, 0u);
                }
            }
#endif
        } else s->cmd_vel = pos_command_step(s->cmd_vel, &s->cmd_acc, w, vmax, acc, dec, jerk);
        VelCtrl_SetTargetFastAxis(axis, s->cmd_vel);
        VelCtrl_MarkTerminalBrakeAxis(axis, s->terminal_brake_active);
        if (terminal->deadband_enabled && terminal_cascade &&
            s->phase_idx >= s->phase_count &&
            fabs(precise_error) <= terminal->recovery_max_error &&
            fabs(s->cmd_vel) <= POS_CTRL_MICRO_V_ENTER) {
            VelCtrl_SetIntegralDeadbandAxis(axis,
                (float)((double)s->kp * (0.5 * terminal_window + 1e-6)));
            /* Use the existing inner-band and low-speed gates. An arrival
             * dropout cannot restart the finite window or clear the I bias. */
            VelCtrl_SetTerminalReleaseAxis(axis,
                (fabs(precise_error) <= 0.5 * terminal_window + 1e-6 &&
                 avel <= POS_CTRL_MICRO_V_ENTER && terminal_release_open) ? 1u : 0u);
        }
        s->out_v = vc.out_v; /* 本拍速度环已按上一拍指令写DAC，发布真实内环输出 */
    } else {
        /* ---- 微步段：旁路内环，直接电压 ---- */
        float v_out = 0.0f;

        /* 微步直写对应轴DAC时屏蔽该轴内环，确保每轴DAC单一写者。 */
        VelCtrl_SetOutputHoldAxis(axis, 1u);
        s->cmd_vel = 0.0f;
        s->cmd_acc = 0.0f;
        VelCtrl_SetTargetFastAxis(axis, 0.0f);
        if (aerr <= POS_CTRL_MICRO_DEADBAND) {
            v_out = 0.0f;                   /* 带内：0V静摩擦锁定 */
            s->push = 0u;
            s->fine_t = POS_CTRL_MICRO_REST_MS;
            if (s->u > POS_CTRL_MICRO_U) {
                s->u = POS_CTRL_MICRO_U;
            }
        } else if (s->push == 0u) {
            v_out = 0.0f;
            s->fine_t++;
            if (s->fine_t >= POS_CTRL_MICRO_REST_MS) {
                s->push = 1u;
                s->fine_t = 0u;
                s->dir = (err >= 0.0f) ? 1.0f : -1.0f;
                s->ang0 = angle;
            }
        } else {
            /* 编码器角度按单圈回绕；用最短环绕差，避免跨0/360度时把
             * 约360度的数值跳变误判成单步位移已达上限。 */
            float disp = wrap180(angle - s->ang0);

            v_out = s->dir * s->u;
            s->fine_t++;
            if (disp < 0.0f) disp = -disp;
            if (disp >= POS_CTRL_MICRO_CAP) {
                /* 已走满一步：本拍立即撤电压。原来本拍仍写s_u，会多推
                 * 整整1ms（约再走1个CAP），使单步位移接近2×CAP并造成
                 * 固定单向过冲，终段残差总停在死区边界上。 */
                v_out = 0.0f;
                if (s->u > POS_CTRL_MICRO_U) {   /* 走满一步：降压 */
                    s->u -= POS_CTRL_MICRO_U_ESC;
                }
                s->push = 0u;
                s->fine_t = 0u;
            } else if (s->fine_t >= POS_CTRL_MICRO_TMAX_MS) {
                s->u += POS_CTRL_MICRO_U_ESC;    /* 堵转：升压重试 */
                if (s->u > POS_CTRL_MICRO_U_MAX) {
                    s->u = POS_CTRL_MICRO_U_MAX;
                }
                s->push = 0u;
                s->fine_t = 0u;
            } else if (vc.vel_dps > POS_CTRL_MICRO_V_ABORT ||
                       vc.vel_dps < -POS_CTRL_MICRO_V_ABORT) {
                s->u = POS_CTRL_MICRO_U;         /* 失控保护：降压回基准 */
                s->push = 0u;
                s->fine_t = 0u;
            }
        }
        s->out_v = v_out;
        FPGA_IO_DAC_WriteIsr(axis, pos_volt_to_code(FPGA_IO_DAC_Voltage(axis, v_out)));
    }

    /* Preserve encoder count precision at the arrival boundary. */
    const double arrival_error = precise_error;
    if (s->phase_idx >= s->phase_count && fabs(arrival_error) <= POS_CTRL_ARRIVAL_TOL_DEG &&
        avel <= POS_CTRL_MICRO_V_ENTER) {
        if (s->still_cnt < POS_CTRL_SETTLE_MS) s->still_cnt++;
    } else {
        s->still_cnt = 0u;
    }
    if (s->in_pos == 0u && s->still_cnt >= POS_CTRL_SETTLE_MS) {
        s->hist[s->hist_idx] = ch2_scurve_cascade ? (float)arrival_error : err;
        s->hist_idx = (uint16_t)((s->hist_idx + 1u) % POS_CTRL_STAT_N);
        if (s->stops != 0xFFFFFFFFu) s->stops++;
    }
    s->in_pos = (s->still_cnt >= POS_CTRL_SETTLE_MS) ? 1u : 0u;
}

void PosCtrl_SetTargetPosAxis(uint8_t axis, float deg)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return;

    if (!isfinite(deg)) return;
    if (deg > POS_CTRL_TARGET_LIMIT)  deg = POS_CTRL_TARGET_LIMIT;
    if (deg < 0.0f)                   deg = 0.0f;
    s->target = wrap360(deg);
}

int PosCtrl_SetPidPAxis(uint8_t axis, float kp, float ki, float kd)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return -1;

    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f) {
        return -1;
    }
    s->kp = kp;
    s->ki = ki;                              /* 预留 */
    s->kd = kd;                              /* 相对规划速度的阻尼 */
    return 0;
}

int PosCtrl_SetVMaxAxis(uint8_t axis, float dps)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return -1;

    if (!isfinite(dps) || dps < POS_CTRL_MOTION_MIN || dps > POS_CTRL_W_LIMIT ||
        (PosCtrl_DirectAxis(axis)&&dps>POS_DIRECT_PLAN_VMAX_DPS))
        return -1;
    s->vmax = dps;
    return 0;
}

int PosCtrl_SetAccAxis(uint8_t axis, float dps2)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return -1;

    if (!isfinite(dps2) || dps2 < POS_CTRL_MOTION_MIN || dps2 > POS_CTRL_ACCEL_LIMIT ||
        (PosCtrl_DirectAxis(axis)&&dps2>10.0f))
        return -1;
    s->acc = dps2;
    return 0;
}

int PosCtrl_SetDecAxis(uint8_t axis, float dps2)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return -1;

    if (!isfinite(dps2) || dps2 < POS_CTRL_MOTION_MIN || dps2 > POS_CTRL_ACCEL_LIMIT ||
        (PosCtrl_DirectAxis(axis)&&dps2>10.0f))
        return -1;
    s->dec = dps2;
    return 0;
}

int PosCtrl_SetJerkAxis(uint8_t axis, float dps3)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return -1;

    if (!isfinite(dps3) || dps3 < POS_CTRL_MOTION_MIN || dps3 > POS_CTRL_JERK_LIMIT ||
        (PosCtrl_DirectAxis(axis)&&dps3>10.0f))
        return -1;
    s->jerk = dps3;
    return 0;
}

void PosCtrl_GetStatusAxis(uint8_t axis, PosCtrl_Status_t *st)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (st == 0) return;
    if (s == 0) {
        memset(st, 0, sizeof(*st));
        return;
    }

    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(axis);		
    float angle = enc_deg(e);

    st->active = s->active_prev;
    st->zone = PosCtrl_DirectAxis(axis)?3u:s->hold_active ? 2u : s->zone;
    st->in_position = s->in_pos;
    st->target = s->target;
    st->err = axis == 2u ?
              (float)pos_encoder_error(s->target, e->position) : wrap180(s->target - angle);
    st->out_v = s->out_v;
    st->vmax = s->vmax;
    st->acc = s->acc;
    st->dec = s->dec;
    st->jerk = s->jerk;
    st->ref_pos = s->ref_pos_pub;
    st->ref_vel = s->ref_vel_pub;
    st->profile_busy = (s->phase_idx < s->phase_count) ? 1u : 0u;
    st->ref_acc=(float)s->ref_acc;
    st->direct_fault=PosCtrl_DirectAxis(axis)?s->direct.fault:0u;
    st->terminal_brake_enabled=pos_terminal_brake_enabled(axis)?1u:0u;
    st->terminal_brake_active=s->terminal_brake_active;
}

void PosCtrl_GetPosStatAxis(uint8_t axis, PosCtrl_PosStat_t *st)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (st == 0) return;
    if (s == 0) {
        memset(st, 0, sizeof(*st));
        return;
    }

    uint16_t n, i;
    float sum = 0.0f;

    st->stops = s->stops;
    n = (s->stops < POS_CTRL_STAT_N) ? (uint16_t)s->stops : (uint16_t)POS_CTRL_STAT_N;
    st->count = n;
    st->last = (n > 0u)
             ? s->hist[(uint16_t)((s->hist_idx + POS_CTRL_STAT_N - 1u) % POS_CTRL_STAT_N)]
             : 0.0f;
    if (n == 0u) {
        st->mean = 0.0f;
        st->min = 0.0f;
        st->max = 0.0f;
        st->range = 0.0f;
        st->sigma = 0.0f;
        return;
    }
    st->min = s->hist[0];
    st->max = s->hist[0];
    for (i = 0u; i < n; ++i) {
        sum += s->hist[i];
        if (s->hist[i] < st->min) st->min = s->hist[i];
        if (s->hist[i] > st->max) st->max = s->hist[i];
    }
    st->mean = sum / (float)n;
    st->range = st->max - st->min;
    {
        float ss = 0.0f;
        for (i = 0u; i < n; ++i) {
            float d = s->hist[i] - st->mean;
            ss += d * d;
        }
        st->sigma = sqrtf(ss / (float)n);
    }
}

void PosCtrl_ResetPosStatAxis(uint8_t axis)
{
    PosCtrl_State_t * const s = pos_state(axis);
    if (s == 0) return;

    uint16_t i;

    for (i = 0u; i < POS_CTRL_STAT_N; ++i) {
        s->hist[i] = 0.0f;
    }
    s->hist_idx = 0u;
    s->stops = 0u;
}

/* Legacy entrypoints address CH2. */
void PosCtrl_Init(void)
{
    PosCtrl_InitAxis(2u);
}

void PosCtrl_1msIsr(uint8_t active)
{
    PosCtrl_1msIsrAxis(2u, active);
}

void PosCtrl_SetTargetPos(float deg)
{
    PosCtrl_SetTargetPosAxis(2u, deg);
}

int PosCtrl_SetPidP(float kp, float ki, float kd)
{
    return PosCtrl_SetPidPAxis(2u, kp, ki, kd);
}

int PosCtrl_SetVMax(float dps)
{
    return PosCtrl_SetVMaxAxis(2u, dps);
}

int PosCtrl_SetAcc(float dps2)
{
    return PosCtrl_SetAccAxis(2u, dps2);
}

int PosCtrl_SetDec(float dps2)
{
    return PosCtrl_SetDecAxis(2u, dps2);
}

int PosCtrl_SetJerk(float dps3)
{
    return PosCtrl_SetJerkAxis(2u, dps3);
}

void PosCtrl_GetStatus(PosCtrl_Status_t *st)
{
    PosCtrl_GetStatusAxis(2u, st);
}

void PosCtrl_GetPosStat(PosCtrl_PosStat_t *st)
{
    PosCtrl_GetPosStatAxis(2u, st);
}

void PosCtrl_ResetPosStat(void)
{
    PosCtrl_ResetPosStatAxis(2u);
}


void PosCtrl_GetPidAxis(uint8_t axis,float pid[3]){
    PosCtrl_State_t *s=pos_state(axis);if(!pid)return;pid[0]=pid[1]=pid[2]=0;
    if(s){pid[0]=s->kp;pid[1]=s->ki;pid[2]=s->kd;}
}
