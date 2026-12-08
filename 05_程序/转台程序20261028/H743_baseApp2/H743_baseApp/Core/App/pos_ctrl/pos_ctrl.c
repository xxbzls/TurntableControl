/*=============================================================================
 * 位置运动规划+级联跟踪。规划及速度指令每1ms更新，随后下一拍速度PID
 * 使用该指令；微步直写DAC保持原调用顺序及输出互斥。
 * 目标/运动参数由主循环仅写对齐volatile float邮箱；规划状态仅ISR修改。
 * 规划采用分段恒加速度、精确跨段积分，支持三角形/梯形及途中反向。
 *=============================================================================*/
#include "pos_ctrl.h"
#include "../fpga_io/fpga_io.h"
#include "../vel_ctrl/vel_ctrl.h"
#include <math.h>

static float   s_kp = POS_CTRL_DEF_KP;
static float   s_ki = POS_CTRL_DEF_KI;   /* 预留（行程P环无需I） */
static float   s_kd = POS_CTRL_DEF_KD;   /* 实际速度相对规划速度的阻尼 */

static volatile float s_target;         /* 最终目标（°，[0,360)，主循环邮箱） */
static volatile float s_vmax = POS_CTRL_DEF_VMAX;
static volatile float s_acc = POS_CTRL_DEF_ACC;
static volatile float s_dec = POS_CTRL_DEF_DEC;
static volatile float s_jerk = POS_CTRL_DEF_JERK;

/* 规划状态只由ISR更新。double防止低速时位置增量小于单精度角度ULP。 */
#define POS_PLAN_PHASES 5u
#define POS_DT 0.001
static double s_ref_pos;
static double s_ref_vel;
static double s_goal;
static double s_phase_acc[POS_PLAN_PHASES];
static double s_phase_left[POS_PLAN_PHASES];
static uint8_t s_phase_count;
static uint8_t s_phase_idx;
static float s_planned_target;
static float s_planned_vmax, s_planned_acc, s_planned_dec;
static float s_cmd_vel;
static float s_cmd_acc;             /* 发送给速度内环的速度指令当前加速度 */
/* 对外发布单精度快照，主循环无需读取非原子的double状态。 */
static float s_ref_pos_pub, s_ref_vel_pub;
static uint8_t s_zone;                  /* 0=行程(级联) 1=微步(直写DAC) */

/* 微步直接电压状态 */
static uint8_t  s_push;                 /* 0=间歇 1=脉冲推进 */
static float    s_dir;                  /* 脉冲方向 */
static float    s_u;                    /* 脉冲电压（堵转自适应） */
static float    s_ang0;                 /* 脉冲起点角度 */
static uint16_t s_fine_t;               /* 区内计时（ms） */

static float   s_out_v;                 /* 当前输出电压 */
static uint8_t s_active_prev;

/* 到位 */
static uint16_t s_still_cnt;
static uint8_t  s_in_pos;

/* POSSTAT残差环形 */
static float    s_hist[POS_CTRL_STAT_N];
static uint16_t s_hist_idx;
static uint32_t s_stops;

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

static uint16_t pos_volt_to_code(float v)
{
    int c;
    if (v > 5.0f)  v = 5.0f;
    if (v < -5.0f) v = -5.0f;
    c = (int)((v + 5.0f) * 6553.5f);
    if (c < 0) c = 0;
    if (c > 65535) c = 65535;
    return (uint16_t)c;
}

/* 添加一个恒加速度段；最多为制动、加速、匀速、减速四段。 */
static void pos_plan_add(double acceleration, double seconds)
{
    if (seconds > 0.0 && s_phase_count < POS_PLAN_PHASES) {
        s_phase_acc[s_phase_count] = acceleration;
        s_phase_left[s_phase_count] = seconds;
        s_phase_count++;
    }
}

/* 从当前规划位置/速度重规划。当前速度朝反向或来不及刹停时，先按
 * PDEC停下（允许必要的规划过冲），然后再到新目标；不瞬间反向。 */
static void pos_plan_build(float vmax, float acc, float dec)
{
    double x = s_ref_pos;
    double v = s_ref_vel;
    double distance = s_goal - x;
    double direction = (distance >= 0.0) ? 1.0 : -1.0;
    double speed = direction * v;
    double peak, acc_distance, dec_distance;

    s_phase_count = 0u;
    s_phase_idx = 0u;
    if (speed < 0.0 || speed * speed / (2.0 * dec) > fabs(distance)) {
        double seconds = fabs(v) / dec;
        pos_plan_add((v > 0.0) ? -dec : dec, seconds);
        x += 0.5 * v * seconds;
        v = 0.0;
    }
    distance = s_goal - x;
    direction = (distance >= 0.0) ? 1.0 : -1.0;
    distance = fabs(distance);
    speed = direction * v;

    /* 在线降低最大速度：先按减速度降到新上限，不能直接裁掉当前速度。 */
    if (speed > vmax) {
        double seconds = (speed - vmax) / dec;
        pos_plan_add(-direction * dec, seconds);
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
    pos_plan_add(direction * acc, (peak - speed) / acc);
    if (peak > 0.0 && distance > acc_distance + dec_distance) {
        pos_plan_add(0.0, (distance - acc_distance - dec_distance) / peak);
    }
    pos_plan_add(-direction * dec, peak / dec);
    if (s_phase_count == 0u) {
        s_ref_pos = s_goal;
        s_ref_vel = 0.0;
    }
}

/* 在1ms内可跨越段边界，位置和速度连续；终点仅消除积分舍入误差。 */
static void pos_plan_step(void)
{
    double dt = POS_DT;
    while (dt > 0.0 && s_phase_idx < s_phase_count) {
        double left = s_phase_left[s_phase_idx];
        double t = (left < dt) ? left : dt;
        double a = s_phase_acc[s_phase_idx];
        s_ref_pos += s_ref_vel * t + 0.5 * a * t * t;
        s_ref_vel += a * t;
        dt -= t;
        s_phase_left[s_phase_idx] -= t;
        if (s_phase_left[s_phase_idx] <= 0.0) s_phase_idx++;
    }
    if (s_phase_idx >= s_phase_count) {
        s_ref_pos = s_goal;
        s_ref_vel = 0.0;
    }
    /* 同时平移目标，保留跨0/360度的既定方向和连续距离。 */
    while (s_ref_pos >= 360.0) { s_ref_pos -= 360.0; s_goal -= 360.0; }
    while (s_ref_pos < 0.0) { s_ref_pos += 360.0; s_goal += 360.0; }
    s_ref_pos_pub = wrap360((float)s_ref_pos);
    s_ref_vel_pub = (float)s_ref_vel;
}

/* 最终速度指令也做加减速限制；反向先减速到0，下一拍再反向加速。
 * 降低PVMAX时允许旧指令按PDEC逐步回到新上限，避免速度指令跳变。 */
static float pos_command_step(float current, float requested, float acc,
                               float dec, float jerk)
{
    float delta = requested - current;
    float limit;
    float target_acc;
    float da;
    float next;

    if (fabsf(delta) <= 0.000001f) {
        target_acc = 0.0f;
    } else {
        /* 同向增速用PACC；减速、跨零和反向均先用PDEC。 */
        if (current * requested >= 0.0f && fabsf(requested) > fabsf(current)) {
            limit = acc;
        } else {
            limit = dec;
        }
        target_acc = (delta > 0.0f) ? limit : -limit;
        /* 距离目标不足一个采样周期时，不引入额外位置过冲。 */
        if (fabsf(delta) < limit * (float)POS_DT) {
            target_acc = delta / (float)POS_DT;
        }
    }

    /* 对速度指令的加速度进行jerk限幅：acc(k+1)-acc(k)≤J*dt。 */
    da = jerk * (float)POS_DT;
    if (s_cmd_acc < target_acc - da) s_cmd_acc += da;
    else if (s_cmd_acc > target_acc + da) s_cmd_acc -= da;
    else s_cmd_acc = target_acc;

    next = current + s_cmd_acc * (float)POS_DT;
    if ((delta > 0.0f && next >= requested) ||
        (delta < 0.0f && next <= requested) ||
        fabsf(delta) <= 0.000001f) {
        s_cmd_acc = 0.0f;
        return requested;
    }
    return next;
}

/* 终段状态复位（进入微步区时调用） */
#if POS_CTRL_MICRO_ENABLE
static void pos_fine_reset(void)
{
    s_push = 0u;
    s_fine_t = POS_CTRL_MICRO_REST_MS;
    s_dir = 0.0f;
    s_u = POS_CTRL_MICRO_U;
    s_ang0 = 0.0f;
}
#endif

void PosCtrl_Init(void)
{
    s_target = 0.0f;
    s_vmax = POS_CTRL_DEF_VMAX;
    s_acc = POS_CTRL_DEF_ACC;
    s_dec = POS_CTRL_DEF_DEC;
    s_jerk = POS_CTRL_DEF_JERK;
    s_ref_pos = s_ref_vel = s_goal = 0.0;
    s_phase_count = s_phase_idx = 0u;
    s_planned_target = 0.0f;
    s_planned_vmax = s_vmax;
    s_planned_acc = s_acc;
    s_planned_dec = s_dec;
    s_cmd_vel = s_cmd_acc = 0.0f;
    s_ref_pos_pub = s_ref_vel_pub = 0.0f;
    s_zone = 0u;                        /* 0=行程 */
    s_push = 0u;
    s_dir = 0.0f;
    s_u = POS_CTRL_MICRO_U;
    s_ang0 = 0.0f;
    s_fine_t = 0u;
    s_out_v = 0.0f;
    s_active_prev = 0u;
    s_kp = POS_CTRL_DEF_KP;
    s_ki = POS_CTRL_DEF_KI;
    s_kd = POS_CTRL_DEF_KD;
    s_still_cnt = 0u;
    s_in_pos = 0u;
    s_hist_idx = 0u;
    s_stops = 0u;
    for (uint16_t i = 0u; i < POS_CTRL_STAT_N; ++i) {
        s_hist[i] = 0.0f;
    }
}

void PosCtrl_1msIsr(uint8_t active)
{
    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(2u);
    const float angle = enc_deg(e);
    const float target = s_target; /* 同拍使用一致的邮箱快照 */
    const float vmax = s_vmax;
    const float acc = s_acc;
    const float dec = s_dec;
    const float jerk = s_jerk;
    const float err = wrap180(target - angle);
    const float aerr = (err >= 0.0f) ? err : -err;
    VelCtrl_Status_t vc;
    float avel;

    VelCtrl_GetStatus(&vc);
    avel = (vc.vel_dps >= 0.0f) ? vc.vel_dps : -vc.vel_dps;
    /* 失活：清终段状态（DAC输出归vel_ctrl——其停机路径已归零） */
    if (active == 0u) {
        if (s_active_prev != 0u) {
            FPGA_IO_DAC_WriteIsr(2u, pos_volt_to_code(0.0f));
        }
        s_active_prev = 0u;
        s_ref_pos = s_goal = angle;
        s_ref_vel = 0.0;
        s_phase_count = s_phase_idx = 0u;
        s_cmd_vel = 0.0f;
        s_cmd_acc = 0.0f;
        s_ref_pos_pub = angle;
        s_ref_vel_pub = 0.0f;
        s_zone = 0u;
        s_push = 0u;
        s_dir = 0.0f;
        s_u = POS_CTRL_MICRO_U;
        s_ang0 = 0.0f;
        s_fine_t = 0u;
        s_out_v = 0.0f;
        s_still_cnt = 0u;
        s_in_pos = 0u;
        VelCtrl_SetOutputHold(0u);
        return;
    }
    if (s_active_prev == 0u) {
        s_ref_pos = angle;
        s_ref_vel = vc.vel_dps;
        s_cmd_vel = vc.target_ramp;
        s_cmd_acc = 0.0f;
        s_goal = s_ref_pos + wrap180(target - angle);
        s_planned_target = target;
        s_planned_vmax = vmax;
        s_planned_acc = acc;
        s_planned_dec = dec;
        pos_plan_build(vmax, acc, dec);
        s_zone = 0u;
        VelCtrl_ResetIntegrator();
    } else if (target != s_planned_target || vmax != s_planned_vmax ||
               acc != s_planned_acc || dec != s_planned_dec) {
        if (target != s_planned_target) {
            /* 目标只在ISR改规划，保持规划位置/速度连续；单圈最短路径。 */
            s_goal = s_ref_pos + wrap180(target - (float)s_ref_pos);
            s_still_cnt = 0u;
            s_in_pos = 0u;
        }
        s_planned_target = target;
        s_planned_vmax = vmax;
        s_planned_acc = acc;
        s_planned_dec = dec;
        pos_plan_build(vmax, acc, dec);
        s_zone = 0u;
        s_push = 0u;
    }
    s_active_prev = 1u;
    pos_plan_step();

    /* 区选择（位置滞回+速度门控）：未降到低速前保持级联速度环，
     * 让速度环继续完成制动，避免微步直写阶段承接较大惯性。 */
#if POS_CTRL_MICRO_ENABLE
    if (s_zone == 0u && s_phase_idx >= s_phase_count &&
        aerr <= POS_CTRL_MICRO_ENTER && avel <= POS_CTRL_MICRO_V_ENTER &&
        fabsf(s_cmd_vel) <= POS_CTRL_MICRO_V_ENTER) {
        s_zone = 1u;
        pos_fine_reset();
    } else if (s_zone == 1u && aerr > POS_CTRL_MICRO_EXIT) {
        s_zone = 0u;
    }
#else
    /* 编译期禁止微步时，强制保持行程级联区，速度环始终负责DAC输出。 */
    s_zone = 0u;
#endif

    if (s_zone == 0u) {
        /* 行程段必须交还DAC给速度内环。此函数运行在VelCtrl_1msIsr之后，
         * 状态对下一拍生效；若仍保持hold=1，速度环不会写DAC，位置无法动。 */
        VelCtrl_SetOutputHold(0u);
        /* 规划速度前馈+规划位置误差修正；D仅阻尼速度偏差。
         * 若沿用-Kd×实际速度，会抵消正常规划匀速，无法按设定速度运行。 */
        float track_err = wrap180(s_ref_pos_pub - angle);
        float w = s_ref_vel_pub + s_kp * track_err -
                  s_kd * (vc.vel_dps - s_ref_vel_pub);
        if (w > vmax) w = vmax;
        if (w < -vmax) w = -vmax;
        s_cmd_vel = pos_command_step(s_cmd_vel, w, acc, dec, jerk);
        VelCtrl_SetTargetFast(s_cmd_vel);
        s_out_v = vc.out_v; /* 本拍速度环已按上一拍指令写DAC，发布真实内环输出 */
    } else {
        /* ---- 微步段：旁路内环，直接电压 ---- */
        float v_out = 0.0f;

        /* 微步直写DAC时屏蔽内环，确保DAC2单一写者。 */
        VelCtrl_SetOutputHold(1u);
        s_cmd_vel = 0.0f;
        s_cmd_acc = 0.0f;
        VelCtrl_SetTargetFast(0.0f);
        if (aerr <= POS_CTRL_SETTLE_TOL) {
            v_out = 0.0f;                   /* 带内：0V静摩擦锁定 */
            s_push = 0u;
            s_fine_t = POS_CTRL_MICRO_REST_MS;
            if (s_u > POS_CTRL_MICRO_U) {
                s_u = POS_CTRL_MICRO_U;
            }
        } else if (s_push == 0u) {
            v_out = 0.0f;
            s_fine_t++;
            if (s_fine_t >= POS_CTRL_MICRO_REST_MS) {
                s_push = 1u;
                s_fine_t = 0u;
                s_dir = (err >= 0.0f) ? 1.0f : -1.0f;
                s_ang0 = angle;
            }
        } else {
            /* 编码器角度按单圈回绕；用最短环绕差，避免跨0/360度时把
             * 约360度的数值跳变误判成单步位移已达上限。 */
            float disp = wrap180(angle - s_ang0);

            v_out = s_dir * s_u;
            s_fine_t++;
            if (disp < 0.0f) disp = -disp;
            if (disp >= POS_CTRL_MICRO_CAP) {
                /* 已走满一步：本拍立即撤电压。原来本拍仍写s_u，会多推
                 * 整整1ms（约再走1个CAP），使单步位移接近2×CAP并造成
                 * 固定单向过冲，终段残差总停在死区边界上。 */
                v_out = 0.0f;
                if (s_u > POS_CTRL_MICRO_U) {   /* 走满一步：降压 */
                    s_u -= POS_CTRL_MICRO_U_ESC;
                }
                s_push = 0u;
                s_fine_t = 0u;
            } else if (s_fine_t >= POS_CTRL_MICRO_TMAX_MS) {
                s_u += POS_CTRL_MICRO_U_ESC;    /* 堵转：升压重试 */
                if (s_u > POS_CTRL_MICRO_U_MAX) {
                    s_u = POS_CTRL_MICRO_U_MAX;
                }
                s_push = 0u;
                s_fine_t = 0u;
            } else if (vc.vel_dps > POS_CTRL_MICRO_V_ABORT ||
                       vc.vel_dps < -POS_CTRL_MICRO_V_ABORT) {
                s_u = POS_CTRL_MICRO_U;         /* 失控保护：降压回基准 */
                s_push = 0u;
                s_fine_t = 0u;
            }
        }
        s_out_v = v_out;
        FPGA_IO_DAC_WriteIsr(2u, pos_volt_to_code(v_out));
    }

    /* 规划结束、最终位置误差及实际速度持续满足条件才判到位。
     * 微步关闭时只置标志，不切断速度环，继续保持位置跟踪。 */
    if (s_phase_idx >= s_phase_count && aerr <= POS_CTRL_SETTLE_TOL &&
        avel <= POS_CTRL_MICRO_V_ENTER) {
        if (s_still_cnt < POS_CTRL_SETTLE_MS) s_still_cnt++;
    } else {
        s_still_cnt = 0u;
    }
    if (s_in_pos == 0u && s_still_cnt >= POS_CTRL_SETTLE_MS) {
        s_hist[s_hist_idx] = err;               /* 记录到位残差 */
        s_hist_idx = (uint16_t)((s_hist_idx + 1u) % POS_CTRL_STAT_N);
        if (s_stops != 0xFFFFFFFFu) s_stops++;
    }
    s_in_pos = (s_still_cnt >= POS_CTRL_SETTLE_MS) ? 1u : 0u;
}

void PosCtrl_SetTargetPos(float deg)
{
    if (!isfinite(deg)) return;
    if (deg > POS_CTRL_TARGET_LIMIT)  deg = POS_CTRL_TARGET_LIMIT;
    if (deg < 0.0f)                   deg = 0.0f;
    s_target = wrap360(deg);
}

int PosCtrl_SetPidP(float kp, float ki, float kd)
{
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f) {
        return -1;
    }
    s_kp = kp;
    s_ki = ki;                              /* 预留 */
    s_kd = kd;                              /* 相对规划速度的阻尼 */
    return 0;
}

int PosCtrl_SetVMax(float dps)
{
    if (!isfinite(dps) || dps < POS_CTRL_MOTION_MIN || dps > POS_CTRL_W_LIMIT)
        return -1;
    s_vmax = dps;
    return 0;
}

int PosCtrl_SetAcc(float dps2)
{
    if (!isfinite(dps2) || dps2 < POS_CTRL_MOTION_MIN || dps2 > POS_CTRL_ACCEL_LIMIT)
        return -1;
    s_acc = dps2;
    return 0;
}

int PosCtrl_SetDec(float dps2)
{
    if (!isfinite(dps2) || dps2 < POS_CTRL_MOTION_MIN || dps2 > POS_CTRL_ACCEL_LIMIT)
        return -1;
    s_dec = dps2;
    return 0;
}

int PosCtrl_SetJerk(float dps3)
{
    if (!isfinite(dps3) || dps3 < POS_CTRL_MOTION_MIN || dps3 > POS_CTRL_JERK_LIMIT)
        return -1;
    s_jerk = dps3;
    return 0;
}

void PosCtrl_GetStatus(PosCtrl_Status_t *st)
{
    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(2u);
    float angle = enc_deg(e);

    if (st == 0) {
        return;
    }
    st->active = s_active_prev;
    st->zone = s_zone;
    st->in_position = s_in_pos;
    st->target = s_target;
    st->err = wrap180(s_target - angle);
    st->out_v = s_out_v;
    st->vmax = s_vmax;
    st->acc = s_acc;
    st->dec = s_dec;
    st->jerk = s_jerk;
    st->ref_pos = s_ref_pos_pub;
    st->ref_vel = s_ref_vel_pub;
    st->profile_busy = (s_phase_idx < s_phase_count) ? 1u : 0u;
}

void PosCtrl_GetPosStat(PosCtrl_PosStat_t *st)
{
    uint16_t n, i;
    float sum = 0.0f;

    if (st == 0) {
        return;
    }
    st->stops = s_stops;
    n = (s_stops < POS_CTRL_STAT_N) ? (uint16_t)s_stops : (uint16_t)POS_CTRL_STAT_N;
    st->count = n;
    st->last = (n > 0u)
             ? s_hist[(uint16_t)((s_hist_idx + POS_CTRL_STAT_N - 1u) % POS_CTRL_STAT_N)]
             : 0.0f;
    if (n == 0u) {
        st->mean = 0.0f;
        st->min = 0.0f;
        st->max = 0.0f;
        st->range = 0.0f;
        st->sigma = 0.0f;
        return;
    }
    st->min = s_hist[0];
    st->max = s_hist[0];
    for (i = 0u; i < n; ++i) {
        sum += s_hist[i];
        if (s_hist[i] < st->min) st->min = s_hist[i];
        if (s_hist[i] > st->max) st->max = s_hist[i];
    }
    st->mean = sum / (float)n;
    st->range = st->max - st->min;
    {
        float ss = 0.0f;
        for (i = 0u; i < n; ++i) {
            float d = s_hist[i] - st->mean;
            ss += d * d;
        }
        st->sigma = sqrtf(ss / (float)n);
    }
}

void PosCtrl_ResetPosStat(void)
{
    uint16_t i;

    for (i = 0u; i < POS_CTRL_STAT_N; ++i) {
        s_hist[i] = 0.0f;
    }
    s_hist_idx = 0u;
    s_stops = 0u;
}
