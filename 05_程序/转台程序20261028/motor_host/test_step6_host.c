/*=============================================================================
 * 步骤6安全策略主机端单元测试（无硬件，gcc编译运行）
 *
 * 用mock IO层驱动平台无关的motor_ctrl.c，验证故障判定链与恢复路径：
 *   1. 健康运行（STOP/进VEL/使能/出力）无故障误报；
 *   2. 编码器断线（seq停更）：年龄>2ms先退STOP（拒绝闭环维持），
 *      >5ms进SAFE（fault=AGE），检测延时实测打印；
 *   3. 断线期间ENABLE恢复被拒（FAULT_PRESENT）；重连后恢复OK；
 *   4. 错误暴增（1s窗口内>100）→立即SAFE（ENC_BURST）；
 *   5. 错误质量告警（1s增量>10连续3窗口）→SAFE（ENC_QUALITY）；
 *   6. FPGA GLOBAL_ERROR→SAFE（FPGA，错误码锁存）；未清恢复被拒；
 *   7. ESTOP→SAFE（ESTOP）；SAFE锁定中模式/目标命令被拒；
 *   8. 状态位组装（EN/SAFE/VEL/POS/AGE_WARN/AGE_FATAL/ENC_WARN/FPGA）。
 *
 * 编译：gcc -I../../Core/App/motor_ctrl test_step6_host.c ../../Core/App/motor_ctrl/motor_ctrl.c -lm -o test_step6 && ./test_step6
 *============================================================================*/
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "motor_ctrl.h"
#include "motor_ctrl_config.h"

/* ---------------- mock硬件层 ---------------- */
static struct {
    uint32_t pos;            /* 模拟位置（25位空间） */
    uint16_t seq;            /* 样本序号 */
    uint16_t err;            /* 错误计数 */
    int      connected;      /* 1=编码器在线（seq每拍+1） */
    uint16_t age;            /* 端口侧年龄跟踪（复刻port逻辑） */
    uint16_t last_seq;
    int      hw_fault;       /* FPGA GLOBAL_ERROR模拟 */
    uint16_t hw_code;
    /* 输出记录 */
    float    last_v;
    int      en_state;
    uint32_t dac_writes;     /* set_output_v调用次数 */
} m;

static bool mock_get_feedback(Motor_Feedback_t *fb)
{
    if (m.connected) {
        m.seq = (uint16_t)(m.seq + 1u);
        m.pos = (m.pos + 2000u) & (MOTOR_ENC_MODULO - 1u);  /* ≈21°/s */
    }
    /* 与motor_ctrl_port.c一致的年龄跟踪 */
    if (m.seq != m.last_seq) {
        m.last_seq = m.seq;
        m.age = 0u;
    } else if (m.age < 0xFFFFu) {
        m.age++;
    }
    fb->raw_position = m.pos;
    fb->angle_deg = (float)m.pos * MOTOR_ENC_DEG_PER_LSB;
    fb->status = 0u;
    fb->error_count = m.err;
    fb->sample_seq = m.seq;
    fb->sample_age_ms = m.age;
    fb->sample_valid = (m.connected != 0);
    return true;
}

static void mock_set_output_v(float volt)  { m.last_v = volt; m.dac_writes++; }
static void mock_set_driver_enable(bool e) { m.en_state = e ? 1 : 0; }
static bool mock_get_hw_fault(uint16_t *code)
{
    if (m.hw_fault) {
        if (code) *code = m.hw_code;
        return true;
    }
    return false;
}

static const Motor_Ctrl_IO_t mock_io = {
    mock_get_feedback, mock_set_output_v, mock_set_driver_enable, mock_get_hw_fault,
};

/* ---------------- 测试辅助 ---------------- */
static int g_pass = 0, g_fail = 0;

#define CHECK(desc, cond)                                                  \
    do {                                                                   \
        if (cond) { g_pass++; printf("  [PASS] %s\n", desc); }             \
        else      { g_fail++; printf("  [FAIL] %s  (line %d)\n", desc, __LINE__); } \
    } while (0)

static Motor_Ctrl_Status_t st;

static void tick(int n)
{
    for (int i = 0; i < n; i++) {
        Motor_Ctrl_1msIsr();
    }
}

/* 上电：健康反馈跑t ms，保证streak/测速就绪 */
static void boot(int ms)
{
    memset(&m, 0, sizeof(m));
    m.connected = 1;
    Motor_Ctrl_Init(&mock_io);
    tick(ms);
}

int main(void)
{
    printf("===== 步骤6安全策略主机单元测试 =====\n\n");

    /* ---------- T1 健康运行无故障误报 ---------- */
    printf("[T1] 健康运行：上电500ms，STOP无故障\n");
    boot(500);
    Motor_Ctrl_GetStatus(&st);
    CHECK("mode=STOP", st.mode == MOTOR_MODE_STOP);
    CHECK("无SAFE", st.safe_lock == 0);
    CHECK("无故障码", st.fault == MOTOR_FAULT_NONE);
    CHECK("使能脚低", m.en_state == 0);
    CHECK("bits无异常", (st.status_bits & ~(MOTOR_ST_EN | MOTOR_ST_SAFE | MOTOR_ST_OPEN |
                                            MOTOR_ST_VEL | MOTOR_ST_POS)) == 0);

    /* ---------- T2 进VEL+使能+出力 ---------- */
    printf("[T2] VEL模式：进入/使能/目标出力\n");
    CHECK("进VEL", Motor_Ctrl_SetMode(MOTOR_MODE_VEL) == MOTOR_OK);
    CHECK("使能请求", Motor_Ctrl_EnableRequest() == MOTOR_OK);
    tick(3);                                   /* 使能时序2拍 */
    Motor_Ctrl_GetStatus(&st);
    CHECK("已使能", st.enabled == 1 && m.en_state == 1);
    CHECK("bits含EN|VEL", (st.status_bits & MOTOR_ST_EN) && (st.status_bits & MOTOR_ST_VEL));
    CHECK("VSEL目标", Motor_Ctrl_SetTargetVel(100.0f) == MOTOR_OK);
    tick(200);
    Motor_Ctrl_GetStatus(&st);
    CHECK("速度跟踪(~21°/s实测→目标100斜坡中)", st.vel_dps > 15.0f);
    CHECK("有输出电压", m.last_v > 0.0f);

    /* ---------- T3 编码器断线：退STOP→SAFE时序 ---------- */
    printf("[T3] 编码器断线：>2ms退STOP，>5ms进SAFE(AGE)\n");
    {
        int t_demote = -1, t_safe = -1;
        m.connected = 0;                        /* 拔线：seq停更 */
        for (int t = 1; t <= 20; t++) {
            Motor_Ctrl_1msIsr();
            Motor_Ctrl_GetStatus(&st);
            if (t_demote < 0 && st.mode == MOTOR_MODE_STOP && st.enabled == 0) {
                t_demote = t;
            }
            if (t_safe < 0 && st.safe_lock == 1) {
                t_safe = t;
                break;
            }
        }
        printf("  退STOP@%dms, SAFE@%dms (阈值: WARN=%d SAFE=%d)\n",
               t_demote, t_safe, MOTOR_SAMPLE_WARN_MS, MOTOR_SAMPLE_SAFE_MS);
        CHECK("退STOP发生在WARN之后", t_demote > (int)MOTOR_SAMPLE_WARN_MS);
        CHECK("退STOP在SAFE之前", (t_demote >= 0 && (t_safe < 0 || t_demote <= t_safe)));
        CHECK("SAFE发生且≤10ms", (t_safe > (int)MOTOR_SAMPLE_SAFE_MS) && t_safe <= 10);
        Motor_Ctrl_GetStatus(&st);
        CHECK("fault=AGE(2)", st.fault == MOTOR_FAULT_AGE);
        CHECK("bits含SAFE|AGE_FATAL",
              (st.status_bits & MOTOR_ST_SAFE) && (st.status_bits & MOTOR_ST_AGE_FATAL));
        CHECK("使能脚已拉低", m.en_state == 0);
        CHECK("输出0V", m.last_v == 0.0f);

        /* 断线期间恢复被拒 */
        CHECK("断线中ENABLE恢复被拒",
              Motor_Ctrl_ClearFault() == MOTOR_ERR_FAULT_PRESENT);
        /* SAFE锁定中命令被拒 */
        CHECK("SAFE中进VEL被拒", Motor_Ctrl_SetMode(MOTOR_MODE_VEL) == MOTOR_ERR_SAFE);
        CHECK("SAFE中VSEL被拒", Motor_Ctrl_SetTargetVel(50.0f) == MOTOR_ERR_SAFE);

        /* 重连→恢复 */
        m.connected = 1;
        tick(10);
        CHECK("重连后ENABLE恢复OK", Motor_Ctrl_ClearFault() == MOTOR_OK);
        Motor_Ctrl_GetStatus(&st);
        CHECK("恢复后STOP无锁", st.mode == MOTOR_MODE_STOP && st.safe_lock == 0);
        CHECK("重进VEL", Motor_Ctrl_SetMode(MOTOR_MODE_VEL) == MOTOR_OK);
    }

    /* ---------- T4 错误暴增→ENC_BURST ---------- */
    printf("[T4] 错误暴增：单窗内>100→立即SAFE(ENC_BURST)\n");
    boot(500);
    Motor_Ctrl_SetMode(MOTOR_MODE_VEL);
    Motor_Ctrl_EnableRequest();
    tick(3);
    m.err += 101;                              /* 拍内注入101个错误帧 */
    tick(2);
    Motor_Ctrl_GetStatus(&st);
    CHECK("进SAFE", st.safe_lock == 1);
    CHECK("fault=ENC_BURST(5)", st.fault == MOTOR_FAULT_ENC_BURST);
    CHECK("使能脚拉低", m.en_state == 0);

    /* ---------- T5 错误质量告警3窗口→ENC_QUALITY ---------- */
    printf("[T5] 质量告警：1s增量>10连续3窗口→SAFE(ENC_QUALITY)\n");
    boot(500);
    Motor_Ctrl_SetMode(MOTOR_MODE_VEL);
    Motor_Ctrl_EnableRequest();
    tick(3);
    {
        int w;
        for (w = 0; w < 3; w++) {
            m.err += 15;                       /* 每窗口15错误：>10告警，<100不暴增 */
            tick(1000);
            Motor_Ctrl_GetStatus(&st);
            printf("  窗口%d后: safe=%u warn=%u bits=0x%04X\n",
                   w + 1, st.safe_lock, st.enc_warn_cnt, st.status_bits);
            if (st.safe_lock) break;
        }
        CHECK("第3窗口进SAFE", st.safe_lock == 1);
        CHECK("fault=ENC_QUALITY(4)", st.fault == MOTOR_FAULT_ENC_QUALITY);
        CHECK("告警计数=3", st.enc_warn_cnt == 3);
        CHECK("bits含ENC_WARN", st.status_bits & MOTOR_ST_ENC_WARN);
    }

    /* ---------- T6 FPGA GLOBAL_ERROR ---------- */
    printf("[T6] FPGA故障：GLOBAL_ERROR→SAFE(FPGA)，错误码锁存\n");
    boot(500);
    Motor_Ctrl_SetMode(MOTOR_MODE_VEL);
    Motor_Ctrl_EnableRequest();
    tick(3);
    m.hw_fault = 1;
    m.hw_code = 0x0005;
    tick(2);
    Motor_Ctrl_GetStatus(&st);
    CHECK("进SAFE", st.safe_lock == 1);
    CHECK("fault=FPGA(6)", st.fault == MOTOR_FAULT_FPGA);
    CHECK("错误码锁存0x0005", st.fpga_error == 0x0005);
    CHECK("bits含FPGA_ERR", st.status_bits & MOTOR_ST_FPGA_ERR);
    CHECK("FPGA错误未清恢复被拒",
          Motor_Ctrl_ClearFault() == MOTOR_ERR_FAULT_PRESENT);
    m.hw_fault = 0;                            /* FPGA侧清错 */
    tick(2);
    CHECK("清错后恢复OK", Motor_Ctrl_ClearFault() == MOTOR_OK);

    /* ---------- T7 ESTOP人工急停 ---------- */
    printf("[T7] ESTOP：立即SAFE(ESTOP)，恢复路径全流程\n");
    boot(500);
    Motor_Ctrl_SetMode(MOTOR_MODE_VEL);
    Motor_Ctrl_EnableRequest();
    tick(3);
    Motor_Ctrl_SetTargetVel(100.0f);
    tick(50);
    Motor_Ctrl_EmergencyStop();
    Motor_Ctrl_GetStatus(&st);
    CHECK("立即SAFE", st.safe_lock == 1);
    CHECK("fault=ESTOP(1)", st.fault == MOTOR_FAULT_ESTOP);
    CHECK("使能脚立即拉低", m.en_state == 0);
    CHECK("SAFE中DAC2被拒(模式/安全锁任一)",
          Motor_Ctrl_SetOpenVoltage(1.0f) == MOTOR_ERR_SAFE ||
          Motor_Ctrl_SetOpenVoltage(1.0f) == MOTOR_ERR_MODE);
    tick(3);                                   /* ISR补写0V */
    Motor_Ctrl_GetStatus(&st);
    CHECK("0V已写出", st.out_v == 0.0f && m.last_v == 0.0f);
    CHECK("恢复→STOP", Motor_Ctrl_ClearFault() == MOTOR_OK);
    Motor_Ctrl_GetStatus(&st);
    CHECK("恢复后STOP", st.mode == MOTOR_MODE_STOP && st.safe_lock == 0);
    /* 恢复后重新走全流程 */
    CHECK("重进VEL", Motor_Ctrl_SetMode(MOTOR_MODE_VEL) == MOTOR_OK);
    CHECK("重新使能", Motor_Ctrl_EnableRequest() == MOTOR_OK);
    tick(3);
    Motor_Ctrl_GetStatus(&st);
    CHECK("再次运行", st.enabled == 1 && (st.status_bits & MOTOR_ST_VEL));

    /* ---------- T8 进模式门槛：反馈差时拒绝 ---------- */
    printf("[T8] 门槛：年龄>WARN时进VEL/POS被拒（ERR,2）\n");
    boot(500);
    m.connected = 0;
    tick(4);                                   /* 年龄=4：>2且<5 */
    Motor_Ctrl_GetStatus(&st);
    CHECK("年龄=4ms", st.sample_age_ms == 4);
    CHECK("bits含AGE_WARN", st.status_bits & MOTOR_ST_AGE_WARN);
    CHECK("进VEL被拒", Motor_Ctrl_SetMode(MOTOR_MODE_VEL) == MOTOR_ERR_MODE);
    CHECK("进POS被拒", Motor_Ctrl_SetMode(MOTOR_MODE_POS) == MOTOR_ERR_MODE);

    printf("\n===== 结果: %d 通过, %d 失败 =====\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
