#include "protocol.h"
#include <QtTest>
#include <cstring>
#include <cmath>
#include <limits>
#include <vector>
#include <algorithm>
using std::isfinite; // C firmware headers use the unqualified C math name.
extern "C" {
#include "gpio.h"
#include "fpga_io.h"
#include "vel_ctrl.h"
#include "pos_ctrl.h"
#include "turntable_wire.h"
#include "turntable_binary_app.h"
#include "firmware_test_shim.h"
#include "pid_flash_mock.h"
#include "pid_store.h"
}
namespace {
FPGA_IO_Enc_t encoder;
FPGA_IO_Enc_t auxiliaryEncoders[2];
QByteArray uartRx,uartTx,uartInsTx,uartNetTx;
quint32 appTick;
uint8_t velocityMode;
GPIO_PinState enablePin=GPIO_PIN_RESET;
GPIO_PinState enablePin0=GPIO_PIN_RESET;
uint16_t dacCodes[3];
unsigned dacWrites[3];
bool dacFlips[3];
bool invalidHardwareWrite;
bool fpgaReady=true;
FPGA_IO_Enc_t &axisEncoder(uint8_t axis){return axis==2?encoder:auxiliaryEncoders[axis];}
void tick(){++encoder.sample_seq;VelCtrl_1msIsr();}
void tickAxis(uint8_t axis){++axisEncoder(axis).sample_seq;VelCtrl_1msIsrAxis(axis);}
void tickBoth(){++auxiliaryEncoders[0].sample_seq;++encoder.sample_seq;VelCtrl_1msIsrAxis(0);VelCtrl_1msIsrAxis(2);}
VelCtrl_Status_t status(){VelCtrl_Status_t s={};VelCtrl_GetStatus(&s);return s;}
PosCtrl_Status_t positionStatus(){PosCtrl_Status_t s={};PosCtrl_GetStatus(&s);return s;}
VelCtrl_Status_t axisStatus(uint8_t axis){VelCtrl_Status_t s={};VelCtrl_GetStatusAxis(axis,&s);return s;}
PosCtrl_Status_t axisPositionStatus(uint8_t axis){PosCtrl_Status_t s={};PosCtrl_GetStatusAxis(axis,&s);return s;}
void setAxisAngle(uint8_t axis,double angle){angle=std::fmod(angle,360.);if(angle<0)angle+=360.;axisEncoder(axis).position=uint32_t(std::llround(angle*(double(POS_CTRL_ENC_MODULO)/360.)))&(POS_CTRL_ENC_MODULO-1u);}
void setAngle(double angle){setAxisAngle(2,angle);}
float positionTick(){tick();PosCtrl_1msIsr(1);return status().target_ramp;}
double floatUlp(float value){
    const float inf=std::numeric_limits<float>::infinity();
    return std::max(std::abs(double(std::nextafter(value,inf))-value),
                    std::abs(double(std::nextafter(value,-inf))-value));
}
// Matches Function_1msIsr: sample refresh, queued command, velocity ISR,
// enabled position ISR, then feedback. In particular, enable stays pending
// while the following command is considered by Binary_BeforeControl.
void functionCycle(){
    ++appTick;++encoder.sample_seq;for(auto &e:auxiliaryEncoders)++e.sample_seq;
    Binary_BeforeControl(&velocityMode);
    VelCtrl_1msIsr();
    PosCtrl_1msIsr(velocityMode==0u&&status().enabled?1u:0u);
    Binary_AfterControl(velocityMode);
}
void axesFunctionCycle(int heldAxis=-1){
    ++appTick;
    for(uint8_t axis=0;axis<3;++axis)if(axis!=heldAxis)++axisEncoder(axis).sample_seq;
    Binary_BeforeControlAxes();VelCtrl_1msIsrAxis(0);VelCtrl_1msIsrAxis(2);
    for(uint8_t axis:{uint8_t(0),uint8_t(2)})
        PosCtrl_1msIsrAxis(axis,Binary_VelocityMode(axis)==0u&&axisStatus(axis).enabled?1u:0u);
    Binary_AfterControlAxes();
}
QByteArray controlFrame(quint8 opcode,double p1=0,double p2=0){
    tt::ControlContract contract;contract.length=32;contract.negative=tt::NegativeEncoding::TwosComplement;
    std::array<tt::AxisCommand,3> axes;axes[2].opcode=opcode;axes[2].p1=p1;axes[2].p2=p2;
    QString error;return tt::buildControl(axes,contract,&error);
}
void receiveControl(const QByteArray &bytes){uartRx+=bytes;Binary_Task();}
QByteArray axesControlFrame(const std::array<tt::AxisCommand,3> &axes){
    tt::ControlContract contract;contract.length=32;contract.negative=tt::NegativeEncoding::TwosComplement;
    QString error;return tt::buildControl(axes,contract,&error);
}
int latestBinaryError(){
    tt::Parser parser;int error=-1;
    for(const auto &packet:parser.feed(uartTx))if(packet.kind==tt::Packet::Debug)error=packet.debug.lastError;
    return error;
}
struct CommandTrace {
    std::vector<float> v{0.f,0.f};
    void append(float next){v.push_back(next);}
    bool bounded(double acc,double dec,double jerk) const {
        for(size_t i=2;i<v.size();++i){
            const double dv=double(v[i])-v[i-1];
            const double aLimit=(double(v[i-1])*dv>=0)?acc:dec;
            const double quantA=floatUlp(v[i])+floatUlp(v[i-1]);
            if(std::abs(dv)>aLimit*.001+quantA+1.e-10)return false;
            const double second=dv-(double(v[i-1])-v[i-2]);
            const double quantJ=.5*floatUlp(v[i])+floatUlp(v[i-1])+.5*floatUlp(v[i-2]);
            if(std::abs(second)>jerk*.000001+quantJ+1.e-10)return false;
        }
        return true;
    }
};
void startConstant(int direction,float vmax,float acc=10,float dec=10,float jerk=10){
    PosCtrl_SetVMax(vmax);PosCtrl_SetAcc(acc);PosCtrl_SetDec(dec);PosCtrl_SetJerk(jerk);
    PosCtrl_SetPidP(1.e9f,0,0);PosCtrl_SetTargetPos(direction>0?90.f:270.f);
    tick();VelCtrl_Enable(1);tick();tick();
}
void forceRequest(int direction){
    // The real position P term saturates to the chosen sign. This changes only
    // the sampled encoder, never the controller's private command state.
    setAngle(positionStatus().ref_pos-direction*.25);
}
}
extern "C" {
uint8_t FPGA_IO_Ready(void){return fpgaReady?1:0;}
uint8_t FPGA_IO_Fault(void){return 0;}
void HAL_GPIO_WritePin(void *port,uint16_t pin,GPIO_PinState state){
    if(port==F_INNER_ENABLE_OUT_GPIO_Port&&pin==F_INNER_ENABLE_OUT_Pin)enablePin0=state;
    else if(port==F_OUTER_ENABLE_OUT_GPIO_Port&&pin==F_OUTER_ENABLE_OUT_Pin)enablePin=state;
    else invalidHardwareWrite=true;
}
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t channel){return channel==2u?&encoder:&auxiliaryEncoders[channel];}
uint32_t FPGA_IO_ENC_Position(uint8_t channel){return FPGA_IO_ENC_Data(channel)->position;}
uint8_t FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t axis){
    if((axis!=0u&&axis!=2u)||!fpgaReady)return 0u;
    auto &sample=axisEncoder(axis);
    if(!FPGA_IO_ENC_FeedbackValid(&sample))return 0u;
    sample.mechanical_zero=(sample.position+sample.mechanical_zero)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
    sample.position=0u;
    return 1u;
}
uint8_t FPGA_IO_ENC_RestoreMechanicalZero(uint8_t axis,uint32_t offset){
    if((axis!=0u&&axis!=2u)||offset>FPGA_IO_ENC_CONTROL_POSITION_MASK||!fpgaReady)return 0u;
    auto &sample=axisEncoder(axis);
    sample.position=(sample.position+sample.mechanical_zero-offset)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
    sample.mechanical_zero=offset;
    return 1u;
}
uint8_t FPGA_IO_DirectionAxis(uint8_t axis,uint8_t measurement){
    if((axis!=0u&&axis!=2u)||measurement>1u)return 0u;
    const bool original=axis==2u&&(measurement?FPGA_IO_CH2_REVERSE_COORDINATE:FPGA_IO_CH2_REVERSE_DAC);
    const bool flipped=measurement?axisEncoder(axis).direction_reversed:dacFlips[axis];
    return original!=flipped?2u:1u;
}
uint8_t FPGA_IO_SetDirectionAxis(uint8_t axis,uint8_t measurement,uint8_t direction){
    const uint8_t current=FPGA_IO_DirectionAxis(axis,measurement);
    if(!fpgaReady||!current||(direction!=1u&&direction!=2u))return 0u;
    if(direction==current)return 1u;
    if(!measurement)dacFlips[axis]=!dacFlips[axis];
    else{
        auto &e=axisEncoder(axis);
        e.position=(0u-e.position)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
        e.mechanical_zero=(0u-e.mechanical_zero)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
        e.direction_reversed^=1u;
    }
    return 1u;
}
uint8_t FPGA_IO_DirectionsMatchedAxis(uint8_t axis){
    return (axis==0u||axis==2u)&&dacFlips[axis]==bool(axisEncoder(axis).direction_reversed);
}
float FPGA_IO_DAC_Voltage(uint8_t axis,float voltage){
    return FPGA_IO_DirectionAxis(axis,0u)==2u?-voltage:voltage;
}
uint16_t Uart_rxData_get(int uart,uint8_t *bytes,uint16_t size){
    if(uart!=UART_DEBUG_PORT)return 0u;
    const auto n=qMin(int(size),uartRx.size());std::memcpy(bytes,uartRx.constData(),size_t(n));uartRx.remove(0,n);return uint16_t(n);
}
int Uart_tx_busy(int){return 0;}
uint8_t Uart_try_send(int uart,const uint8_t *bytes,uint16_t size){
    if(uart==UART_DEBUG_PORT)uartTx+=QByteArray(reinterpret_cast<const char *>(bytes),size);
    else if(uart==UART_INS_STATUS_PORT)uartInsTx+=QByteArray(reinterpret_cast<const char *>(bytes),size);
    else if(uart==UART_NET_STATUS_PORT)uartNetTx+=QByteArray(reinterpret_cast<const char *>(bytes),size);
    return 1u;
}
void Uart_send(int uart,uint8_t *bytes,uint16_t size){(void)Uart_try_send(uart,bytes,size);}
uint32_t App_Timer1_GetTick(void){return appTick;}
void FPGA_IO_GetDigitalSnapshot(FPGA_IO_DigitalSnapshot_t *out){*out={};}
void App_Watchdog_ReportMainProgress(void){}
int FPGA_IO_DAC_Set(uint8_t channel,uint16_t code){if(channel!=0&&channel!=2){invalidHardwareWrite=true;return -1;}dacCodes[channel]=code;++dacWrites[channel];return 0;}
void FPGA_IO_DAC_WriteIsr(uint8_t channel,uint16_t code){if(channel!=0&&channel!=2){invalidHardwareWrite=true;return;}dacCodes[channel]=code;++dacWrites[channel];}
}
class MotionDefaultsTests:public QObject {
    Q_OBJECT
private slots:
    void init(){PIDFlashMock_Reset();
        fpgaReady=true;std::memset(&encoder,0,sizeof(encoder));std::memset(auxiliaryEncoders,0,sizeof(auxiliaryEncoders));
        encoder.online=1;encoder.status=11;for(auto &e:auxiliaryEncoders){e.online=1;e.status=11;}
        uartRx.clear();uartTx.clear();uartInsTx.clear();uartNetTx.clear();appTick=0;velocityMode=1;
        enablePin=enablePin0=GPIO_PIN_RESET;invalidHardwareWrite=false;
        std::memset(dacCodes,0,sizeof(dacCodes));std::memset(dacWrites,0,sizeof(dacWrites));
        std::memset(dacFlips,0,sizeof(dacFlips));
        VelCtrl_InitAxis(0);VelCtrl_SetShapeAxis(0,0);PosCtrl_InitAxis(0);VelCtrl_Init();PosCtrl_Init();Binary_Init();
    }

#if FPGA_IO_CH0_BISS18_NORMALIZE && FPGA_IO_CH2_BISS18_NORMALIZE && !VEL_CTRL_CH0_AVERAGE_ENABLE
    void stabilizationQualifiesNativeStandstill_data(){
        QTest::addColumn<int>("axis");
        QTest::addColumn<int>("failure");
        QTest::addColumn<bool>("clockJitter");
        QTest::newRow("CH0 dither across zero")<<0<<0<<false;
        QTest::newRow("CH2 dither across zero")<<2<<0<<false;
        QTest::newRow("CH0 dither with 2 ms FPGA tick gaps")<<0<<0<<true;
        QTest::newRow("CH0 genuine motion")<<0<<1<<false;
        QTest::newRow("CH0 stale sample")<<0<<2<<false;
        QTest::newRow("CH0 invalid sample")<<0<<3<<false;
    }
    void stabilizationQualifiesNativeStandstill(){
        QFETCH(int,axis);
        QFETCH(int,failure);
        QFETCH(bool,clockJitter);
        const auto channel=uint8_t(axis);
        auto &sample=axisEncoder(channel);
        constexpr uint32_t step=1u<<FPGA_IO_BISS_TO_CONTROL_SHIFT;
        const auto cycle=[&](int heldAxis=-1){
            Binary_UpdateAttitudeInput(.04f,-.03f,4,appTick+1u);
            axesFunctionCycle(heldAxis);
        };
        const auto nextDither=[&](int i){
            if(clockJitter&&i%7==0){
                cycle(axis); // Read the previous publication for one host tick.
                ++sample.sample_seq; // The following poll can see the sequence advance twice.
            }
            sample.position=(i%2)?0u:(0u-step)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
            cycle();
        };
        for(int i=0;i<120;++i)nextDither(i);
        uartTx.clear();
        for(int i=0;i<25;++i){
            if(failure==1){
                sample.position=(sample.position+step)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
                cycle();
            }else nextDither(i);
        }
        QVERIFY(qAbs(axisStatus(channel).vel_dps)>.1f);
        tt::Parser parser;
        bool gotFeedback=false;
        for(const auto &packet:parser.feed(uartTx))if(packet.kind==tt::Packet::Feedback){
            gotFeedback=true;
            QCOMPARE(bool(packet.telemetry.status[channel]&0x10),failure==1);
        }
        QVERIFY(gotFeedback);
        if(failure==2)cycle(axis);
        if(failure==3)sample.status=0x13;

        const auto attitude=axis==0?tt::RollHoldRoll:tt::RollHoldPitch;
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        // Explicitly select 0.0 deg/s strict standstill mode so native 18-bit standstill qualification is exercised.
        tt::RollHoldTuning strict{10,10,30,100,100,100,0,0};
        receiveControl(tt::buildRollHoldTuningUpdate(axis,strict,true,true));
        cycle();
#endif
        const auto start=tt::buildRollHold(1,2,axis,attitude);
        receiveControl(start);
        uartTx.clear();
        for(int i=0;i<7;++i){
            if(failure==1){sample.position=(sample.position+step)&FPGA_IO_ENC_CONTROL_POSITION_MASK;cycle();}
            else cycle(failure==2?axis:-1);
        }
        QCOMPARE(bool(axisStatus(channel).enabled),failure==0);
        if(failure){
            bool gotRejection=false;
            for(const auto &packet:parser.feed(uartTx))if(packet.kind==tt::Packet::RollHold&&packet.rollHold.axis==axis)
                gotRejection|=packet.rollHold.reason==TT_ROLL_HOLD_CH2_NOT_READY;
            QVERIFY(gotRejection);
            sample.status=0x0b;
            for(int i=0;i<52;++i)nextDither(i);
            QVERIFY(!axisStatus(channel).enabled);
            receiveControl(start);
            for(int i=0;i<7;++i)nextDither(i);
            QVERIFY(axisStatus(channel).enabled);
        }
    }
    void stabilizationAcceptsOnlyFinishedNativePositionHandover_data(){
        QTest::addColumn<float>("target");
        QTest::addColumn<int>("holdTicks");
        QTest::addColumn<bool>("accepted");
        QTest::newRow("settled within one count")<<.001f<<750<<true;
        QTest::newRow("settled outside one count")<<.015f<<750<<false;
        QTest::newRow("still planning")<<.050f<<10<<false;
    }
    void stabilizationAcceptsOnlyFinishedNativePositionHandover(){
        QFETCH(float,target);
        QFETCH(int,holdTicks);
        QFETCH(bool,accepted);
        const auto cycle=[](){
            Binary_UpdateRollInput(.04f,4,appTick+1u);
            axesFunctionCycle();
        };
        for(int i=0;i<110;++i)cycle();
        std::array<tt::AxisCommand,3> command{};
        command[0].opcode=0x64;
        receiveControl(axesControlFrame(command));
        for(int i=0;i<4;++i)cycle();
        QVERIFY(axisStatus(0).enabled);
        command[0]={0x61,target,1.0};
        receiveControl(axesControlFrame(command));
        for(int i=0;i<holdTicks;++i)cycle();
        QCOMPARE(Binary_VelocityMode(0),uint8_t(0));
        const auto position=axisPositionStatus(0);
        QVERIFY(position.active);
        QCOMPARE(bool(position.profile_busy),holdTicks==10);
        if(accepted)QVERIFY(qAbs(position.err)>1./3600.);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll));
        for(int i=0;i<8;++i)cycle();
        QCOMPARE(bool(Binary_VelocityMode(0)),accepted);
    }
    void native18BitTerminalWindowMatchesNativeCount(){
        QCOMPARE(POS_CTRL_CH0_TERMINAL_WINDOW,POS_CTRL_ARRIVAL_TOL_DEG);
        QCOMPARE(POS_CTRL_CH2_TERMINAL_WINDOW,POS_CTRL_ARRIVAL_TOL_DEG);
        QCOMPARE(POS_CTRL_CH0_ENC_COUNT_DEG,POS_CTRL_ARRIVAL_TOL_DEG);
        QCOMPARE(POS_CTRL_CH2_ENC_COUNT_DEG,POS_CTRL_ARRIVAL_TOL_DEG);
        QCOMPARE(POS_CTRL_CH0_RECOVERY_PROGRESS,2.0*POS_CTRL_ARRIVAL_TOL_DEG);
        QCOMPARE(POS_CTRL_CH2_RECOVERY_PROGRESS,2.0*POS_CTRL_ARRIVAL_TOL_DEG);
    }
#endif

    void stabilizedRateUsesSelectedRamp(){
        constexpr bool single=TT_ROLL_HOLD_SINGLE_RAMP||VEL_CTRL_STABILIZATION_GYRO_FEEDBACK;
        constexpr float firstAxisStep=TT_ROLL_HOLD_FAST_SETTLE?.010001f:.002001f;
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            QCOMPARE(VelCtrl_SetShapeAxis(axis,1),0);
            QCOMPARE(VelCtrl_SetJerkAxis(axis,10.f),0);
        }
        QCOMPARE(VelCtrl_SetAccelerationAxis(0,10.f),0);
        QCOMPARE(VelCtrl_SetAccelerationAxis(2,.5f),0);
        const auto attitudeCycle=[&](float roll,float pitch){
            ++appTick;
            for(uint8_t axis:{uint8_t(0),uint8_t(2)})++axisEncoder(axis).sample_seq;
            Binary_UpdateAttitudeInput(roll,pitch,4,appTick);
            Binary_BeforeControlAxes();
            for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
                const uint8_t positionMode=Binary_VelocityMode(axis)==0u?1u:0u;
                PosCtrl_PrepareOutputAxis(axis,positionMode);
                VelCtrl_1msIsrAxis(axis);
                PosCtrl_1msIsrAxis(axis,positionMode&&axisStatus(axis).enabled?1u:0u);
            }
            Binary_AfterControlAxes();
        };
        for(int n=0;n<110;++n)attitudeCycle(.5f,-.4f);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll));
        attitudeCycle(.5f,-.4f);
        receiveControl(tt::buildRollHold(1,2,2,tt::RollHoldPitch));
        for(int n=0;n<6;++n)attitudeCycle(.5f,-.4f);
        QVERIFY(axisStatus(0).enabled);
        QVERIFY(axisStatus(2).enabled);

        for(int n=0;n<20;++n){
            const auto previous0=axisStatus(0),previous2=axisStatus(2);
            attitudeCycle(.5f,-.4f);
            const auto current0=axisStatus(0),current2=axisStatus(2);
            QVERIFY(qAbs(current0.target_set-previous0.target_set)<=firstAxisStep);
            QVERIFY(qAbs(current2.target_set-previous2.target_set)<=(single?.000501f:.002001f));
            if(single){
                QCOMPARE(current0.target_ramp,current0.target_set);
                QCOMPARE(current2.target_ramp,current2.target_set);
                VelCtrl_Diagnostics_t trace{};
                VelCtrl_GetDiagnosticsAxis(2,&trace);
                QCOMPARE(trace.command_used,current2.target_ramp);
                QCOMPARE(trace.terminal_brake,uint8_t(0));
                QVERIFY(qAbs(trace.command_acceleration)<=.501f);
            }
        }
        const auto step0=axisStatus(0),step2=axisStatus(2);
        QVERIFY(step0.target_set>0.f&&step2.target_set<0.f);
        if(!single){
            QVERIFY(step0.target_ramp<step0.target_set);
            QVERIFY(step2.target_ramp>step2.target_set);
        }

        bool changedSign=false;
        for(int n=0;n<75;++n){
            attitudeCycle(-.5f,.4f);
            const auto s=axisStatus(0);
            if(s.target_set<-.0001f){
                if(single)QCOMPARE(s.target_ramp,s.target_set);
                else QVERIFY(s.target_ramp>0.f);
                changedSign=true;
                break;
            }
        }
        QVERIFY(changedSign);

        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            receiveControl(tt::buildRollHold(2,0,axis));
            attitudeCycle(-.5f,.4f);
            QCOMPARE(axisStatus(axis).enabled,uint8_t(0));
            QCOMPARE(axisStatus(axis).target_ramp,0.f);
            QCOMPARE(VelCtrl_SetTargetAxis(axis,.2f),0);
            QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
        }
        for(int n=0;n<5;++n)attitudeCycle(-.5f,.4f);
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            const auto speed=axisStatus(axis);
            QVERIFY(speed.enabled);
            QVERIFY(speed.target_ramp>0.f&&speed.target_ramp<.01f);
        }
    }

#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
    void stabilizedCh0WindowsPdAndKeepsIntegralFeedback(){
        constexpr int windowMs=VEL_CTRL_CH0_AVERAGE_MS;
        constexpr uint32_t mask=VEL_CTRL_ENC_MODULO-1u;
        constexpr uint32_t nativeStep=1u<<FPGA_IO_BISS_TO_CONTROL_SHIFT;
        constexpr float kp=.336f,ki=56.16f,kd=.0001f;
        using Trace=std::array<VelCtrl_Diagnostics_t,windowMs+2>;
        const auto collect=[&](uint8_t axis,bool shaped,Trace &trace){
            auto &sample=axisEncoder(axis);
            sample.position=VEL_CTRL_ENC_MODULO-nativeStep;
            sample.sample_seq=65530u;
            VelCtrl_InitAxis(axis);
            QCOMPARE(VelCtrl_SetPidAxis(axis,kp,ki,kd),0);
            tickAxis(axis);
            QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
            tickAxis(axis);tickAxis(axis);
            QVERIFY(axisStatus(axis).enabled);
            if(shaped)QCOMPARE(VelCtrl_SetShapedTargetAxis(axis,0.f),0);
            else QCOMPARE(VelCtrl_SetTargetAxis(axis,0.f),0);
            for(int n=0;n<=windowMs;++n)tickAxis(axis);

            // A single native encoder count at the rollover exercises the
            // physical 18-bit grid after it is mapped into control counts.
            sample.position=(sample.position+nativeStep)&mask;
            for(auto &sampleDiagnostics:trace){
                tickAxis(axis);
                VelCtrl_GetDiagnosticsAxis(axis,&sampleDiagnostics);
            }
        };

        Trace normal0{},stable0{},normal2{},stable2{};
        collect(0,false,normal0);collect(0,true,stable0);
        collect(2,false,normal2);collect(2,true,stable2);

        VelCtrl_Config_t config{};
        VelCtrl_GetConfigAxis(0,&config);
        const double oneCountDps=nativeStep*(360000.0/VEL_CTRL_ENC_MODULO);
        const double windowScale=1.0/(windowMs*config.lpf_alpha);
        QVERIFY(std::abs(stable0[0].raw_velocity-oneCountDps)<1e-7);
        QVERIFY(std::abs(normal0[0].p_term+kp*config.lpf_alpha*oneCountDps)<1e-6);
        QVERIFY(std::abs(stable0[0].p_term+kp*oneCountDps/windowMs)<1e-6);
        QVERIFY(std::abs(normal0[0].d_term)>1e-5);
        QVERIFY(std::abs(stable0[0].d_term-normal0[0].d_term*windowScale)<1e-6);
        QCOMPARE(stable0[windowMs-1].p_term,stable0[0].p_term);
        QCOMPARE(stable0[windowMs].p_term,0.f);
        for(size_t n=0;n<normal0.size();++n){
            QCOMPARE(stable0[n].raw_velocity,normal0[n].raw_velocity);
            QCOMPARE(stable0[n].i_candidate,normal0[n].i_candidate);
            QCOMPARE(stable0[n].displacement_integral,uint8_t(1));
            QCOMPARE(stable0[n].displacement_reconciled,normal0[n].displacement_reconciled);
            QCOMPARE(stable2[n].p_term,normal2[n].p_term);
            QCOMPARE(stable2[n].i_candidate,normal2[n].i_candidate);
            QCOMPARE(stable2[n].d_term,normal2[n].d_term);
        }
    }
#endif

    void stabilizedGyroDampingUsesFreshMappedRate(){
#if TT_ROLL_HOLD_GYRO_DAMPING
        uint8_t sequence=0;
        float gyro[3]={.04f,-.04f,40.f};
        const auto attitudeCycle=[&](bool publish=true,float roll=0.f,float pitch=0.f){
            if(publish)Binary_UpdateInsFrame(roll,pitch,gyro,4,++sequence,appTick+1);
            axesFunctionCycle();
        };
        for(int n=0;n<110;++n)attitudeCycle();
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll));
        attitudeCycle();
        receiveControl(tt::buildRollHold(1,1,2,tt::RollHoldPitch));
        for(int n=0;n<35;++n)attitudeCycle();
        QVERIFY(axisStatus(0).enabled&&axisStatus(2).enabled);
        QCOMPARE(axisStatus(0).target_ramp,0.f);
        QCOMPARE(axisStatus(2).target_ramp,0.f);
        gyro[0]=0.5f;
        attitudeCycle();
        const float pulse=axisStatus(0).target_ramp;
        QVERIFY(pulse>0.f);
        attitudeCycle(false);
        attitudeCycle(false);
        QCOMPARE(axisStatus(0).target_ramp,pulse);

        gyro[0]=1.f;
        gyro[1]=.5f;
        for(int n=0;n<60;++n)attitudeCycle();
        QVERIFY(qAbs(axisStatus(0).target_ramp-.019f)<1.e-6f);
        QVERIFY(qAbs(axisStatus(2).target_ramp+.009f)<1.e-6f);

        gyro[0]=10.f;
        for(int n=0;n<60;++n)attitudeCycle();
        QVERIFY(qAbs(axisStatus(0).target_ramp-.05f)<1.e-6f);
        gyro[0]=std::numeric_limits<float>::quiet_NaN();
        for(int n=0;n<30;++n)attitudeCycle();
        QCOMPARE(axisStatus(0).target_ramp,0.f);
        QVERIFY(qAbs(axisStatus(2).target_ramp+.009f)<1.e-6f);

        gyro[0]=1.f;
        for(int n=0;n<25;++n)attitudeCycle(true,0.f,.6f);
        QCOMPARE(axisStatus(0).target_ramp,0.f);
        for(int n=0;n<400;++n)attitudeCycle();
        QVERIFY(qAbs(axisStatus(0).target_ramp-.019f)<1.e-6f);
        for(int n=0;n<16;++n)attitudeCycle(false);
        QVERIFY(axisStatus(0).enabled&&axisStatus(2).enabled);
        QCOMPARE(axisStatus(0).target_ramp,0.f);
        QCOMPARE(axisStatus(2).target_ramp,0.f);
        for(int n=0;n<6;++n)attitudeCycle(false);
        QVERIFY(!axisStatus(0).enabled&&!axisStatus(2).enabled);
#else
        QSKIP("gyro damping is disabled in this build");
#endif
    }

#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    void stabilizedGyroProjectsBodyRatesOntoBothEulerAxes(){
        constexpr float radiansPerDegree=.0174532925199433f;
        constexpr float roll=6.f,pitch=8.f,yawRate=30.f,kp=.2f;
        const auto bodyRates=[=](float rollRate,float pitchRate){
            const float rollRad=roll*radiansPerDegree,pitchRad=pitch*radiansPerDegree;
            return std::array<float,3>{
                rollRate-yawRate*std::sin(pitchRad),
                pitchRate*std::cos(rollRad)+yawRate*std::sin(rollRad)*std::cos(pitchRad),
                -pitchRate*std::sin(rollRad)+yawRate*std::cos(rollRad)*std::cos(pitchRad)
            };
        };
        for(uint8_t axis:{uint8_t(0),uint8_t(2)})
            QCOMPARE(VelCtrl_SetPidAxis(axis,kp,0.f,0.f),0);
        uint8_t sequence=0;
        const auto attitudeCycle=[&](const std::array<float,3> &gyro){
            Binary_UpdateInsFrame(roll,pitch,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        };
        const auto checkRate=[&](uint8_t axis,float targetFrameRate){
            VelCtrl_Diagnostics_t trace{};
            VelCtrl_GetDiagnosticsAxis(axis,&trace);
            QVERIFY(std::abs(trace.p_term-kp*(trace.command_used-targetFrameRate))<1.e-4f);
        };
        const auto pureYaw=bodyRates(0.f,0.f);
        for(int n=0;n<110;++n)attitudeCycle(pureYaw);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll));
        attitudeCycle(pureYaw);
        receiveControl(tt::buildRollHold(1,1,2,tt::RollHoldPitch));
        for(int n=0;n<24;++n)attitudeCycle(pureYaw);
        QVERIFY(axisStatus(0).enabled&&axisStatus(2).enabled);
        checkRate(0,0.f);
        checkRate(2,0.f);

        const auto combinedRates=bodyRates(1.25f,-.75f);
        for(int n=0;n<24;++n)attitudeCycle(combinedRates);
        checkRate(0,-1.25f); // Direction 2 maps positive roll into negative axis rate.
        checkRate(2,-.75f);  // Direction 1 retains the pitch rate sign.
    }

    void stabilizedGyroCoastsOnLastRateButFreezesStaleIntegral(){
        QCOMPARE(VelCtrl_SetPidAxis(0,.2f,2.f,0.f),0);
        const std::array<float,3> gyro{1.5f,0.f,0.f};
        uint8_t sequence=0;
        const auto publish=[&]{
            Binary_UpdateInsFrame(0.f,0.f,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        };
        const auto diagnostic=[]{
            VelCtrl_Diagnostics_t trace{};
            VelCtrl_GetDiagnosticsAxis(0,&trace);
            return trace;
        };
        for(int n=0;n<110;++n)publish();
        receiveControl(tt::buildRollHold(1,1,0,tt::RollHoldRoll));
        for(int n=0;n<200;++n)publish();
        QVERIFY(axisStatus(0).enabled);
        const auto fresh=diagnostic();
        QVERIFY(std::abs(fresh.p_term+.3f)<1.e-6f);
        for(int age=1;age<=8;++age){
            axesFunctionCycle();
            QVERIFY(axisStatus(0).enabled);
            const auto trace=diagnostic();
            QCOMPARE(trace.p_term,fresh.p_term);
            QVERIFY(std::abs(trace.i_candidate-(fresh.i_candidate-std::min(age,3)*.003f))<1.e-6f);
        }
        const float pausedIntegral=diagnostic().i_candidate;
        publish();
        const auto resumed=diagnostic();
        QVERIFY(std::abs(resumed.i_candidate-pausedIntegral+.003f)<1.e-6f);
        for(int age=1;age<20;++age){
            axesFunctionCycle();
            QVERIFY(axisStatus(0).enabled);
            const auto trace=diagnostic();
            QCOMPARE(trace.p_term,resumed.p_term);
            QVERIFY(std::abs(trace.i_candidate-(resumed.i_candidate-std::min(age,3)*.003f))<1.e-6f);
        }
        axesFunctionCycle();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        QCOMPARE(axisStatus(0).out_v,0.f);
    }

    void stabilizedEncoderKeepsIntegratingWithoutFreshGyro(){
        constexpr float kp=.2f,ki=2.f;
        QCOMPARE(VelCtrl_SetPidAxis(0,kp,ki,0.f),0);
        const std::array<float,3> gyro{1.5f,0.f,0.f};
        uint8_t sequence=0;
        const auto attitudeCycle=[&]{
            // Roll uses the encoder when cross tilt exceeds the gyro envelope.
            Binary_UpdateInsFrame(.05f,25.f,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        };
        for(int n=0;n<110;++n)attitudeCycle();
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll));
        for(int n=0;n<40;++n)attitudeCycle();
        QVERIFY(axisStatus(0).enabled);
        VelCtrl_Diagnostics_t trace{};
        VelCtrl_GetDiagnosticsAxis(0,&trace);
        QVERIFY(trace.command_used>0.f);
        for(int age=1;age<20;++age){
            const float previousIntegral=trace.i_candidate;
            axesFunctionCycle();
            QVERIFY(axisStatus(0).enabled);
            VelCtrl_GetDiagnosticsAxis(0,&trace);
            QCOMPARE(trace.p_term,kp*trace.command_used);
            QVERIFY(std::abs(trace.i_candidate-previousIntegral-ki*trace.command_used*.001f)<1.e-6f);
        }
    }

#if TT_ROLL_HOLD_RATE_PREVIEW
    void stabilizedRatePreviewUsesFreshClosingRoll_data(){
        QTest::addColumn<float>("sign");
        QTest::newRow("positive-roll")<<1.f;
        QTest::newRow("negative-roll")<<-1.f;
    }

    void stabilizedRatePreviewUsesFreshClosingRoll(){
        QFETCH(float,sign);
        constexpr float angle=.01f,gain=25.f,tolerance=1.e-5f;
        const float tilt=sign*angle;
        const float rollRad=tilt*.0174532925199433f;
        uint8_t sequence=0;
        const auto attitudeCycle=[&](float rollRate,float pitchRate){
            const std::array<float,3> gyro{rollRate,
                pitchRate*std::cos(rollRad),-pitchRate*std::sin(rollRad)};
            Binary_UpdateInsFrame(tilt,tilt,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        };
        const auto normalizedTarget=[=](uint8_t axis){return sign*axisStatus(axis).target_ramp;};
        for(int n=0;n<110;++n)attitudeCycle(0.f,0.f);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,10,250));
        attitudeCycle(0.f,0.f);
        receiveControl(tt::buildRollHold(1,2,2,tt::RollHoldPitch,10,250));
        for(int n=0;n<100;++n)attitudeCycle(0.f,0.f);
        QVERIFY(axisStatus(0).enabled&&axisStatus(2).enabled);
        QVERIFY(std::abs(normalizedTarget(0)-gain*angle)<tolerance);
        QVERIFY(std::abs(normalizedTarget(2)-gain*angle)<tolerance);

        for(int n=0;n<70;++n)attitudeCycle(-sign*.5f,-sign*.5f);
        QVERIFY(std::abs(normalizedTarget(0)-gain*(angle-.012f*.5f))<tolerance);
        QVERIFY(std::abs(normalizedTarget(2)-gain*angle)<tolerance);
        for(int n=0;n<70;++n){
            attitudeCycle(-sign,-sign);
            QVERIFY(normalizedTarget(0)>=0.f);
        }
        QCOMPARE(normalizedTarget(0),0.f);
        QVERIFY(std::abs(normalizedTarget(2)-gain*angle)<tolerance);

        // The host publishes with age zero; the fourth repeat reaches the cutoff.
        for(int n=0;n<3;++n){
            axesFunctionCycle();
            QCOMPARE(normalizedTarget(0),0.f);
        }
        axesFunctionCycle();
        QVERIFY(axisStatus(0).enabled);
        QVERIFY(normalizedTarget(0)>0.f);

        for(int n=0;n<70;++n)attitudeCycle(sign,sign);
        QVERIFY(std::abs(normalizedTarget(0)-gain*angle)<tolerance);
        QVERIFY(std::abs(normalizedTarget(2)-gain*angle)<tolerance);
    }
#endif

#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
    void stabilizedGyroCommissioningWaitsForFreshConflict(){
#else
    void stabilizedGyroDoesNotTripOnOppositeRelativeRate(){
#endif
        QCOMPARE(VelCtrl_SetPidAxis(0,.2f,0.f,0.f),0);
        const std::array<float,3> gyro{1.5f,0.f,0.f};
        uint8_t sequence=0;
        const auto attitudeCycle=[&](bool publish=true){
            if(publish)Binary_UpdateInsFrame(0.f,0.f,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        };
        setAxisAngle(0,10.);
        for(int n=0;n<110;++n)attitudeCycle();
        receiveControl(tt::buildRollHold(1,1,0,tt::RollHoldRoll));
        for(int n=0;n<200;++n)attitudeCycle();
        QVERIFY(axisStatus(0).enabled);
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
        int firstConflict=-1;
        for(int n=1;n<=100;++n){
            // Fresh samples arrive every 3 ms except for one 9 ms gap.
            const bool publish=n%3==0&&(n<30||n>35);
            if(n==35)firstConflict=-1;
            if(publish&&firstConflict<0&&axisStatus(0).vel_dps<-1.f)firstConflict=n;
            setAxisAngle(0,10.-n*.002);
            attitudeCycle(publish);
            if(publish&&firstConflict>=0&&n-firstConflict>=50){
                QCOMPARE(axisStatus(0).enabled,uint8_t(0));
                return;
            }
            QVERIFY(axisStatus(0).enabled);
        }
        QFAIL("Commissioning never tripped on a confirmed 50 ms sign mismatch");
#else
        for(int n=1;n<=80;++n){
            setAxisAngle(0,10.-n*.002); // -2 deg/s relative to the simulated base.
            attitudeCycle();
        }
        QVERIFY(axisStatus(0).enabled);
        QVERIFY(axisStatus(0).vel_dps<-1.f);
        VelCtrl_Diagnostics_t trace{};
        VelCtrl_GetDiagnosticsAxis(0,&trace);
        QVERIFY(std::abs(trace.p_term+.3f)<1.e-6f);
#endif
    }
#endif

#if TT_ROLL_HOLD_FAST_SETTLE
    void stabilizedFastRateStaysWithinBrakingEnvelope_data(){
        QTest::addColumn<float>("acceleration");
        QTest::addColumn<float>("splitBrake");
        QTest::addColumn<int>("gainTenths");
        QTest::newRow("original-10")<<10.f<<10.f<<500;
        QTest::newRow("fast-rise-20-kp25")<<20.f<<10.f<<250;
        QTest::newRow("fast-rise-20-kp50")<<20.f<<10.f<<500;
        QTest::newRow("smaller-axis-limit")<<5.f<<5.f<<500;
    }

    void stabilizedFastRateStaysWithinBrakingEnvelope(){
        QFETCH(float,acceleration);
        QFETCH(float,splitBrake);
        QFETCH(int,gainTenths);
        constexpr float angle=.04f,tolerance=1.e-6f;
        const float brake=TT_ROLL_HOLD_SPLIT_BRAKE?splitBrake:acceleration;
        const float rateLimit=std::sqrt(brake*angle);
        const float brakeSlew=TT_ROLL_HOLD_SPLIT_BRAKE?
            qMin(TT_ROLL_HOLD_BRAKE_SLEW_DPS2,acceleration):acceleration;
        const float riseStep=acceleration*.001f,brakeStep=brakeSlew*.001f;
        QCOMPARE(VelCtrl_SetAccelerationAxis(0,acceleration),0);
        const auto attitudeCycle=[&](float roll){
            Binary_UpdateAttitudeInput(roll,0.f,4,appTick+1);
            axesFunctionCycle();
        };
        for(int n=0;n<110;++n)attitudeCycle(angle);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,10,gainTenths));
        for(int n=0;n<120;++n){
            const float before=axisStatus(0).target_ramp;
            attitudeCycle(angle);
            const float after=axisStatus(0).target_ramp;
            if(after!=0.f)
                QVERIFY(std::abs(after-before-qMin(riseStep,rateLimit-before))<tolerance);
        }
        QVERIFY(axisStatus(0).enabled);
        QVERIFY(std::abs(axisStatus(0).target_ramp-rateLimit)<tolerance);

        for(int n=0;n<220;++n){
            const float before=axisStatus(0).target_ramp;
            attitudeCycle(-angle);
            const float decrease=before-axisStatus(0).target_ramp;
            if(before>=brakeStep)
                QVERIFY(std::abs(decrease-brakeStep)<tolerance);
            else if(before>0.f)
                QVERIFY(decrease>0.f&&decrease<=brakeStep+tolerance);
            else
                QVERIFY(std::abs(decrease-qMin(riseStep,before+rateLimit))<tolerance);
        }
        QVERIFY(std::abs(axisStatus(0).target_ramp+rateLimit)<tolerance);

        for(int n=0;n<120;++n){
            const float before=axisStatus(0).target_ramp;
            attitudeCycle(0.f);
            QVERIFY(std::abs(axisStatus(0).target_ramp-before-qMin(brakeStep,-before))<tolerance);
        }
        QCOMPARE(axisStatus(0).target_ramp,0.f);
        QVERIFY(axisStatus(0).enabled);
    }

#if TT_ROLL_HOLD_NEAR_LEVEL_BOOST
    void stabilizedTuningUsesFirmwareDefaultsAndUpdatesTheActiveRamp(){
        constexpr float roll=.4f;
        const auto run=[&](int ticks){
            for(int n=0;n<ticks;++n){
                const float gyro[3]={0.f,0.f,0.f};
                Binary_UpdateInsFrame(roll,0.f,gyro,4,uint8_t(appTick+1),appTick+1);
                axesFunctionCycle();
            }
        };
        const auto readTuning=[&]{
            uartTx.clear();
            receiveControl(tt::buildRollHoldTuningQuery());
            run(8);
            tt::Parser parser;
            std::array<tt::RollHoldStatus,3> replies{};
            for(const auto &packet:parser.feed(uartTx)){
                if(packet.kind==tt::Packet::RollHold)replies[packet.rollHold.axis]=packet.rollHold;
            }
            return replies;
        };

        run(110);
        auto replies=readTuning();
        QCOMPARE(int(replies[0].protocolVersion),5);
        QCOMPARE(int(replies[2].protocolVersion),5);
        auto tuning=replies[0].tuning;
        QCOMPARE(tuning.rateTenths,10);
        QCOMPARE(tuning.kpTenths,10);
        QCOMPARE(tuning.boostTenths,30);
        QCOMPARE(tuning.accelTenths,100);
        QCOMPARE(tuning.brakeTenths,100);
        QCOMPARE(tuning.slewTenths,100);

        receiveControl(tt::buildRollHoldTuningStart(2,0,tt::RollHoldRoll,tuning));
        run(6);
        QVERIFY(axisStatus(0).enabled);
        QVERIFY(!axisStatus(2).enabled);
        float previous=axisStatus(0).target_ramp;
        run(1);
        QVERIFY(std::abs(axisStatus(0).target_ramp-previous-.01f)<1.e-6f);

        tuning.kpTenths=20;
        tuning.accelTenths=200;
        receiveControl(tt::buildRollHoldTuningUpdate(0,tuning));
        run(1);  // The event commits after the current attitude-control step.
        previous=axisStatus(0).target_ramp;
        run(1);
        QVERIFY(std::abs(axisStatus(0).target_ramp-previous-.02f)<1.e-6f);
        QVERIFY(axisStatus(0).enabled);
        replies=readTuning();
        QCOMPARE(replies[0].tuning.accelTenths,200);
        QCOMPARE(replies[0].tuning.kpTenths,20);
        QCOMPARE(replies[2].tuning.accelTenths,100);
        QCOMPARE(replies[2].tuning.kpTenths,10);
        VelCtrl_Config_t axisConfig{};
        VelCtrl_GetConfigAxis(0,&axisConfig);
        QCOMPARE(axisConfig.acceleration,VEL_CTRL_DEF_ACC_DPS2);

        auto invalid=tuning;
        invalid.slewTenths=10;
        receiveControl(tt::buildRollHoldTuningUpdate(0,invalid));
        run(2);
        replies=readTuning();
        QVERIFY(replies[0].flags&tt::RollHoldTuningRejected);
        QCOMPARE(replies[0].tuning.slewTenths,100);
        QVERIFY(axisStatus(0).enabled);

        uartTx.clear();
        run(100);
        tt::Parser attitudeParser;
        bool receivedAttitude=false;
        for(const auto &packet:attitudeParser.feed(uartTx))
            if(packet.kind==tt::Packet::InsAttitude&&packet.insAttitude.valid)receivedAttitude=true;
        QVERIFY(receivedAttitude);

        tuning.kpTenths=40;
        receiveControl(tt::buildRollHoldTuningUpdate(0,tuning));
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
        run(8);
        QVERIFY(!axisStatus(0).enabled);
        replies=readTuning();
        QCOMPARE(replies[0].tuning.kpTenths,20);
    }

#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    void stabilizationPreviewCanBeAdjustedOnCh2(){
        constexpr float pitch=.025f;
        const auto run=[&](int ticks,float pitchRate){
            for(int n=0;n<ticks;++n){
                const float gyro[3]={0.f,pitchRate,0.f};
                Binary_UpdateInsFrame(0.f,pitch,gyro,4,uint8_t(appTick+1),appTick+1);
                axesFunctionCycle();
            }
        };
        const auto readTuning=[&]{
            uartTx.clear();
            receiveControl(tt::buildRollHoldTuningQuery(true));
            run(8,0.f);
            tt::Parser parser;
            std::array<tt::RollHoldStatus,3> replies{};
            for(const auto &packet:parser.feed(uartTx))
                if(packet.kind==tt::Packet::RollHold)replies[packet.rollHold.axis]=packet.rollHold;
            return replies;
        };

        run(110,-1.f);
        auto replies=readTuning();
        QCOMPARE(int(replies[0].protocolVersion),6);
        QCOMPARE(int(replies[2].protocolVersion),6);
        const int ch0InitialPreview=TT_ROLL_HOLD_RATE_PREVIEW?12:0;
        QCOMPARE(replies[0].tuning.previewMs,ch0InitialPreview);
        auto tuning=replies[2].tuning;
        QCOMPARE(tuning.previewMs,0);
        tuning.boostTenths=0;
        receiveControl(tt::buildRollHoldTuningStart(2,2,tt::RollHoldPitch,tuning,true));
        run(110,-1.f);
        QVERIFY(axisStatus(2).enabled);
        QVERIFY(std::abs(axisStatus(2).target_ramp-pitch)<1.e-5f);

        tuning.previewMs=12;
        receiveControl(tt::buildRollHoldTuningUpdate(2,tuning,true));
        run(110,-1.f);
        QVERIFY(std::abs(axisStatus(2).target_ramp-(pitch-.012f))<1.e-5f);
        run(110,1.f);
        QVERIFY(std::abs(axisStatus(2).target_ramp-pitch)<1.e-5f);
        replies=readTuning();
        QCOMPARE(replies[2].tuning.previewMs,12);
        QCOMPARE(replies[0].tuning.previewMs,ch0InitialPreview);

        receiveControl(tt::buildRollHoldTuningUpdate(2,tuning)); // Legacy v5 does not carry preview.
        run(110,-1.f);
        QVERIFY(std::abs(axisStatus(2).target_ramp-(pitch-.012f))<1.e-5f);
        tuning.previewMs=0;
        receiveControl(tt::buildRollHoldTuningUpdate(2,tuning,true));
        run(110,-1.f);
        QVERIFY(std::abs(axisStatus(2).target_ramp-pitch)<1.e-5f);
        QCOMPARE(readTuning()[2].tuning.previewMs,0);
    }

    void stabilizedAttitudeIntegralCancelsGyroBiasAndHoldsZero(){
        constexpr float biasDps=0.01f; // Simulated uncompensated gyro bias / Earth-rate offset.
        const std::array<float,3> gyro{biasDps,0.f,0.f};
        uint8_t sequence=0;
        const auto runWithError=[&](float rollDeg,const std::array<float,3> &g,int ticks){
            for(int n=0;n<ticks;++n){
                Binary_UpdateInsFrame(rollDeg,0.f,g.data(),4,++sequence,appTick+1);
                axesFunctionCycle();
            }
        };
        // Start with direction=1: positive roll requires negative command, and positive gyro maps to +inertial.
        runWithError(0.f,gyro,110);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,10,10));
        runWithError(0.f,gyro,8);
        QVERIFY(axisStatus(0).enabled);

        // During fast motion (|rate| > 0.15 deg/s), the quasi-static bias integrator must not wind up.
        const std::array<float,3> fastGyro{0.5f,0.f,0.f};
        runWithError(0.01f,fastGyro,300);
        // Immediately return to 0 deg and verify zero command (no wound-up integral).
        runWithError(0.f,fastGyro,100);
        QVERIFY(qAbs(axisStatus(0).target_ramp)<1.e-6f);

        // Now hold a small steady error (0.01 deg) at low rate for > 150 ms dwell + integration time.
        runWithError(0.01f,gyro,400);
        // Return error to 0.000 deg: the learned bias integral must remain held (not crushed by brake_rate=0).
        runWithError(0.f,gyro,100);
        const float learnedBias=axisStatus(0).target_ramp;
        QVERIFY(learnedBias>0.0005f&&learnedBias<=0.050001f);

        // Stop must clear the attitude integrator cleanly.
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
        runWithError(0.f,gyro,4);
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        QCOMPARE(axisStatus(0).target_ramp,0.f);
    }

    void stabilizedGyroDerivativeScalesWithSampleSpan(){
        QCOMPARE(VelCtrl_SetPidAxis(0,0.2f,0.f,0.01f),0);
        uint8_t sequence=0;
        std::array<float,3> gyro{0.f,0.f,0.f};
        for(int n=0;n<110;++n){
            Binary_UpdateInsFrame(0.f,0.f,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        }
        receiveControl(tt::buildRollHold(1,1,0,tt::RollHoldRoll,10,10));
        for(int n=0;n<10;++n){
            Binary_UpdateInsFrame(0.f,0.f,gyro.data(),4,++sequence,appTick+1);
            axesFunctionCycle();
        }
        QVERIFY(axisStatus(0).enabled);
        // Simulate a 4 ms INS update interval (250 Hz) with a 0.4 deg/s step (true filtered step = 0.2 deg/s in 4 ms -> 50 deg/s^2).
        axesFunctionCycle();
        axesFunctionCycle();
        axesFunctionCycle();
        gyro[0]=0.4f;
        Binary_UpdateInsFrame(0.f,0.f,gyro.data(),4,++sequence,appTick+1);
        axesFunctionCycle();
        VelCtrl_Diagnostics_t d{};
        VelCtrl_GetDiagnosticsAxis(0,&d);
        // With 1 ms scaling, 0.2 deg/s * 1000 Hz * 0.01 would be 2.0 V; with 4 ms scaling it is 0.5 V (or filtered <= 0.5 V).
        QVERIFY(std::abs(d.d_term)>0.1f&&std::abs(d.d_term)<=0.501f);
        // Next held tick must not drop D to a zero-spike when D filter is active (or must remain bounded).
        axesFunctionCycle();
        VelCtrl_Diagnostics_t held{};
        VelCtrl_GetDiagnosticsAxis(0,&held);
        QVERIFY(std::abs(held.d_term)<=0.501f);
    }
#endif
#endif
#endif

    void stabilizedRecoveryBoostKeepsInBandGain(){
#if TT_ROLL_HOLD_NEAR_LEVEL_BOOST
        const float maxStep=TT_ROLL_HOLD_FAST_SETTLE?
            qMin(TT_ROLL_HOLD_ACCEL_DPS2,VEL_CTRL_DEF_ACC_DPS2)*.001f+.000001f:.002001f;
        const auto expectedRate=[](float kp,float boost,float error){
            float rate=kp*error;
            if(boost>kp&&error>.001f){
                const float span=.25f-.001f;
                const float u=qMin(1.f,(error-.001f)/span);
                rate+=(boost-kp)*span*(u-.5f*u*u);
            }
            return rate;
        };
        const auto attitudeCycle=[&](float roll,float pitch){
            Binary_UpdateAttitudeInput(roll,pitch,4,appTick+1);
            axesFunctionCycle();
        };
        for(int n=0;n<110;++n)attitudeCycle(0.f,0.f);
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,10,10));
        attitudeCycle(0.f,0.f);
        receiveControl(tt::buildRollHold(1,2,2,tt::RollHoldPitch,10,20));
        for(int n=0;n<8;++n)attitudeCycle(0.f,0.f);
        QVERIFY(axisStatus(0).enabled&&axisStatus(2).enabled);
        for(int n=0;n<150;++n){
            const auto before0=axisStatus(0),before2=axisStatus(2);
            attitudeCycle(.07f,-.07f);
            const auto after0=axisStatus(0),after2=axisStatus(2);
            QVERIFY(qAbs(after0.target_ramp-before0.target_ramp)<=maxStep);
            QVERIFY(qAbs(after2.target_ramp-before2.target_ramp)<=maxStep);
            QCOMPARE(after0.target_ramp,after0.target_set);
            QCOMPARE(after2.target_ramp,after2.target_set);
        }
        const float at007=expectedRate(1.f,3.f,.07f);
        QVERIFY(qAbs(axisStatus(0).target_ramp-at007)<1.e-5f);
        QVERIFY(qAbs(axisStatus(2).target_ramp+expectedRate(2.f,3.f,.07f))<1.e-5f);
        // Verify no zero-slope flat plateau between 0.084 deg and 0.25 deg: strictly increasing!
        for(int n=0;n<250;++n)attitudeCycle(.15f,-.15f);
        const float at015=axisStatus(0).target_ramp;
        QVERIFY(qAbs(at015-expectedRate(1.f,3.f,.15f))<1.e-5f);
        QVERIFY(at015>at007+.10f);
        for(int n=0;n<250;++n)attitudeCycle(.25f,-.25f);
        const float at025=axisStatus(0).target_ramp;
        QVERIFY(qAbs(at025-expectedRate(1.f,3.f,.25f))<1.e-5f);
        QVERIFY(at025>at015+.10f);
        for(int n=0;n<250;++n)attitudeCycle(.27f,-.27f);
        // Beyond 0.25 deg, slope returns smoothly to Kp (delta = Kp * 0.02).
        QVERIFY(qAbs(axisStatus(0).target_ramp-(at025+.02f))<1.e-5f);
        QVERIFY(qAbs(axisStatus(2).target_ramp+expectedRate(2.f,3.f,.27f))<1.e-5f);
        for(int n=0;n<400;++n)attitudeCycle(.0008f,-.0008f);
        QVERIFY(qAbs(axisStatus(0).target_ramp-.0008f)<1.e-6f);
        QVERIFY(qAbs(axisStatus(2).target_ramp+.0016f)<1.e-6f);
#else
        QSKIP("recovery boost is disabled in this build");
#endif
    }

    void orientationChangePreservesVelocityHistoryAndInhibitsUnmatchedEnable(){
        constexpr uint8_t axis=2u;
        auto &e=axisEncoder(axis);
        e.position=1000u;
        tickAxis(axis);
        for(int i=0;i<12;++i){++e.position;tickAxis(axis);}
        const float speed=axisStatus(axis).vel_dps;
        QVERIFY(speed>0.f&&speed<.1f);
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis,1u,uint8_t(3u-FPGA_IO_DirectionAxis(axis,1u))),uint8_t(1));
        VelCtrl_RebaseFeedbackAxis(axis);
        QCOMPARE(axisStatus(axis).vel_dps,-speed);
        QCOMPARE(VelCtrl_EnableAxis(axis,1),-1);
        QCOMPARE(enablePin,GPIO_PIN_RESET);
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis,0u,uint8_t(3u-FPGA_IO_DirectionAxis(axis,0u))),uint8_t(1));
        --e.position;tickAxis(axis);
        VelCtrl_Diagnostics_t diagnostic;
        VelCtrl_GetDiagnosticsAxis(axis,&diagnostic);
        QVERIFY(std::abs(diagnostic.raw_velocity+360000.f/VEL_CTRL_ENC_MODULO)<1e-7f);
        QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
    }

    void pairedDirectionsPreserveCh0PhysicalFeedforward(){
#if defined(VEL_CTRL_CH0_ANGLE_FF_ENABLE) && VEL_CTRL_CH0_ANGLE_FF_ENABLE && !VEL_CTRL_CH0_PID_CORE
        constexpr uint8_t axis=0u;
        constexpr uint32_t mask=FPGA_IO_ENC_CONTROL_POSITION_MASK;
        uint16_t originalCode=0u;
        for(bool reversed:{false,true}){
            init();
            auto &e=axisEncoder(axis);
            setAxisAngle(axis,30.0);
            uint32_t count=e.position;
            if(reversed){
                QCOMPARE(FPGA_IO_SetDirectionAxis(axis,1u,2u),uint8_t(1));
                QCOMPARE(FPGA_IO_SetDirectionAxis(axis,0u,2u),uint8_t(1));
            }
            QCOMPARE(VelCtrl_SetPidAxis(axis,0.f,0.f,0.f),0);
            VelCtrl_SetAccelerationAxis(axis,100000.f);
            VelCtrl_SetTargetAxis(axis,reversed?-1.f:1.f);
            tickAxis(axis);
            QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
            for(int i=0;i<25;++i){
                count=(count+93u)&mask; // Same physical motion in both passes.
                e.position=reversed?(0u-count)&mask:count;
                tickAxis(axis);
            }
            if(reversed)QCOMPARE(dacCodes[axis],originalCode);
            else{
                originalCode=dacCodes[axis];
                QVERIFY(originalCode!=uint16_t(0x8000));
            }
        }
#else
        QSKIP("CH0 angle feedforward in the commissioned PID is disabled in this build");
#endif
    }

    void pidStorageLoadsRealControllersWithoutEnable(){
        const float pid[6]={.4f,.44f,0,6,0,16};QCOMPARE(PIDStore_SaveAxis(0,pid),int(PID_STORE_OK));
        VelCtrl_Init();VelCtrl_InitAxis(0);PosCtrl_Init();PosCtrl_InitAxis(0);Binary_Init();
        VelCtrl_Config_t c;VelCtrl_GetConfigAxis(0,&c);QCOMPARE(c.kp,.4f);QCOMPARE(c.ki,.44f);QCOMPARE(c.kd,0.f);
        float posPid[3];PosCtrl_GetPidAxis(0,posPid);QCOMPARE(posPid[0],6.f);QCOMPARE(posPid[2],16.f);
        VelCtrl_GetConfigAxis(2,&c);QCOMPARE(c.kp,.001f);QCOMPARE(c.ki,.02f); // Unsaved CH2 defaults retained.
        for(uint8_t a:{uint8_t(0),uint8_t(2)}){QCOMPARE(axisStatus(a).enabled,uint8_t(0));VelCtrl_GetConfigAxis(a,&c);QCOMPARE(c.enable_pending,uint8_t(0));}
        QCOMPARE(enablePin,GPIO_PIN_RESET);QCOMPARE(enablePin0,GPIO_PIN_RESET);
    }
    void stabilizationTuningFlashRestoresBothAxesWithoutEnable(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        const auto readTuning=[&]{
            uartTx.clear();
            receiveControl(tt::buildRollHoldTuningQuery(true,true));
            for(int i=0;i<8;++i)axesFunctionCycle();
            tt::Parser parser;
            std::array<tt::RollHoldStatus,3> replies{};
            for(const auto &packet:parser.feed(uartTx))
                if(packet.kind==tt::Packet::RollHold)replies[packet.rollHold.axis]=packet.rollHold;
            return replies;
        };
        const auto storage=[&](int axis,int operation,quint32 revision,bool extended=true){
            uartTx.clear();
            receiveControl(tt::buildPidStorage(axis+1,operation,123,revision,extended));
            axesFunctionCycle();
            appTick+=2;
            Binary_PersistenceTask();
            Binary_AfterControlAxes();
            tt::Parser parser;
            for(const auto &packet:parser.feed(uartTx))
                if(packet.kind==tt::Packet::Storage&&packet.storage.token==123)return packet.storage;
            tt::PidStorageStatus missing;
            missing.result=255;
            return missing;
        };

        // CH2 inherits the live speed acceleration on its first write. Saving persists the readback.
        QCOMPARE(VelCtrl_SetAccelerationAxis(2,16.f),0);
        const auto initial=readTuning();
        auto ch0=initial[0].tuning;
        auto ch2=initial[2].tuning;
        QCOMPARE(ch2.accelTenths,160);
        QCOMPARE(ch0.engageSpeedTenths,tt::RollHoldDefaultEngageSpeedTenths);
        QCOMPARE(ch2.engageSpeedTenths,tt::RollHoldDefaultEngageSpeedTenths);
        ch0.rateTenths=60;ch0.kpTenths=120;ch0.boostTenths=200;
        ch0.accelTenths=240;ch0.brakeTenths=180;ch0.slewTenths=130;ch0.engageSpeedTenths=75;
        ch2.rateTenths=80;ch2.kpTenths=140;ch2.boostTenths=180;ch2.previewMs=17;ch2.engageSpeedTenths=0;
        receiveControl(tt::buildRollHoldTuningUpdate(0,ch0,true,true));
        axesFunctionCycle();
        receiveControl(tt::buildRollHoldTuningUpdate(2,ch2,true,true));
        axesFunctionCycle();
        const int section=PID_STORE_SECTION_ROLL_HOLD;
        QCOMPARE(storage(0,section,0).result,quint8(5));
        QCOMPARE(pid_mock_programs,0u);
        const auto saved0=storage(0,section,1);
        QCOMPARE(saved0.result,quint8(0));
        QCOMPARE(saved0.format,quint16(3));
        QCOMPARE(saved0.savedSections,quint8(0x20));
        PIDStore_AxisSettings savedSettings{};
        QVERIFY(PIDStore_GetAxisSettings(0,&savedSettings));
        // Persist the effective CH0 default as shown by E1, including the trial's 12 ms.
        QCOMPARE(int(savedSettings.roll_hold_tuning.preview_ms),ch0.previewMs);
        QCOMPARE(int(savedSettings.roll_hold_tuning.engage_speed_tenths),ch0.engageSpeedTenths);
        QCOMPARE(storage(2,0,0).savedSections,quint8(0));
        QCOMPARE(storage(2,section,1).result,quint8(0));
        const auto legacy=storage(0,0,0,false);
        QCOMPARE(legacy.format,quint16(2));
        QCOMPARE(legacy.savedSections,quint8(0));

        VelCtrl_Init();VelCtrl_InitAxis(0);PosCtrl_Init();PosCtrl_InitAxis(0);Binary_Init();
        const auto restored=readTuning();
        QVERIFY(restored[0].tuning==ch0);
        QVERIFY(restored[2].tuning==ch2);
        for(int axis:{0,2}){
            QCOMPARE(axisStatus(uint8_t(axis)).enabled,uint8_t(0));
            QCOMPARE(restored[axis].state,quint8(TT_ROLL_HOLD_OFF));
            QCOMPARE(storage(axis,0,0).loadedSections,quint8(0x20));
        }
#else
        QSKIP("This build has no stabilization gyro tuning.");
#endif
    }
    void stabilizationDynamicEngageAndBumplessHandover(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        constexpr uint8_t axis=0;
        auto &sample=axisEncoder(axis);
        const auto readV7=[&]{
            uartTx.clear();
            receiveControl(tt::buildRollHoldTuningQuery(true,true));
            const float zeroGyro[3]={0.f,0.f,0.f};
            for(int i=0;i<8;++i){
                Binary_UpdateInsFrame(2.0f,0.f,zeroGyro,4,uint8_t(appTick+1),appTick+1);
                axesFunctionCycle();
            }
            tt::Parser parser;
            tt::RollHoldStatus reply{};
            for(const auto &packet:parser.feed(uartTx))
                if(packet.kind==tt::Packet::RollHold&&packet.rollHold.axis==axis)reply=packet.rollHold;
            return reply;
        };
        const auto advanceMotion=[&](double dps,float rollDeg,float gyroXDps,int ticks){
            const double countsPerMs=dps*(33554432.0/360.0)*0.001;
            double accum=0.0;
            const float gyro[3]={gyroXDps,0.f,0.f};
            for(int i=0;i<ticks;++i){
                accum+=countsPerMs;
                const int32_t step=int32_t(std::lround(accum));
                accum-=step;
                sample.position=(sample.position+uint32_t(step))&FPGA_IO_ENC_CONTROL_POSITION_MASK;
                Binary_UpdateInsFrame(rollDeg,0.f,gyro,4,uint8_t(appTick+1),appTick+1);
                axesFunctionCycle();
            }
        };

        // Warm up INS readiness while unpowered axis sways at +3.0 deg/s (direction=2: positive motion -> -3.0 deg/s roll gyro).
        advanceMotion(3.0,2.0f,-3.0f,110);
        const auto initial=readV7();
        QCOMPARE(int(initial.protocolVersion),7);
        QCOMPARE(initial.tuning.engageSpeedTenths,50);

        // Re-warm INS readiness while swaying at +3.0 deg/s, then engage smoothly.
        advanceMotion(3.0,2.0f,-3.0f,110);
        auto startTuning=initial.tuning;
        startTuning.rateTenths=100; // 10 deg/s limit.
        receiveControl(tt::buildRollHoldTuningStart(2,axis,tt::RollHoldRoll,startTuning,true,true));
        advanceMotion(3.0,2.0f,-3.0f,4);
        QVERIFY(axisStatus(axis).enabled);
        QVERIFY2(axisStatus(axis).target_ramp>2.0f,
                 qPrintable(QString("Expected bumpless handover near +3.0 deg/s, got %1").arg(axisStatus(axis).target_ramp)));

        // Stop stabilization, then sway at +7.0 deg/s (> default +/-5.0 deg/s): must be rejected.
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,axis));
        advanceMotion(7.0,2.0f,7.0f,40);
        QVERIFY(!axisStatus(axis).enabled);
        uartTx.clear();
        receiveControl(tt::buildRollHoldTuningStart(2,axis,tt::RollHoldRoll,startTuning,true,true));
        advanceMotion(7.0,2.0f,7.0f,5);
        QVERIFY(!axisStatus(axis).enabled);
        tt::Parser parser;
        bool rejected=false;
        for(const auto &packet:parser.feed(uartTx))
            if(packet.kind==tt::Packet::RollHold&&packet.rollHold.axis==axis)
                rejected|=packet.rollHold.reason==TT_ROLL_HOLD_CH2_NOT_READY;
        QVERIFY(rejected);

        // Raise engage speed limit to +/-10.0 deg/s via E0 v7 UPDATE: +7.0 deg/s is now accepted.
        startTuning.engageSpeedTenths=100;
        receiveControl(tt::buildRollHoldTuningUpdate(axis,startTuning,true,true));
        advanceMotion(7.0,2.0f,7.0f,5);
        QCOMPARE(readV7().tuning.engageSpeedTenths,100);
        receiveControl(tt::buildRollHoldTuningStart(2,axis,tt::RollHoldRoll,startTuning,true,true));
        advanceMotion(7.0,2.0f,7.0f,5);
        QVERIFY(axisStatus(axis).enabled);

        // Active host rate command on axis (even < 10 deg/s) must still be rejected.
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,axis));
        advanceMotion(0.0,0.0f,0.0f,20);
        std::array<tt::AxisCommand,3> cmd{};
        cmd[axis]={0x64,0.0,0.0};
        receiveControl(axesControlFrame(cmd));
        advanceMotion(0.0,0.0f,0.0f,5);
        cmd[axis]={0x69,2.0,10.0};
        receiveControl(axesControlFrame(cmd));
        advanceMotion(2.0,1.0f,-2.0f,20);
        uartTx.clear();
        receiveControl(tt::buildRollHoldTuningStart(2,axis,tt::RollHoldRoll,startTuning,true,true));
        advanceMotion(2.0,1.0f,-2.0f,5);
        bool activeCmdRejected=false;
        for(const auto &packet:parser.feed(uartTx))
            if(packet.kind==tt::Packet::RollHold&&packet.rollHold.axis==axis)
                activeCmdRejected|=packet.rollHold.reason==TT_ROLL_HOLD_CH2_NOT_READY;
        QVERIFY(activeCmdRejected);
#else
        QSKIP("This build has no stabilization gyro tuning.");
#endif
    }

    void stabilizationLimitExceedCagesToEncoderZeroAndRecoversAfterOneMinute_data(){
        QTest::addColumn<int>("axis");
        QTest::addColumn<double>("tripAngleDeg");
        QTest::addColumn<quint8>("expectedAlarmBit");
        QTest::newRow("CH0-upper-limit")<<0<<25.2<<quint8(TT_CB_STATUS_INNER_UPPER_OK);
        QTest::newRow("CH2-lower-limit")<<2<<-25.2<<quint8(TT_CB_STATUS_OUTER_LOWER_OK);
    }

    void stabilizationLimitExceedCagesToEncoderZeroAndRecoversAfterOneMinute(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        QFETCH(int,axis);
        QFETCH(double,tripAngleDeg);
        QFETCH(quint8,expectedAlarmBit);
        const uint8_t ch=uint8_t(axis);
        const uint8_t other=axis==0?2u:0u;
        const auto attitude=axis==0?tt::RollHoldRoll:tt::RollHoldPitch;
        const auto otherAttitude=axis==0?tt::RollHoldPitch:tt::RollHoldRoll;
        QCOMPARE(VelCtrl_SetPidAxis(ch,0.2f,0.f,0.f),0);
        uint8_t seq=0u;
        auto latestControlBoardMask=[&](const QByteArray &buf)->int{
            // RS422-1 同时发 EB 90 31 记录帧，反向查找最近一帧校验正确的 AA AA DD。
            for(int start=buf.size()-int(TT_CONTROL_BOARD_STATUS_SIZE);start>=0;--start){
                if(quint8(buf[start])!=0xAAu||quint8(buf[start+1])!=0xAAu||quint8(buf[start+2])!=0xDDu)continue;
                quint8 s=0;for(int k=2;k<14;++k)s=quint8(s+quint8(buf[start+k]));
                if(s==quint8(buf[start+14]))return int(quint8(buf[start+5]));
            }
            return -1;
        };
        const auto stepIns=[&](float angleDeg,float gyroDps,bool publishIns=true){
            const float roll=axis==0?angleDeg:0.f;
            const float pitch=axis==2?angleDeg:0.f;
            const float gyro[3]={axis==0?gyroDps:0.f,axis==2?gyroDps:0.f,0.f};
            if(publishIns)Binary_UpdateInsFrame(roll,pitch,gyro,4,++seq,appTick+1u);
            axesFunctionCycle();
        };

        // Start dual-axis stabilization cleanly near mechanical zero 0 deg.
        setAxisAngle(0,0.0);setAxisAngle(2,0.0);
        for(int i=0;i<110;++i)stepIns(0.f,0.f);
        receiveControl(tt::buildRollHold(1,2,ch,attitude,150,100));
        stepIns(0.f,0.f);
        receiveControl(tt::buildRollHold(1,2,other,otherAttitude,150,100));
        for(int i=0;i<20;++i)stepIns(0.f,0.f);
        QVERIFY(axisStatus(ch).enabled);
        QVERIFY(axisStatus(other).enabled);
        const int normalMask=latestControlBoardMask(uartInsTx);
        QVERIFY(normalMask>=0);
        QVERIFY((normalMask&expectedAlarmBit)!=0);

        // Cross +/-25 deg limit: axis stays enabled, asserts AA AA DD limit alarm, switches to encoder control.
        double encDeg=tripAngleDeg;
        setAxisAngle(ch,encDeg);
        uartInsTx.clear();uartNetTx.clear();
        for(int i=0;i<40;++i)stepIns(5.f,4.f); // Non-zero INS angle & gyro should NOT drive or fault caged axis.
        QVERIFY(axisStatus(ch).enabled);
        QVERIFY(axisStatus(other).enabled);
        const int alarmMask=latestControlBoardMask(uartInsTx);
        QVERIFY(alarmMask>=0);
        QCOMPARE(alarmMask&expectedAlarmBit,0);
        // Command must drive encoder back toward 0 deg (opposite sign of tripAngleDeg).
        QVERIFY(tripAngleDeg*axisStatus(ch).target_ramp< -0.1f);
        // Inner velocity loop must use encoder feedback (0 deg/s here), NOT INS gyro (4 deg/s):
        // p_term == kp * (command_used - 0).
        VelCtrl_Diagnostics_t diag{};
        VelCtrl_GetDiagnosticsAxis(ch,&diag);
        QVERIFY(std::abs(diag.p_term-0.2f*diag.command_used)<1.e-4f);

        // Simulate gimbal slewing back to mechanical zero under encoder command.
        for(int i=0;i<6000;++i){
            encDeg+=double(axisStatus(ch).target_ramp)*0.001;
            setAxisAngle(ch,encDeg);
            stepIns(28.f,0.f); // Ship still rolling > 25 deg while gimbal returns to 0 deg.
            QVERIFY(axisStatus(ch).enabled);
        }
        QVERIFY2(std::abs(encDeg)<0.05,qPrintable(QString("Expected encoder return to 0 deg, got %1").arg(encDeg)));
        QVERIFY(std::abs(axisStatus(ch).target_ramp)<0.2f);
        // Both 100 Hz INS and 1 Hz network board status frames still report the latched limit alarm while caged.
        QCOMPARE(latestControlBoardMask(uartInsTx)&expectedAlarmBit,0);
        QCOMPARE(latestControlBoardMask(uartNetTx)&expectedAlarmBit,0);

        // Momentary INS dropout while caged must NOT disable the gimbal; keep holding encoder 0 deg.
        for(int i=0;i<50;++i){
            stepIns(0.f,0.f,false);
            QVERIFY(axisStatus(ch).enabled);
        }

        // Hold encoder at 0 deg with INS inside +/-25 deg for 30 s, then spike > 25 deg (must reset 60 s timer).
        setAxisAngle(ch,0.0);
        for(int i=0;i<30000;++i)stepIns(8.f,0.f);
        QCOMPARE(latestControlBoardMask(uartInsTx)&expectedAlarmBit,0);
        QVERIFY(std::abs(axisStatus(ch).target_ramp)<0.01f);
        for(int i=0;i<10;++i)stepIns(26.f,0.f); // Exceeds +/-25 deg -> resets 1-minute countdown.

        // 40 s after the spike: still < 60 s, must remain caged at encoder 0 deg.
        for(int i=0;i<40000;++i)stepIns(8.f,0.f);
        QCOMPARE(latestControlBoardMask(uartInsTx)&expectedAlarmBit,0);
        QVERIFY(std::abs(axisStatus(ch).target_ramp)<0.01f);

        // Remaining 20 s (+ a few ms to ramp): reaches continuous 60 s within +/-25 deg -> resumes INS stabilization!
        uartInsTx.clear();
        for(int i=0;i<20050;++i)stepIns(8.f,0.f);
        QVERIFY(axisStatus(ch).enabled);
        const int recoveredMask=latestControlBoardMask(uartInsTx);
        QVERIFY(recoveredMask>=0);
        QVERIFY((recoveredMask&expectedAlarmBit)!=0);
        // Positive INS roll/pitch (+8 deg) with direction=2 demands positive stabilizing velocity command.
        QVERIFY2(axisStatus(ch).target_ramp>0.5f,
                 qPrintable(QString("Expected INS stabilization command > 0.5 deg/s, got %1").arg(axisStatus(ch).target_ramp)));
        // Confirm inner loop switched back to INS gyro feedback.
        for(int i=0;i<15;++i)stepIns(0.f,1.5f);
        VelCtrl_GetDiagnosticsAxis(ch,&diag);
        // direction=2 maps +1.5 deg/s gyro to -1.5 deg/s inertial velocity -> err = cmd - (-1.5).
        QVERIFY(std::abs(diag.p_term-0.2f*(diag.command_used+1.5f))<0.05f);

        // Trigger limit again and verify user STOP exits cleanly while caged.
        setAxisAngle(ch,tripAngleDeg);
        for(int i=0;i<10;++i)stepIns(0.f,0.f);
        QVERIFY(axisStatus(ch).enabled);
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,ch));
        for(int i=0;i<5;++i)stepIns(0.f,0.f);
        QCOMPARE(axisStatus(ch).enabled,uint8_t(0));
        QCOMPARE(axisStatus(ch).target_ramp,0.f);
#else
        QSKIP("Limit-exceeded encoder caging requires stabilization gyro tuning build.");
#endif
    }

    void stabilizationRejectsStartWhenEncoderOutsideWorkingRange(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        const float zeroGyro[3]={0.f,0.f,0.f};
        uint8_t seq=0u;
        const auto step=[&](){
            Binary_UpdateInsFrame(-1.2f,3.3f,zeroGyro,4,++seq,appTick+1u);
            axesFunctionCycle();
        };
        const auto reasons=[&](int axis){
            tt::Parser p;QList<quint8> out;
            for(const auto &packet:p.feed(uartTx))
                if(packet.kind==tt::Packet::RollHold&&packet.rollHold.axis==axis)out.append(packet.rollHold.reason);
            return out;
        };
        // 未修零位：CH0 停在 139.8°，CH2 停在 72.7°（台架实测场景）。
        setAxisAngle(0,139.8);setAxisAngle(2,72.7);
        for(int i=0;i<110;++i)step();
        uartTx.clear();
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,150,100));
        for(int i=0;i<20;++i)step();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        QCOMPARE(axisStatus(0).target_ramp,0.f);
        QVERIFY(reasons(0).contains(quint8(TT_ROLL_HOLD_ENCODER_OUT_OF_RANGE)));
        // -30° (330°) 同样拒绝。
        setAxisAngle(0,330.0);
        uartTx.clear();
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,150,100));
        for(int i=0;i<20;++i)step();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        QVERIFY(reasons(0).contains(quint8(TT_ROLL_HOLD_ENCODER_OUT_OF_RANGE)));
        // 修零位后在工作区内（-10°）正常投入，且不处于归零保持。
        setAxisAngle(0,350.0);
        uartTx.clear();
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,150,100));
        for(int i=0;i<20;++i)step();
        QVERIFY(axisStatus(0).enabled);
        const auto ok=reasons(0);
        QVERIFY(!ok.isEmpty());
        QVERIFY(!ok.contains(quint8(TT_ROLL_HOLD_ENCODER_OUT_OF_RANGE)));
        QVERIFY(!ok.contains(quint8(TT_ROLL_HOLD_LIMIT_CAGED)));
        // 运行中晃出 ±25°：仍使能，E1 上报“编码器归零保持中”。
        setAxisAngle(0,26.0);
        uartTx.clear();
        for(int i=0;i<20;++i)step();
        QVERIFY(axisStatus(0).enabled);
        QVERIFY(reasons(0).contains(quint8(TT_ROLL_HOLD_LIMIT_CAGED)));
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
        for(int i=0;i<5;++i)step();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
#else
        QSKIP("Encoder working-range start guard requires stabilization gyro tuning build.");
#endif
    }

    void stabilizationInnerPidIsIndependentFromMotionPid(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        const float zeroGyro[3]={0.f,0.f,0.f};
        uint8_t seq=0u;
        const auto step=[&](float gyroY){
            const float g[3]={0.f,gyroY,0.f};
            Binary_UpdateInsFrame(0.f,0.f,g,4,++seq,appTick+1u);
            axesFunctionCycle();
        };
        setAxisAngle(0,0.0);setAxisAngle(2,0.0);
        QCOMPARE(VelCtrl_SetPidAxis(2u,0.25f,8.0f,0.0f),0);
        for(int i=0;i<110;++i)step(0.f);
        receiveControl(tt::buildRollHold(1,2,2,tt::RollHoldPitch,150,100));
        for(int i=0;i<20;++i)step(0.f);
        QVERIFY(axisStatus(2u).enabled);
        // 在线设置 CH2 独立稳台速度环 PID（P=1.0, I=30.0），不得影响运动控制速度环 PID（仍为 P=0.25, I=8.0）。
        QString err;
        uartTx.clear();
        receiveControl(tt::buildStabilizationVelocityPid(3,1.0,30.0,0.0,&err));
        QVERIFY(err.isEmpty());
        for(int i=0;i<15;++i)step(1.0f);
        VelCtrl_Config_t cfg{};
        VelCtrl_GetConfigAxis(2u,&cfg);
        QCOMPARE(cfg.kp,0.25f);QCOMPARE(cfg.ki,8.0f);
        VelCtrl_Diagnostics_t diag{};
        VelCtrl_GetDiagnosticsAxis(2u,&diag);
        QVERIFY(std::abs(diag.p_term-1.0f*(diag.command_used+1.0f))<0.05f);
        // E5 帧必须回读出独立稳台 PID。
        tt::Parser p;bool gotE5=false;
        for(const auto &pkt:p.feed(uartTx))
            if(pkt.kind==tt::Packet::StabPid&&pkt.stabPid.axis==2&&pkt.stabPid.custom&&
               std::abs(pkt.stabPid.kp-1.0)<1e-4&&std::abs(pkt.stabPid.ki-30.0)<1e-4)
                gotE5=true;
        QVERIFY(gotE5);
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,2));
        for(int i=0;i<5;++i)step(0.f);
#else
        QSKIP("Independent stabilization PID test requires stabilization gyro build.");
#endif
    }

    void mechanicalZeroAllowedBumplesslyWhileStabilizing(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        const float zeroGyro[3]={0.f,0.f,0.f};
        uint8_t seq=0u;
        const auto step=[&](){
            Binary_UpdateInsFrame(0.f,0.f,zeroGyro,4,++seq,appTick+1u);
            axesFunctionCycle();
        };
        setAxisAngle(0,12.5);setAxisAngle(2,352.0);
        for(int i=0;i<110;++i)step();
        receiveControl(tt::buildRollHold(1,2,0,tt::RollHoldRoll,150,100));
        for(int i=0;i<25;++i)step();
        QVERIFY(axisStatus(0).enabled);
        const float outBefore=axisStatus(0).out_v;

        // 投入稳定状态下执行 C7 置零：必须返回 TT_ZERO_OK，保持使能、编码器归 0、测速与 DA 无跳变。
        uartTx.clear();
        receiveControl(tt::buildMechanicalZero(1,77));
        for(int i=0;i<15;++i)step();
        QVERIFY(axisStatus(0).enabled);
        QCOMPARE(FPGA_IO_ENC_Position(0),uint32_t(0));
        QVERIFY(std::abs(axisStatus(0).vel_dps)<0.05f);
        QVERIFY(std::abs(axisStatus(0).out_v-outBefore)<0.05f);
        tt::Parser p;
        bool gotOk=false;
        for(const auto &pkt:p.feed(uartTx))
            if(pkt.kind==tt::Packet::MechanicalZero&&pkt.mechanicalZero.axis==1&&
               pkt.mechanicalZero.requestId==77&&pkt.mechanicalZero.result==tt::MechanicalZeroResult::Success)
                gotOk=true;
        QVERIFY(gotOk);

        // 退出稳定干净停机。
        receiveControl(tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
        for(int i=0;i<5;++i)step();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
#else
        QSKIP("Stabilization mechanical zero test requires stabilization gyro build.");
#endif
    }

    void rs422OneStreamsTelemetryEveryMillisecond(){
        const float gyro[3]={12.5f,-3.25f,0.75f};
        setAxisAngle(0,10.0);setAxisAngle(2,350.0);
        uartNetTx.clear();
        uint8_t seq=0u;
        /* 量产默认关闭 1kHz EB 90 31，仅发送 1Hz AA AA DD 状态帧。 */
        for(int i=0;i<1100;++i){
            Binary_UpdateInsFrame(1.5f,-2.25f,gyro,4,++seq,appTick+1u);
            axesFunctionCycle();
        }
        int default1k=0,defaultBoard=0;
        for(int pos=0;pos+int(TT_CONTROL_BOARD_STATUS_SIZE)<=uartNetTx.size();){
            const auto b=[&](int k){return quint8(uartNetTx[pos+k]);};
            if(pos+int(TT_TELEMETRY_1K_SIZE)<=uartNetTx.size()&&b(0)==0xEBu&&b(1)==0x90u&&b(2)==TT_TELEMETRY_1K_TYPE){
                ++default1k;pos+=int(TT_TELEMETRY_1K_SIZE);continue;
            }
            if(b(0)==0xAAu&&b(1)==0xAAu&&b(2)==0xDDu){++defaultBoard;pos+=int(TT_CONTROL_BOARD_STATUS_SIZE);continue;}
            ++pos;
        }
        QCOMPARE(default1k,0);
        QVERIFY(defaultBoard>=1);

        /* 调试开启 1kHz 开关（D3 sel=6）后，每 1ms 发送 EB 90 31 并附带 1Hz AA AA DD。 */
        QString err;
        const auto enable1k=tt::buildTelemetry1kSwitch(true,&err);
        QVERIFY(err.isEmpty());
        uartNetTx.clear();
        receiveControl(enable1k);
        axesFunctionCycle();
        uartNetTx.clear();
        for(int i=0;i<1100;++i){
            Binary_UpdateInsFrame(1.5f,-2.25f,gyro,4,++seq,appTick+1u);
            axesFunctionCycle();
        }
        int frames=0,boardFrames=0,gaps=0,last=-1;
        double ch0=-1,ch2=-1;float gx=0,roll=0,pitch=0;
        for(int pos=0;pos+int(TT_TELEMETRY_1K_SIZE)<=uartNetTx.size();){
            const auto b=[&](int k){return quint8(uartNetTx[pos+k]);};
            if(b(0)==0xEBu&&b(1)==0x90u&&b(2)==TT_TELEMETRY_1K_TYPE&&b(3)==TT_TELEMETRY_1K_SIZE){
                quint8 s=0;for(int k=2;k<48;++k)s=quint8(s+b(k));
                QCOMPARE(s,b(48));
                if(last>=0&&quint8(last+1)!=b(4))++gaps;
                last=b(4);++frames;
                const char *d=uartNetTx.constData()+pos;
                memcpy(&gx,d+12,4);memcpy(&roll,d+24,4);memcpy(&pitch,d+28,4);
                quint32 e0,e2;memcpy(&e0,d+32,4);memcpy(&e2,d+36,4);
                ch0=e0*1e-7;ch2=e2*1e-7;
                pos+=int(TT_TELEMETRY_1K_SIZE);continue;
            }
            if(b(0)==0xAAu&&b(1)==0xAAu&&b(2)==0xDDu){++boardFrames;pos+=int(TT_CONTROL_BOARD_STATUS_SIZE);continue;}
            ++pos;
        }
        QVERIFY2(frames>=1090,qPrintable(QString("frames=%1").arg(frames)));
        QCOMPARE(gaps,0);
        QVERIFY(boardFrames>=1);
        QCOMPARE(gx,12.5f);QCOMPARE(roll,1.5f);QCOMPARE(pitch,-2.25f);
        QVERIFY(std::abs(ch0-10.0)<1e-4);
        QVERIFY(std::abs(ch2-350.0)<1e-4);
    }

    void insAttitudeV2ReportsContinuityAndChecksumStats(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        const float zeroGyro[3]={0.f,0.f,0.f};
        receiveControl(tt::buildRollHoldTuningQuery(true,true));
        Binary_UpdateInsLinkStats(12345u,2u,3u,1u);
        for(int i=0;i<80;++i){
            Binary_UpdateInsFrame(0.25f,-0.5f,zeroGyro,4,uint8_t(i),appTick+1u);
            axesFunctionCycle();
        }
        tt::Parser parser;
        bool sawValidStats=false;
        for(const auto &packet:parser.feed(uartTx)){
            if(packet.kind==tt::Packet::InsAttitude&&packet.insAttitude.hasLinkStats&&packet.insAttitude.valid){
                QCOMPARE(packet.insAttitude.rxFrames,quint32(12345u));
                QCOMPARE(packet.insAttitude.checksumErrors,quint32(2u));
                QCOMPARE(packet.insAttitude.sequenceGaps,quint32(3u));
                QCOMPARE(packet.insAttitude.duplicates,quint32(1u));
                sawValidStats=true;
            }
        }
        QVERIFY(sawValidStats);

        // Even after INS stops arriving (valid == false), E4 v2 still reports rising checksum errors.
        uartTx.clear();
        Binary_UpdateInsLinkStats(12345u,7u,3u,1u);
        for(int i=0;i<120;++i)axesFunctionCycle();
        parser.reset(tt::Profile::Document);
        bool sawInvalidStats=false;
        for(const auto &packet:parser.feed(uartTx)){
            if(packet.kind==tt::Packet::InsAttitude&&packet.insAttitude.hasLinkStats&&!packet.insAttitude.valid){
                QCOMPARE(packet.insAttitude.rxFrames,quint32(12345u));
                QCOMPARE(packet.insAttitude.checksumErrors,quint32(7u));
                QCOMPARE(packet.insAttitude.sequenceGaps,quint32(3u));
                QCOMPARE(packet.insAttitude.duplicates,quint32(1u));
                sawInvalidStats=true;
            }
        }
        QVERIFY(sawInvalidStats);
#else
        QSKIP("INS E4 v2 stats require v7 stabilization build.");
#endif
    }
    void realPositionAndSpeedControllersKeepAxisParametersSeparate(){
        QCOMPARE(VelCtrl_SetPidAxis(0,.35f,25.f,.00009f),0);
        QCOMPARE(VelCtrl_SetPidAxis(2,.31f,18.f,.00017f),0);
        QCOMPARE(VelCtrl_SetAccelerationAxis(0,20.f),0);
        QCOMPARE(VelCtrl_SetAccelerationAxis(2,12.f),0);
        QCOMPARE(PosCtrl_SetPidPAxis(0,5.f,0.f,80.f),0);
        QCOMPARE(PosCtrl_SetPidPAxis(2,4.f,0.f,15.f),0);
        QCOMPARE(PosCtrl_SetVMaxAxis(0,9.f),0);
        QCOMPARE(PosCtrl_SetVMaxAxis(2,3.f),0);
        QCOMPARE(PosCtrl_SetDecAxis(0,8.f),0);
        QCOMPARE(PosCtrl_SetDecAxis(2,5.f),0);

        VelCtrl_Config_t ch0{},ch2{};
        VelCtrl_GetConfigAxis(0,&ch0);VelCtrl_GetConfigAxis(2,&ch2);
        QCOMPARE(ch0.kp,.35f);QCOMPARE(ch0.ki,25.f);QCOMPARE(ch0.kd,.00009f);
        QCOMPARE(ch2.kp,.31f);QCOMPARE(ch2.ki,18.f);QCOMPARE(ch2.kd,.00017f);
        QCOMPARE(ch0.acceleration,20.f);QCOMPARE(ch2.acceleration,12.f);
        const auto p0=axisPositionStatus(0),p2=axisPositionStatus(2);
        QCOMPARE(p0.vmax,9.f);QCOMPARE(p2.vmax,3.f);QCOMPARE(p0.dec,8.f);QCOMPARE(p2.dec,5.f);
        float pid[3];
        PosCtrl_GetPidAxis(0,pid);QCOMPARE(pid[0],5.f);QCOMPARE(pid[2],80.f);
        PosCtrl_GetPidAxis(2,pid);QCOMPARE(pid[0],4.f);QCOMPARE(pid[2],15.f);
    }
    void pidStorageRejectsPendingEnable(){
        std::array<tt::AxisCommand,3> axes;axes[0].opcode=0x64;receiveControl(axesControlFrame(axes));Binary_BeforeControlAxes();
        VelCtrl_Config_t c;VelCtrl_GetConfigAxis(0,&c);QVERIFY(c.enable_pending);QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        receiveControl(tt::buildPidStorage(1,1,123,0));Binary_BeforeControlAxes();Binary_AfterControlAxes();
        tt::Parser parser;bool rejected=false;for(const auto &p:parser.feed(uartTx))if(p.kind==tt::Packet::Storage){QCOMPARE(p.storage.result,quint8(2));rejected=true;}
        QVERIFY(rejected);appTick+=2;Binary_PersistenceTask();QCOMPARE(pid_mock_erases,0u);
    }

    void overflowingVelocityPidDisablesBeforeDacClamps(){
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            tickAxis(axis);
            QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
            tickAxis(axis);tickAxis(axis);
            QCOMPARE(axisStatus(axis).enabled,uint8_t(1));
            QCOMPARE(VelCtrl_SetPidAxis(axis,std::numeric_limits<float>::max(),0,0),0);
            VelCtrl_SetTargetFastAxis(axis,4.0f);
            tickAxis(axis);
            QCOMPARE(axisStatus(axis).enabled,uint8_t(0));
            QCOMPARE(axisStatus(axis).watchdog,uint8_t(1));
            QCOMPARE(dacCodes[axis],uint16_t(0x8000u));
        }
    }

    void positionArrivalUsesNativeEncoderCode_data(){
        QTest::addColumn<int>("axis");
        QTest::addColumn<float>("target");
        QTest::addColumn<int>("offsetCounts");
        QTest::addColumn<bool>("arrived");
        for(int axis:{0,2}){
            QTest::newRow(qPrintable(QString("ch%1-one-above-zero").arg(axis)))<<axis<<0.f<<1<<true;
            QTest::newRow(qPrintable(QString("ch%1-one-below-zero").arg(axis)))<<axis<<0.f<<-1<<true;
            QTest::newRow(qPrintable(QString("ch%1-two-above-zero").arg(axis)))<<axis<<0.f<<2<<false;
            QTest::newRow(qPrintable(QString("ch%1-two-below-zero").arg(axis)))<<axis<<0.f<<-2<<false;
            QTest::newRow(qPrintable(QString("ch%1-between-codes").arg(axis)))<<axis<<200.f<<0<<true;
            QTest::newRow(qPrintable(QString("ch%1-outside-between-codes").arg(axis)))<<axis<<200.f<<1<<false;
            QTest::newRow(qPrintable(QString("ch%1-wrap-above-target").arg(axis)))<<axis<<359.9995f<<0<<true;
        }
    }
    void positionArrivalUsesNativeEncoderCode(){
        QFETCH(int,axis);QFETCH(float,target);QFETCH(int,offsetCounts);QFETCH(bool,arrived);
        const uint8_t channel=uint8_t(axis);
        constexpr double nativeStep=360.0/(1u<<FPGA_IO_BISS_POSITION_BITS);
        const double nearest=std::llround(double(target)/nativeStep)*nativeStep;
        setAxisAngle(channel,nearest);
        PosCtrl_SetTargetPosAxis(channel,target);
        VelCtrl_EnableAxis(channel,1);
        tickAxis(channel);tickAxis(channel);
        for(int i=0;i<200;++i){tickAxis(channel);PosCtrl_1msIsrAxis(channel,1);}
        setAxisAngle(channel,nearest+offsetCounts*nativeStep);
        for(int i=0;i<200;++i){tickAxis(channel);PosCtrl_1msIsrAxis(channel,1);}
        const auto pos=axisPositionStatus(channel);
        QCOMPARE(pos.target,target);
        QCOMPARE(pos.in_position,uint8_t(arrived));
        QCOMPARE(pos.profile_busy,uint8_t(0));
    }
    void bothAxesUseFiftyMillisecondArrivalTimer(){
        constexpr double nativeStep=360.0/(1u<<FPGA_IO_BISS_POSITION_BITS);
        setAxisAngle(0,180);setAngle(180);PosCtrl_SetTargetPosAxis(0,180);PosCtrl_SetTargetPos(180);
        tickBoth();
        VelCtrl_EnableAxis(0,1);VelCtrl_Enable(1);tickBoth();tickBoth();
        for(int i=0;i<49;++i){tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);}
        QCOMPARE(axisPositionStatus(0).in_position,uint8_t(0));QCOMPARE(positionStatus().in_position,uint8_t(0));
        tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);
        QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));QCOMPARE(positionStatus().in_position,uint8_t(1));
        setAxisAngle(0,180-nativeStep);setAngle(180-nativeStep);
        for(int i=0;i<200;++i){tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);}
        QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));QCOMPARE(positionStatus().in_position,uint8_t(1));
        setAngle(180-2*nativeStep);
        tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);
        QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));
        QCOMPARE(positionStatus().in_position,uint8_t(0));
    }

    void ch0PositionReferenceStartsWithLimitedJerk(){
        setAxisAngle(0,0);PosCtrl_SetTargetPosAxis(0,10);VelCtrl_EnableAxis(0,1);
        tickAxis(0);tickAxis(0);PosCtrl_1msIsrAxis(0,1);
        const auto p=axisPositionStatus(0);
        // Continuous integration of J=10 for 1ms: v=J*t^2/2, x=J*t^3/6.
        QVERIFY(std::abs(p.ref_vel-0.000005f)<1.e-10f);
        QVERIFY(std::abs(p.ref_pos-1.6666667e-9f)<1.e-13f);
        setAngle(0);PosCtrl_SetTargetPos(10);VelCtrl_Enable(1);tick();tick();PosCtrl_1msIsr(1);
#if POS_CTRL_CH2_SCURVE_CASCADE_ENABLE
        QVERIFY(std::abs(positionStatus().ref_vel-.000005f)<1.e-10f);
#else
        QVERIFY(std::abs(positionStatus().ref_vel-.01f)<1.e-7f);
#endif
    }
#if POS_CTRL_CH2_SCURVE_CASCADE_ENABLE
    void ch2PositionCommandUsesScurveAndRetainsHoldingOutput(){
        std::array<tt::AxisCommand,3> commands{};
        commands[2].opcode=0x64;
        receiveControl(axesControlFrame(commands));axesFunctionCycle();axesFunctionCycle();
        QCOMPARE(axisStatus(2).enabled,uint8_t(1));
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        commands[2]={0x61,1,1};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();
        QCOMPARE(Binary_VelocityMode(2),uint8_t(0));
        QVERIFY(std::abs(positionStatus().ref_vel-.000005f)<1.e-10f);

        bool finished=false;
        for(int i=0;i<5000;++i){
            const auto p=positionStatus();
            QVERIFY(p.ref_vel>=0.f && p.ref_vel<=1.f+1.e-6f);
            setAngle(p.ref_pos);axesFunctionCycle();
            if(!p.profile_busy){finished=true;break;}
        }
        QVERIFY(finished);
        setAngle(1);
        for(int i=0;i<250;++i)axesFunctionCycle();
        QCOMPARE(positionStatus().in_position,uint8_t(1));
        QCOMPARE(positionStatus().zone,uint8_t(0));
        QCOMPARE(positionStatus().terminal_brake_enabled,uint8_t(1));

        VelCtrl_SeedIntegratorAxis(2,.12f);
        const auto writes=dacWrites[2];
        for(int i=0;i<100;++i)axesFunctionCycle();
        QCOMPARE(dacWrites[2]-writes,100u); // The velocity loop remains the DAC writer at arrival.
        // The release window can unwind 2 mV in 100 ms while retaining load bias.
        QVERIFY(std::abs(axisStatus(2).out_v-.12f)<.003f);
        QVERIFY(FPGA_IO_CH2_REVERSE_DAC ? dacCodes[2]<32768u : dacCodes[2]>32768u);
        QCOMPARE(axisStatus(0).out_v,0.f);
    }
#endif
    void ch0PositionReferenceDynamics_data(){
        QTest::addColumn<float>("initial");QTest::addColumn<float>("target");
        QTest::addColumn<float>("vmax");QTest::addColumn<float>("acc");
        QTest::addColumn<float>("dec");QTest::addColumn<float>("jerk");
        QTest::newRow("short-triangular")<<0.f<<.01f<<10.f<<10.f<<10.f<<10.f;
        QTest::newRow("ten-degrees")<<0.f<<10.f<<10.f<<10.f<<10.f<<10.f;
        QTest::newRow("cruise")<<0.f<<90.f<<10.f<<10.f<<10.f<<10.f;
        QTest::newRow("asymmetric-negative")<<30.f<<0.f<<3.f<<2.f<<1.f<<10.f;
        QTest::newRow("positive-wrap")<<359.f<<1.f<<10.f<<10.f<<10.f<<10.f;
        QTest::newRow("negative-wrap")<<1.f<<359.f<<10.f<<10.f<<10.f<<10.f;
        QTest::newRow("low-jerk")<<0.f<<1.f<<10.f<<10.f<<10.f<<.01f;
    }
    void ch0PositionReferenceDynamics(){
        QFETCH(float,initial);QFETCH(float,target);QFETCH(float,vmax);
        QFETCH(float,acc);QFETCH(float,dec);QFETCH(float,jerk);
        setAxisAngle(0,initial);PosCtrl_SetTargetPosAxis(0,target);
        PosCtrl_SetVMaxAxis(0,vmax);PosCtrl_SetAccAxis(0,acc);
        PosCtrl_SetDecAxis(0,dec);PosCtrl_SetJerkAxis(0,jerk);PosCtrl_SetPidPAxis(0,0,0,0);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        double previousV=0,previousA=0,previousProgress=0;bool finished=false;
        const double origin=double(axisEncoder(0).position)*360./double(POS_CTRL_ENC_MODULO);
        const double direction=std::remainder(double(target)-origin,360.)>=0?1:-1;
        for(int i=0;i<120000;++i){
            PosCtrl_1msIsrAxis(0,1);const auto p=axisPositionStatus(0);
            const double a=(double(p.ref_vel)-previousV)*1000.;
            const double quantA=(floatUlp(p.ref_vel)+floatUlp(float(previousV)))*1000.;
            const double quantJ=4*std::max(floatUlp(p.ref_vel),floatUlp(float(previousV)))*1.e6;
            QVERIFY(std::isfinite(p.ref_pos));QVERIFY(std::isfinite(p.ref_vel));
            QVERIFY(std::abs(p.ref_vel)<=vmax+1.e-5);
            QVERIFY(direction*p.ref_vel>=-1.e-6);
            const double progress=direction*std::remainder(double(p.ref_pos)-origin,360.);
            const double positionQuant=4*(floatUlp(p.ref_pos)+floatUlp(initial))+1.e-8;
            QVERIFY2(progress>=previousProgress-positionQuant,qPrintable(QString("i=%1 progress=%2 previous=%3 ref=%4 tol=%5").arg(i).arg(progress,0,'g',15).arg(previousProgress,0,'g',15).arg(p.ref_pos,0,'g',15).arg(positionQuant,0,'g',15)));
            QVERIFY(progress<=std::abs(std::remainder(double(target)-origin,360.))+positionQuant);
            previousProgress=progress;
            QVERIFY(a*direction<=acc+quantA+1.e-5);QVERIFY(a*direction>=-dec-quantA-1.e-5);
            QVERIFY2(std::abs(a-previousA)<=jerk*.001+quantJ+1.e-5,"Reference acceleration has an unbounded jerk step");
            previousV=p.ref_vel;previousA=a;
            setAxisAngle(0,p.ref_pos);tickAxis(0);
            if(!p.profile_busy){finished=true;QCOMPARE(p.ref_vel,0.f);
                QVERIFY(std::abs(std::remainder(double(p.ref_pos)-target,360.))<.00004);break;}
        }
        QVERIFY(finished);
    }
    void ch0PositionReferenceReplansWithoutAccelerationJump(){
        PosCtrl_SetTargetPosAxis(0,30);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        double previousV=0,previousA=0,previousX=0;bool finished=false;
        for(int i=0;i<40000;++i){
            if(i==700){PosCtrl_SetTargetPosAxis(0,350);PosCtrl_SetVMaxAxis(0,2);}
            if(i==1800)PosCtrl_SetJerkAxis(0,5);
            PosCtrl_1msIsrAxis(0,1);const auto p=axisPositionStatus(0);
            const double a=(double(p.ref_vel)-previousV)*1000.;
            const double quantJ=4*std::max(floatUlp(p.ref_vel),floatUlp(float(previousV)))*1.e6;
            QVERIFY(std::abs(a-previousA)<=(i>=1800?5.:10.)*.001+quantJ+1.e-5);
            QVERIFY(std::abs(std::remainder(double(p.ref_pos)-previousX,360.))<.011);
            previousV=p.ref_vel;previousA=a;previousX=p.ref_pos;
            setAxisAngle(0,p.ref_pos);tickAxis(0);
            if(i>1800&&!p.profile_busy){finished=true;QCOMPARE(p.ref_vel,0.f);
                QVERIFY(std::abs(std::remainder(double(p.ref_pos)-350.,360.))<.00004);break;}
        }
        QVERIFY(finished);
    }
    void ch0PositionCommandFollowingPlant_data(){
        QTest::addColumn<float>("initial");QTest::addColumn<float>("target");
        QTest::newRow("one")<<0.f<<1.f;
        QTest::newRow("ten")<<0.f<<10.f;
        QTest::newRow("thirty")<<0.f<<30.f;
        QTest::newRow("ninety")<<0.f<<90.f;
        QTest::newRow("negative-ten")<<30.f<<20.f;
        QTest::newRow("wrap-positive")<<359.f<<1.f;
        QTest::newRow("wrap-negative")<<1.f<<359.f;
    }
    void ch0PositionCommandFollowingPlant(){
        QFETCH(float,initial);QFETCH(float,target);
        setAxisAngle(0,initial);PosCtrl_SetTargetPosAxis(0,target);VelCtrl_EnableAxis(0,1);
        tickAxis(0);tickAxis(0);
        const double distance=std::remainder(double(target)-initial,360.);
        const double direction=distance>=0?1:-1,goal=initial+distance;
        double angle=initial,overshoot=0;CommandTrace trace;bool finished=false;
        const QString directory=QString::fromLocal8Bit(qgetenv("TT_TRAJECTORY_TRACE_DIR"));
        QFile file;QTextStream output;
        if(!directory.isEmpty()){
            QVERIFY(QDir().mkpath(directory));
            file.setFileName(directory+"/"+QString::fromLatin1(QTest::currentDataTag())+".csv");
            QVERIFY(file.open(QIODevice::WriteOnly|QIODevice::Truncate));output.setDevice(&file);
            output<<"time_s,reference_deg,reference_dps,command_dps,actual_deg,actual_dps,error_deg,zone,busy\n";
            output.setRealNumberNotation(QTextStream::FixedNotation);output.setRealNumberPrecision(9);
        }
        for(int i=0;i<60000;++i){
            // Command-following ideal plant only, not a model of the motor/drive.
            angle+=axisStatus(0).target_ramp*.001;setAxisAngle(0,angle);tickAxis(0);
            PosCtrl_1msIsrAxis(0,1);const auto p=axisPositionStatus(0);const auto v=axisStatus(0);
            trace.append(v.target_ramp);overshoot=std::max(overshoot,direction*(angle-goal));
            QVERIFY(std::abs(v.target_ramp)<=10.f+1.e-5f);
            QVERIFY(std::abs(std::remainder(double(p.err),360.))<=std::abs(distance)+5.);
            if(file.isOpen())output<<(i+1)*.001<<','<<p.ref_pos<<','<<p.ref_vel<<','<<v.target_ramp<<','<<angle<<','<<v.vel_dps<<','<<p.err<<','<<int(p.zone)<<','<<int(p.profile_busy)<<'\n';
            if((POS_CTRL_MICRO_ENABLE&&POS_CTRL_CH0_MICRO_ENABLE)?p.zone==1:p.in_position!=0){
                finished=true;
                if(POS_CTRL_MICRO_ENABLE&&POS_CTRL_CH0_MICRO_ENABLE){QCOMPARE(v.target_ramp,0.f);QVERIFY(std::abs(p.err)<=POS_CTRL_MICRO_ENTER);}
                else{QCOMPARE(p.zone,uint8_t(0));QVERIFY(std::abs(std::remainder(double(p.target)-axisEncoder(0).position*360./33554432.,360.))<=POS_CTRL_ARRIVAL_TOL_DEG);QVERIFY(std::abs(v.vel_dps)<=POS_CTRL_MICRO_V_ENTER);}
                qInfo("CH0 ideal model %s: time=%.3fs overshoot=%.9fdeg",QTest::currentDataTag(),(i+1)*.001,overshoot);
                break;
            }
        }
        QVERIFY2(finished,"CH0 ideal plant must converge into terminal control");
        QVERIFY2(trace.bounded(10,10,10),"CH0 final command violates acceleration/jerk bounds");
#if POS_CTRL_CH0_SCURVE
        // Interim model regression guard, NOT the final device accuracy target.
        QVERIFY2(overshoot<1.1,"New reference regressed to the old large model overshoot");
#endif
    }
    void ch0DistanceBrakeWithFollowingLag_data(){
        QTest::addColumn<double>("initial");QTest::addColumn<double>("goal");
        QTest::addColumn<double>("lag");QTest::addColumn<float>("acc");
        QTest::addColumn<float>("dec");QTest::addColumn<float>("jerk");
        QTest::newRow("negative-100")<<200.<<100.<<.02<<10.f<<10.f<<10.f;
        QTest::newRow("positive-100")<<90.<<100.<<.02<<10.f<<10.f<<10.f;
        QTest::newRow("one")<<10.<<1.<<.02<<10.f<<10.f<<10.f;
        QTest::newRow("wrap")<<359.<<1.<<.02<<10.f<<10.f<<10.f;
        QTest::newRow("lag-50ms")<<0.<<10.<<.05<<10.f<<10.f<<10.f;
        QTest::newRow("lag-100ms")<<0.<<10.<<.1<<10.f<<10.f<<10.f;
        QTest::newRow("lower-acc")<<0.<<10.<<.02<<5.f<<10.f<<10.f;
        QTest::newRow("lower-dec")<<0.<<10.<<.02<<10.f<<2.f<<10.f;
        QTest::newRow("lower-jerk")<<0.<<10.<<.02<<10.f<<10.f<<5.f;
        QTest::newRow("higher-jerk")<<0.<<10.<<.02<<10.f<<10.f<<20.f;
    }
    void ch0DistanceBrakeWithFollowingLag(){
        QFETCH(double,initial);QFETCH(double,goal);QFETCH(double,lag);
        QFETCH(float,acc);QFETCH(float,dec);QFETCH(float,jerk);
        setAxisAngle(0,initial);PosCtrl_SetTargetPosAxis(0,float(goal));
        PosCtrl_SetVMaxAxis(0,1);PosCtrl_SetAccAxis(0,acc);PosCtrl_SetDecAxis(0,dec);PosCtrl_SetJerkAxis(0,jerk);
        PosCtrl_SetPidPAxis(0,8,0,0);VelCtrl_SetPidAxis(0,.4f,.44f,0);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        const double delta=std::remainder(goal-initial,360.),direction=delta>=0?1:-1;
        double x=initial,velocity=0,overshoot=0;CommandTrace trace;int stable=0;double lastMax=0;
        // Synthetic follower with 2% cruise lag, response lag and quantized encoder.
        // Exercises the actual C governor, not a fitted motor/drive/PID stability model.
        const int ticks=int((std::abs(delta)+70)*1000);
        for(int i=0;i<ticks;++i){
            velocity+=(.98*axisStatus(0).target_ramp-velocity)*.001/lag;
            x+=velocity*.001;setAxisAngle(0,x);tickAxis(0);PosCtrl_1msIsrAxis(0,1);
            const auto p=axisPositionStatus(0);trace.append(axisStatus(0).target_ramp);
            overshoot=std::max(overshoot,direction*(x-(initial+delta)));
            const double residual=std::abs(std::remainder(goal-axisEncoder(0).position*360./33554432.,360.));
            if(i>=ticks-10000)lastMax=std::max(lastMax,residual);
            if(!p.profile_busy&&p.in_position)++stable;else stable=0;
        }
        qInfo("CH0 lag model %s: maxovershoot=%.9f last10max=%.9f stable=%d",QTest::currentDataTag(),overshoot,lastMax,stable);
        QVERIFY2(trace.bounded(acc,dec,jerk),"Distance brake must preserve configured acceleration and jerk");
        // Regression bounds for synthetic lag stress, not device acceptance:
        // 100ms unknown plant delay cannot be cancelled by command kinematics alone.
        QVERIFY2(overshoot<(lag>=.1?.1:.05),"Following-lag stress overshoot exceeds its regression bound");
        QVERIFY2(lastMax<=1./3600.&&stable>=10000,"Quantized follower must stay within1arcsec in final10s");
    }
    void ch0HoldPreservesBiasAndResumesInsideArrivalWindow(){
        setAxisAngle(0,200.01);PosCtrl_SetTargetPosAxis(0,200);
        VelCtrl_SetPidAxis(0,.4f,.44f,0);PosCtrl_SetPidPAxis(0,8,0,0);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        for(int i=0;i<10000;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        for(int i=0;i<3000;++i){setAxisAngle(0,200.00005);tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(2));QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));
        VelCtrl_Diagnostics_t before,after;VelCtrl_GetDiagnosticsAxis(0,&before);QVERIFY(before.i_candidate<-.05f);
        const auto writes=dacWrites[0],writes2=dacWrites[2];
        for(int i=0;i<3000;++i){setAxisAngle(0,200.00005+(i%3-1)*360./33554432.);tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        VelCtrl_GetDiagnosticsAxis(0,&after);QCOMPARE(after.i_candidate,before.i_candidate);
        QVERIFY(axisStatus(0).out_v<-.05f);QCOMPARE(axisStatus(0).enabled,uint8_t(1));
        QCOMPARE(dacWrites[0]-writes,3000u);QCOMPARE(dacWrites[2],writes2);
        // Release at 0.75 * terminal window, without waiting to violate the full arrival window.
        const double releaseStep=0.00005+0.85*POS_CTRL_CH0_TERMINAL_WINDOW;
        for(int i=1;i<=20;++i){setAxisAngle(0,200.00005-releaseStep*i/20.);tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(0));QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));
        for(int i=0;i<100;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        VelCtrl_GetDiagnosticsAxis(0,&after);QVERIFY(after.i_candidate>before.i_candidate+1.e-6f);
    }
    void ch0HoldDoesNotLeakIntoRateOrRetarget(){
        setAxisAngle(0,10);PosCtrl_SetTargetPosAxis(0,10);VelCtrl_SetPidAxis(0,.4f,.44f,0);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        for(int i=0;i<1000;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(2));
        PosCtrl_SetTargetPosAxis(0,11);tickAxis(0);PosCtrl_1msIsrAxis(0,1);
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(0));QVERIFY(axisPositionStatus(0).profile_busy);
        PosCtrl_1msIsrAxis(0,0);VelCtrl_SetTargetAxis(0,.1f);
        for(int i=0;i<300;++i)tickAxis(0);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);QVERIFY(d.i_candidate>.001f);
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(0));
    }
    void ch0HoldKeepsPositionCorrectionWithoutGrowingIntegral(){
        setAxisAngle(0,10);PosCtrl_SetTargetPosAxis(0,10);PosCtrl_SetPidPAxis(0,8,0,0);
        VelCtrl_SetPidAxis(0,.4f,.44f,0);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        for(int i=0;i<1000;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(2));
        VelCtrl_Diagnostics_t before,after;VelCtrl_GetDiagnosticsAxis(0,&before);
        // Remain inside the hold band, but deliberately keep a nonzero error.
        setAxisAngle(0,9.9999);
        for(int i=0;i<500;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(2));
        const double error=10.-axisEncoder(0).position*360./33554432.;
        QVERIFY(error>0);QVERIFY(std::abs(axisStatus(0).target_ramp-8*error)<1.e-7);
        VelCtrl_GetDiagnosticsAxis(0,&after);QCOMPARE(after.i_candidate,before.i_candidate);
        QVERIFY(axisStatus(0).out_v>before.i_candidate);
    }
    void ch0OpposingBiasRecoveryIsBoundedAndModeScoped(){
        tickBoth();
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            VelCtrl_SetPidAxis(axis,.4f,.44f,0);QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
            tickAxis(axis);tickAxis(axis);VelCtrl_SetTargetFastAxis(axis,-.1f);
            QCOMPARE(axisStatus(axis).enabled,uint8_t(1));
            for(int i=0;i<5000;++i)tickAxis(axis);
            VelCtrl_SetTargetFastAxis(axis,0);
        }
        VelCtrl_Diagnostics_t a,b,c;VelCtrl_GetDiagnosticsAxis(0,&a);
        VelCtrl_SetBiasRecoveryAxis(0,1);
        VelCtrl_GetDiagnosticsAxis(2,&c);
        for(int i=0;i<500;++i)tickBoth();
        VelCtrl_GetDiagnosticsAxis(0,&b);
        QVERIFY(std::abs((b.i_candidate-a.i_candidate)-.01f)<.00002f);
        QCOMPARE(b.bias_recovery,uint8_t(1));
        VelCtrl_Diagnostics_t other;VelCtrl_GetDiagnosticsAxis(2,&other);
        QCOMPARE(other.i_candidate,c.i_candidate);QCOMPARE(other.bias_recovery,uint8_t(0));
        VelCtrl_SetIntegratorHoldAxis(0,1);a=b;
        for(int i=0;i<100;++i)tickAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&b);QCOMPARE(b.i_candidate,a.i_candidate);QCOMPARE(b.bias_recovery,uint8_t(0));
        VelCtrl_SetIntegratorHoldAxis(0,0);VelCtrl_SetBiasRecoveryAxis(0,-1);
        for(int i=0;i<100;++i)tickAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&b);QCOMPARE(b.i_candidate,a.i_candidate);
        VelCtrl_SetBiasRecoveryAxis(0,1);VelCtrl_SetTargetAxis(0,0);
        for(int i=0;i<100;++i)tickAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&b);QCOMPARE(b.i_candidate,a.i_candidate);QCOMPARE(b.bias_recovery,uint8_t(0));
        VelCtrl_SetBiasRecoveryAxis(0,1);
        for(int i=0;i<15000;++i){
            tickAxis(0);VelCtrl_GetDiagnosticsAxis(0,&b);
            QVERIFY(b.i_candidate<=0.f);
        }
        QCOMPARE(b.i_candidate,0.f); // Unwind cannot create an opposite new bias.
    }
    void ch0TerminalRecoveryNeedsStallAndStopsOnProgress_data(){
        QTest::addColumn<int>("sign");QTest::newRow("negative-correction")<<1;
        QTest::newRow("positive-correction")<<-1;
    }
    void ch0TerminalRecoveryNeedsStallAndStopsOnProgress(){
        QFETCH(int,sign);
        setAxisAngle(0,100+sign*.001);PosCtrl_SetTargetPosAxis(0,100);
        VelCtrl_SetPidAxis(0,.4f,.44f,0);PosCtrl_SetPidPAxis(0,8,0,0);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        // Build a positive bias that opposes the coming negative correction.
        PosCtrl_1msIsrAxis(0,1);
        VelCtrl_SetTargetFastAxis(0,sign*.1f);
        for(int i=0;i<5000;++i)tickAxis(0);
        for(int i=0;i<2000;++i){
            setAxisAngle(0,100+sign*.001+(i%2?3:-3)*360./33554432.);
            tickAxis(0);PosCtrl_1msIsrAxis(0,1);
        }
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(sign*d.i_candidate>.1f);QCOMPARE(d.bias_recovery,uint8_t(1));
        setAxisAngle(0,100+sign*.0009);
        for(int i=0;i<20;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        tickAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.bias_recovery,uint8_t(0));
        // A new trajectory and leaving position mode both withdraw recovery.
        PosCtrl_SetTargetPosAxis(0,110);tickAxis(0);PosCtrl_1msIsrAxis(0,1);tickAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.bias_recovery,uint8_t(0));
        PosCtrl_1msIsrAxis(0,0);tickAxis(0);VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.bias_recovery,uint8_t(0));
    }
    void ch0RecoveryDoesNotWaitForNoisyArrivalViolation_data(){
        QTest::addColumn<int>("sign");QTest::newRow("negative-correction")<<1;
        QTest::newRow("positive-correction")<<-1;
    }
    void ch0RecoveryDoesNotWaitForNoisyArrivalViolation(){
        QFETCH(int,sign);
        const double meanError=0.72*POS_CTRL_CH0_TERMINAL_WINDOW;
        setAxisAngle(0,100+sign*meanError);PosCtrl_SetTargetPosAxis(0,100);
        VelCtrl_SetPidAxis(0,.4f,.44f,0);PosCtrl_SetPidPAxis(0,8,0,0);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);PosCtrl_1msIsrAxis(0,1);
        VelCtrl_SetTargetFastAxis(0,sign*.1f);
        for(int i=0;i<5000;++i)tickAxis(0);
        int applied=0;
        for(int i=0;i<2000;++i){
            // Entire trace stays within the arrival window. Mean error is above
            // the inner 0.5*window recovery band; jitter crosses that inner
            // boundary briefly and must not keep restarting the timer.
            setAxisAngle(0,100+sign*meanError+(i%2?6:-6)*360./33554432.);
            tickAxis(0);PosCtrl_1msIsrAxis(0,1);
            VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);applied+=d.bias_recovery;
            const double err=100.-axisEncoder(0).position*360./33554432.;
            QVERIFY(std::abs(err)<POS_CTRL_CH0_TERMINAL_WINDOW);
        }
        QVERIFY(applied>1000);
        setAxisAngle(0,100);
        for(int i=0;i<300;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.bias_recovery,uint8_t(0));
    }

// Insert inside MotionDefaultsTests private slots. Uses the existing init(),
// tickAxis(), axisEncoder(), axisStatus() and setAxisAngle() test helpers.
// These cases keep the velocity outputs disabled; measurement still runs.

    void ch0PositionAccelerationUsesAdjacentPidCommands(){
        VelCtrl_SetShapeAxis(0,1);PosCtrl_SetTargetPosAxis(0,1);
        PosCtrl_SetPidPAxis(0,8,0,0);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        float previous=d.command_used;bool changing=false;
        for(int i=0;i<300;++i){
            // Production order: position updates the NEXT inner-loop command.
            PosCtrl_1msIsrAxis(0,1);tickAxis(0);VelCtrl_GetDiagnosticsAxis(0,&d);
            const float acceleration=(d.command_used-previous)*1000.f;
            QCOMPARE(d.command_acceleration,acceleration);
            changing|=acceleration!=0.f;previous=d.command_used;
        }
        QVERIFY(changing);
    }
    void fastTargetAccelerationUsesConsumedCommands_data(){
        QTest::addColumn<int>("axis");QTest::addColumn<int>("shape");
        for(int axis:{0,2})for(int shape:{0,1})
            QTest::newRow(qPrintable(QString("axis%1-shape%2").arg(axis).arg(shape)))<<axis<<shape;
    }
    void fastTargetAccelerationUsesConsumedCommands(){
        QFETCH(int,axis);QFETCH(int,shape);VelCtrl_SetShapeAxis(uint8_t(axis),uint8_t(shape));
        tickAxis(uint8_t(axis));QCOMPARE(VelCtrl_EnableAxis(uint8_t(axis),1),0);tickAxis(uint8_t(axis));tickAxis(uint8_t(axis));
        float previous=0;
        for(float requested:{.1f,.2f,.2f,-.1f,0.f,.15f}){
            // Multiple setters between PID cycles must not become extra samples.
            VelCtrl_SetTargetFastAxis(uint8_t(axis),.3f);
            VelCtrl_SetTargetFastAxis(uint8_t(axis),requested);
            tickAxis(uint8_t(axis));VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(uint8_t(axis),&d);
            QCOMPARE(d.command_used,requested);
            QCOMPARE(d.command_acceleration,(requested-previous)*1000.f);
            previous=requested;
        }
    }
    void fastTargetDiagnosticsTrackPidAndDac(){
        VelCtrl_SetShapeAxis(0,1);VelCtrl_SetShapeAxis(2,0);
        tickBoth();
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            VelCtrl_SetPidAxis(axis,.4f,.66f,.0001f);VelCtrl_SetAccelerationAxis(axis,100000);
            QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
        }
        tickBoth();tickBoth();
        float expectedD0 = 0.0f, expectedD2 = 0.0f;
        float previousCommand = 0.0f;
        constexpr unsigned tau2=POS_CTRL_CH2_SCURVE_CASCADE_ENABLE?VEL_CTRL_CH2_D_FILTER_MS:0u;
        for(float requested:{.1f,.2f,.2f,-.1f,0.f,.15f}){
            // A linear rate command reaches the same PID input in one cycle.
            VelCtrl_SetTargetFastAxis(0,requested);VelCtrl_SetTargetAxis(2,requested);tickBoth();
            VelCtrl_Diagnostics_t a,b;VelCtrl_GetDiagnosticsAxis(0,&a);VelCtrl_GetDiagnosticsAxis(2,&b);
            QCOMPARE(a.command_used,b.command_used);QCOMPARE(a.p_term,b.p_term);
            QCOMPARE(a.i_candidate,b.i_candidate);
            const float rawD = .0001f * (requested - previousCommand) * 1000.0f;
            previousCommand = requested;
            expectedD0 += (rawD - expectedD0) / (1.0f + VEL_CTRL_CH0_D_FILTER_MS);
            expectedD2 += (rawD - expectedD2) / (1.0f + tau2);
            QVERIFY(std::abs(a.d_term - expectedD0) < 1.e-7f);
            QVERIFY(std::abs(b.d_term - expectedD2) < 1.e-7f);
            QCOMPARE(a.unclamped,a.p_term + a.i_candidate + a.d_term);
            QCOMPARE(b.unclamped,b.p_term + b.i_candidate + b.d_term);
            QCOMPARE(axisStatus(0).out_v,a.unclamped);
            QCOMPARE(dacCodes[0],uint16_t((a.unclamped + VEL_CTRL_OUT_V_LIMIT) * (65535.0f / (2.0f * VEL_CTRL_OUT_V_LIMIT))));
            QCOMPARE(axisStatus(2).out_v,b.unclamped);
            const float ch2Voltage = FPGA_IO_CH2_REVERSE_DAC ? -b.unclamped : b.unclamped;
            QCOMPARE(dacCodes[2],uint16_t((ch2Voltage + VEL_CTRL_OUT_V_LIMIT) * (65535.0f / (2.0f * VEL_CTRL_OUT_V_LIMIT))));
        }
    }
#if VEL_CTRL_CH0_D_FILTER_MS > 0u
    void ch0DerivativeFilterResetsAndRespectsZeroGain(){
        QCOMPARE(VelCtrl_SetPidAxis(0,.35f,0.f,.00008f),0);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);
        tickAxis(0);tickAxis(0);
        VelCtrl_SetTargetFastAxis(0,.2f);tickAxis(0);
        VelCtrl_Diagnostics_t d;
        VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(d.d_term > 0.0f);

        QCOMPARE(VelCtrl_SetPidAxis(0,.35f,0.f,0.f),0);
        tickAxis(0);VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.d_term,0.f);

        QCOMPARE(VelCtrl_EnableAxis(0,0),0);
        QCOMPARE(VelCtrl_SetPidAxis(0,.35f,0.f,.00008f),0);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);
        tickAxis(0);
        VelCtrl_SetTargetFastAxis(0,.1f);tickAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(axisStatus(0).enabled,uint8_t(1));
        QCOMPARE(d.command_used,.1f);
        QCOMPARE(d.d_term,0.f);
    }
#endif
    void explicitRateAfterFastTargetKeepsHighPrecisionAcceleration(){
        VelCtrl_SetShapeAxis(0,1);QCOMPARE(VelCtrl_SetJerkAxis(0,.001f),0);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        VelCtrl_SetTargetFastAxis(0,1000);tickAxis(0);
        QCOMPARE(VelCtrl_SetTargetAxis(0,1001),0);tickAxis(0);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.command_used,1000.f); // Float velocity cannot yet represent this increment.
        QVERIFY(std::abs(d.command_acceleration-.000001f)<1.e-12f);
    }
    void fastTargetDiagnosticStateClearedOnHoldOrDisable_data(){
        QTest::addColumn<bool>("hold");QTest::newRow("output-hold")<<true;QTest::newRow("disable-stop")<<false;
    }
    void fastTargetDiagnosticStateClearedOnHoldOrDisable(){
        QFETCH(bool,hold);
        tickBoth();
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            VelCtrl_SetShapeAxis(axis,1);VelCtrl_SetJerkAxis(axis,.001f);QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
        }
        tickBoth();tickBoth();VelCtrl_SetTargetFastAxis(0,1000);tickAxis(0);
        if(hold){VelCtrl_SetOutputHoldAxis(0,1);VelCtrl_SetTargetFastAxis(0,1000);tickAxis(0);VelCtrl_SetOutputHoldAxis(0,0);}
        else{VelCtrl_EnableAxis(0,0);VelCtrl_SetTargetFastAxis(0,1000);tickAxis(0);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);}
        // No new fast setter: the retained target resumes the ordinary rate ramp.
        VelCtrl_SetTargetAxis(2,1000);
        // CH0's enable-completion cycle already ran once; match it on CH2.
        if(!hold)tickAxis(2);
        for(int i=0;i<50;++i){
            tickBoth();VelCtrl_Diagnostics_t a,b;VelCtrl_GetDiagnosticsAxis(0,&a);VelCtrl_GetDiagnosticsAxis(2,&b);
            QCOMPARE(a.command_used,b.command_used);QCOMPARE(a.command_acceleration,b.command_acceleration);
        }
    }
    void ch0PositionCaptureUsesTheSameCommandAsItsPidTerms(){
        setAxisAngle(0,100);VelCtrl_SetPidAxis(0,.4f,.66f,0);PosCtrl_SetPidPAxis(0,8,0,0);
        std::array<tt::AxisCommand,3> commands;commands[0].opcode=0x64;
        receiveControl(axesControlFrame(commands));for(int i=0;i<4;++i)axesFunctionCycle();
        commands[0].opcode=0x61;commands[0].p1=100.1;commands[0].p2=1;
        // Start beyond initial float position quantization, while commands change.
        receiveControl(axesControlFrame(commands));for(int i=0;i<50;++i)axesFunctionCycle();
        receiveControl(tt::buildCaptureCommand(1,0,0,0,0));
        for(int i=0;i<60;++i)axesFunctionCycle();
        tt::Parser parser;quint32 id=0;
        for(const auto &packet:parser.feed(uartTx))
            if(packet.kind==tt::Packet::Actual&&packet.actual.axis==0)id=packet.actual.captureId;
        QVERIFY(id!=0);
        receiveControl(tt::buildCaptureCommand(1,1,id));axesFunctionCycle();
        commands={};commands[0].opcode=0x65;receiveControl(axesControlFrame(commands));axesFunctionCycle();
        uartTx.clear();receiveControl(tt::buildCaptureCommand(1,2,id,0));axesFunctionCycle();
        parser.reset(tt::Profile::Document);bool found=false,havePrevious=false,changing=false;float previous=0;
        for(const auto &packet:parser.feed(uartTx))if(packet.kind==tt::Packet::Capture){
            found=true;QVERIFY(packet.capture.hasParameters);QVERIFY(!packet.capture.samples.isEmpty());
            for(const auto &sample:packet.capture.samples){
                QVERIFY(!(sample.flags&4)); // Position mode; next outer command differs.
                const double reconstructed=.4*(sample.value[0]-sample.value[2]);
                QVERIFY2(std::abs(sample.value[3]-reconstructed)<1.e-7,
                         "D5 command and P term must refer to the same velocity-control cycle");
                if(havePrevious){
                    const float acceleration=(float(sample.value[0])-previous)*1000.f;
                    QVERIFY2(std::abs(sample.value[8]-acceleration)<=2*floatUlp(acceleration),
                             "D5 acceleration must be the adjacent captured PID-command difference");
                    changing|=acceleration!=0.f;
                }
                previous=float(sample.value[0]);havePrevious=true;
            }
        }
        QVERIFY(found);QVERIFY(changing);
    }
    void ch0BrakeRetargetAndOnlineDecReductionRemainContinuous(){
        setAxisAngle(0,0);PosCtrl_SetTargetPosAxis(0,2);PosCtrl_SetVMaxAxis(0,1);
        PosCtrl_SetPidPAxis(0,8,0,0);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        double x=0;CommandTrace trace;bool changed=false,finished=false;
        for(int i=0;i<30000;++i){
            x+=axisStatus(0).target_ramp*.001;setAxisAngle(0,x);tickAxis(0);PosCtrl_1msIsrAxis(0,1);
            const float v=axisStatus(0).target_ramp;trace.append(v);
            const double a=(trace.v.back()-trace.v[trace.v.size()-2])*1000.;
            // Lower PDEC while old negative acceleration is already larger.
            if(!changed&&v>.3f&&a<-.5){PosCtrl_SetDecAxis(0,.2f);PosCtrl_SetTargetPosAxis(0,359);changed=true;}
            if(changed&&!axisPositionStatus(0).profile_busy&&axisPositionStatus(0).in_position){finished=true;break;}
            QVERIFY(std::isfinite(v));
        }
        QVERIFY(changed);QVERIFY(finished);QVERIFY(trace.bounded(10,10,10));
        QCOMPARE(axisPositionStatus(0).target,359.f);
    }
    void ch0IntegratorHoldCannotMaskEncoderWatchdog(){
        setAxisAngle(0,1);PosCtrl_SetTargetPosAxis(0,1);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        for(int i=0;i<200;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(2));
        // Do not advance sequence; use the production active gate after stop.
        for(int i=0;i<110;++i){VelCtrl_1msIsrAxis(0);PosCtrl_1msIsrAxis(0,axisStatus(0).enabled);}
        QCOMPARE(axisStatus(0).watchdog,uint8_t(1));QCOMPARE(axisStatus(0).enabled,uint8_t(0));
        QCOMPARE(enablePin0,GPIO_PIN_RESET);QCOMPARE(axisStatus(0).out_v,0.f);QCOMPARE(axisPositionStatus(0).zone,uint8_t(0));
    }
    void rateProfileDefaultsAndValidation(){
        VelCtrl_InitAxis(0);VelCtrl_Config_t a,b;VelCtrl_GetConfigAxis(0,&a);VelCtrl_GetConfigAxis(2,&b);
        QCOMPARE(a.shape,uint8_t(1));QCOMPARE(b.shape,uint8_t(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE!=0));QCOMPARE(a.jerk,10.f);QCOMPARE(a.kp,.001f);QCOMPARE(a.ki,.02f);QCOMPARE(a.kd,0.f);
        QCOMPARE(VelCtrl_SetJerkAxis(0,0),-1);QCOMPARE(VelCtrl_SetJerkAxis(0,std::numeric_limits<float>::infinity()),-1);QCOMPARE(VelCtrl_SetShapeAxis(0,2),-1);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);QCOMPARE(VelCtrl_SetShapeAxis(0,0),-1);QCOMPARE(VelCtrl_SetJerkAxis(0,20),-1);
        tickBoth();tickBoth();QCOMPARE(VelCtrl_SetShapeAxis(0,0),-1);
    }
    void rateSCurveAccelerationJerkReverseAndRetarget(){
        VelCtrl_SetShapeAxis(0,1);VelCtrl_SetTargetAxis(0,3);VelCtrl_EnableAxis(0,1);tickBoth();tickBoth();
        CommandTrace trace;trace.append(axisStatus(0).target_ramp);
        for(int n=0;n<2200;++n){tickBoth();trace.append(axisStatus(0).target_ramp);}
        QVERIFY(trace.bounded(10,10,10));QCOMPARE(axisStatus(0).target_ramp,3.f);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);QVERIFY(std::abs(d.command_acceleration)<.0001f);
        // Reversal and a second retarget while accelerating must also respect jerk.
        VelCtrl_SetTargetAxis(0,-3);
        for(int n=0;n<2800;++n){if(n==300)VelCtrl_SetTargetAxis(0,1);tickBoth();trace.append(axisStatus(0).target_ramp);}
        QVERIFY(trace.bounded(10,10,10));QCOMPARE(axisStatus(0).target_ramp,1.f);
        VelCtrl_EnableAxis(0,0);QCOMPARE(axisStatus(0).target_ramp,0.f);QCOMPARE(enablePin0,GPIO_PIN_RESET);tickBoth();QCOMPARE(dacCodes[0],uint16_t(32768));
        QCOMPARE(axisStatus(2).enabled,uint8_t(0));
    }
    void actualParametersAndAutomaticCaptureEndToEnd(){
        VelCtrl_SetShapeAxis(0,1);VelCtrl_SetPidAxis(0,.001f,.02f,0);
        receiveControl(tt::buildCaptureCommand(1,0));axesFunctionCycle();
        std::array<tt::AxisCommand,3> a;a[0].opcode=0x64;receiveControl(axesControlFrame(a));axesFunctionCycle();axesFunctionCycle();
        a[0]={0x69,3,10};receiveControl(axesControlFrame(a));
        for(int n=0;n<2300;++n)axesFunctionCycle();
        receiveControl(tt::buildParameterQuery(1));for(int n=0;n<20;++n)axesFunctionCycle();
        tt::Parser parser;tt::ActualParameters params;bool got=false;
        for(const auto &p:parser.feed(uartTx))if(p.kind==tt::Packet::Actual&&p.actual.axis==0){params=p.actual;got=true;}
        QVERIFY(got);QCOMPARE(params.captureState,quint8(3));QCOMPARE(params.captureCount,quint16(2048));QCOMPARE(params.shape,quint8(1));QVERIFY(qAbs(params.value[0]-.001)<1.e-8);
        a[0].opcode=0x62;receiveControl(axesControlFrame(a));axesFunctionCycle();uartTx.clear();
        receiveControl(tt::buildCaptureCommand(1,2,params.captureId));for(int n=0;n<20;++n)axesFunctionCycle();
        parser.reset(tt::Profile::Document);tt::CaptureChunk chunk;got=false;
        for(const auto &p:parser.feed(uartTx))if(p.kind==tt::Packet::Capture){chunk=p.capture;got=true;}
        QVERIFY(got);QCOMPARE(chunk.total,quint16(2048));QCOMPARE(chunk.samples.size(),4);QVERIFY(chunk.hasParameters);QVERIFY(chunk.trigger<2048);QCOMPARE(chunk.revision,params.revision);
        QVERIFY(qAbs(chunk.parameters[0]-.001)<1.e-8);QCOMPARE(chunk.parameters[7],10.0);QCOMPARE(chunk.shape,quint8(1));
        // A frozen capture remains immutable even if live PID changes afterwards.
        QString error;receiveControl(tt::buildFinePid(1,false,.1,.02,0,&error));axesFunctionCycle();uartTx.clear();
        receiveControl(tt::buildCaptureCommand(1,2,params.captureId));for(int n=0;n<20;++n)axesFunctionCycle();
        parser.reset(tt::Profile::Document);got=false;for(const auto &p:parser.feed(uartTx))if(p.kind==tt::Packet::Capture){got=true;QVERIFY(qAbs(p.capture.parameters[0]-.001)<1.e-8);QCOMPARE(p.capture.oldestTick,chunk.oldestTick);}
        QVERIFY(got);
        uartTx.clear();VelCtrl_EnableAxis(0,1);receiveControl(tt::buildCaptureCommand(1,2,params.captureId));axesFunctionCycle();VelCtrl_EnableAxis(0,0);
        for(int n=0;n<20;++n)axesFunctionCycle();parser.reset(tt::Profile::Document);
        for(const auto &p:parser.feed(uartTx))QVERIFY(p.kind!=tt::Packet::Capture);
    }

#if FPGA_IO_CH0_SYNC_DIAG && !FPGA_IO_CH0_SYNC_CLOSED_LOOP
    void syncDiagnosticRejectsBothAxisEnables(){
        QCOMPARE(VelCtrl_EnableAxis(0, 1), -1);
        QCOMPARE(VelCtrl_EnableAxis(2, 1), -1);
        for (int i = 0; i < 5; ++i) tickBoth();
        QCOMPARE(axisStatus(0).enabled, uint8_t(0));
        QCOMPARE(axisStatus(2).enabled, uint8_t(0));
        QCOMPARE(enablePin0, GPIO_PIN_RESET);
        QCOMPARE(enablePin, GPIO_PIN_RESET);
    }
#endif
    void startupRemainsDisabled(){const auto s=status();QCOMPARE(s.enabled,uint8_t(0));QCOMPARE(s.target_set,0.f);QCOMPARE(s.target_ramp,0.f);QCOMPARE(enablePin,GPIO_PIN_RESET);}
    void unavailableFpgaBlocksEnable(){
        fpgaReady=false;
        QCOMPARE(VelCtrl_Enable(1),-1);tick();tick();
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);
        QCOMPARE(enablePin,GPIO_PIN_RESET);
    }
    void runtimeFpgaFailureStopsImmediately(){
        tick();VelCtrl_SetTarget(10);QCOMPARE(VelCtrl_Enable(1),0);tick();tick();
        QCOMPARE(enablePin,GPIO_PIN_SET);QVERIFY(status().target_ramp>0.f);
        fpgaReady=false;tick();
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);
        QCOMPARE(status().out_v,0.f);QCOMPARE(enablePin,GPIO_PIN_RESET);
    }
    void disableStillStopsImmediately(){
        startConstant(1,10);for(int i=0;i<500;++i)positionTick();
        QVERIFY(status().target_ramp>.1f);
        VelCtrl_Enable(0);PosCtrl_1msIsr(0);
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);
        QCOMPARE(enablePin,GPIO_PIN_RESET);QCOMPARE(positionStatus().active,uint8_t(0));
    }
    void ch2PositionDefaults(){PosCtrl_Status_t s={};PosCtrl_GetStatus(&s);QCOMPARE(s.vmax,10.f);QCOMPARE(s.acc,10.f);QCOMPARE(s.dec,10.f);QCOMPARE(s.jerk,10.f);QCOMPARE(s.active,uint8_t(0));}
    void velocityAccelerationUsesSeconds(){
        QCOMPARE(VelCtrl_SetShapeAxis(2,0),0);
        tick();VelCtrl_SetTarget(5);QCOMPARE(VelCtrl_Enable(1),0);tick();tick();
        QVERIFY(qAbs(status().target_ramp-.01f)<.000001f); // 10°/s² × 0.001s；不能误写成每ms加10。
        for(int i=0;i<99;++i)tick();QVERIFY(qAbs(status().target_ramp-1.f)<.0001f);
        for(int i=0;i<401;++i)tick();QVERIFY(qAbs(status().target_ramp-5.f)<.001f);
        VelCtrl_SetTarget(0);for(int i=0;i<100;++i)tick();QVERIFY(qAbs(status().target_ramp-4.f)<.001f);QCOMPARE(status().enabled,uint8_t(1));
    }
    void constantCommand_data(){
        QTest::addColumn<int>("direction");QTest::addColumn<float>("speed");
        QTest::newRow("positive-one")<<1<<1.f;QTest::newRow("positive-five")<<1<<5.f;
        QTest::newRow("negative-one")<<-1<<1.f;QTest::newRow("negative-five")<<-1<<5.f;
    }
    void constantCommand(){
        QFETCH(int,direction);QFETCH(float,speed);startConstant(direction,speed);
        CommandTrace trace;
        for(int i=0;i<4000;++i){const float v=positionTick();trace.append(v);QVERIFY(direction*v>=-1.e-7f);QVERIFY(direction*v<=speed+1.e-6f);}
        QVERIFY2(trace.bounded(10,10,10),"Actual C target_ramp violates acceleration or jerk");
        for(size_t i=trace.v.size()-500;i<trace.v.size();++i)QVERIFY(std::abs(trace.v[i]-direction*speed)<1.e-6f);
    }
    void asymmetricAccelerationAndDeceleration_data(){
        QTest::addColumn<int>("direction");
        QTest::newRow("positive")<<1;QTest::newRow("negative")<<-1;
    }
    void asymmetricAccelerationAndDeceleration(){
        QFETCH(int,direction);startConstant(direction,3,2,1,10);CommandTrace trace;
        for(int i=0;i<2500;++i)trace.append(positionTick());
        QVERIFY(std::abs(trace.v.back()-direction*3.f)<1.e-6f);
        PosCtrl_SetVMax(1);
        for(int i=0;i<3000;++i){trace.append(positionTick());QVERIFY(direction*trace.v.back()>=1.f-1.e-6f);}
        QVERIFY2(trace.bounded(2,1,10),"PACC/PDEC must constrain actual command in their respective directions");
        QVERIFY(std::abs(trace.v.back()-direction*1.f)<1.e-6f);
    }
    void reversalStopsBeforeChangingDirection_data(){
        QTest::addColumn<int>("direction");
        QTest::newRow("positive-to-negative")<<1;QTest::newRow("negative-to-positive")<<-1;
    }
    void reversalStopsBeforeChangingDirection(){
        QFETCH(int,direction);startConstant(direction,1);CommandTrace trace;
        for(int i=0;i<1000;++i)trace.append(positionTick());
        // With the remaining-distance brake, a correction away from the old
        // goal is suppressed. Reverse the actual goal before requesting it.
        if(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE) PosCtrl_SetTargetPos(direction>0?270.f:90.f);
        bool sawZero=false,sawNegative=false;
        for(int i=0;i<2000;++i){forceRequest(-direction);const float v=positionTick();trace.append(v);
            if(v==0.f)sawZero=true;
            if(direction*v<0.f){QVERIFY(sawZero);sawNegative=true;}QVERIFY(std::abs(v)<=1.f+1.e-6f);
        }
        QVERIFY(sawZero);QVERIFY(sawNegative);QVERIFY(trace.bounded(10,10,10));
        QVERIFY(std::abs(trace.v.back()+direction*1.f)<1.e-6f);
    }
    void requestChangeWhileAccelerating(){
        startConstant(1,10);CommandTrace trace;
        for(int i=0;i<400;++i)trace.append(positionTick());
        // A newly lowered limit can lie below the existing command. Recover
        // continuously; once acceleration is unwound, speed must fall to 0.1.
        PosCtrl_SetVMax(.1f);
        for(int i=0;i<2500;++i){trace.append(positionTick());QVERIFY(std::isfinite(trace.v.back()));QVERIFY(trace.v.back()>=.1f-1.e-6f);}
        QVERIFY(trace.bounded(10,10,10));
        for(size_t i=trace.v.size()-500;i<trace.v.size();++i)QVERIFY(std::abs(trace.v[i]-.1f)<1.e-6f);
    }
    void lowJerkAccumulatesBelowFloatResolution(){
        startConstant(1,1,10,10,.001f);CommandTrace trace;
        for(int i=0;i<2000;++i)trace.append(positionTick());
        // J*t^2/2 with semi-implicit 1 ms integration, still below any limit.
        QVERIFY(std::abs(trace.v.back()-.002001f)<.000003f);QVERIFY(trace.bounded(10,10,.001));
    }
    void quantizedTargetConvergesWithoutChatter(){
        const float nearOne=std::nextafter(1.f,2.f);startConstant(1,nearOne);
        CommandTrace trace;for(int i=0;i<3000;++i)trace.append(positionTick());
        QVERIFY(trace.bounded(10,10,10));
        for(size_t i=trace.v.size()-500;i<trace.v.size();++i)QCOMPARE(trace.v[i],nearOne);
    }
    void subUlpVelocityStepsStillConverge(){
        const float next=std::nextafter(1.f,2.f);startConstant(1,next,10,10,.001f);
        VelCtrl_SetTargetFast(1.f);CommandTrace trace;trace.v={1.f,1.f};
        for(int i=0;i<1000;++i)trace.append(positionTick());
        QVERIFY(trace.bounded(10,10,.001));
        for(size_t i=trace.v.size()-500;i<trace.v.size();++i)QCOMPARE(trace.v[i],next);
    }
    void idealVelocityPlantSettlesAndHandsOver_data(){
        QTest::addColumn<float>("initial");QTest::addColumn<float>("target");
        QTest::newRow("one-degree")<<0.f<<1.f;
        QTest::newRow("thirty-degrees")<<0.f<<30.f;
        QTest::newRow("ninety-degrees")<<0.f<<90.f;
        QTest::newRow("negative-thirty")<<30.f<<0.f;
        QTest::newRow("positive-wrap")<<359.f<<1.f;
        QTest::newRow("negative-wrap")<<1.f<<359.f;
    }
    void idealVelocityPlantSettlesAndHandsOver(){
        QFETCH(float,initial);QFETCH(float,target);setAngle(initial);
        PosCtrl_SetTargetPos(target);VelCtrl_Enable(1);tick();tick();
        double angle=initial;CommandTrace trace;bool handedOver=false;
        const double initialError=std::abs(std::remainder(double(target)-initial,360.));
        for(int i=0;i<30000;++i){
            angle+=status().target_ramp*.001;setAngle(angle);
            const float v=positionTick();trace.append(v);const auto p=positionStatus();
            QVERIFY(std::abs(v)<=10.f+1.e-6f);QVERIFY(std::abs(p.err)<=initialError+5.f);
            if(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE ? p.in_position != 0u : p.zone == 1u){
                handedOver=true;
                if(!POS_CTRL_CH2_SCURVE_CASCADE_ENABLE){
                    QCOMPARE(v,0.f);QCOMPARE(trace.v[trace.v.size()-2],0.f);QCOMPARE(trace.v[trace.v.size()-3],0.f);
                }
                break;
            }
        }
        if(!POS_CTRL_CH2_SCURVE_CASCADE_ENABLE)
            QVERIFY2(trace.bounded(10,10,10),"Travel and microstep handover must preserve command jerk");
        QVERIFY2(handedOver,"Ideal command-following plant must reach the terminal condition");
        QVERIFY(std::abs(positionStatus().err)<=(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE ?
             POS_CTRL_ARRIVAL_TOL_DEG : POS_CTRL_MICRO_ENTER));
    }
    void movingTargetReversalAndSpeedReductionConverge(){
        PosCtrl_SetTargetPos(30);VelCtrl_Enable(1);tick();tick();
        double angle=0.;CommandTrace trace;bool handedOver=false;
        for(int i=0;i<40000;++i){
            if(i==1000){PosCtrl_SetTargetPos(350);PosCtrl_SetVMax(2);}
            angle+=status().target_ramp*.001;setAngle(angle);
            const float v=positionTick();trace.append(v);const auto p=positionStatus();
            QVERIFY(std::abs(v)<=10.f+1.e-6f);QVERIFY(std::abs(p.err)<35.f);
            if(i>1000&&(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE ? p.in_position != 0u : p.zone == 1u)){
                handedOver=true;break;
            }
        }
        if(!POS_CTRL_CH2_SCURVE_CASCADE_ENABLE) QVERIFY(trace.bounded(10,10,10));
        QVERIFY(handedOver);
        QVERIFY(std::abs(positionStatus().err)<=(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE ?
             POS_CTRL_ARRIVAL_TOL_DEG : POS_CTRL_MICRO_ENTER));
    }
    void binaryEnablePendingRejectsMotionWithoutReplay(){
        receiveControl(controlFrame(0x62));functionCycle();
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);
        receiveControl(controlFrame(0x64)+controlFrame(0x69,10,10));
        functionCycle();QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(enablePin,GPIO_PIN_RESET);
        functionCycle();QCOMPARE(status().enabled,uint8_t(1));QCOMPARE(enablePin,GPIO_PIN_SET);
        // The rate frame was consumed while enable was pending. It must stay
        // rejected instead of being retained and replayed when enable finishes.
        for(int i=0;i<110;++i){functionCycle();QCOMPARE(status().target_set,0.f);QCOMPARE(status().target_ramp,0.f);}
        QCOMPARE(latestBinaryError(),4);
        receiveControl(controlFrame(0x69,10,10));functionCycle();
        QCOMPARE(velocityMode,uint8_t(1));QCOMPARE(status().target_set,10.f);
        QVERIFY(status().target_ramp>0.f);QVERIFY(status().target_ramp<.011f);
    }
    void binaryStoppedPositionCanEnableThenSwitchToVelocity(){
        velocityMode=0;setAngle(90);PosCtrl_SetTargetPos(180);
        receiveControl(controlFrame(0x64));functionCycle();functionCycle();
        QCOMPARE(status().enabled,uint8_t(1));QCOMPARE(positionStatus().target,90.f);
        receiveControl(controlFrame(0x61,90,10));functionCycle();
        QCOMPARE(velocityMode,uint8_t(0));QCOMPARE(positionStatus().profile_busy,uint8_t(0));
        receiveControl(controlFrame(0x62));functionCycle();
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(positionStatus().active,uint8_t(0));
        receiveControl(controlFrame(0x64));functionCycle();
        QCOMPARE(status().enabled,uint8_t(0));functionCycle();
        QCOMPARE(status().enabled,uint8_t(1));QCOMPARE(positionStatus().in_position,uint8_t(0));
        QCOMPARE(positionStatus().err,0.f);QCOMPARE(status().target_ramp,0.f);
        // No artificial 50 ms wait: aligned, stationary position mode is safe
        // to leave immediately after the real two-cycle enable sequence.
        receiveControl(controlFrame(0x69,2,10));functionCycle();
        QCOMPARE(velocityMode,uint8_t(1));QCOMPARE(status().target_set,2.f);
        QCOMPARE(positionStatus().active,uint8_t(0));
        for(int i=0;i<110;++i)functionCycle();QCOMPARE(latestBinaryError(),0);
    }
    void zeroVelocityRecoversStationaryPositionResidualWithoutRelayCycle(){
        std::array<tt::AxisCommand,3> a;setAxisAngle(0,90);a[0]={0x64,0,0};receiveControl(axesControlFrame(a));for(int i=0;i<5;++i)axesFunctionCycle();
        a[0]={0x61,90,10};receiveControl(axesControlFrame(a));for(int i=0;i<60;++i)axesFunctionCycle();
        setAxisAngle(0,90.+2*POS_CTRL_ARRIVAL_TOL_DEG);for(int i=0;i<60;++i)axesFunctionCycle();
        const auto pos=axisPositionStatus(0);QVERIFY(std::abs(pos.err)>POS_CTRL_ARRIVAL_TOL_DEG);QCOMPARE(pos.profile_busy,uint8_t(0));QVERIFY(std::abs(axisStatus(0).target_ramp)<.1f);
        QCOMPARE(enablePin0,GPIO_PIN_SET);const auto other=axisStatus(2);const auto otherDac=dacWrites[2];
        a[0]={0x69,0,10};receiveControl(axesControlFrame(a));for(int i=0;i<10;++i)axesFunctionCycle();
        QCOMPARE(Binary_VelocityMode(0),uint8_t(1));QCOMPARE(axisStatus(0).enabled,uint8_t(1));QCOMPARE(enablePin0,GPIO_PIN_SET);QCOMPARE(axisStatus(0).target_ramp,0.f);
        QCOMPARE(axisStatus(2).enabled,other.enabled);QCOMPARE(axisStatus(2).target_set,other.target_set);QVERIFY(dacWrites[2]>=otherDac); // normal other-axis ISR only
    }
    void binaryBusyPositionRejectsRateThenSettledPositionAllowsRate(){
        receiveControl(controlFrame(0x64));functionCycle();functionCycle();
        receiveControl(controlFrame(0x61,1,10));functionCycle();
        QCOMPARE(velocityMode,uint8_t(0));QCOMPARE(positionStatus().profile_busy,uint8_t(1));
        receiveControl(controlFrame(0x69,2,10));functionCycle();
        QCOMPARE(velocityMode,uint8_t(0));QCOMPARE(positionStatus().target,1.f);
        double angle=0.;
        for(int i=0;i<110;++i){angle+=status().target_ramp*.001;setAngle(angle);functionCycle();}
        QCOMPARE(latestBinaryError(),7);
        bool terminal=false;
        for(int i=0;i<30000;++i){
            angle+=status().target_ramp*.001;setAngle(angle);functionCycle();
            const auto p=positionStatus();
            if(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE ? p.in_position != 0u : p.zone == 1u){
                terminal=true;break;
            }
        }
        QVERIFY(terminal);
        // Fix the simulated encoder at the target and let the measurement
        // filter and settle timer finish before sending the next command.
        setAngle(1);for(int i=0;i<120;++i)functionCycle();
        QCOMPARE(positionStatus().profile_busy,uint8_t(0));
        QCOMPARE(positionStatus().in_position,uint8_t(1));QCOMPARE(status().target_ramp,0.f);
        QVERIFY(std::abs(status().vel_dps)<.1f);
        receiveControl(controlFrame(0x69,2,10));functionCycle();
        QCOMPARE(velocityMode,uint8_t(1));QCOMPARE(status().target_set,2.f);
        for(int i=0;i<110;++i)functionCycle();QCOMPARE(latestBinaryError(),0);
    }
    void binaryInitializationFailureNeverEnables(){
        fpgaReady=false;Binary_Init();
        receiveControl(controlFrame(0x64)+controlFrame(0x69,10,10));
        for(int i=0;i<110;++i){functionCycle();QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);}
        QCOMPARE(enablePin,GPIO_PIN_RESET);QCOMPARE(status().target_set,0.f);QCOMPARE(latestBinaryError(),8);
        receiveControl(controlFrame(0x64));for(int i=0;i<60;++i)functionCycle();
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(enablePin,GPIO_PIN_RESET);
        tt::Parser parser;bool faultReported=false;
        for(const auto &packet:parser.feed(uartTx))if(packet.kind==tt::Packet::Feedback){
            faultReported=true;QVERIFY(packet.telemetry.status[2]&0x80);QVERIFY(!(packet.telemetry.status[2]&0x20));
        }
        QVERIFY(faultReported);
        receiveControl(controlFrame(0x62));functionCycle();
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);
    }
    void axesStartDisabledWithSeparateOutputs(){
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));QCOMPARE(status().enabled,uint8_t(0));
        QCOMPARE(enablePin0,GPIO_PIN_RESET);QCOMPARE(enablePin,GPIO_PIN_RESET);
        QCOMPARE(dacCodes[0],uint16_t(32768));QCOMPARE(dacCodes[2],uint16_t(32768));
        QCOMPARE(dacWrites[0],1u);QCOMPARE(dacWrites[2],1u);QCOMPARE(dacWrites[1],0u);
        QCOMPARE(axisPositionStatus(0).acc,10.f);QCOMPARE(positionStatus().acc,10.f);
    }
    void axesHaveIndependentTargetsPidAndEnable(){
        QCOMPARE(VelCtrl_SetPidAxis(0,.25f,0,0),0);QCOMPARE(VelCtrl_SetPidAxis(2,.1f,0,0),0);
        QCOMPARE(VelCtrl_SetAccelerationAxis(0,10),0);QCOMPARE(VelCtrl_SetAccelerationAxis(2,20),0);
        QCOMPARE(VelCtrl_SetTargetAxis(0,4),0);QCOMPARE(VelCtrl_SetTargetAxis(2,-4),0);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);tickAxis(0);
        QCOMPARE(enablePin0,GPIO_PIN_RESET);QCOMPARE(enablePin,GPIO_PIN_RESET);
        tickAxis(0);QCOMPARE(enablePin0,GPIO_PIN_SET);QCOMPARE(enablePin,GPIO_PIN_RESET);
        QCOMPARE(status().enabled,uint8_t(0));QCOMPARE(status().target_ramp,0.f);QCOMPARE(dacWrites[2],1u);
        QCOMPARE(VelCtrl_SetShapeAxis(2,0),0);tickAxis(2);
        QCOMPARE(VelCtrl_EnableAxis(2,1),0);tickAxis(2);tickAxis(2);
        for(int i=0;i<100;++i)tickBoth();
        const auto a=axisStatus(0),b=status();
        QVERIFY(std::abs(a.target_ramp-1.01f)<.00001f);QVERIFY(std::abs(b.target_ramp+2.02f)<.00001f);
        QVERIFY(std::abs(a.out_v-.25f*a.target_ramp)<.000001f);
        QVERIFY(std::abs(b.out_v-.1f*b.target_ramp)<.000001f);
        QVERIFY(dacCodes[0]>32768u);
        QVERIFY(FPGA_IO_CH2_REVERSE_DAC ? dacCodes[2]>32768u : dacCodes[2]<32768u);
        const auto code2=dacCodes[2];const auto writes2=dacWrites[2];
        QCOMPARE(VelCtrl_EnableAxis(0,0),0);tickAxis(0);
        QCOMPARE(enablePin0,GPIO_PIN_RESET);QCOMPARE(dacCodes[0],uint16_t(32768));
        QCOMPARE(enablePin,GPIO_PIN_SET);QCOMPARE(dacCodes[2],code2);QCOMPARE(dacWrites[2],writes2);
        QCOMPARE(status().enabled,uint8_t(1));QCOMPARE(status().target_set,-4.f);QCOMPARE(status().target_ramp,b.target_ramp);
        tickBoth();QVERIFY(status().target_ramp<b.target_ramp);QCOMPARE(axisStatus(0).target_ramp,0.f);
    }
    void integratorsLimitsAndOutputHoldAreIndependent(){
        // This test requires immediate setpoint arrival on both rate ramps.
        QCOMPARE(VelCtrl_SetShapeAxis(2,0),0);
        QCOMPARE(VelCtrl_SetPidAxis(0,0,1,0),0);QCOMPARE(VelCtrl_SetPidAxis(2,0,2,0),0);
        tickBoth();
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            VelCtrl_SetAccelerationAxis(axis,100000);VelCtrl_SetTargetAxis(axis,1);QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
        }
        tickBoth();tickBoth();for(int i=0;i<19;++i)tickBoth();
        QVERIFY(std::abs(axisStatus(0).out_v-.020f)<.000001f);QVERIFY(std::abs(status().out_v-.040f)<.000001f);
        // Change CH0 gains and clear only CH0's stored integral.
        QCOMPARE(VelCtrl_SetPidAxis(0,0,3,0),0);VelCtrl_ResetIntegratorAxis(0);VelCtrl_SetILimitAxis(0,.004f);
        tickAxis(0);QVERIFY(std::abs(axisStatus(0).out_v-.003f)<.000001f);
        tickAxis(0);QVERIFY(std::abs(axisStatus(0).out_v-.004f)<.000001f);
        QVERIFY(std::abs(status().out_v-.040f)<.000001f);tickAxis(2);QVERIFY(std::abs(status().out_v-.042f)<.000001f);
        const auto writes0=dacWrites[0];VelCtrl_SetOutputHoldAxis(0,1);tickBoth();
        QCOMPARE(axisStatus(0).out_v,0.f);QCOMPARE(axisStatus(0).target_ramp,0.f);QCOMPARE(dacWrites[0],writes0);
        QVERIFY(std::abs(status().out_v-.044f)<.000001f);
        QVERIFY(FPGA_IO_CH2_REVERSE_DAC ? dacCodes[2]<32768u : dacCodes[2]>32768u);
        VelCtrl_SetOutputHoldAxis(0,0);tickBoth();
        QVERIFY(std::abs(axisStatus(0).out_v-.003f)<.000001f);QVERIFY(std::abs(status().out_v-.046f)<.000001f);
    }
#if VEL_CTRL_CH0_PLL_ENABLE
    void cascadedCh0PllTracksLowSpeedAndRecoversAfterSampleGap(){
        VelCtrl_Config_t cfg;
        VelCtrl_GetConfigAxis(0,&cfg);QCOMPARE(cfg.lpf_alpha,100.f);
        VelCtrl_GetConfigAxis(2,&cfg);QCOMPARE(cfg.lpf_alpha,.5f);
        VelCtrl_SetPidAxis(0,.4f,0,0);VelCtrl_EnableAxis(0,1);

        const uint32_t mask=VEL_CTRL_ENC_MODULO-1u;
        auto &enc=axisEncoder(0);
        enc.position=mask-10u;enc.sample_seq=65530u;
        tickAxis(0);tickAxis(0);
        // One count every 10 ms crosses both the encoder and sequence wraps.
        for(int k=1;k<=400;++k){
            if(k%10==0)enc.position=(enc.position+1u)&mask;
            tickAxis(0);
            if(k>200){
                QVERIFY(std::abs(axisStatus(0).vel_dps-36000./VEL_CTRL_ENC_MODULO)<.00015);
                VelCtrl_Diagnostics_t d;
                VelCtrl_GetDiagnosticsAxis(0,&d);
                QVERIFY(std::abs(d.p_term-.4f*(d.command_used-axisStatus(0).vel_dps))<1e-7);
            }
        }
        const float speed=axisStatus(0).vel_dps;
        VelCtrl_1msIsrAxis(0);QCOMPARE(axisStatus(0).vel_dps,speed);
        enc.position=(enc.position+5000u)&mask;
        enc.sample_seq+=21u;VelCtrl_1msIsrAxis(0);
        QCOMPARE(axisStatus(0).vel_dps,0.f);
        for(int k=1;k<=200;++k){
            if(k%10==0)enc.position=(enc.position-1u)&mask;
            tickAxis(0);
        }
        QVERIFY(std::abs(axisStatus(0).vel_dps+36000./VEL_CTRL_ENC_MODULO)<.00015);
        for(int k=0;k<200;++k)tickAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps)<1e-7);
    }
#elif VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
    void cascadedCh0TwoSampleFeedbackKeepsOriginalIntegral(){
        const uint32_t mask=VEL_CTRL_ENC_MODULO-1u;
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        auto &enc=axisEncoder(0);
        enc.position=mask-2u;
        enc.sample_seq=65533u;
        QCOMPARE(VelCtrl_SetPidAxis(0,.35f,1.f,.00008f),0);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);
        tickAxis(0);
        tickAxis(0);

        // Opposite one-period displacements exercise angle and sequence wrap.
        enc.position=(enc.position+6u)&mask;
        tickAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps-1.5*unit)<1e-7);
        VelCtrl_Diagnostics_t d;
        VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(std::abs(d.p_term+.35*1.5*unit)<1e-7);
        QVERIFY(std::abs(d.d_term+.00008*1000*1.5*unit)<1e-7);
        QVERIFY(std::abs(d.i_candidate+3*unit*.001)<1e-7);

        enc.position=(enc.position-6u)&mask;
        tickAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps-.75*unit)<1e-7);
        VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(std::abs(d.i_candidate+1.5*unit*.001)<1e-7);

        // A repeated read leaves the estimate unchanged. The following
        // two-period segment already covers the whole measurement window.
        VelCtrl_1msIsrAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps-.75*unit)<1e-7);
        enc.position=(enc.position+8u)&mask;
        enc.sample_seq+=2u;
        VelCtrl_1msIsrAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps-2.375*unit)<1e-7);
        enc.position=(enc.position+2u)&mask;
        tickAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps-2.6875*unit)<1e-7);

        enc.position=(enc.position+200u)&mask;
        enc.sample_seq+=21u;
        VelCtrl_1msIsrAxis(0);
        QCOMPARE(axisStatus(0).vel_dps,0.f);
        enc.position=(enc.position+6u)&mask;
        tickAxis(0);
        QVERIFY(std::abs(axisStatus(0).vel_dps-3*unit)<1e-7);
    }
#elif VEL_CTRL_CH0_AVERAGE_ENABLE
    void cascadedCh0UsesTenMsAverageForVelocityPidAndFeedback(){
        QVERIFY(!PosCtrl_DirectAxis(0));QCOMPARE(VEL_CTRL_CH0_AVERAGE_MS,10);
        VelCtrl_Config_t cfg;VelCtrl_GetConfigAxis(0,&cfg);QCOMPARE(cfg.lpf_alpha,-10.f);
        VelCtrl_SetPidAxis(0,.4f,0,0);VelCtrl_EnableAxis(0,1);
        tickAxis(0);tickAxis(0);
        for(int k=0;k<10;++k){axisEncoder(0).position+=10;tickAxis(0);}
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        for(int k=1;k<=10;++k){
            tickAxis(0);
            const double expected=(10-k)*unit;
            QVERIFY(std::abs(axisStatus(0).vel_dps-expected)<1e-7);
            QVERIFY(std::abs(axisStatus(0).out_v+.4*expected)<1e-7);
        }
        // Feed a real position outer-loop command into that same speed PID.
        PosCtrl_SetTargetPosAxis(0,1);PosCtrl_1msIsrAxis(0,1);tickAxis(0);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(std::abs(d.p_term-.4f*(d.command_used-axisStatus(0).vel_dps))<1e-7);
        VelCtrl_GetConfigAxis(2,&cfg);QCOMPARE(cfg.lpf_alpha,.5f);
    }
#endif
#if !VEL_CTRL_CH0_PLL_ENABLE && !VEL_CTRL_CH0_AVERAGE_ENABLE && !VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
    void axesUseTheirReportedIirCoefficients(){
        tickBoth();
        axisEncoder(0).position+=8u;
        axisEncoder(2).position+=8u;
        tickBoth();
        const float raw=8.f*(360000.f/VEL_CTRL_ENC_MODULO);
        const float expected[]={VEL_CTRL_CH0_LPF_ALPHA,VEL_CTRL_VEL_LPF_ALPHA};
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            VelCtrl_Config_t cfg{};
            VelCtrl_GetConfigAxis(axis,&cfg);
            QCOMPARE(cfg.lpf_alpha,expected[axis/2]);
            QVERIFY(std::abs(axisStatus(axis).vel_dps-raw*cfg.lpf_alpha)<1.e-7f);
        }
        tickBoth();
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            const float alpha=expected[axis/2];
            QVERIFY(std::abs(axisStatus(axis).vel_dps-raw*alpha*(1.f-alpha))<1.e-7f);
        }
    }
#endif
    void axesMeasureTheirOwnEncoderAcrossWrap(){
        const uint32_t mask=VEL_CTRL_ENC_MODULO-1u;
        auxiliaryEncoders[0].position=mask-50u;encoder.position=20;tickBoth();
        for(int i=0;i<160;++i){
            auxiliaryEncoders[0].position=(auxiliaryEncoders[0].position+100u)&mask;
            encoder.position=(encoder.position-25u)&mask;tickBoth();
        }
        const double scale=360000./VEL_CTRL_ENC_MODULO;
        QVERIFY(std::abs(axisStatus(0).vel_dps-100*scale)<.00001);
        QVERIFY(std::abs(status().vel_dps+25*scale)<.00001);
        const float otherSpeed=status().vel_dps;
        auxiliaryEncoders[0].position=(auxiliaryEncoders[0].position+200u)&mask;tickAxis(0);
        QCOMPARE(status().vel_dps,otherSpeed);QVERIFY(axisStatus(0).vel_dps>100*scale);
    }
    void encoderFreezeStopsOnlyItsOwnAxis_data(){
        QTest::addColumn<int>("frozen");QTest::newRow("CH0-frozen")<<0;QTest::newRow("CH2-frozen")<<2;
    }
    void encoderFreezeStopsOnlyItsOwnAxis(){
        QFETCH(int,frozen);const uint8_t other=frozen==0?2u:0u;
        tickBoth();
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            QCOMPARE(VelCtrl_SetShapeAxis(axis,0),0);
            VelCtrl_SetAccelerationAxis(axis,100000);VelCtrl_SetTargetAxis(axis,axis==0?3:-4);QCOMPARE(VelCtrl_EnableAxis(axis,1),0);
        }
        tickBoth();tickBoth();tickBoth();
        for(unsigned i=1;i<=VEL_CTRL_WD_FREEZE_MS;++i){
            ++axisEncoder(other).sample_seq;VelCtrl_1msIsrAxis(0);VelCtrl_1msIsrAxis(2);
            if(i<VEL_CTRL_WD_FREEZE_MS)QCOMPARE(axisStatus(uint8_t(frozen)).enabled,uint8_t(1));
            QCOMPARE(axisStatus(other).enabled,uint8_t(1));QCOMPARE(axisStatus(other).watchdog,uint8_t(0));
        }
        QCOMPARE(axisStatus(uint8_t(frozen)).enabled,uint8_t(0));QCOMPARE(axisStatus(uint8_t(frozen)).watchdog,uint8_t(1));
        QCOMPARE(axisStatus(uint8_t(frozen)).target_ramp,0.f);QCOMPARE(dacCodes[frozen],uint16_t(32768));
        QCOMPARE(frozen==0?enablePin0:enablePin,GPIO_PIN_RESET);
        QCOMPARE(other==0?enablePin0:enablePin,GPIO_PIN_SET);
        QCOMPARE(axisStatus(other).target_ramp,other==0?3.f:-4.f);QVERIFY(dacCodes[other]!=32768u);
        for(int i=0;i<20;++i){++axisEncoder(other).sample_seq;VelCtrl_1msIsrAxis(0);VelCtrl_1msIsrAxis(2);}
        QCOMPARE(axisStatus(other).enabled,uint8_t(1));QVERIFY(dacCodes[other]!=32768u);
    }
    void ch2CommandsAboveFiveRemainIndependentOfCh0(){
        std::array<tt::AxisCommand,3> commands{};
        commands[0].opcode=commands[2].opcode=0x64;
        receiveControl(axesControlFrame(commands));axesFunctionCycle();axesFunctionCycle();
        QCOMPARE(status().enabled,uint8_t(1));

        commands[0]={0x69,12,10};commands[2]={0x69,-8,10};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();
        QCOMPARE(axisStatus(0).target_set,12.f);
        QCOMPARE(status().target_set,-8.f);

        const double countsPerTick=8.0*VEL_CTRL_ENC_MODULO/360000.0;
        const uint32_t start=encoder.position;
        for(int i=1;i<=2000;++i){
            encoder.position=(start-std::llround(i*countsPerTick))&(VEL_CTRL_ENC_MODULO-1u);
            axesFunctionCycle();
            QVERIFY(status().enabled!=0);
        }
        QCOMPARE(status().target_ramp,-8.f);
        QVERIFY(std::abs(status().vel_dps+8.f)<.02f);
        QCOMPARE(axisStatus(0).enabled,uint8_t(1));
    }

    void ch2PositionCommandsAcceptSpeedsAboveFive_data(){
        QTest::addColumn<int>("opcode");
        QTest::newRow("absolute")<<0x61;
        QTest::newRow("relative")<<0x63;
    }

    void ch2PositionCommandsAcceptSpeedsAboveFive(){
        QFETCH(int,opcode);
        receiveControl(controlFrame(0x64));axesFunctionCycle();axesFunctionCycle();
        receiveControl(controlFrame(quint8(opcode),60,8));axesFunctionCycle();
        QCOMPARE(Binary_VelocityMode(2),uint8_t(0));
        QCOMPARE(positionStatus().vmax,8.f);
        QVERIFY(positionStatus().profile_busy);
        for(int i=0;i<2400;++i)axesFunctionCycle();
        QVERIFY(positionStatus().ref_vel>5.f);
        QVERIFY(status().target_ramp>5.f);
    }

#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    void synchronizedFeedbackHoldsOutputAndTrajectory_data(){
        QTest::addColumn<int>("axis");
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP
        QTest::newRow("CH0")<<0;
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
        QTest::newRow("CH2")<<2;
#endif
    }
    void synchronizedFeedbackHoldsOutputAndTrajectory(){
        QFETCH(int,axis);
        const auto channel=uint8_t(axis);
        auto &sample=axisEncoder(channel);
        std::array<tt::AxisCommand,3> commands{};
        commands[axis]={0x64,0,0};
        receiveControl(axesControlFrame(commands));
        axesFunctionCycle();axesFunctionCycle();
        QCOMPARE(axisStatus(channel).enabled,uint8_t(1));
        commands[axis]={0x61,5,1};
        receiveControl(axesControlFrame(commands));
        for(int i=0;i<100;++i)axesFunctionCycle();
        const auto positionBefore=axisPositionStatus(channel);
        const auto outputBefore=dacCodes[axis];
        const auto writesBefore=dacWrites[axis];
        const auto rampBefore=axisStatus(channel).target_ramp;
        sample.status=0x13;
        sample.online=0;
        axesFunctionCycle(axis);axesFunctionCycle(axis);
        QCOMPARE(axisStatus(channel).enabled,uint8_t(1));
        QCOMPARE(dacCodes[axis],outputBefore);
        QCOMPARE(dacWrites[axis],writesBefore);
        QCOMPARE(axisStatus(channel).target_ramp,rampBefore);
        QCOMPARE(axisPositionStatus(channel).ref_pos,positionBefore.ref_pos);
        QCOMPARE(axisPositionStatus(channel).in_position,positionBefore.in_position);
        sample.status=0x0b;
        sample.online=1;
        axesFunctionCycle();
        QCOMPARE(axisStatus(channel).enabled,uint8_t(1));
        VelCtrl_Diagnostics_t diagnostics{};
        VelCtrl_GetDiagnosticsAxis(channel,&diagnostics);
        QCOMPARE(diagnostics.sample_delta,uint16_t(3));
        QVERIFY(dacWrites[axis]>writesBefore);

        // The first returning frame advances FPGA seq by one, but 21 ms have elapsed.
        const auto writesAfterRecovery=dacWrites[axis];
        for(int i=0;i<20;++i)axesFunctionCycle(axis);
        QCOMPARE(dacWrites[axis],writesAfterRecovery);
        QCOMPARE(axisStatus(channel).enabled,uint8_t(1));
        axesFunctionCycle();
        QCOMPARE(axisStatus(channel).enabled,uint8_t(0));
        QCOMPARE(axisStatus(channel).watchdog,uint8_t(1));
        QCOMPARE(dacCodes[axis],uint16_t(0x8000u));
    }
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    void ch2RejectsInvalidFeedbackAndRequiresFreshReenable(){
        std::array<tt::AxisCommand,3> commands{};
        commands[0].opcode=commands[2].opcode=0x64;
        receiveControl(axesControlFrame(commands));
        axesFunctionCycle();
        axesFunctionCycle();
        QCOMPARE(status().enabled,uint8_t(1));
        QCOMPARE(axisStatus(0).enabled,uint8_t(1));

        encoder.status=0x13;
        encoder.online=0;
        for(unsigned i=1;i<VEL_CTRL_BAD_FRAME_LIMIT;++i){
            axesFunctionCycle(2);
            QCOMPARE(status().enabled,uint8_t(1));
        }
        axesFunctionCycle(2);
        QCOMPARE(status().enabled,uint8_t(0));
        QCOMPARE(dacCodes[2],uint16_t(32768));
        QCOMPARE(enablePin,GPIO_PIN_RESET);
        QCOMPARE(axisStatus(0).enabled,uint8_t(1));
        const auto target=status().target_set;
        commands={};
        commands[2]={0x69,1,10};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();
        QCOMPARE(status().target_set,target);

        encoder.status=0x0b;
        encoder.online=1;
        axesFunctionCycle();
        QCOMPARE(status().enabled,uint8_t(0)); // Valid feedback cannot auto-rearm.
        commands[2]={0x64,0,0};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();
        VelCtrl_1msIsrAxis(2); // The final enable tick requires a new sample.
        QCOMPARE(enablePin,GPIO_PIN_RESET);
        axesFunctionCycle();
        QCOMPARE(status().enabled,uint8_t(1));
        QCOMPARE(enablePin,GPIO_PIN_SET);
        QCOMPARE(status().target_set,0.f);
    }
#endif
#if POS_CTRL_CH2_SCURVE_CASCADE_ENABLE
    void ch2PositionHandoverKeepsLoadBiasAndSingleDacWriter(){
        std::array<tt::AxisCommand,3> commands{};
        commands[2].opcode=0x64;
        receiveControl(axesControlFrame(commands));axesFunctionCycle();axesFunctionCycle();
        QCOMPARE(status().enabled,uint8_t(1));
        VelCtrl_SeedIntegratorAxis(2,.12f);
        auto writes=dacWrites[2];
        commands[2]={0x61,0,.05};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();axesFunctionCycle();
        QCOMPARE(Binary_VelocityMode(2),uint8_t(0));
        QCOMPARE(dacWrites[2]-writes,2u);
        QVERIFY(qAbs(status().out_v-.12f)<.001f);

        writes=dacWrites[2];
        commands[2]={0x69,0,10};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();
        QCOMPARE(Binary_VelocityMode(2),uint8_t(1));
        QCOMPARE(dacWrites[2]-writes,1u);
        QVERIFY(qAbs(status().out_v-.12f)<.001f);
    }
    void ch2TerminalNoiseDoesNotBypassJerkLimit(){
        std::array<tt::AxisCommand,3> commands{};
        commands[2].opcode=0x64;
        receiveControl(axesControlFrame(commands));axesFunctionCycle();axesFunctionCycle();
        commands[2]={0x61,0,.05};
        receiveControl(axesControlFrame(commands));axesFunctionCycle();
        for(int i=0;i<250;++i)axesFunctionCycle();
        QVERIFY(positionStatus().in_position);
        encoder.position=19u;
        axesFunctionCycle();
        CommandTrace trace;
        trace.append(status().target_ramp);
        axesFunctionCycle();
        trace.append(status().target_ramp);
        // Close the net-displacement window over the repeating noise before
        // checking the trigger. The initial offset is a real net displacement.
        for(int i=0;i<20;++i){
            encoder.position=i%2==0?19u:24u;
            axesFunctionCycle();
            trace.append(status().target_ramp);
        }
        for(int i=0;i<80;++i){
            encoder.position=i%2==0?19u:24u; // Repeating jitter with no net displacement.
            axesFunctionCycle();
            trace.append(status().target_ramp);
            QCOMPARE(positionStatus().terminal_brake_active,uint8_t(0));
        }
        QVERIFY(trace.bounded(10,10,10));
    }
#endif
    void positionPlannersAndParametersAreIndependent(){
        setAxisAngle(0,45);setAxisAngle(2,135);
        PosCtrl_SetTargetPosAxis(0,75);PosCtrl_SetVMaxAxis(0,1);PosCtrl_SetAccAxis(0,2);PosCtrl_SetDecAxis(0,3);PosCtrl_SetJerkAxis(0,4);
        PosCtrl_SetTargetPosAxis(2,105);PosCtrl_SetVMaxAxis(2,3);PosCtrl_SetAccAxis(2,5);PosCtrl_SetDecAxis(2,6);PosCtrl_SetJerkAxis(2,7);
        tickBoth();QCOMPARE(VelCtrl_EnableAxis(0,1),0);QCOMPARE(VelCtrl_EnableAxis(2,1),0);tickBoth();tickBoth();
        for(int i=0;i<500;++i){tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);}
        const auto a=axisPositionStatus(0),b=positionStatus();
        QCOMPARE(a.target,75.f);QCOMPARE(b.target,105.f);QCOMPARE(a.active,uint8_t(1));QCOMPARE(b.active,uint8_t(1));
        QVERIFY(a.ref_pos>45.f);QVERIFY(b.ref_pos<135.f);QVERIFY(a.ref_vel>0.f);QVERIFY(b.ref_vel<0.f);
        QVERIFY(axisStatus(0).target_ramp>0.f);QVERIFY(status().target_ramp<0.f);
        QCOMPARE(a.vmax,1.f);QCOMPARE(a.acc,2.f);QCOMPARE(a.dec,3.f);QCOMPARE(a.jerk,4.f);
        QCOMPARE(b.vmax,3.f);QCOMPARE(b.acc,5.f);QCOMPARE(b.dec,6.f);QCOMPARE(b.jerk,7.f);
        const auto velocity2=status();const auto writes2=dacWrites[2];
        PosCtrl_SetPidPAxis(0,100,0,0);PosCtrl_SetTargetPosAxis(0,40);PosCtrl_SetVMaxAxis(0,2);PosCtrl_SetAccAxis(0,9);
        for(int i=0;i<10;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        const auto unchanged=positionStatus();QCOMPARE(unchanged.target,b.target);QCOMPARE(unchanged.ref_pos,b.ref_pos);
        QCOMPARE(unchanged.ref_vel,b.ref_vel);QCOMPARE(unchanged.acc,b.acc);QCOMPARE(unchanged.jerk,b.jerk);
        QCOMPARE(status().target_ramp,velocity2.target_ramp);QCOMPARE(dacWrites[2],writes2);
        tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);
        QVERIFY(positionStatus().ref_pos<b.ref_pos);QCOMPARE(positionStatus().target,105.f);
        QCOMPARE(VelCtrl_EnableAxis(0,0),0);PosCtrl_1msIsrAxis(0,0);
        QCOMPARE(axisPositionStatus(0).active,uint8_t(0));QCOMPARE(positionStatus().active,uint8_t(1));QCOMPARE(status().enabled,uint8_t(1));
    }

    void ch0FinalPositionKeepsVelocityIntegratorAndOutput(){
        // Simulate a sustained load: measured angle is held just outside the
        // old micro-entry band while the velocity PI builds its steady output.
        setAxisAngle(0,200.01);PosCtrl_SetTargetPosAxis(0,200);
        VelCtrl_SetPidAxis(0,.4f,.44f,0);PosCtrl_SetPidPAxis(0,2,0,12);
        VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        for(int i=0;i<20000;++i){tickAxis(0);PosCtrl_1msIsrAxis(0,1);}
        VelCtrl_Diagnostics_t diag;VelCtrl_GetDiagnosticsAxis(0,&diag);
        QVERIFY(diag.i_candidate<-.1f);QCOMPARE(axisPositionStatus(0).zone,uint8_t(0));
        const auto other=positionStatus();const auto otherVelocity=status();const auto writes2=dacWrites[2];
        // Slowly approach the old 0.005deg transition, then reach the target.
        // No mechanical plant is assumed: this specifically tests handover,
        // preservation of the load-supporting integral, and DAC ownership.
        for(int i=0;i<4000;++i){
            const double angle=i<1000?200.01-.01*(i+1)/1000.:200.;setAxisAngle(0,angle);
            tickAxis(0);PosCtrl_1msIsrAxis(0,1);
            QVERIFY(axisPositionStatus(0).zone!=1u);
        }
        VelCtrl_GetDiagnosticsAxis(0,&diag);QVERIFY(diag.i_candidate<-.05f);
        QVERIFY(axisStatus(0).out_v<-.05f);QVERIFY(std::abs(axisStatus(0).target_ramp)<1.e-6f);
        QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));QCOMPARE(axisStatus(0).enabled,uint8_t(1));
        QCOMPARE(positionStatus().target,other.target);QCOMPARE(status().enabled,otherVelocity.enabled);QCOMPARE(dacWrites[2],writes2);
    }

    void microstepOutputAndPositionStatisticsAreIndependent(){
        setAxisAngle(0,45);setAngle(135);PosCtrl_SetTargetPosAxis(0,45);PosCtrl_SetTargetPos(135);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);QCOMPARE(VelCtrl_Enable(1),0);tickBoth();tickBoth();
        const auto writes2=dacWrites[2];PosCtrl_1msIsrAxis(0,1);
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(0));QCOMPARE(dacWrites[2],writes2);
        QCOMPARE(positionStatus().active,uint8_t(0));
        for(int i=0;i<80;++i){tickBoth();PosCtrl_1msIsrAxis(0,1);PosCtrl_1msIsrAxis(2,1);}
        PosCtrl_PosStat_t a={},b={};PosCtrl_GetPosStatAxis(0,&a);PosCtrl_GetPosStatAxis(2,&b);
        QVERIFY(a.stops>0);QVERIFY(b.stops>0);QCOMPARE(axisPositionStatus(0).in_position,uint8_t(1));QCOMPARE(positionStatus().in_position,uint8_t(1));
        PosCtrl_ResetPosStatAxis(0);PosCtrl_GetPosStatAxis(0,&a);PosCtrl_PosStat_t preserved={};PosCtrl_GetPosStatAxis(2,&preserved);
        QCOMPARE(a.stops,quint32(0));QCOMPARE(preserved.stops,b.stops);QCOMPARE(preserved.count,b.count);
        PosCtrl_1msIsrAxis(2,0);VelCtrl_SetTarget(-1);
        for(int i=0;i<20;++i){tickBoth();PosCtrl_1msIsrAxis(0,1);}
        QCOMPARE(axisStatus(0).target_ramp,0.f);QVERIFY(status().target_ramp<0.f);
        QVERIFY(FPGA_IO_CH2_REVERSE_DAC ? dacCodes[2]>32768u : dacCodes[2]<32768u);
        QCOMPARE(axisPositionStatus(0).zone,uint8_t(2));
    }
    void legacyInitializationAndSettersKeepCh0State(){
        PosCtrl_SetTargetPosAxis(0,45);PosCtrl_SetVMaxAxis(0,2);PosCtrl_SetAccAxis(0,3);
        VelCtrl_SetTargetAxis(0,7);VelCtrl_EnableAxis(0,1);tickAxis(0);tickAxis(0);
        const auto a=axisStatus(0);const auto code0=dacCodes[0];const auto writes0=dacWrites[0];
        VelCtrl_Init();PosCtrl_Init();VelCtrl_SetTarget(-5);VelCtrl_SetAcceleration(20);PosCtrl_SetTargetPos(135);tick();
        QCOMPARE(axisStatus(0).enabled,a.enabled);QCOMPARE(axisStatus(0).target_set,7.f);QCOMPARE(axisStatus(0).target_ramp,a.target_ramp);
        QCOMPARE(axisPositionStatus(0).target,45.f);QCOMPARE(axisPositionStatus(0).vmax,2.f);QCOMPARE(axisPositionStatus(0).acc,3.f);
        QCOMPARE(dacCodes[0],code0);QCOMPARE(dacWrites[0],writes0);QCOMPARE(enablePin0,GPIO_PIN_SET);
        QCOMPARE(status().target_set,-5.f);QCOMPARE(positionStatus().target,135.f);
    }
    void binaryAxesMoveAndStopIndependently(){
        std::array<tt::AxisCommand,3>a;a[0].opcode=a[2].opcode=0x64;
        receiveControl(axesControlFrame(a));axesFunctionCycle();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));QCOMPARE(status().enabled,uint8_t(0));
        axesFunctionCycle();QCOMPARE(axisStatus(0).enabled,uint8_t(1));QCOMPARE(status().enabled,uint8_t(1));
        a[0].opcode=a[2].opcode=0x69;a[0].p1=10;a[0].p2=10;a[2].p1=-5;a[2].p2=20;
        receiveControl(axesControlFrame(a));for(int i=0;i<250;++i)axesFunctionCycle();
        QCOMPARE(axisStatus(0).target_set,10.f);QCOMPARE(status().target_set,-5.f);
        QVERIFY(axisStatus(0).target_ramp>0);QVERIFY(status().target_ramp<0);QVERIFY(dacCodes[0]>32768u);
        QVERIFY(FPGA_IO_CH2_REVERSE_DAC ? dacCodes[2]>32768u : dacCodes[2]<32768u);
        a={};a[0].opcode=0x62;const auto stop=axesControlFrame(a);
        a={};a[2].opcode=0x69;a[2].p1=-4;a[2].p2=20;
        receiveControl(stop+axesControlFrame(a));axesFunctionCycle();
        QCOMPARE(axisStatus(0).enabled,uint8_t(0));QCOMPARE(axisStatus(0).target_set,0.f);QCOMPARE(dacCodes[0],uint16_t(32768));QCOMPARE(enablePin0,GPIO_PIN_RESET);
        QCOMPARE(status().enabled,uint8_t(1));QCOMPARE(status().target_set,-4.f);QCOMPARE(enablePin,GPIO_PIN_SET);
        const auto before=status().target_ramp;for(int i=0;i<20;++i)axesFunctionCycle();
        QVERIFY(std::abs(status().target_ramp+4.f)<std::abs(before+4.f));QCOMPARE(axisStatus(0).target_ramp,0.f);
    }
    void unsupportedAxisCannotWriteEitherOutput(){
        const auto writes0=dacWrites[0],writes2=dacWrites[2];
        QCOMPARE(VelCtrl_EnableAxis(1,1),-1);QCOMPARE(VelCtrl_SetTargetAxis(1,100),-1);
        QCOMPARE(VelCtrl_SetPidAxis(1,1,2,3),-1);QCOMPARE(PosCtrl_SetAccAxis(1,100),-1);
        VelCtrl_InitAxis(1);VelCtrl_1msIsrAxis(1);PosCtrl_InitAxis(1);PosCtrl_SetTargetPosAxis(1,180);PosCtrl_1msIsrAxis(1,1);
        QCOMPARE(axisStatus(1).enabled,uint8_t(0));QCOMPARE(axisStatus(1).target_set,0.f);QCOMPARE(axisPositionStatus(1).target,0.f);
        QCOMPARE(dacWrites[0],writes0);QCOMPARE(dacWrites[2],writes2);QCOMPARE(enablePin0,GPIO_PIN_RESET);QCOMPARE(enablePin,GPIO_PIN_RESET);
    }
    // Offline command-path comparison. The simulated velocity follows the shaped
    // target through a first-order lag. It does NOT identify the motor from DA.
    // Replay a release from rest, with a separately delayed INS observation.
    void attitudeReturnFromOneTenthDegree(){
#if TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST && VEL_CTRL_STABILIZATION_GYRO_FEEDBACK && TT_ROLL_HOLD_SINGLE_RAMP
        constexpr int duration=1500;
        for(int axis:{0,2})for(int polarity:{-1,1})for(int lag:{0,5,10,15,20,25}){
            const int latency=lag==0?0:(lag<=10?2:(lag==25?5:4));
            for(int trial=0;trial<2;++trial){
                init();
                const uint8_t a=uint8_t(axis);
                const double orientation=axis==2?1.:-1.;
                const int gain=axis==0?50:(trial?100:150);
                const int rate=trial?300:150;
                const int preview=axis==0?12:(trial?4:2);
                const tt::RollHoldTuning settings{150,gain,rate,rate,rate,rate,preview,50};
                QCOMPARE(VelCtrl_SetPidAxis(a,axis==2?.301f:.251f,15.02f,0.f),0);
                const auto feed=[&](double actual,double angle,double gyro){
                    const float sensed=float(std::round(angle*(8388608./180.))*(180./8388608.));
                    const float g[3]={axis==0?float(gyro):0.f,axis==2?float(gyro):0.f,0.f};
                    axisEncoder(a).position=(uint32_t(std::lround(orientation*actual*(262144./360.)))<<7)&0x1ffffffu;
                    Binary_UpdateInsFrame(axis==0?sensed:0.f,axis==2?sensed:0.f,g,4,uint8_t(appTick+1),appTick+1);
                    axesFunctionCycle();
                    uartTx.clear();
                };
                for(int i=0;i<160;++i)feed(0,0,0);
                const auto start=tt::buildRollHoldTuningStart(axis==0?2:1,axis,
                    axis==0?tt::RollHoldRoll:tt::RollHoldPitch,settings,true,true);
                QVERIFY(!start.isEmpty());
                receiveControl(start);
                for(int i=0;i<200;++i)feed(0,0,0);
                QVERIFY(axisStatus(a).enabled);
                const double alpha=lag?1.-std::exp(-1./lag):1.;
                std::vector<double> angle(duration+1),speed(duration+1);
                angle[0]=polarity*.1;
                double overshoot=0,peakRate=0,peakDacCommand=0;
                int first=-1,settled=0;
                for(int i=0;i<duration;++i){
                    const int j=i-latency;
                    feed(angle[i],j<0?0.:angle[j],j<0?0.:speed[j]);
                    const auto st=axisStatus(a);
                    QVERIFY(st.enabled && !invalidHardwareWrite && !axisStatus(2-a).enabled);
                    const double commanded=orientation*double(st.target_ramp);
                    peakRate=std::max(peakRate,std::abs(commanded));
                    peakDacCommand=std::max(peakDacCommand,std::abs(double(st.out_v)));
                    speed[i+1]=speed[i]+alpha*(commanded-speed[i]);
                    angle[i+1]=angle[i]+.001*speed[i+1];
                    overshoot=std::max(overshoot,-polarity*angle[i+1]);
                    if(first<0&&std::abs(angle[i+1])<=.001)first=i+1;
                    if(std::abs(angle[i+1])>.0005)settled=i+2;
                }
                QVERIFY(first>0 && settled<=duration-200);
                QVERIFY(peakRate>0 && peakRate<=15.0 && peakDacCommand<=5.);
                if(trial)QVERIFY(overshoot<=.01);
                qInfo("RETURN,%d,%d,%d,%d,%d,%d,%d,%.8f,%.6f,%.6f",
                      axis,polarity,lag,latency,trial,first,settled,overshoot,peakRate,peakDacCommand);
            }
        }
#else
        QSKIP("Requires the gyro stabilization and tuning build.");
#endif
    }
    void reinitializationRestoresTen(){
        QCOMPARE(VelCtrl_SetShapeAxis(2,0),0);tick();
        QCOMPARE(VelCtrl_SetAcceleration(20),0);VelCtrl_SetTarget(10);QCOMPARE(VelCtrl_Enable(1),0);tick();tick();QVERIFY(qAbs(status().target_ramp-.02f)<.000001f);
        VelCtrl_Init();VelCtrl_Config_t cfg{};VelCtrl_GetConfigAxis(2,&cfg);QCOMPARE(cfg.acceleration,10.f);
        QCOMPARE(cfg.shape,uint8_t(POS_CTRL_CH2_SCURVE_CASCADE_ENABLE!=0));
    }
};
QTEST_GUILESS_MAIN(MotionDefaultsTests)
#include "motion_defaults_tests.moc"
