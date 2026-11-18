// Actual C kernel/protocol regressions. Added as source; not compiled in this task.
#include <QtTest>
#include <cmath>
#include <cstring>
#include <limits>
using std::isfinite;
#include "protocol.h"
extern "C" {
#include "pos_direct.h"
#include "turntable_wire.h"
#include "pos_ctrl.h"
#include "vel_ctrl.h"
#include "gpio.h"
#include "fpga_io.h"
}

namespace {
FPGA_IO_Enc_t encoders[3];
unsigned writes[3];uint16_t codes[3];GPIO_PinState enable0,enable2;
bool reverseDac0;
VelCtrl_Status_t state0(){VelCtrl_Status_t s={};VelCtrl_GetStatusAxis(0,&s);return s;}
void cycle(bool positionMode){
    ++encoders[0].sample_seq;
    PosCtrl_PrepareOutputAxis(0,positionMode?1u:0u);
    VelCtrl_1msIsrAxis(0);
    PosCtrl_1msIsrAxis(0,positionMode&&state0().enabled?1u:0u);
}
}
extern "C" {
uint8_t FPGA_IO_Ready(void){return 1;}
uint8_t FPGA_IO_Fault(void){return 0;}
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t ch){return &encoders[ch];}
float FPGA_IO_DAC_Voltage(uint8_t ch,float voltage){
    return (ch==0u&&reverseDac0)||(ch==2u&&FPGA_IO_CH2_REVERSE_DAC)?-voltage:voltage;
}
uint8_t FPGA_IO_DirectionsMatchedAxis(uint8_t ch){return ch==2u||(ch==0u&&reverseDac0==bool(encoders[0].direction_reversed));}
int FPGA_IO_DAC_Set(uint8_t ch,uint16_t code){codes[ch]=code;++writes[ch];return 0;}
void FPGA_IO_DAC_WriteIsr(uint8_t ch,uint16_t code){codes[ch]=code;++writes[ch];}
void HAL_GPIO_WritePin(void *,uint16_t pin,GPIO_PinState value){
    if(pin==F_INNER_ENABLE_OUT_Pin)enable0=value;
    else if(pin==F_OUTER_ENABLE_OUT_Pin)enable2=value;
}
}

class DirectPositionTests:public QObject {
    Q_OBJECT
private slots:
    void init(){
        std::memset(encoders,0,sizeof(encoders));
        reverseDac0=false;
        for(auto &e:encoders){e.online=1;e.status=11;e.position=POS_CTRL_ENC_MODULO/2;}
        VelCtrl_InitAxis(0);VelCtrl_InitAxis(2);PosCtrl_InitAxis(0);PosCtrl_InitAxis(2);
        std::memset(writes,0,sizeof(writes));
    }
    void reversedDirectPositionUsesPhysicalDacSign(){
        reverseDac0=true;
        encoders[0].direction_reversed=1u;
        PosCtrl_SetTargetPosAxis(0,180);
        QCOMPARE(VelCtrl_EnableAxis(0,1),0);
        cycle(false);cycle(false);
        VelCtrl_SeedIntegratorAxis(0,.35f);cycle(false);cycle(true);
        QVERIFY(state0().out_v>0.f);
        QVERIFY(codes[0]<uint16_t(0x8000));
        QCOMPARE(VelCtrl_EnableAxis(0,0),0);
        cycle(true);
        QCOMPARE(codes[0],uint16_t(0x8000));
    }
    void independentVoltGains(){
        PosDirect_State s;PosDirect_Init(&s);
        QVERIFY(std::abs(s.kp-(.4*8+.66))<1e-6);
        QVERIFY(std::abs(s.ki-.66*8)<1e-6);
        QVERIFY(std::abs(s.kd-.4)<1e-6);
    }
    void directPositionSpeedCapDoesNotRaiseStartupDefault(){
        PosCtrl_Status_t s;PosCtrl_GetStatusAxis(0,&s);
        QCOMPARE(s.vmax,1.f);
        QCOMPARE(PosCtrl_SetVMaxAxis(0,50.f),0);
        PosCtrl_GetStatusAxis(0,&s);QCOMPARE(s.vmax,50.f);
        QCOMPARE(PosCtrl_SetVMaxAxis(0,50.001f),-1);
        PosCtrl_GetStatusAxis(0,&s);QCOMPARE(s.vmax,50.f);
        QCOMPARE(POS_DIRECT_PLAN_VMAX_DPS,50.f);
        QCOMPARE(POS_DIRECT_SPEED_TRIP_DPS,50.f);
    }
    void ch0AverageHasNoZeroPaddingOrExtraIir(){
        VelCtrl_1msIsrAxis(0);
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        for(int k=1;k<=int(VEL_CTRL_CH0_AVERAGE_MS)*2;++k){
            encoders[0].position+=100;cycle(false);
            QVERIFY(std::abs(state0().vel_dps-100*unit)<1e-6);
        }
        VelCtrl_Config_t cfg;VelCtrl_GetConfigAxis(0,&cfg);
        QCOMPARE(cfg.lpf_alpha,VEL_CTRL_AVERAGE_MARKER);
    }
    void ch0WindowAverageCancelsAlternatingCountNoise(){
        VelCtrl_1msIsrAxis(0);
        for(int k=1;k<=int(VEL_CTRL_CH0_AVERAGE_MS)*2;++k){
            encoders[0].position=uint32_t(int64_t(encoders[0].position)+(k%2?10:-10));
            cycle(false);
            if(k>=int(VEL_CTRL_CH0_AVERAGE_MS)){
                QVERIFY(std::abs(state0().vel_dps)<1e-7);
                VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
                QVERIFY(std::abs(d.raw_velocity)>.1f);
            }
        }
    }
    void ch0AverageSlidesEachMsAndFeedsVelocityPid(){
        VelCtrl_1msIsrAxis(0);
        VelCtrl_SetPidAxis(0,.4f,0,0);VelCtrl_EnableAxis(0,1);
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        for(int k=0;k<int(VEL_CTRL_CH0_AVERAGE_MS);++k){encoders[0].position+=10;cycle(false);}
        for(int k=1;k<=int(VEL_CTRL_CH0_AVERAGE_MS);++k){
            cycle(false);
            const double expected=10.*(VEL_CTRL_CH0_AVERAGE_MS-k)/VEL_CTRL_CH0_AVERAGE_MS*unit;
            QVERIFY(std::abs(state0().vel_dps-expected)<1e-7);
            QVERIFY(std::abs(state0().out_v+.4*expected)<1e-7);
        }
    }
    void ch0AverageHandlesEncoderAndSequenceWrap(){
        encoders[0].position=VEL_CTRL_ENC_MODULO-5;encoders[0].sample_seq=65530;
        VelCtrl_1msIsrAxis(0);
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        for(int direction:{1,-1})for(int k=0;k<int(VEL_CTRL_CH0_AVERAGE_MS)*2;++k){
            encoders[0].position=uint32_t(int64_t(encoders[0].position)+direction*10)&(VEL_CTRL_ENC_MODULO-1);
            cycle(false);
            if(k>=int(VEL_CTRL_CH0_AVERAGE_MS)-1)QVERIFY(std::abs(state0().vel_dps-direction*10*unit)<1e-7);
        }
    }
    void ch0AverageDoesNotEnqueueDuplicateSamples(){
        VelCtrl_1msIsrAxis(0);encoders[0].position+=100;cycle(false);
        const float previous=state0().vel_dps;
        for(int k=0;k<5;++k)VelCtrl_1msIsrAxis(0);
        QCOMPARE(state0().vel_dps,previous);
        cycle(false);
        QVERIFY(std::abs(state0().vel_dps-previous*.5f)<1e-7);
    }
    void ch0AverageWeightsSkippedIntervalsAndResetsLongGaps(){
        VelCtrl_1msIsrAxis(0);
        encoders[0].position+=100;cycle(false);
        encoders[0].sample_seq+=3;encoders[0].position+=900;VelCtrl_1msIsrAxis(0);
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        QVERIFY(std::abs(state0().vel_dps-250*unit)<1e-6);
        encoders[0].sample_seq+=20;encoders[0].position+=1000;VelCtrl_1msIsrAxis(0);
        QVERIFY(std::abs(state0().vel_dps-(2000./24)*unit)<1e-6);
        for(int k=0;k<5;++k){encoders[0].sample_seq+=20;VelCtrl_1msIsrAxis(0);}
        QVERIFY(std::abs(state0().vel_dps)<1e-7);
        encoders[0].sample_seq+=21;VelCtrl_1msIsrAxis(0);
        QCOMPARE(state0().vel_dps,0.f);cycle(false);QCOMPARE(state0().vel_dps,0.f);
    }
    void ch2KeepsOriginalIir(){
        VelCtrl_1msIsrAxis(2);
        const double unit=360000./VEL_CTRL_ENC_MODULO;
        encoders[2].position+=100;++encoders[2].sample_seq;VelCtrl_1msIsrAxis(2);
        VelCtrl_Status_t s;VelCtrl_GetStatusAxis(2,&s);
        QVERIFY(std::abs(s.vel_dps-50*unit)<1e-6);
        VelCtrl_Config_t cfg;VelCtrl_GetConfigAxis(2,&cfg);QCOMPARE(cfg.lpf_alpha,.5f);
    }
    void linearCascadeConversion(){
        PosDirect_State s;PosDirect_Init(&s);PosDirect_Reset(&s,0);
        double previous=0,oldIntegral=0;
        for(int k=1;k<2000;++k){
            const double e=.001*std::sin(k*.01),de=(e-previous)/.001;
            oldIntegral+=.66*(de+8*e)*.001;
            const double expected=.4*(de+8*e)+oldIntegral;
            QCOMPARE(PosDirect_Step(&s,e,float(de)),0);
            QVERIFY(std::abs(s.output-expected)<1e-5);previous=e;
        }
    }
    void velocityFeedbackProvidesDamping(){
        PosDirect_State s;PosDirect_Init(&s);PosDirect_Reset(&s,0);
        QCOMPARE(PosDirect_Step(&s,0,-.1f),0);
        QVERIFY(s.d<0);QVERIFY(s.output<0);
    }
    void staticBiasIsRetainedAtTarget(){
        PosDirect_State s;PosDirect_Init(&s);PosDirect_Reset(&s,.35f);
        for(int k=0;k<1000;++k)QCOMPARE(PosDirect_Step(&s,0,0),0);
        QCOMPARE(s.integral,.35f);QCOMPARE(s.output,.35f);
    }
    void positiveAndNegativeSaturationDoNotWindUp(){
        for(float sign:{-1.f,1.f}) {
            PosDirect_State s;PosDirect_Init(&s);PosDirect_Reset(&s,0);
            for(int k=0;k<1000;++k)QCOMPARE(PosDirect_Step(&s,sign*.5,0),0);
            QCOMPARE(s.integral,0.f);QCOMPARE(s.output,sign*POS_DIRECT_OUT_LIMIT_V);
        }
    }
    void oppositeErrorCanUnwindLoadBias(){
        PosDirect_State s;PosDirect_Init(&s);PosDirect_Reset(&s,.8f);
        QCOMPARE(PosDirect_Step(&s,-.01,0),0);QVERIFY(s.integral<.8f);
    }
    void invalidParametersLeaveConfigurationUntouched(){
        PosDirect_State s;PosDirect_Init(&s);const auto original=s;
        for(float p:{0.f,-1.f,std::numeric_limits<float>::infinity()}) {
            QCOMPARE(PosDirect_SetPid(&s,p,1,1),-1);
            QCOMPARE(std::memcmp(&s,&original,sizeof(s)),0);
        }
    }
    void invalidFeedbackAndTrackingTripZeroOutput(){
        for(double error:{1.001,std::numeric_limits<double>::quiet_NaN()}) {
            PosDirect_State s;PosDirect_Init(&s);PosDirect_Reset(&s,.3f);
            QCOMPARE(PosDirect_Step(&s,error,0),-1);
            QCOMPARE(s.output,0.f);QVERIFY(s.fault);QVERIFY(!s.ready);
        }
    }
    void nonfiniteEntryBiasDoesNotBecomeFullScale(){
        PosDirect_State s;PosDirect_Init(&s);
        PosDirect_Reset(&s,std::numeric_limits<float>::quiet_NaN());
        QVERIFY(!s.ready);QCOMPARE(s.output,0.f);
    }
    void directPidHasSeparateSelectorAndAxis(){
        QString error;const auto b=tt::buildDirectPositionPid(3.86,5.28,.4,&error);
        QCOMPARE(b.size(),24);QCOMPARE(quint8(b[6]),quint8(1));QCOMPARE(quint8(b[7]),quint8(3));
        TT_Parser parser;TT_Event event;TT_ParserInit(&parser);int n=0;
        for(char c:b)n+=TT_Feed(&parser,uint8_t(c),&event);
        QCOMPARE(n,1);QCOMPARE(event.kind,uint8_t(0xd3));QCOMPARE(event.selector,uint8_t(3));
        QVERIFY(std::abs(event.pid[1]-5.28f)<1e-6);
        QVERIFY(tt::buildDirectPositionPid(0,1,1,&error).isEmpty());
    }
    void directDacHasOneWriterIncludingPendingEnable(){
        PosCtrl_SetTargetPosAxis(0,180);QCOMPARE(VelCtrl_EnableAxis(0,1),0);
        for(int k=0;k<10;++k){const auto before=writes[0];cycle(true);QCOMPARE(writes[0]-before,1u);}
        QCOMPARE(state0().enabled,uint8_t(1));QCOMPARE(writes[2],0u);
    }
    void reenableCannotResurrectPriorEntryBias(){
        PosCtrl_SetTargetPosAxis(0,180);VelCtrl_EnableAxis(0,1);cycle(false);cycle(false);
        VelCtrl_SeedIntegratorAxis(0,.35f);cycle(false);cycle(true);
        QVERIFY(std::abs(state0().out_v-.35f)<1e-5);
        VelCtrl_EnableAxis(0,0);cycle(true);VelCtrl_EnableAxis(0,1);
        cycle(true);cycle(true);cycle(true);
        QVERIFY(std::abs(state0().out_v)<.001f);
    }
    void positionToVelocityHandoverKeepsSupportingOutput(){
        PosCtrl_SetTargetPosAxis(0,180);VelCtrl_EnableAxis(0,1);cycle(false);cycle(false);
        VelCtrl_SeedIntegratorAxis(0,.35f);cycle(false);cycle(true);
        VelCtrl_SeedIntegratorAxis(0,state0().out_v);VelCtrl_SetTargetAxis(0,0);
        const auto before=writes[0];cycle(false);
        QCOMPARE(writes[0]-before,1u);QVERIFY(std::abs(state0().out_v-.35f)<1e-5);
    }
    void stalledFirstMoveStopsCh0WithZeroDac(){
        PosCtrl_SetVMaxAxis(0,.1f);PosCtrl_SetTargetPosAxis(0,180);
        VelCtrl_EnableAxis(0,1);cycle(true);cycle(true);PosCtrl_SetTargetPosAxis(0,181);
        for(int k=0;k<3000&&state0().enabled;++k)cycle(true);
        QCOMPARE(state0().enabled,uint8_t(0));QCOMPARE(enable0,GPIO_PIN_RESET);
        QCOMPARE(codes[0],uint16_t(32768));QCOMPARE(writes[2],0u);
        PosDirect_State d;PosCtrl_GetDirectDiagnosticsAxis(0,&d);QCOMPARE(d.fault,uint8_t(4));
    }
};
QTEST_APPLESS_MAIN(DirectPositionTests)
#include "direct_position_tests.moc"
