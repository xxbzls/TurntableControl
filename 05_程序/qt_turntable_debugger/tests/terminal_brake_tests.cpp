// Actual selector and controller regressions; source only until user builds.
#include <QtTest>
#include <cmath>
#include <cstring>
#include <limits>
extern "C" {
#include "pos_ctrl.h"
#include "vel_ctrl.h"
#include "gpio.h"
#include "fpga_io.h"
}

namespace {
FPGA_IO_Enc_t encoders[3];
unsigned writes[3];
uint16_t codes[3];
VelCtrl_Status_t velocity(){VelCtrl_Status_t s={};VelCtrl_GetStatusAxis(0,&s);return s;}
PosCtrl_Status_t position(){PosCtrl_Status_t s={};PosCtrl_GetStatusAxis(0,&s);return s;}
void cycle(bool positionMode=true){
    ++encoders[0].sample_seq;
    PosCtrl_PrepareOutputAxis(0,positionMode?1u:0u);
    VelCtrl_1msIsrAxis(0);
    PosCtrl_1msIsrAxis(0,positionMode&&velocity().enabled?1u:0u);
}
int select(double error,double speed,double governed,double requested,double &out){
    return PosTerminal_Select(error,speed,governed,requested,1,1./3600,.010,
                              360./33554432.,&out);
}
}
extern "C" {
uint8_t FPGA_IO_Ready(void){return 1;}
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t axis){return &encoders[axis];}
int FPGA_IO_DAC_Set(uint8_t axis,uint16_t code){codes[axis]=code;++writes[axis];return 0;}
void FPGA_IO_DAC_WriteIsr(uint8_t axis,uint16_t code){codes[axis]=code;++writes[axis];}
void HAL_GPIO_WritePin(void *,uint16_t,GPIO_PinState){}
}

class TerminalBrakeTests:public QObject {
    Q_OBJECT
private slots:
    void init(){
        std::memset(encoders,0,sizeof(encoders));
        for(auto &e:encoders){e.online=1;e.status=11;e.position=POS_CTRL_ENC_MODULO/2;}
        VelCtrl_InitAxis(0);VelCtrl_InitAxis(2);PosCtrl_InitAxis(0);PosCtrl_InitAxis(2);
        VelCtrl_SetPidAxis(0,.4f,.66f,0);PosCtrl_SetPidPAxis(0,8,0,0);
        PosCtrl_SetTargetPosAxis(0,180);std::memset(writes,0,sizeof(writes));
    }
    void measuredCrossingDoesNotWaitForTheOldPositiveCommand(){
        double out=0;
        QCOMPARE(select(-.00006794929504,.03862380981445,.00207450497,
                        -8*.00006794929504,out),1);
        QVERIFY(out<0);QVERIFY(std::abs(out)<.001);
    }
    void fasterReverseCorrectionBrakesMotionAwayFromGoal(){
        double out=0;
        QCOMPARE(select(-.00228881836,.03540515899,-.00435,-.01831054688,out),1);
        QCOMPARE(out,-.01831054688);
    }
    void acceleratingRequestKeepsTheExistingGovernor(){
        double out=0;
        QCOMPARE(select(.001,.01,.005,.02,out),0);QCOMPARE(out,.005);
        QCOMPARE(select(-.001,-.01,-.005,-.02,out),0);QCOMPARE(out,-.005);
    }
    void settledEncoderNoiseDoesNotActivateBraking(){
        double out=0;
        QCOMPARE(select(.1/3600,.001,.0001,0,out),0);QCOMPARE(out,.0001);
        QCOMPARE(select(.5/3600,.01,.002,0,out),0);QCOMPARE(out,.002);
    }
    void terminalGateFollowsTheSelectedVelocityMeasurement(){
        QCOMPARE(PosTerminal_FeedbackSpanSeconds(0,10),.001);
        QCOMPARE(PosTerminal_FeedbackSpanSeconds(1,10),.010);
        QCOMPARE(PosTerminal_FeedbackSpanSeconds(1,100),.100);
        double out=0;
        const double tolerance=1./3600,count=360./33554432.;
        QCOMPARE(PosTerminal_Select(.5*tolerance,.04,0,0,1,tolerance,
                 PosTerminal_FeedbackSpanSeconds(0,10),count,&out),0);
        QCOMPARE(PosTerminal_Select(.5*tolerance,.04,0,0,1,tolerance,
                 PosTerminal_FeedbackSpanSeconds(1,10),count,&out),1);
    }
    void movingAwayDoesNotCountAsTerminalRecoveryProgress(){
        const double count=360./33554432.;
        QVERIFY(!PosRecovery_Progressed(.001,.001+3*count,2*count));
        QVERIFY(!PosRecovery_Progressed(-.001,-.001-3*count,2*count));
        QVERIFY(PosRecovery_Progressed(.001,.001-3*count,2*count));
        QVERIFY(PosRecovery_Progressed(-.001,-.001+3*count,2*count));
        const double awayAnchor=.001+6*count;
        QVERIFY(PosRecovery_Progressed(awayAnchor,awayAnchor-3*count,2*count));
        QVERIFY(!PosRecovery_Progressed(.001,.001-count,2*count));
        QVERIFY(PosRecovery_Progressed(.001,-count,2*count));
        QVERIFY(PosRecovery_Progressed(-.001,count,2*count));
        QVERIFY(PosRecovery_Progressed(0,count,2*count));
        QVERIFY(PosRecovery_Progressed(std::numeric_limits<double>::quiet_NaN(),count,2*count));
    }
    void alreadyZeroCommandStillReleasesFrozenIWhenSpeedIsTooHigh(){
        double out=1;
        QCOMPARE(select(0,.04,0,0,out),1);QCOMPARE(out,0.);
    }
    void invalidInputNeverSelectsAnOverride(){
        double out=0;
        QCOMPARE(select(0,std::numeric_limits<double>::quiet_NaN(),.002,0,out),0);
        QCOMPARE(out,.002);
    }
    void configurationDoesNotEnableTheOtherAxis(){
        QCOMPARE(position().terminal_brake_enabled,uint8_t(POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE?1:0));
        PosCtrl_Status_t other;PosCtrl_GetStatusAxis(2,&other);
        QCOMPARE(other.terminal_brake_enabled,uint8_t(0));
    }
    void actualControllerPreservesIAndMarksConsumedCommandOnly(){
#if !POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE
        QSKIP("Candidate disabled: use TERMINAL_BRAKE=1 for the active-path test");
#endif
        VelCtrl_EnableAxis(0,1);for(int k=0;k<70;++k)cycle();
        VelCtrl_SeedIntegratorAxis(0,.30f);cycle();
        bool observed=false;
        for(int k=0;k<40;++k){
            encoders[0].position+=2;const unsigned before=writes[0];cycle();
            QCOMPARE(writes[0]-before,1u);QCOMPARE(writes[2],0u);
            if(position().terminal_brake_active){
                VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
                QCOMPARE(d.terminal_brake,uint8_t(0)); // this cycle consumed the old request
                cycle();VelCtrl_GetDiagnosticsAxis(0,&d);
                QCOMPARE(d.terminal_brake,uint8_t(1));
                QVERIFY(d.command_used<0);QVERIFY(d.i_candidate>.25f);QVERIFY(d.i_candidate<.30f);
                observed=true;break;
            }
        }
        QVERIFY(observed);
        for(int k=0;k<30;++k){cycle();QVERIFY(velocity().target_ramp<=0);}
        // A rate request clears the pending position marker; no relay cycle.
        VelCtrl_SetTargetAxis(0,0);cycle(false);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.terminal_brake,uint8_t(0));QCOMPARE(velocity().enabled,uint8_t(1));
    }
    void movingReferenceUsesTheOldShaper(){
        VelCtrl_EnableAxis(0,1);cycle();cycle();
        PosCtrl_SetTargetPosAxis(0,181);
        for(int k=0;k<100;++k){cycle();QVERIFY(position().profile_busy);QVERIFY(!position().terminal_brake_active);}
    }
    void disablingStillZerosOnlyItsOwnOutput(){
        VelCtrl_EnableAxis(0,1);cycle();cycle();VelCtrl_EnableAxis(0,0);cycle(false);
        QCOMPARE(codes[0],uint16_t(32767));QCOMPARE(velocity().enabled,uint8_t(0));
        QCOMPARE(position().terminal_brake_active,uint8_t(0));QCOMPARE(writes[2],0u);
    }
};
QTEST_APPLESS_MAIN(TerminalBrakeTests)
#include "terminal_brake_tests.moc"
