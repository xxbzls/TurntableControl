// Actual selector and controller regressions; source only until user builds.
#include <QtTest>
#include <cmath>
#include <cstring>
#include <limits>
using std::isfinite;
extern "C" {
#include "pos_ctrl.h"
#include "vel_ctrl.h"
#include "vel_integral.h"
#include "vel_integral_feedback.h"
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
uint8_t FPGA_IO_Fault(void){return 0;}
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t axis){return &encoders[axis];}
float FPGA_IO_DAC_Voltage(uint8_t axis,float voltage){return axis==2u&&FPGA_IO_CH2_REVERSE_DAC?-voltage:voltage;}
uint8_t FPGA_IO_DirectionsMatchedAxis(uint8_t axis){return axis==0u||axis==2u;}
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
    void terminalIntegralCommandIsContinuousAndSymmetric(){
        const float band=8.f*(.5f/3600.f);
        QCOMPARE(TT_IntegralCommand(0,band),0.f);
        QCOMPARE(TT_IntegralCommand(band,band),0.f);
        QCOMPARE(TT_IntegralCommand(-band,band),0.f);
        QCOMPARE(TT_IntegralCommand(.25f,0),.25f);
        for(int k=0;k<10000;++k){
            // Store the same float input for both signs on x87 hosts.
            const volatile float sample=k*0.000001f;
            const float command=sample;
            const float shaped=TT_IntegralCommand(command,band);
            QVERIFY(shaped>=0&&shaped<=command);
            QVERIFY(std::abs(TT_IntegralCommand(-command,band)+shaped)<=
                    std::numeric_limits<float>::epsilon()*command);
            QVERIFY(std::abs(TT_IntegralCommand(command+1.e-7f,band)-shaped)<1.1e-7f);
        }
    }
    void terminalIntegralKeepsMotionFeedbackAndNeverChangesP(){
        VelCtrl_EnableAxis(0,1);cycle(false);cycle(false);
        VelCtrl_SeedIntegratorAxis(0,.30f);
        const float band=8.f*(.5f/3600.f);
        VelCtrl_SetTargetFastAxis(0,band*.5f);
        VelCtrl_SetIntegralDeadbandAxis(0,band);
        ++encoders[0].sample_seq;
        VelCtrl_1msIsrAxis(0);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.terminal_integral,uint8_t(1));
        QVERIFY(std::abs(d.p_term-.4f*band*.5f)<1.e-7f);
        QVERIFY(std::abs(d.i_candidate-.30f)<1.e-7f); // no tiny-position accumulation
        encoders[0].position+=1;++encoders[0].sample_seq;
        VelCtrl_1msIsrAxis(0);VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(velocity().vel_dps>0);
        QVERIFY(d.i_candidate<.30f); // moving feedback still unwinds I
        QVERIFY(std::abs(d.p_term-.4f*(band*.5f-velocity().vel_dps))<1.e-7f);
        VelCtrl_SetTargetFastAxis(0,-band*.5f);VelCtrl_SetIntegralDeadbandAxis(0,band);
        const float before=d.i_candidate;
        ++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);VelCtrl_GetDiagnosticsAxis(0,&d);
        QVERIFY(d.i_candidate<before); // full opposing position correction is retained
        // A rate request immediately discards the positional dead zone.
        VelCtrl_SetTargetAxis(0,0);++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.terminal_integral,uint8_t(0));
        QCOMPARE(velocity().enabled,uint8_t(1));QCOMPARE(writes[2],0u);
    }
    void terminalIntegralLifecycleAndAxisIsolation(){
        VelCtrl_EnableAxis(0,1);VelCtrl_EnableAxis(2,1);cycle(false);cycle(false);
        ++encoders[2].sample_seq;VelCtrl_1msIsrAxis(2);
        ++encoders[2].sample_seq;VelCtrl_1msIsrAxis(2);
        VelCtrl_SetTargetFastAxis(0,.0005f);VelCtrl_SetIntegralDeadbandAxis(0,.001f);
        VelCtrl_SetTargetFastAxis(2,.0005f);VelCtrl_SetIntegralDeadbandAxis(2,.001f);
        ++encoders[2].sample_seq;VelCtrl_1msIsrAxis(2);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(2,&d);
        QCOMPARE(d.terminal_integral,uint8_t(0));QVERIFY(d.i_candidate>0);
        // Ownership/mode preparation clears the setting BEFORE the next PID.
        PosCtrl_PrepareOutputAxis(0,0);++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.terminal_integral,uint8_t(0));
        VelCtrl_SetIntegralDeadbandAxis(0,.001f);VelCtrl_EnableAxis(0,0);
        VelCtrl_EnableAxis(0,1);cycle(false);cycle(false);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.terminal_integral,uint8_t(0));
    }
    void terminalOpposingCommandUnwindsBeforeStallWithoutReset(){
        VelCtrl_EnableAxis(0,1);cycle(false);cycle(false);
        VelCtrl_SeedIntegratorAxis(0,-.50f);
        VelCtrl_SetTargetFastAxis(0,.0005f);VelCtrl_SetIntegralDeadbandAxis(0,8.f*.5f/3600.f);
        ++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.bias_recovery,uint8_t(1));QCOMPARE(d.terminal_unwind,uint8_t(1));
        QVERIFY(d.i_candidate>-.5f&&d.i_candidate<-.4999f); // bounded, not a reset
        QVERIFY(std::abs(d.i_candidate-(-.5f+.66f*.0005f*.001f+.02f*.001f))<1.e-7f);
        QCOMPARE(velocity().enabled,uint8_t(1));QCOMPARE(writes[2],0u);
        VelCtrl_SetTargetAxis(0,0);++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.terminal_unwind,uint8_t(0));
    }
    void repeatedEncoderSnapshotDoesNotCreateIntegralAreaError(){
#if !VEL_CTRL_CH0_I_DISPLACEMENT_ACTIVE
        QSKIP("Use I_DISPLACEMENT=1 AVERAGE_ENABLE=0 for the corrected ISR path");
#endif
        VelCtrl_SetPidAxis(0,.4f,25.2f,0);VelCtrl_EnableAxis(0,1);cycle(false);cycle(false);
        VelCtrl_SetTargetAxis(0,0);VelCtrl_SeedIntegratorAxis(0,.3f);
        ++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);
        const uint32_t origin=encoders[0].position;
        const float initialI=.3f,initialV=velocity().vel_dps;
        unsigned reconciled=0;
        for(int k=1;k<=4000;++k){
            const unsigned delta=k%37==0?0u:k%37==1?2u:1u;
            encoders[0].sample_seq=uint16_t(encoders[0].sample_seq+delta);
            if(delta){
                const int jitter=int(encoders[0].sample_seq%7)-3;
                encoders[0].position=uint32_t(int(origin)+jitter);
            }
            VelCtrl_1msIsrAxis(0);
            VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
            QCOMPARE(d.displacement_integral,uint8_t(1));reconciled+=d.displacement_reconciled;
        }
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        const double angle=(int(encoders[0].position)-int(origin))*360./POS_CTRL_ENC_MODULO;
        const double filteredAngle=angle-.001*(velocity().vel_dps-initialV);
        QVERIFY(std::abs(d.i_candidate-initialI+25.2*filteredAngle)<.0001);
        QVERIFY(reconciled>100);QCOMPARE(writes[2],0u);
        // A cleared integrator must not inherit the previous prediction debt.
        VelCtrl_ResetIntegratorAxis(0);++encoders[0].sample_seq;VelCtrl_1msIsrAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.displacement_reconciled,uint8_t(0));
        VelCtrl_1msIsrAxis(0); // pending prediction from the repeated snapshot
        VelCtrl_SetPidAxis(0,.4f,21.6f,0);
        encoders[0].sample_seq=uint16_t(encoders[0].sample_seq+2);VelCtrl_1msIsrAxis(0);
        VelCtrl_GetDiagnosticsAxis(0,&d);QCOMPARE(d.displacement_reconciled,uint8_t(0));
    }
    void terminalIntegralCandidateDoesNotFreezeOrAffectMovingReference(){
#if !POS_CTRL_CH0_TERMINAL_I_DEADBAND_ACTIVE
        QSKIP("Build with TERMINAL_I_DEADBAND=1 for candidate integration checks");
#endif
        VelCtrl_EnableAxis(0,1);for(int k=0;k<70;++k)cycle();
        VelCtrl_Diagnostics_t d;VelCtrl_GetDiagnosticsAxis(0,&d);
        QCOMPARE(d.terminal_integral,uint8_t(1));QCOMPARE(position().zone,uint8_t(0));
        VelCtrl_SeedIntegratorAxis(0,.3f);encoders[0].position+=1;cycle();cycle();
        VelCtrl_GetDiagnosticsAxis(0,&d);QVERIFY(d.i_candidate<.3f);
        PosCtrl_SetTargetPosAxis(0,181);cycle();cycle();
        VelCtrl_GetDiagnosticsAxis(0,&d);QVERIFY(position().profile_busy);
        QCOMPARE(d.terminal_integral,uint8_t(0));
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
    void confirmedTravelCanTriggerInsideArrivalBand(){
        const double tolerance=1./3600;
        double out=0;
        QCOMPARE(PosTerminal_SelectProjected(-.6*tolerance,.029,.012,.001,-.3,
                 tolerance,.8*tolerance,&out),1);
        QCOMPARE(out,-.012);
        QCOMPARE(PosTerminal_SelectProjected(.6*tolerance,-.029,-.012,-.001,.3,
                 tolerance,.8*tolerance,&out),1);
        QCOMPARE(out,.012);
        QVERIFY(PosTerminal_BrakingAllowanceSeconds(-.05)>
                PosTerminal_BrakingAllowanceSeconds(.05));
    }
    void projectedBrakeRequiresMotionRiskAndStrongerExistingCorrection(){
        const double tolerance=1./3600;
        double out=0;
        QCOMPARE(PosTerminal_SelectProjected(0,.029,.007,.001,-.3,
                 tolerance,2*tolerance,&out),0);
        QCOMPARE(PosTerminal_SelectProjected(0,-.029,.012,.001,-.3,
                 tolerance,2*tolerance,&out),0);
        QCOMPARE(PosTerminal_SelectProjected(.8*tolerance,.029,.012,.001,-.3,
                 tolerance,1.7*tolerance,&out),0);
        QCOMPARE(PosTerminal_SelectProjected(0,.029,.012,-.03,-.3,
                 tolerance,2*tolerance,&out),0);
        QCOMPARE(out,-.03);
        QCOMPARE(PosTerminal_SelectProjected(0,.029,.012,.001,.02,
                 tolerance,2*tolerance,&out),0);
        QCOMPARE(out,.001);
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
        QCOMPARE(codes[0],uint16_t(32768));QCOMPARE(velocity().enabled,uint8_t(0));
        QCOMPARE(position().terminal_brake_active,uint8_t(0));QCOMPARE(writes[2],0u);
    }
};
QTEST_APPLESS_MAIN(TerminalBrakeTests)
#include "terminal_brake_tests.moc"
