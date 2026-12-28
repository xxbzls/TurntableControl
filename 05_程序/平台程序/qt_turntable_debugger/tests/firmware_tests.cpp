#include "protocol.h"
#include <QtTest>
#include <QtEndian>
#include <cstring>
#include <cmath>
using std::isfinite; // C firmware headers use the unqualified C math name.
extern "C" {
#include "turntable_wire.h"
#include "display_average.h"
#include "turntable_binary_app.h"
#include "firmware_test_shim.h"
#include "pid_flash_mock.h"
#include "pid_store.h"
}
namespace {
#if defined(TT_ROLL_HOLD_AXIS)
constexpr quint8 rollTestAxis=TT_ROLL_HOLD_AXIS;
#else
constexpr quint8 rollTestAxis=2;
#endif
constexpr quint8 rollOtherAxis=2-rollTestAxis;
constexpr quint8 rollOtherEnabled=rollTestAxis==2?1u:0u;
#if defined(TT_ROLL_HOLD_SELECTABLE) && TT_ROLL_HOLD_SELECTABLE
constexpr bool dualAttitudeEnabled=true;
#else
constexpr bool dualAttitudeEnabled=false;
#endif

QByteArray rx,tx,insStatusTx,netStatusTx;
VelCtrl_Status_t velocity;
PosCtrl_Status_t position;
VelCtrl_Status_t velocity0;
PosCtrl_Status_t position0;
FPGA_IO_Enc_t encoders[3];
float commandedAcceleration,commandedAcceleration0;
float velocityPid[3][3],positionPid[3][3];
float rateJerks[3]={10,10,10};uint8_t rateShapes[3]={1,0,0};
quint32 tick;
quint32 mainProgressTick;
bool flashActiveAtMainProgress;
bool fpgaReady,fpgaFault,uartBusy;
FPGA_IO_DigitalSnapshot_t digitalSnapshot{};
unsigned uartStartFailures;
std::array<bool,3> enablePending{};
std::array<bool,3> deferEnable{};
std::array<unsigned,3> enableCalls{};
std::array<unsigned,3> fpgaZeroCalls{},velocityRebaseCalls{},positionRebaseCalls{},stopFaultCalls{};
const std::array<quint8,3> defaultDaDirection{{1,1,1}},defaultMeasurementDirection{{1,1,2}};
std::array<quint8,3> daDirection,measurementDirection;
std::array<quint16,3> directionSafeDac{};
std::array<unsigned,3> directionDacWrites{};
VelCtrl_Status_t &velocityFor(uint8_t axis){return axis==0?velocity0:velocity;}
PosCtrl_Status_t &positionFor(uint8_t axis){return axis==0?position0:position;}
tt::ControlContract fixedContract(){tt::ControlContract c;c.length=32;c.negative=tt::NegativeEncoding::TwosComplement;return c;}
void deliver(const QByteArray &b,uint8_t *mode){rx=b;Binary_Task();Binary_BeforeControl(mode);}
void deliverAxes(const QByteArray &b){rx=b;Binary_Task();Binary_BeforeControlAxes();}
void deliverLimitAxes(const QByteArray &b){++encoders[2].sample_seq;deliverAxes(b);}
tt::PidStorageStatus takeStorageReply(){
    Binary_AfterControlAxes();
    tt::Parser parser;
    const auto packets=parser.feed(tx);
    tx.clear();
    for(const auto &packet:packets){
        if(packet.kind==tt::Packet::Storage)return packet.storage;
    }
    tt::PidStorageStatus missing{};
    missing.result=255;
    return missing;
}
QByteArray zeroRequest(quint8 axis=3){
    auto frame=QByteArray::fromHex("a5a5c70114000301013412000001002800000000");
    frame[6]=char(axis);
    frame[15]=char(0x25u+axis);
    return frame;
}
QByteArray limitRequest(quint8 selector,quint8 axis=3,qint32 lower=0,qint32 upper=0,quint16 id=0x1234){
    auto frame=QByteArray::fromHex("a5a5d90114000000000000000000000000000000");
    frame[6]=char(axis);
    frame[7]=char(selector);
    qToLittleEndian<quint32>(quint32(lower),reinterpret_cast<uchar*>(frame.data()+8));
    qToLittleEndian<quint32>(quint32(upper),reinterpret_cast<uchar*>(frame.data()+12));
    qToLittleEndian<quint16>(id,reinterpret_cast<uchar*>(frame.data()+16));
    quint8 sum=0;
    for(int i=2;i<19;++i)sum+=quint8(frame.at(i));
    frame[19]=char(sum);
    return frame;
}
QByteArray limitReply(quint8 axis,quint8 result,quint8 flags,quint8 alarm,
                       qint32 lower=0,qint32 upper=0,quint16 id=0x1234){
    uint8_t frame[TT_LIMIT_REPLY_SIZE];
    const TT_LimitReply status{axis,result,flags,alarm,lower,upper,id};
    TT_EncodeLimitReply(frame,&status);
    return QByteArray(reinterpret_cast<const char*>(frame),sizeof(frame));
}
void setPosition(quint8 axis,double angle){
    encoders[axis].position=quint32(std::llround(angle*33554432.0/360.0))&0x1ffffffu;
    ++encoders[axis].sample_seq;
}
QByteArray protectionReply(quint8 axis,quint8 result,quint8 flags,quint8 alarm,
                           quint32 position=0,quint32 speed=0,quint32 acceleration=0,
                           quint16 id=0,quint32 trip=0){
    uint8_t frame[TT_PROTECTION_REPLY_SIZE];
    TT_ProtectionReply status{};
    status.axis=axis;status.result=result;status.flags=flags;status.alarm=alarm;
    status.threshold[0]=position;status.threshold[1]=speed;status.threshold[2]=acceleration;
    status.request_id=id;status.trip_value=trip;
    TT_EncodeProtectionReply(frame,&status);
    return QByteArray(reinterpret_cast<const char*>(frame),sizeof(frame));
}
QByteArray directionRequest(quint8 operation,quint8 axis,quint8 direction){
    QByteArray frame(TT_DIRECTION_CONFIG_SIZE,0);
    frame[0]=frame[1]=char(0xa5);frame[2]=char(operation);frame[3]=1;frame[4]=20;
    frame[6]=char(axis);frame[7]=char(direction);
    frame[11]=char(tt::sum(frame,2,11));
    return frame;
}
QByteArray directionQuery(quint8 axis,quint16 id){
    QByteArray frame(TT_DIRECTION_QUERY_SIZE,0);
    frame[0]=frame[1]=char(0xa5);frame[2]=char(0xdd);frame[3]=1;frame[4]=12;
    frame[6]=char(axis);
    qToLittleEndian<quint16>(id,reinterpret_cast<uchar*>(frame.data()+7));
    frame[11]=char(tt::sum(frame,2,11));
    return frame;
}
QByteArray directionReply(quint8 axis,quint8 result,quint8 operation,quint8 da,
                         quint8 measurement,bool rearmBlocked,quint16 id=0){
    const TT_DirectionReply data{axis,result,operation,da,measurement,quint8(rearmBlocked),id};
    uint8_t frame[TT_DIRECTION_REPLY_SIZE];
    TT_EncodeDirectionReply(frame,&data);
    return QByteArray(reinterpret_cast<const char*>(frame),sizeof(frame));
}
QByteArray overshootReport(quint8 axis,quint8 state,quint32 id,quint32 target,quint32 peak){
    const TT_OvershootReport report{axis,state,id,target,peak};
    uint8_t frame[TT_OVERSHOOT_REPORT_SIZE];
    TT_EncodeOvershootReport(frame,&report);
    return QByteArray(reinterpret_cast<const char*>(frame),sizeof(frame));
}
void overshootTick(const QByteArray &command={},bool fresh=true){
    ++tick;
    if(fresh){++encoders[0].sample_seq;++encoders[2].sample_seq;}
    if(!command.isEmpty()){rx=command;Binary_Task();}
    Binary_BeforeControlAxes();
    Binary_AfterControlAxes();
}
void rollTick(float angle,quint8 status=3,const QByteArray &command={}){
    Binary_UpdateRollInput(angle,status,tick+1);
    overshootTick(command);
}
void attitudeTick(float roll,float pitch,quint8 status=3,const QByteArray &command={}){
    Binary_UpdateAttitudeInput(roll,pitch,status,tick+1);
    overshootTick(command);
}
QByteArray rollHoldCommand(int action,int direction=0){
    return tt::buildRollHold(action,direction,rollTestAxis);
}
std::array<tt::RollHoldStatus,3> takeAttitudeReplies(){
    tt::Parser parser;
    std::array<tt::RollHoldStatus,3> results{};
    for(auto &result:results)result.state=255;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind==tt::Packet::RollHold)results.at(packet.rollHold.axis)=packet.rollHold;
    }
    tx.clear();
    return results;
}
tt::RollHoldStatus takeRollReply(){
    return takeAttitudeReplies()[rollTestAxis];
}
void drainOvershootReports(){
    for(int i=0;i<12;++i)Binary_AfterControlAxes();
}
QByteArray overshootCommand(quint8 opcode,float position=0,float maxRate=0,quint8 axis=2){
    std::array<tt::AxisCommand,3> command{};
    command[axis]={opcode,position,maxRate};
    return tt::buildControl(command,fixedContract(),nullptr);
}
void protectionTick(int count_delta=0){
    ++tick;
    ++encoders[2].sample_seq;
    encoders[2].position=(encoders[2].position+quint32(count_delta))&0x1ffffffu;
    Binary_BeforeControlAxes();
}
QByteArray zeroReply(quint8 axis,quint8 result){
    auto frame=QByteArray::fromHex("a5a5d8010b00030034122d");
    frame[6]=char(axis);
    frame[7]=char(result);
    frame[10]=char(0x2au+axis+result);
    return frame;
}
}
extern "C" {
uint16_t Uart_rxData_get(int uart,uint8_t *b,uint16_t size){
    if(uart!=UART_DEBUG_PORT)return 0;
    const auto n=qMin(int(size),rx.size());std::memcpy(b,rx.constData(),size_t(n));rx.remove(0,n);return uint16_t(n);
}
int Uart_tx_busy(int uart){return (uart==UART_DEBUG_PORT&&uartBusy)?1:0;}
uint8_t Uart_try_send(int uart,const uint8_t *b,uint16_t size){
    if(uart==UART_INS_STATUS_PORT){
        insStatusTx+=QByteArray(reinterpret_cast<const char *>(b),size);
        return 1;
    }
    if(uart==UART_NET_STATUS_PORT){
        netStatusTx+=QByteArray(reinterpret_cast<const char *>(b),size);
        return 1;
    }
    if(uartBusy)return 0;
    if(uartStartFailures){--uartStartFailures;return 0;}
    tx+=QByteArray(reinterpret_cast<const char *>(b),size);
    return 1;
}
void Uart_send(int uart,uint8_t *b,uint16_t size){(void)Uart_try_send(uart,b,size);}
uint32_t App_Timer1_GetTick(){return tick;}
void App_Watchdog_ReportMainProgress(){
    mainProgressTick=tick;
    flashActiveAtMainProgress=Binary_PersistenceActive()!=0;
}
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t ch){return &encoders[ch];}
uint32_t FPGA_IO_ENC_Position(uint8_t ch){return encoders[ch].position;}
uint8_t FPGA_IO_DirectionAxis(uint8_t axis,uint8_t measurement){
    return measurement?measurementDirection[axis]:daDirection[axis];
}
uint8_t FPGA_IO_DirectionsMatchedAxis(uint8_t axis){
    return (measurementDirection[axis]!=defaultMeasurementDirection[axis])==
        (daDirection[axis]!=defaultDaDirection[axis]);
}
uint8_t FPGA_IO_SetDirectionAxis(uint8_t axis,uint8_t measurement,uint8_t direction){
    auto &old=measurement?measurementDirection[axis]:daDirection[axis];
    if(measurement&&old!=direction){
        auto &sample=encoders[axis];
        sample.position=(0u-sample.position)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
        sample.mechanical_zero=(0u-sample.mechanical_zero)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
        sample.direction_reversed^=1u;
    }
    old=direction;
    return 1u;
}
float FPGA_IO_DAC_Voltage(uint8_t axis,float voltage){return daDirection[axis]==2u?-voltage:voltage;}
void FPGA_IO_DAC_WriteIsr(uint8_t axis,uint16_t code){
    ++directionDacWrites[axis];
    directionSafeDac[axis]=code;
}
uint8_t FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t ch){
    ++fpgaZeroCalls[ch];
    auto &sample=encoders[ch];
    sample.mechanical_zero=(sample.position+sample.mechanical_zero)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
    sample.position=0u;
    return 1u;
}
uint8_t FPGA_IO_ENC_RestoreMechanicalZero(uint8_t axis,uint32_t offset){
    if((axis!=0u&&axis!=2u)||offset>FPGA_IO_ENC_CONTROL_POSITION_MASK||!fpgaReady||fpgaFault)return 0u;
    auto &sample=encoders[axis];
    sample.position=(sample.position+sample.mechanical_zero-offset)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
    sample.mechanical_zero=offset;
    return 1u;
}
void VelCtrl_StopFaultAxis(uint8_t axis){
    ++stopFaultCalls[axis];
    auto &status=velocityFor(axis);
    status.enabled=0;
    status.watchdog=1;
    status.target_set=status.target_ramp=status.out_v=0;
    enablePending[axis]=false;
}
void VelCtrl_RebaseFeedbackAxis(uint8_t axis){++velocityRebaseCalls[axis];}
void PosCtrl_RebaseFeedbackAxis(uint8_t axis){
    ++positionRebaseCalls[axis];
    positionFor(axis).target=float(encoders[axis].position*360.0/33554432.0);
}
uint8_t FPGA_IO_Ready(){return fpgaReady?1u:0u;}
uint8_t FPGA_IO_Fault(){return fpgaFault?1u:0u;}
void FPGA_IO_GetDigitalSnapshot(FPGA_IO_DigitalSnapshot_t *out){*out=digitalSnapshot;}
uint8_t VelCtrl_FeedbackFreshAxis(uint8_t axis){return FPGA_IO_ENC_FeedbackValid(&encoders[axis]);}
uint8_t VelCtrl_FeedbackHeldAxis(uint8_t){return 0u;}
void VelCtrl_GetConfigAxis(uint8_t a,VelCtrl_Config_t *c){
    *c={};
    c->kp=velocityPid[a][0];c->ki=velocityPid[a][1];c->kd=velocityPid[a][2];
    const float writtenAcceleration=a==0?commandedAcceleration0:commandedAcceleration;
    c->acceleration=writtenAcceleration>0.f?writtenAcceleration:VEL_CTRL_DEF_ACC_DPS2;
    c->jerk=rateJerks[a];c->shape=rateShapes[a];c->lpf_alpha=.5;c->i_limit=5;
    c->enable_pending=enablePending[a];
}
void VelCtrl_GetDiagnosticsAxis(uint8_t,VelCtrl_Diagnostics_t *d){*d={};}
void VelCtrl_SeedIntegratorAxis(uint8_t,float){}
void PosCtrl_GetPidAxis(uint8_t a,float p[3]){for(int i=0;i<3;++i)p[i]=positionPid[a][i];}
uint8_t PosCtrl_DirectAxis(uint8_t){return 0;}
int PosCtrl_SetDirectPidAxis(uint8_t,float,float,float){return -1;}
void PosCtrl_GetDirectDiagnosticsAxis(uint8_t,PosDirect_State *s){*s={};}
void PosCtrl_ClearDirectFaultAxis(uint8_t){}
int VelCtrl_SetJerkAxis(uint8_t a,float v){if(velocityFor(a).enabled||v<.001f||v>1.e7f)return -1;rateJerks[a]=v;return 0;}
int VelCtrl_SetShapeAxis(uint8_t a,uint8_t v){if(velocityFor(a).enabled||v>1)return -1;rateShapes[a]=v;return 0;}
void VelCtrl_GetStatusAxis(uint8_t a,VelCtrl_Status_t *s){*s=velocityFor(a);}
void PosCtrl_GetStatusAxis(uint8_t a,PosCtrl_Status_t *s){*s=positionFor(a);}
int VelCtrl_SetTargetAxis(uint8_t a,float v){velocityFor(a).target_set=v;return 0;}
int VelCtrl_SetShapedTargetAxis(uint8_t a,float v){return VelCtrl_SetTargetAxis(a,v);}
int VelCtrl_EnableAxis(uint8_t a,uint8_t e){
    ++enableCalls[a];
    auto &status=velocityFor(a);
    enablePending[a]=e&&deferEnable[a]&&!status.enabled;
    if(!enablePending[a])status.enabled=e;
    if(e)status.watchdog=0;
    return 0;
}
int VelCtrl_SetAccelerationAxis(uint8_t a,float v){if(v<.001f||v>100000)return -1;(a==0?commandedAcceleration0:commandedAcceleration)=v;return 0;}
void PosCtrl_SetTargetPosAxis(uint8_t a,float v){positionFor(a).target=v;}
int PosCtrl_SetVMaxAxis(uint8_t a,float v){if(v<.001f||v>2000)return -1;positionFor(a).vmax=v;return 0;}
int PosCtrl_SetAccAxis(uint8_t a,float v){if(v<.001f||v>100000)return -1;positionFor(a).acc=v;return 0;}
int PosCtrl_SetDecAxis(uint8_t a,float v){if(v<.001f||v>100000)return -1;positionFor(a).dec=v;return 0;}
int PosCtrl_SetJerkAxis(uint8_t a,float v){if(v<.001f||v>10000000)return -1;positionFor(a).jerk=v;return 0;}
int PosCtrl_SetPidPAxis(uint8_t a,float p,float i,float d){positionPid[a][0]=p;positionPid[a][1]=i;positionPid[a][2]=d;return 0;}
int VelCtrl_SetPidAxis(uint8_t a,float p,float i,float d){velocityPid[a][0]=p;velocityPid[a][1]=i;velocityPid[a][2]=d;return 0;}
static float stabVelocityPid[3][3]={};
static uint8_t stabVelocityPidCustom[3]={};
int VelCtrl_SetStabilizationPidAxis(uint8_t a,float p,float i,float d){stabVelocityPid[a][0]=p;stabVelocityPid[a][1]=i;stabVelocityPid[a][2]=d;stabVelocityPidCustom[a]=1;return 0;}
void VelCtrl_GetStabilizationPidAxis(uint8_t a,float *p,float *i,float *d,uint8_t *c){
    const uint8_t custom=stabVelocityPidCustom[a];
    if(p)*p=custom?stabVelocityPid[a][0]:velocityPid[a][0];
    if(i)*i=custom?stabVelocityPid[a][1]:velocityPid[a][1];
    if(d)*d=custom?stabVelocityPid[a][2]:velocityPid[a][2];
    if(c)*c=custom;
}
int VelCtrl_StartDirectionProbeAxis(uint8_t,uint16_t){return 0;}
void VelCtrl_AbortDirectionProbeAxis(uint8_t){}
void VelCtrl_GetDirectionProbeAxis(uint8_t,VelCtrl_DirProbe_t *out){if(out)std::memset(out,0,sizeof(*out));}
void VelCtrl_ClearDirectionProbeCompletedAxis(uint8_t){}
void VelCtrl_GetStatus(VelCtrl_Status_t *s){VelCtrl_GetStatusAxis(2,s);}
void PosCtrl_GetStatus(PosCtrl_Status_t *s){PosCtrl_GetStatusAxis(2,s);}
int VelCtrl_SetTarget(float v){return VelCtrl_SetTargetAxis(2,v);}
int VelCtrl_Enable(uint8_t e){return VelCtrl_EnableAxis(2,e);}
int VelCtrl_SetAcceleration(float v){return VelCtrl_SetAccelerationAxis(2,v);}
void PosCtrl_SetTargetPos(float v){PosCtrl_SetTargetPosAxis(2,v);}
int PosCtrl_SetVMax(float v){return PosCtrl_SetVMaxAxis(2,v);}
int PosCtrl_SetAcc(float v){return PosCtrl_SetAccAxis(2,v);}
int PosCtrl_SetDec(float v){return PosCtrl_SetDecAxis(2,v);}
int PosCtrl_SetJerk(float v){return PosCtrl_SetJerkAxis(2,v);}
int PosCtrl_SetPidP(float p,float i,float d){return PosCtrl_SetPidPAxis(2,p,i,d);}
int VelCtrl_SetPid(float p,float i,float d){return VelCtrl_SetPidAxis(2,p,i,d);}
}
class FirmwareTests:public QObject {
    Q_OBJECT
private slots:
    void displayFrameRoundtripAndChecksums();
    void displayAverageIsWrapSafeAndOutputOnly();
    void controlBoardStatusStreamsAt100HzAnd1HzWithZeroWrapAndLimits();
    void hardwareResetButtonDebouncesAndRecoversStabilization();
    void c5GyroFilterConfiguresAndPersistsInFlash();
    void init(){PIDFlashMock_Reset();rx.clear();tx.clear();insStatusTx.clear();netStatusTx.clear();velocity={};position={};velocity0={};position0={};std::memset(velocityPid,0,sizeof(velocityPid));std::memset(positionPid,0,sizeof(positionPid));std::memset(encoders,0,sizeof(encoders));for(auto &e:encoders){e.online=1;e.status=0xb;}tick=0;commandedAcceleration=commandedAcceleration0=0;fpgaReady=true;fpgaFault=uartBusy=false;uartStartFailures=0;digitalSnapshot={};enablePending.fill(false);deferEnable.fill(false);fpgaZeroCalls.fill(0);velocityRebaseCalls.fill(0);positionRebaseCalls.fill(0);stopFaultCalls.fill(0);daDirection=defaultDaDirection;measurementDirection=defaultMeasurementDirection;directionSafeDac.fill(0);directionDacWrites.fill(0);Binary_Init();}
    void pidStorageOnlineSaveAndBootLoad();
    void directionFlashSaveAndBootLoad();
    void mechanicalZeroAndAngleLimitsFlashRestore_data();
    void mechanicalZeroAndAngleLimitsFlashRestore();
#if FPGA_IO_CH0_BISS18_NORMALIZE || FPGA_IO_CH2_BISS18_NORMALIZE
    void biss18KeepsFlashZeroInNativeCounts_data();
    void biss18KeepsFlashZeroInNativeCounts();
    void biss18RejectsIncompatibleFlashZero_data();
    void biss18RejectsIncompatibleFlashZero();
#endif
    void savedLimitsProtectTheirCoordinateBasis();
    void missingDisabledLimitRecordBlocksMismatchedZero();
    void failedZeroRestoreRequiresReferencingAgain();
    void pidStorageGuardsAndFailedSave();
    void pidStorageMaintenanceDoesNotReplayCommands();
    void pidStorageWireValidation();
    void manualCaptureWrapExportAndGuards();
    void inertialCaptureKeepsFrameIdentity();
    void holdCaptureWaitsForArrival_data();
    void holdCaptureWaitsForArrival();
    void diagnosticsWireValidation();
    void hostToFirmwareControl();
    void corruptAndFragmentedControl();
    void rejectsUnimplementedAxis();
    void disabledMovementRejected();
    void enableDoesNotMoveToOldTarget();
    void stopPreemptsQueuedMotion();
    void motionAndPidExtensions();
    void fixedPidDecodedFromWire();
    void mechanicalZeroWireValidation();
    void mechanicalZeroRebasesOnlySelectedAxis();
    void mechanicalZeroRejectsUnsafeState();
    void angleLimitSettingsUseAtomicAxisState();
    void angleLimitRejectsShortestPathAcrossForbiddenArc();
    void angleLimitStopsOnlyTheAffectedAxisAndAllowsInwardRecovery();
    void angleLimitInvalidatesLostEncoderContinuity();
    void angleLimitInwardRecoveryBoundsOutwardDrift();
    void overshootTracksRawPeakUntilContinuousSettling();
    void overshootUsesCommandDirection_data();
    void overshootUsesCommandDirection();
    void overshootInterruptsOnGapAndRebasesWithCoordinate();
    void directionChangesRequireMatchedPairBeforeRearm();
    void directionConfigurationPreservesLimitsOnRefusal();
    void protectionSpeedTripLatchesThroughConfiguration();
    void stopCancelsQueuedProtectionWritesButPreservesQueries();
    void protectionPositionUsesPlannedReferenceOnly();
    void protectionZeroPositionThresholdDoesNotTripOnSameCount();
    void protectionAccelerationUsesRollingEncoderWindows();
    void protectionSettingsFlashRestore_data();
    void protectionSettingsFlashRestore();
    void digitalStatusReadbackIsPassiveAndCoalesced();
    void deviceFeedbackDecodedByHost();
    void deviceDebugDecodedByHost();
    void oneSecondAverage();
    void actualPlanningParametersAreReported();
    void initializationFailureRejectsEnableAndMotion();
    void fpgaFaultRejectsEnableAndReportsAlarm();
    void oneShotControlPersistsWithoutSerialFrames();
    void accelerationDoesNotReportSteady();
    void modeChangeRequiresStoppedAxis();
    void enabledPositionWithResidualCanRealign_data();
    void enabledPositionWithResidualCanRealign();
    void stationaryPositionCanSelectZeroSpeed_data();
    void stationaryPositionCanSelectZeroSpeed();
    void rollHoldRequiresQualifiedNavigation_data();
    void rollHoldRequiresQualifiedNavigation();
    void rollHoldRejectsMovingAxis();
    void rollHoldCH2ReturnsBeyondFiveDegrees();
    void rollHoldCH0ReturnsFromManualPosition_data();
    void rollHoldCH0ReturnsFromManualPosition();
    void rollHoldCH0KeepsDirectionAcrossAttitudeWrap_data();
    void rollHoldCH0KeepsDirectionAcrossAttitudeWrap();
    void rollHoldCH0ChoosesPermittedReturnPath_data();
    void rollHoldCH0ChoosesPermittedReturnPath();
    void rollHoldCH0StopsOnlyAtConfiguredTravelLimit();
    void attitudeHoldStartsAndRunsBeyondFiveDegrees();
    void ordinaryCH0MovesWithNavigationUnavailable();
    void rollHoldWaitsForDriveEnable();
    void rollHoldStopCancelsPendingEnable_data();
    void rollHoldStopCancelsPendingEnable();
    void rollHoldDisarmsOnInvalidNavigation_data();
    void rollHoldDisarmsOnInvalidNavigation();
    void rollHoldControlsDirectionAndRate_data();
    void rollHoldControlsDirectionAndRate();
    void rollHoldStopsOnStaleInputWithoutRestart();
    void rollHoldStopPreemptsQueuedStarts();
    void rollHoldIgnoresRequestsForOtherAxis();
    void rollHoldCH0BenchKeepsCH2Disabled();
    void attitudeHoldBothAxesUseIndependentInputs_data();
    void attitudeHoldBothAxesUseIndependentInputs();
    void attitudeHoldKeepsIndependentRateLimits();
    void attitudeHoldRejectsInvalidRate();
    void attitudeHoldKeepsIndependentGains();
    void attitudeHoldAppliesAndReportsExtendedLimits();
    void attitudeHoldAppliesWideLimitsAndReportsInertialAttitude();
    void attitudeHoldRejectsInvalidGain_data();
    void attitudeHoldRejectsInvalidGain();
    void attitudeHoldStopPreemptsOnlySameAxis();
    void rawPositionScaleAndHostParsing();
    void simultaneousAxisControlAndEnable();
    void simultaneousAxisPositionTargets();
    void axisParametersAndPidRemainIndependent();
    void stopPreservesOtherAxisQueuedMotion();
    void rejectedFrameChangesNeitherAxis();
    void axisDebugReportsOwnParametersAndErrors();
    void axisDebugWirePreservesLegacyPayload();
    void stopCancelsOnlyItsOwnQueuedParameters();
};
void FirmwareTests::digitalStatusReadbackIsPassiveAndCoalesced(){
    const auto query=tt::buildDigitalStatusQuery();
    const auto priorEnableCalls=enableCalls;
    digitalSnapshot={0x2bu,0x14u,0x32u,1u};
    velocity0.enabled=velocity.enabled=1u;
    velocity0.target_set=.2f;
    velocity.target_set=-.3f;
    uartBusy=true;
    overshootTick(query+query);
    QVERIFY(tx.isEmpty());
    uartBusy=false;
    for(int i=0;i<25;++i)overshootTick();
    tt::Parser parser;
    QVector<tt::DigitalIoStatus> replies;
    const auto collect=[&]{
        for(const auto &packet:parser.feed(tx)){
            if(packet.kind==tt::Packet::DigitalStatus)replies.append(packet.digitalStatus);
        }
        tx.clear();
    };
    collect();
    QCOMPARE(replies.size(),1);
    const auto first=replies.front();
    QVERIFY(first.tick>1u&&first.tick<=tick);
    QCOMPARE(first.dinFiltered,quint8(0x2b));
    QCOMPARE(first.dinActive,quint8(0x14));
    QCOMPARE(first.doutApplied,quint8(0x32));
    QVERIFY(first.valid);

    digitalSnapshot={};
    overshootTick(query);
    while(tick+1u<first.tick+100u)overshootTick();
    collect();
    QCOMPARE(replies.size(),1);
    for(int i=0;i<15;++i)overshootTick();
    collect();
    QCOMPARE(replies.size(),2);
    QVERIFY(replies.back().tick>=first.tick+100u);
    QVERIFY(!replies.back().valid);

    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(velocity0.target_set,.2f);
    QCOMPARE(velocity.target_set,-.3f);
    QVERIFY(enableCalls==priorEnableCalls);
}

void FirmwareTests::manualCaptureWrapExportAndGuards(){
    QString error;deliverAxes(tt::buildFinePid(1,false,.001,.02,0,&error));deliverAxes(tt::buildMotionParameter(1,6,10,&error));
    deliverAxes(tt::buildCaptureCommand(1,0,0,0,0));
    // Both PID and motion parameter changes are refused while capturing this axis.
    deliverAxes(tt::buildFinePid(1,false,.1,.02,0,&error));QVERIFY(qAbs(velocityPid[0][0]-.001f)<1.e-8f);
    deliverAxes(tt::buildMotionParameter(1,6,100,&error));QCOMPARE(rateJerks[0],10.f);
    for(tick=1;tick<=2500;++tick){for(auto &e:encoders)++e.sample_seq;encoders[0].position=tick;Binary_AfterControlAxes();}
    tt::Parser p;tt::ActualParameters params;for(const auto &f:p.feed(tx))if(f.kind==tt::Packet::Actual&&f.actual.axis==0)params=f.actual;
    QVERIFY(params.captureId!=0);deliverAxes(tt::buildCaptureCommand(1,1,params.captureId));
    velocity0.enabled=1;tx.clear();deliverAxes(tt::buildCaptureCommand(1,2,params.captureId));
    for(int n=0;n<20;++n){++tick;Binary_AfterControlAxes();}
    p.reset(tt::Profile::Document);for(const auto &f:p.feed(tx)){QVERIFY(f.kind!=tt::Packet::Capture);if(f.kind==tt::Packet::Actual&&f.actual.axis==0)QCOMPARE(f.actual.lastError,quint8(11));}
    velocity0.enabled=0;velocity.enabled=1;tx.clear();deliverAxes(tt::buildCaptureCommand(1,2,params.captureId));
    for(int n=0;n<20;++n){++tick;Binary_AfterControlAxes();}p.reset(tt::Profile::Document);for(const auto &f:p.feed(tx))QVERIFY(f.kind!=tt::Packet::Capture);
    velocity.enabled=0;
    for(int index=0;index<2048;index+=4){
        tx.clear();deliverAxes(tt::buildCaptureCommand(1,2,params.captureId,quint16(index)));
        for(int n=0;n<12;++n){++tick;Binary_AfterControlAxes();}
        p.reset(tt::Profile::Document);bool found=false;
        for(const auto &f:p.feed(tx))if(f.kind==tt::Packet::Capture){found=true;const auto &c=f.capture;QCOMPARE(c.first,quint16(index));QCOMPARE(c.total,quint16(2048));QCOMPARE(c.trigger,quint16(65535));QCOMPARE(c.oldestTick,quint32(453));
            for(int n=0;n<c.samples.size();++n){QCOMPARE(c.samples[n].tick,quint32(453+index+n));QCOMPARE(c.samples[n].rawPosition,c.samples[n].tick);}
            if(index==0){QVERIFY(c.hasParameters);QVERIFY(qAbs(c.parameters[0]-.001)<1.e-8);}}
        QVERIFY(found);
    }
    tx.clear();deliverAxes(tt::buildCaptureCommand(1,2,params.captureId+1));for(int n=0;n<20;++n){++tick;Binary_AfterControlAxes();}
    p.reset(tt::Profile::Document);for(const auto &f:p.feed(tx))QVERIFY(f.kind!=tt::Packet::Capture);
}
void FirmwareTests::inertialCaptureKeepsFrameIdentity(){
    deliverAxes(tt::buildCaptureCommand(3,0,0,0,tt::CaptureIns));
    constexpr float gyro[3]={1.5f,-2.f,3.f};
    overshootTick();
    // Observe one INS frame on two controller ticks, then wrap the sequence.
    Binary_UpdateInsFrame(.125f,-.25f,gyro,4,255,tick+1);
    overshootTick();
    overshootTick();
    Binary_UpdateInsFrame(.0625f,-.125f,gyro,4,0,tick+1);
    overshootTick();
    deliverAxes(tt::buildCaptureCommand(3,1,1));
    tx.clear();
    deliverAxes(tt::buildCaptureCommand(3,2,1));
    for(int n=0;n<20;++n)overshootTick();

    tt::Parser parser;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind!=tt::Packet::Capture)continue;
        const auto &chunk=packet.capture;
        QVERIFY(chunk.ins);
        QCOMPARE(chunk.axis,quint8(2));
        QCOMPARE(chunk.samples.size(),4);
        QVERIFY(!(chunk.samples[0].flags&8u));
        QCOMPARE(chunk.samples[1].flags>>8,255);
        QCOMPARE(chunk.samples[2].flags>>8,255);
        QCOMPARE(chunk.samples[3].flags>>8,0);
        QVERIFY(chunk.samples[3].flags&8u);
        QCOMPARE(chunk.samples[1].value[0],.125);
        QCOMPARE(chunk.samples[1].value[1],-.25);
        QCOMPARE(chunk.samples[1].value[2],1.5);
        QCOMPARE(chunk.samples[1].value[3],-2.);
        QCOMPARE(chunk.samples[1].value[4],3.);
        QCOMPARE(chunk.samples[2].value[9],1.);
        QCOMPARE(chunk.samples[3].value[9],0.);
        return;
    }
    QFAIL("Missing inertial capture reply");
}
void FirmwareTests::holdCaptureWaitsForArrival_data(){
    QTest::addColumn<quint32>("triggerPosition");
    QTest::addColumn<bool>("arrivedAtTrigger");
    constexpr quint32 nativeCount=POS_CTRL_ENC_MODULO>>FPGA_IO_BISS_POSITION_BITS;
    QTest::newRow("positive-angle")<<quint32(2*nativeCount)<<true;
    QTest::newRow("negative-angle-wrap")<<quint32(POS_CTRL_ENC_MODULO-2*nativeCount)<<true;
    QTest::newRow("dropout-within-threshold")<<nativeCount<<false;
}
void FirmwareTests::holdCaptureWaitsForArrival(){
    QFETCH(quint32,triggerPosition);
    QFETCH(bool,arrivedAtTrigger);
    constexpr quint32 nativeCount=POS_CTRL_ENC_MODULO>>FPGA_IO_BISS_POSITION_BITS;
    auto advance=[](int count){
        while(count-- > 0){
            ++tick;
            for(auto &e:encoders)++e.sample_seq;
            Binary_AfterControlAxes();
        }
    };
    auto actual=[](){
        tt::Parser parser;
        tt::ActualParameters result{};
        for(const auto &frame:parser.feed(tx)){
            if(frame.kind==tt::Packet::Actual&&frame.actual.axis==0)result=frame.actual;
        }
        tx.clear();
        return result;
    };
    QVERIFY(tt::buildCaptureCommand(3,0,0,0,tt::CaptureCh0Hold).isEmpty());
    velocity0.enabled=1;
    deliverAxes(tt::buildCaptureCommand(1,0,0,0,tt::CaptureCh0Hold));
    std::array<tt::AxisCommand,3> commands{};
    commands[0]={0x61,0,1};
    deliverAxes(tt::buildControl(commands,fixedContract(),nullptr));
    position0.active=1;
    position0.profile_busy=1;
    position0.in_position=1;
    encoders[0].position=2*nativeCount;
    advance(10050);
    QCOMPARE(actual().captureState,quint8(1));

    position0.profile_busy=0;
    advance(6000);
    position0.in_position=0;
    advance(1);
    position0.in_position=1;
    advance(9999);
    QCOMPARE(actual().captureState,quint8(1));
    // A one-code residual is still inside the position arrival window.
    encoders[0].position=nativeCount;
    deliverAxes(tt::buildParameterQuery(1));
    advance(100);
    QCOMPARE(actual().captureState,quint8(1));

    encoders[0].position=triggerPosition;
    position0.in_position=arrivedAtTrigger;
    const quint32 triggerTick=tick+1;
    advance(1);
    advance(1024);
    const auto frozen=actual();
    QCOMPARE(frozen.captureState,quint8(3));
    QCOMPARE(frozen.captureCount,quint16(TT_CAPTURE_CAPACITY));
    QVERIFY(frozen.captureId!=0);
    QCOMPARE(velocity0.enabled,uint8_t(1));

    velocity0.enabled=0;
    deliverAxes(tt::buildCaptureCommand(1,2,frozen.captureId,1020));
    advance(20);
    tt::Parser parser;
    bool found=false;
    for(const auto &frame:parser.feed(tx)){
        if(frame.kind!=tt::Packet::Capture)continue;
        found=true;
        const auto &chunk=frame.capture;
        QCOMPARE(chunk.trigger,quint16(1023));
        QCOMPARE(chunk.oldestTick,triggerTick-1023);
        QCOMPARE(chunk.samples.size(),4);
        QCOMPARE(chunk.samples.back().tick,triggerTick);
        QCOMPARE(chunk.samples.back().rawPosition,triggerPosition);
    }
    QVERIFY(found);
}
void FirmwareTests::diagnosticsWireValidation(){
    TT_Parameters params={};params.axis=0;params.value[0]=.001f;params.capture_axis=0;uint8_t out[TT_PARAM_SIZE];TT_EncodeParameters(out,&params);
    const QByteArray frame(reinterpret_cast<char *>(out),sizeof(out));
    for(int split=0;split<=frame.size();++split){tt::Parser p;auto r=p.feed(frame.left(split));r+=p.feed(frame.mid(split));QCOMPARE(r.size(),1);QCOMPARE(r[0].kind,tt::Packet::Actual);QVERIFY(qAbs(r[0].actual.value[0]-.001)<1.e-8);}
    TT_CaptureSample samples[4]={};for(int i=0;i<4;++i){samples[i].tick=0xfffffffeu+quint32(i);samples[i].value[1]=float(-i);}
    uint8_t data[TT_CAPTURE_MAX_FRAME];const unsigned len=TT_EncodeCapture(data,&params,7,0,4,1,samples,4,TT_CAPTURE_AXIS_SUBTYPE);QCOMPARE(len,unsigned(297));
    const QByteArray good(reinterpret_cast<char *>(data),int(len));tt::Parser p;QVERIFY(p.feed(good.left(87)).isEmpty());auto r=p.feed(good.mid(87));QCOMPARE(r.size(),1);QCOMPARE(r[0].capture.samples[3].tick,quint32(1));QCOMPARE(r[0].capture.samples[2].value[1],-2.0);
    // CRC failure and a checked but inconsistent sample count must resynchronize.
    QByteArray bad=good;bad[20]=char(quint8(bad[20])^1);QByteArray malformed=good;malformed[14]=5;malformed[296]=char(tt::sum(malformed,2,296));
    p.reset(tt::Profile::Document);r=p.feed(bad+malformed+good);QCOMPARE(r.size(),1);QVERIFY(p.stats().badChecksums>0);
    TT_Parser device;TT_ParserInit(&device);TT_Event e;int count=0;auto cmd=tt::buildCaptureCommand(3,2,0x12345678,1020,0);
    for(char b:cmd)count+=TT_Feed(&device,uint8_t(b),&e);QCOMPARE(count,1);QCOMPARE(e.capture_id,uint32_t(0x12345678));QCOMPARE(e.capture_index,uint16_t(1020));QCOMPARE(e.axis,uint8_t(3));
    QVERIFY(tt::buildMotionParameter(1,7,.5,nullptr).isEmpty());QVERIFY(!tt::buildMotionParameter(1,7,0,nullptr).isEmpty());QVERIFY(tt::buildCaptureCommand(2,0).isEmpty());
}
void FirmwareTests::hostToFirmwareControl(){
    QString error;
    std::array<tt::AxisCommand,3> a{};
    a[0]={0x61,90,2}; a[2]={0x69,-10,20};
    const auto b=QByteArray::fromHex("a5a56140548900400d0300"
                                    "000000000000000000"
                                    "69c0bdf0ff80841e0000000f");
    QCOMPARE(tt::buildControl(a,fixedContract(),&error),b);
    TT_Parser parser;TT_ParserInit(&parser);TT_Event event;int n=0;
    for(char c:b)n+=TT_Feed(&parser,quint8(c),&event);
    QCOMPARE(n,1);QCOMPARE(event.command[0].p1,90.f);QCOMPARE(event.command[0].p2,2.f);
    QCOMPARE(event.command[2].p1,-10.f);QCOMPARE(event.command[2].p2,20.f);
    uint8_t mode=0;velocity0.enabled=velocity.enabled=1;
    // The older byte order has the same checksum. This fixture decodes to
    // out-of-range commands and must not be retried as a second wire format.
    const auto old=QByteArray::fromHex("a5a5610089544000030d40"
                                      "000000000000000000"
                                      "69fff0bdc0001e848000000f");
    deliver(old,&mode);
    QCOMPARE(position0.target,0.f);QCOMPARE(velocity.target_set,0.f);QCOMPARE(mode,uint8_t(0));
    deliver(b,&mode);
    QCOMPARE(position0.target,90.f);QCOMPARE(position0.vmax,2.f);
    QCOMPARE(mode,uint8_t(1));QCOMPARE(velocity.target_set,-10.f);QCOMPARE(commandedAcceleration,20.f);
}
void FirmwareTests::fpgaFaultRejectsEnableAndReportsAlarm(){
    fpgaFault=true;
    std::array<tt::AxisCommand,3> axes{};
    axes[0].opcode=axes[2].opcode=0x64;
    deliverAxes(tt::buildControl(axes,fixedContract(),nullptr));
    QCOMPARE(velocity0.enabled,uint8_t(0));
    QCOMPARE(velocity.enabled,uint8_t(0));
    for(tick=1;tick<=25;++tick)Binary_AfterControlAxes();
    tt::Parser parser;
    int alarms=0,details=0;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind==tt::Packet::Feedback){
            QVERIFY(packet.telemetry.status[0]&128);
            QVERIFY(packet.telemetry.status[2]&128);
            ++alarms;
        }else if(packet.kind==tt::Packet::Actual){
            QCOMPARE(packet.actual.lastError,quint8(8));
            ++details;
        }
    }
    QVERIFY(alarms>0);
    QVERIFY(details>=2);
}
void FirmwareTests::oneShotControlPersistsWithoutSerialFrames(){
    constexpr quint32 start=0xffffff00u;
    tick=start;
    std::array<tt::AxisCommand,3> axes{};
    axes[0].opcode=axes[2].opcode=0x64;
    deliverAxes(tt::buildControl(axes,fixedContract(),nullptr));
    axes[0]={0x61,30,1};
    axes[2]={0x69,-1,10};
    deliverAxes(tt::buildControl(axes,fixedContract(),nullptr));

    // Continue processing control with fresh encoder samples and no incoming frames.
    for(quint32 elapsed=1;elapsed<=1500;++elapsed){
        tick=start+elapsed;
        for(auto &encoder:encoders)++encoder.sample_seq;
        Binary_BeforeControlAxes();
        Binary_AfterControlAxes();
    }
    QCOMPARE(velocity.enabled,uint8_t(1));
    QCOMPARE(velocity.target_set,-1.0f);
    QCOMPARE(velocity0.enabled,uint8_t(1));
    QCOMPARE(position0.target,30.0f);

    // A control frame with zero opcodes and parameters remains a no-op.
    const auto emptyControl=tt::buildControl({},fixedContract(),nullptr);
    QCOMPARE(emptyControl.size(),32);
    deliverAxes(emptyControl);
    QCOMPARE(velocity.enabled,uint8_t(1));
    QCOMPARE(velocity.target_set,-1.0f);
    QCOMPARE(position0.target,30.0f);

    axes[0]={};
    axes[2]={0x62,0,0};
    deliverAxes(tt::buildControl(axes,fixedContract(),nullptr));
    QCOMPARE(velocity.enabled,uint8_t(0));
    QCOMPARE(velocity.target_set,0.0f);
    QCOMPARE(velocity0.enabled,uint8_t(1));
}
void FirmwareTests::corruptAndFragmentedControl(){QString error;std::array<tt::AxisCommand,3>a;a[2].opcode=0x61;a[2].p1=90;a[2].p2=2;
    auto good=tt::buildControl(a,fixedContract(),&error);auto bad=good;bad[8]=char(quint8(bad.at(8))^1);TT_Parser p;TT_ParserInit(&p);TT_Event e;int n=0;
    for(char c:QByteArray("garbage")+bad+good+good)n+=TT_Feed(&p,quint8(c),&e);QCOMPARE(n,2);QVERIFY(p.bad_checksum>0);QCOMPARE(e.command[2].p1,90.f);
}
void FirmwareTests::rejectsUnimplementedAxis(){QString error;std::array<tt::AxisCommand,3>a;a[1].opcode=0x61;a[1].p1=90;a[1].p2=2;a[2]=a[1];velocity.enabled=1;uint8_t mode=1;
    deliver(tt::buildControl(a,fixedContract(),&error),&mode);QCOMPARE(position.target,0.f);QCOMPARE(mode,uint8_t(1));}
void FirmwareTests::disabledMovementRejected(){QString error;std::array<tt::AxisCommand,3>a;a[2].opcode=0x69;a[2].p1=10;a[2].p2=20;uint8_t mode=1;deliver(tt::buildControl(a,fixedContract(),&error),&mode);QCOMPARE(velocity.target_set,0.f);QCOMPARE(velocity.enabled,uint8_t(0));}
void FirmwareTests::enableDoesNotMoveToOldTarget(){QString error;encoders[2].position=8388608;position.target=180;std::array<tt::AxisCommand,3>a;a[2].opcode=0x64;uint8_t mode=0;
    deliver(tt::buildControl(a,fixedContract(),&error),&mode);QCOMPARE(position.target,90.f);QCOMPARE(velocity.target_set,0.f);QCOMPARE(velocity.enabled,uint8_t(1));}
void FirmwareTests::stopPreemptsQueuedMotion(){QString error;std::array<tt::AxisCommand,3>a;a[2].opcode=0x69;a[2].p1=10;a[2].p2=20;rx=tt::buildControl(a,fixedContract(),&error);Binary_Task();
    a[2].opcode=0x62;rx=tt::buildControl(a,fixedContract(),&error);Binary_Task();uint8_t mode=1;velocity.enabled=1;Binary_BeforeControl(&mode);QCOMPARE(velocity.enabled,uint8_t(0));QCOMPARE(velocity.target_set,0.f);}
void FirmwareTests::motionAndPidExtensions(){QString error;uint8_t mode=0;deliver(tt::buildMotionParameter(3,2,12.5,&error),&mode);QCOMPARE(position.acc,12.5f);
    TT_Parser p;TT_ParserInit(&p);TT_Event e;int n=0;const auto b=tt::buildFinePid(3,false,.001,.02,0,&error);for(char c:b)n+=TT_Feed(&p,quint8(c),&e);QCOMPARE(n,1);QVERIFY(qAbs(e.pid[0]-.001f)<1e-8f);
    QVERIFY(tt::buildPid(3,false,.001,.02,0,&error).isEmpty()); // 禁止定点PID静默把Kp变成0
}
void FirmwareTests::fixedPidDecodedFromWire(){
    const auto b=QByteArray::fromHex("a5a5c60118000302d20400002e16000006120f0000000025");
    TT_Parser parser;TT_ParserInit(&parser);TT_Event event;int n=0;
    for(char c:b)n+=TT_Feed(&parser,quint8(c),&event);
    QCOMPARE(n,1);QCOMPARE(event.kind,uint8_t(0xc6));
    QCOMPARE(event.axis,uint8_t(3));QCOMPARE(event.selector,uint8_t(2));
    QCOMPARE(event.pid[0],12.34f);QCOMPARE(event.pid[1],56.78f);QCOMPARE(event.pid[2],9876.54f);
    deliverAxes(b);
    QCOMPARE(velocityPid[2][0],12.34f);QCOMPARE(velocityPid[2][1],56.78f);QCOMPARE(velocityPid[2][2],9876.54f);
}
void FirmwareTests::mechanicalZeroWireValidation(){
    auto valid=zeroRequest();
    auto badChecksum=valid;
    badChecksum[15]=0;
    auto ordinary=valid;
    ordinary[13]=0;
    ordinary[15]=char(0x27);
    auto badTail=valid;
    badTail[16]=1;
    auto badVersion=valid;
    badVersion[3]=2;
    badVersion[15]=char(0x29);
    auto badLength=valid;
    badLength[4]=19;
    badLength[15]=char(0x27);
    TT_Parser parser;
    TT_ParserInit(&parser);
    TT_Event event{};
    int accepted=0;
    const auto input=badChecksum+ordinary+badTail+badVersion+badLength+valid;
    for(char b:input)accepted+=TT_Feed(&parser,quint8(b),&event);
    QCOMPARE(accepted,1);
    QVERIFY(parser.bad_checksum>0);
    QCOMPARE(event.kind,quint8(0xc7));
    QCOMPARE(event.axis,quint8(3));
    QCOMPARE(event.zero_request_id,quint16(0x1234));

    const TT_ZeroReply reply{0x1234,3,TT_ZERO_OK};
    uint8_t frame[TT_ZERO_REPLY_SIZE];
    TT_EncodeZeroReply(frame,&reply);
    QCOMPARE(QByteArray(reinterpret_cast<const char *>(frame),TT_ZERO_REPLY_SIZE),zeroReply(3,TT_ZERO_OK));
}

void FirmwareTests::mechanicalZeroRebasesOnlySelectedAxis(){
    encoders[0].position=8388608;
    encoders[2].position=12345678;
    velocity0.enabled=1;
    velocity0.target_set=3.f;
    position.target=45.f;
    velocityPid[2][0]=.31f;
    deliverAxes(tt::buildDebugSwitch(true,10));
    uartBusy=true; // Leave a pre-zero D7 frame in the firmware display queue.
    for(tick=1;tick<=10;++tick){
        for(auto &encoder:encoders)++encoder.sample_seq;
        Binary_AfterControlAxes();
    }

    std::array<tt::AxisCommand,3> queued{};
    queued[0]={0x69,5,10};
    queued[2].opcode=0x64;
    rx=zeroRequest()+tt::buildControl(queued,fixedContract(),nullptr);
    Binary_Task();
    Binary_BeforeControlAxes();
    Binary_BeforeControlAxes();
    QCOMPARE(fpgaZeroCalls[2],1u);
    QCOMPARE(velocityRebaseCalls[2],1u);
    QCOMPARE(positionRebaseCalls[2],1u);
    QCOMPARE(fpgaZeroCalls[0]+velocityRebaseCalls[0]+positionRebaseCalls[0],0u);
    QCOMPARE(position.target,0.f);
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity0.target_set,5.f);
    QCOMPARE(encoders[0].position,8388608u);
    QCOMPARE(velocityPid[2][0],.31f);

    uartBusy=false;
    uartStartFailures=1;
    ++encoders[2].sample_seq;
    Binary_AfterControlAxes();
    QVERIFY(tx.isEmpty());
    Binary_AfterControlAxes();
    QCOMPARE(tx,zeroReply(3,TT_ZERO_OK));
    QCOMPARE(fpgaZeroCalls[2],1u);
    tx.clear();
    for(tick=12;tick<=35;++tick){
        for(auto &encoder:encoders)++encoder.sample_seq;
        Binary_AfterControlAxes();
    }
    tt::Parser parser;
    bool baseReported=false,displayReported=false;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind==tt::Packet::Feedback){
            QCOMPARE(packet.telemetry.position[2],0.0);
            QCOMPARE(packet.telemetry.velocity[2],0.0);
            baseReported=true;
        }
        if(packet.kind==tt::Packet::Display){
            QCOMPARE(packet.display.position[2],0.0);
            displayReported=true;
        }
    }
    QVERIFY(baseReported);
    QVERIFY(displayReported);

    std::array<tt::AxisCommand,3> commands{};
    commands[2].opcode=0x64;
    deliverAxes(tt::buildControl(commands,fixedContract(),nullptr));
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(position.target,0.f);
    commands[2]={0x61,10,2};
    deliverAxes(tt::buildControl(commands,fixedContract(),nullptr));
    QCOMPARE(position.target,10.f);
    encoders[2].position=1048576u; // 11.25 degrees in the rebased coordinate.
    commands[2]={0x63,-2,2};
    deliverAxes(tt::buildControl(commands,fixedContract(),nullptr));
    QCOMPARE(position.target,9.25f);
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity0.target_set,5.f);
    QCOMPARE(position0.target,0.f);
    QCOMPARE(encoders[0].position,8388608u);
}

void FirmwareTests::mechanicalZeroRejectsUnsafeState(){
    encoders[2].position=12345678;
    auto check=[&](quint8 expected,quint8 axis=3){
        tx.clear();
        deliverAxes(zeroRequest(axis));
        Binary_AfterControlAxes();
        QCOMPARE(tx,zeroReply(axis,expected));
        QCOMPARE(encoders[2].position,12345678u);
        QCOMPARE(fpgaZeroCalls[2]+velocityRebaseCalls[2]+positionRebaseCalls[2],0u);
    };
    check(TT_ZERO_INVALID_AXIS,2);
    velocity.enabled=1;
    check(TT_ZERO_NOT_STOPPED);
    QCOMPARE(velocity.enabled,quint8(1));
    velocity.enabled=0;
    enablePending[2]=true;
    check(TT_ZERO_NOT_STOPPED);
    enablePending[2]=false;
    velocity.vel_dps=.2f;
    check(TT_ZERO_NOT_STOPPED);
    velocity.vel_dps=0.f;
    velocity.out_v=.01f;
    check(TT_ZERO_NOT_STOPPED);
    velocity.out_v=0.f;
    encoders[2].online=0;
    check(TT_ZERO_INVALID_FEEDBACK);
    encoders[2].online=1;
    fpgaFault=true;
    check(TT_ZERO_INVALID_FEEDBACK);
    fpgaFault=false;
    deliverAxes(tt::buildPidStorage(3,1,123,0));
    check(TT_ZERO_BUSY);
    Binary_Init();
    deliverAxes(tt::buildCaptureCommand(3,0));
    check(TT_ZERO_BUSY);
}

void FirmwareTests::angleLimitSettingsUseAtomicAxisState(){
    constexpr quint8 both=TT_LIMIT_LOWER|TT_LIMIT_UPPER;
    const auto check=[&](const QByteArray &request,const QByteArray &reply){
        tx.clear();
        deliverLimitAxes(request);
        Binary_AfterControlAxes();
        QCOMPARE(tx,reply);
    };
    check(limitRequest(TT_LIMIT_QUERY),limitReply(3,TT_LIMIT_OK,0,0));
    setPosition(2,20);
    check(limitRequest(TT_LIMIT_SET,3,-3000000,1000000),limitReply(3,TT_LIMIT_INVALID_RANGE,0,0));
    check(limitRequest(TT_LIMIT_SET,3,-3000000,4000000),limitReply(3,TT_LIMIT_OK,both,0,-3000000,4000000));
    check(limitRequest(TT_LIMIT_SET,3,100000,9000000),limitReply(3,TT_LIMIT_INVALID_RANGE,both,0,-3000000,4000000));
    velocity.enabled=1;
    check(limitRequest(TT_LIMIT_DISABLE),limitReply(3,TT_LIMIT_NOT_STOPPED,both,0,-3000000,4000000));
    velocity.enabled=0;
    encoders[2].online=0;
    check(limitRequest(TT_LIMIT_DISABLE),limitReply(3,TT_LIMIT_INVALID_FEEDBACK,both,0,-3000000,4000000));
    encoders[2].online=1;
    check(zeroRequest(),zeroReply(3,TT_ZERO_LIMIT_ACTIVE));
    QCOMPARE(fpgaZeroCalls[2],0u);
    check(limitRequest(TT_LIMIT_QUERY,1),limitReply(1,TT_LIMIT_OK,0,0));

    // Legacy C3 updates one bound and leaves the other in force.
    check(QByteArray::fromHex("a5a5c30114000301010000004000001d00000000"),
          limitReply(3,TT_LIMIT_OK,both,0,-3000000,9000000,0));
    check(limitRequest(TT_LIMIT_DISABLE),limitReply(3,TT_LIMIT_OK,0,0));
}

void FirmwareTests::angleLimitRejectsShortestPathAcrossForbiddenArc(){
    setPosition(2,-170);
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-17500000,17500000));
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    const float oldTarget=position.target;
    command[2]={0x61,170,20};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(position.target,oldTarget);
    command[2]={0x63,-20,20};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(position.target,oldTarget);
    command[2]={0x61,-160,20};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(position.target,200.f);

    setPosition(2,0);
    position.active=1;
    position.ref_pos=190;
    command[2]={0x61,170,20};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(position.target,200.f);
    QCOMPARE(stopFaultCalls[2],0u);
}

void FirmwareTests::angleLimitStopsOnlyTheAffectedAxisAndAllowsInwardRecovery(){
    constexpr quint8 both=TT_LIMIT_LOWER|TT_LIMIT_UPPER;
    setPosition(2,174);
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-17500000,17500000));
    velocity0.enabled=1;
    velocity0.target_set=2.f;
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    command[2]={0x69,1,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(velocity.target_set,1.f);

    // Crossing the upper boundary trips before another controller tick,
    // cancels the queued pre-trip enable, and leaves CH0's command intact.
    setPosition(2,176);
    command[2]={0x64,0,0};
    command[0]={0x69,3,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(velocity.target_set,0.f);
    QCOMPARE(stopFaultCalls[2],1u);
    QCOMPARE(stopFaultCalls[0],0u);
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity0.target_set,3.f);
    Binary_AfterControlAxes(); // Drain the correlated settings reply first.
    tx.clear();
    for(tick=1;tick<=4;++tick)Binary_AfterControlAxes();
    QVERIFY(tx.contains(limitReply(3,TT_LIMIT_OK,both,TT_LIMIT_UPPER_ALARM,-17500000,17500000,0)));

    // At +181 degrees the single-turn encoder wraps, but the alarm remains upper.
    setPosition(2,181);
    Binary_BeforeControlAxes();
    QCOMPARE(velocity.enabled,quint8(0));
    command[0]={};
    const auto enable=tt::buildControl(command,fixedContract(),nullptr);
    velocity.vel_dps=.2f; // Axis is still coasting after the drive was disabled.
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));
    velocity.vel_dps=0.f;
    velocity.out_v=.001f;
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));
    velocity.out_v=0.f;
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(1));
    command[2]={0x69,1,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(velocity.target_set,0.f);
    command[2]={0x69,-1,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(velocity.target_set,-1.f);
    setPosition(2,172);
    Binary_BeforeControlAxes();
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(stopFaultCalls[2],1u);
    tx.clear();
    deliverLimitAxes(limitRequest(TT_LIMIT_QUERY));
    Binary_AfterControlAxes();
    QCOMPARE(tx,limitReply(3,TT_LIMIT_OK,both,TT_LIMIT_NO_ALARM,-17500000,17500000));

    // A lower-limit crossing in position mode uses the same stop path.
    command[2]={0x69,0,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    setPosition(2,30);
    Binary_BeforeControlAxes();
    setPosition(2,-120);
    command[2]={0x61,-160,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(position.target,200.f);
    setPosition(2,-176);
    Binary_BeforeControlAxes();
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],2u);
    QCOMPARE(velocity0.enabled,quint8(1));
    tx.clear();
    deliverLimitAxes(limitRequest(TT_LIMIT_QUERY));
    Binary_AfterControlAxes();
    QCOMPARE(tx,limitReply(3,TT_LIMIT_OK,both,TT_LIMIT_LOWER_ALARM,-17500000,17500000));
}

void FirmwareTests::angleLimitInvalidatesLostEncoderContinuity(){
    constexpr quint8 both=TT_LIMIT_LOWER|TT_LIMIT_UPPER;
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-1000000,1000000));
    Binary_AfterControlAxes();
    tx.clear();
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QVERIFY(velocity.enabled);
    velocity0.enabled=1;
    Binary_BeforeControlAxes(); // Stale sequence despite an online encoder.
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],1u);
    QCOMPARE(velocity0.enabled,quint8(1));
    for(int i=0;i<20;++i)Binary_BeforeControlAxes();
    setPosition(2,2);
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(velocity.enabled,quint8(0));
    for(tick=1;tick<=20;++tick)Binary_AfterControlAxes();
    tt::Parser parser;
    bool reported=false;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind==tt::Packet::Actual&&packet.actual.axis==2){
            QCOMPARE(packet.actual.lastError,quint8(20));
            reported=true;
        }
    }
    QVERIFY(reported);

    tx.clear();
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-2000000,2000000));
    Binary_AfterControlAxes();
    QCOMPARE(tx,limitReply(3,TT_LIMIT_INVALID_FEEDBACK,both,0,-1000000,1000000));
    tx.clear();
    deliverLimitAxes(limitRequest(TT_LIMIT_DISABLE));
    Binary_AfterControlAxes();
    QCOMPARE(tx,limitReply(3,TT_LIMIT_OK,0,0));
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-1000000,1000000));
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    QCOMPARE(velocity.enabled,quint8(1));
}

void FirmwareTests::angleLimitInwardRecoveryBoundsOutwardDrift(){
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-1000000,1000000));
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    setPosition(2,11);
    Binary_BeforeControlAxes();
    QCOMPARE(stopFaultCalls[2],1u);

    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    command[2]={0x69,-1,10};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    for(int i=0;i<8;++i){
        ++encoders[2].sample_seq;
        ++encoders[2].position;
        Binary_BeforeControlAxes();
        QCOMPARE(velocity.enabled,quint8(1));
    }
    ++encoders[2].sample_seq;
    ++encoders[2].position;
    Binary_BeforeControlAxes();
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],2u);
}

void FirmwareTests::overshootTracksRawPeakUntilContinuousSettling(){
    velocity.enabled=1;
    encoders[2].position=32505856u; // 348.75 degrees.
    encoders[2].sample_seq=0xfffe;
    overshootTick(overshootCommand(0x61,11.25f,20));
    position.active=1;
    position.profile_busy=1;
    drainOvershootReports();
    const auto start=overshootReport(3,TT_OVERSHOOT_TRACKING,1,1125000,0);
    QVERIFY(tx.contains(start));
    tx.clear();

    encoders[2].position=1048577u; // One raw count beyond 11.25 degrees.
    overshootTick(); // sample sequence wraps 0xffff -> 0.
    encoders[2].position=1048576u;
    overshootTick();
    position.profile_busy=0;
    position.ref_pos=11.25f;
    position.in_position=1;
    for(int i=0;i<400;++i)overshootTick();
    position.in_position=0;
    overshootTick();
    position.in_position=1;
    const auto complete=overshootReport(3,TT_OVERSHOOT_COMPLETE,1,1125000,107);
    for(int i=0;i<999;++i)overshootTick();
    QVERIFY(!tx.contains(complete));
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_TRACKING,1,1125000,107)));
    overshootTick();
    drainOvershootReports();
    QVERIFY(tx.contains(complete));

    tx.clear();
    overshootTick(overshootCommand(0x61,11.25f,20));
    drainOvershootReports();
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_TRACKING,2,1125000,0)));
    encoders[2].position=1048592u; // Same target with no approach direction.
    overshootTick(overshootCommand(0x62));
    drainOvershootReports();
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_INTERRUPTED,2,1125000,0)));
}

void FirmwareTests::overshootUsesCommandDirection_data(){
    QTest::addColumn<quint8>("opcode");
    QTest::addColumn<float>("parameter");
    QTest::addColumn<quint32>("initial");
    QTest::addColumn<quint32>("intermediate");
    QTest::addColumn<quint32>("finalCount");
    QTest::addColumn<quint32>("target");
    QTest::newRow("wrapped-negative")<<quint8(0x61)<<348.75f<<1048576u<<0u<<31457280u<<34875000u;
    QTest::newRow("wrapped-relative")<<quint8(0x63)<<22.5f<<32505856u<<0u<<2097152u<<1125000u;
    QTest::newRow("antipodal-negative-tie")<<quint8(0x61)<<180.f<<0u<<25165824u<<15728640u<<18000000u;
}

void FirmwareTests::overshootUsesCommandDirection(){
    QFETCH(quint8,opcode);
    QFETCH(float,parameter);
    QFETCH(quint32,initial);
    QFETCH(quint32,intermediate);
    QFETCH(quint32,finalCount);
    QFETCH(quint32,target);
    velocity.enabled=1;
    encoders[2].position=initial;
    overshootTick(overshootCommand(opcode,parameter,20));
    position.active=1;
    position.profile_busy=1;
    encoders[2].position=intermediate;
    overshootTick();
    encoders[2].position=finalCount;
    overshootTick(overshootCommand(0x62)); // Last fresh pre-stop sample still counts.
    drainOvershootReports();
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_INTERRUPTED,1,target,112500000)));
}

void FirmwareTests::overshootInterruptsOnGapAndRebasesWithCoordinate(){
    velocity0.enabled=velocity.enabled=1;
    auto command=overshootCommand(0x61,90,20,0);
    overshootTick(command);
    position0.active=1;
    overshootTick(overshootCommand(0x61,11.25f,20));
    position.active=1;
    position.profile_busy=1;
    encoders[2].position=2097152u;
    overshootTick(overshootCommand(0x61,90,20)); // Busy, so this target is rejected.
    overshootTick({},false);
    drainOvershootReports();
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_FEEDBACK_GAP,1,1125000,112500000)));
    QVERIFY(!tx.contains(overshootReport(3,TT_OVERSHOOT_TRACKING,2,9000000,0)));

    overshootTick(overshootCommand(0x62));
    position.profile_busy=0;
    overshootTick(zeroRequest());
    drainOvershootReports();
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_NONE,1,0,0)));
    QVERIFY(!tx.contains(overshootReport(1,TT_OVERSHOOT_NONE,1,0,0)));
    overshootTick(overshootCommand(0x64));
    position.active=0;
    overshootTick(overshootCommand(0x61,10,20));
    overshootTick(overshootCommand(0x62));
    overshootTick(directionRequest(0xc9,3,1));
    drainOvershootReports();
    QVERIFY(tx.contains(overshootReport(3,TT_OVERSHOOT_NONE,2,0,0)));
}

void FirmwareTests::directionChangesRequireMatchedPairBeforeRearm(){
    constexpr quint16 queryId=0x5342;
    const auto check=[&](const QByteArray &request,const QByteArray &expected){
        tx.clear();
        deliverLimitAxes(request);
        Binary_AfterControlAxes();
        QCOMPARE(tx,expected);
    };
    setPosition(2,90);
    setPosition(0,45);
    check(directionQuery(3,queryId),directionReply(3,TT_DIRECTION_OK,0,1,2,false,queryId));
    check(directionQuery(2,queryId),directionReply(2,TT_DIRECTION_INVALID_AXIS,0,0,0,false,queryId));
    check(tt::buildProtectionThreshold(3,true,tt::ProtectionType::Speed,1.),
          protectionReply(3,0,TT_PROTECTION_SPEED_ENABLED,0,0,100));
    tx.clear();
    uartStartFailures=1;
    deliverLimitAxes(directionRequest(0xc9,3,1));
    Binary_AfterControlAxes();
    QVERIFY(tx.isEmpty());
    Binary_AfterControlAxes();
    QCOMPARE(tx,directionReply(3,TT_DIRECTION_OK,0xc9,1,1,true));
    QCOMPARE(encoders[2].position,25165824u);
    QCOMPARE(position.target,270.f);
    QCOMPARE(encoders[0].position,4194304u);
    QCOMPARE(velocityRebaseCalls[2],1u);
    QCOMPARE(positionRebaseCalls[2],1u);
    QCOMPARE(velocityRebaseCalls[0]+positionRebaseCalls[0],0u);

    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    const auto enable=tt::buildControl(command,fixedContract(),nullptr);
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));
    check(directionRequest(0xc8,3,2),directionReply(3,TT_DIRECTION_OK,0xc8,2,1,false));
    QCOMPARE(directionDacWrites[2],1u);
    QCOMPARE(directionSafeDac[2],quint16(0x8000));
    QCOMPARE(directionDacWrites[0],0u);
    QCOMPARE(velocity.enabled,quint8(0));
    check(directionRequest(0xc8,3,2),directionReply(3,TT_DIRECTION_OK,0xc8,2,1,false));
    QCOMPARE(directionDacWrites[2],1u);
    check(tt::buildProtectionQuery(3,queryId),
          protectionReply(3,0,TT_PROTECTION_SPEED_ENABLED,0,0,100,0,queryId));
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(velocity0.enabled,quint8(0));
}

void FirmwareTests::directionConfigurationPreservesLimitsOnRefusal(){
    const auto check=[&](const QByteArray &request,const QByteArray &expected){
        tx.clear();
        deliverLimitAxes(request);
        Binary_AfterControlAxes();
        QCOMPARE(tx,expected);
    };
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-3000000,4000000));
    Binary_AfterControlAxes();
    check(directionRequest(0xc9,3,1),directionReply(3,TT_DIRECTION_LIMITS_ACTIVE,0xc9,1,2,false));
    check(directionRequest(0xc9,3,2),directionReply(3,TT_DIRECTION_OK,0xc9,1,2,false));
    QCOMPARE(velocityRebaseCalls[2]+positionRebaseCalls[2],0u);

    velocity.enabled=1;
    check(directionRequest(0xc8,3,2),directionReply(3,TT_DIRECTION_NOT_STOPPED,0xc8,1,2,false));
    velocity.enabled=0;
    enablePending[2]=true;
    check(directionRequest(0xc8,3,2),directionReply(3,TT_DIRECTION_NOT_STOPPED,0xc8,1,2,false));
    enablePending[2]=false;
    encoders[2].online=0;
    check(directionRequest(0xc8,3,2),directionReply(3,TT_DIRECTION_INVALID_FEEDBACK,0xc8,1,2,false));
    QCOMPARE(directionDacWrites[2],0u);
    QCOMPARE(FPGA_IO_DirectionsMatchedAxis(2),quint8(1));
}

void FirmwareTests::protectionSpeedTripLatchesThroughConfiguration(){
    using Metric=tt::ProtectionType;
    const auto query=tt::buildProtectionQuery(3,0x5342);
    auto check=[&](const QByteArray &command,const QByteArray &response){
        tx.clear();
        deliverLimitAxes(command);
        Binary_AfterControlAxes();
        QCOMPARE(tx,response);
    };
    check(query,protectionReply(3,0,0,0,0,0,0,0x5342));
    check(tt::buildProtectionThreshold(3,true,Metric::Speed,1.),
          protectionReply(3,0,TT_PROTECTION_SPEED_ENABLED,0,0,100));

    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    const auto enable=tt::buildControl(command,fixedContract(),nullptr);
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(1));
    velocity0.enabled=1;
    velocity0.target_set=4.f;
    check(tt::buildProtectionThreshold(3,false,Metric::Speed,0),
          protectionReply(3,TT_PROTECTION_NOT_STOPPED,TT_PROTECTION_SPEED_ENABLED,0,0,100));

    rx=enable;Binary_Task(); // Pre-trip duplicate enable must be discarded.
    protectionTick(-100); // 1.0729 deg/s, negative direction at the count wrap.
    QCOMPARE(stopFaultCalls[2],1u);
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity0.target_set,4.f);
    check(query,protectionReply(3,0,TT_PROTECTION_SPEED_ENABLED,TT_PROTECTION_SPEED,0,100,0,0x5342,107));

    // Unrelated command and clearing the threshold leave the recorded event intact.
    deliverLimitAxes(tt::buildDebugSwitch(false,10));
    check(tt::buildProtectionThreshold(3,false,Metric::Speed,0),
          protectionReply(3,0,0,TT_PROTECTION_SPEED,0,0,0,0,107));
    velocity.vel_dps=.3f;
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));
    check(query,protectionReply(3,0,0,TT_PROTECTION_SPEED,0,0,0,0x5342,107));
    velocity.vel_dps=0.f;
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(1));
    check(query,protectionReply(3,0,0,0,0,0,0,0x5342));
}

void FirmwareTests::stopCancelsQueuedProtectionWritesButPreservesQueries(){
    using Metric=tt::ProtectionType;
    deliverLimitAxes(tt::buildProtectionThreshold(3,true,Metric::Speed,2.));
    Binary_AfterControlAxes();
    tx.clear();
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x62;
    rx=tt::buildProtectionThreshold(3,false,Metric::Speed,0)+
        tt::buildProtectionThreshold(1,true,Metric::PositionError,3.)+
        tt::buildProtectionQuery(3,0x5342)+tt::buildControl(command,fixedContract(),nullptr);
    Binary_Task();
    for(int i=0;i<3;++i){protectionTick();Binary_AfterControlAxes();}
    QVERIFY(tx.contains(protectionReply(1,0,TT_PROTECTION_POSITION_ERROR_ENABLED,0,300)));
    QVERIFY(tx.contains(protectionReply(3,0,TT_PROTECTION_SPEED_ENABLED,0,0,200,0,0x5342)));
    QVERIFY(!tx.contains(protectionReply(3,0,0,0)));
}

void FirmwareTests::protectionPositionUsesPlannedReferenceOnly(){
    using Metric=tt::ProtectionType;
    deliverLimitAxes(tt::buildProtectionThreshold(3,true,Metric::PositionError,.10));
    Binary_AfterControlAxes();
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    setPosition(2,359.95);
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    command[2]={0x61,70,1};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));

    position.ref_pos=0.f;
    position.active=1;
    QCOMPARE(position.target,70.f);
    protectionTick();
    QCOMPARE(velocity.enabled,quint8(1)); // 0.05° reference error across 0°.
    setPosition(2,359.80);
    protectionTick();
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],1u);
    tx.clear();
    deliverLimitAxes(tt::buildProtectionQuery(3,0x5342));
    Binary_AfterControlAxes();
    QCOMPARE(tx,protectionReply(3,0,TT_PROTECTION_POSITION_ERROR_ENABLED,TT_PROTECTION_POSITION_ERROR,
                               10,0,0,0x5342,20));
}

void FirmwareTests::protectionZeroPositionThresholdDoesNotTripOnSameCount(){
    using Metric=tt::ProtectionType;
    encoders[2].position=33554430u;
    deliverLimitAxes(tt::buildProtectionThreshold(3,true,Metric::PositionError,0.));
    Binary_AfterControlAxes();
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    command[2]={0x61,15,1};
    deliverLimitAxes(tt::buildControl(command,fixedContract(),nullptr));
    position.active=1;
    const double measured=encoders[2].position*360.0/33554432.0;
    position.ref_pos=float(measured);
    QVERIFY(double(position.ref_pos)!=measured);
    protectionTick();
    QCOMPARE(velocity.enabled,quint8(1));
    protectionTick(-8);
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],1u);
}

void FirmwareTests::protectionAccelerationUsesRollingEncoderWindows(){
    using Metric=tt::ProtectionType;
    deliverLimitAxes(tt::buildProtectionThreshold(3,true,Metric::Acceleration,10.));
    Binary_AfterControlAxes();
    std::array<tt::AxisCommand,3> command{};
    command[2].opcode=0x64;
    const auto enable=tt::buildControl(command,fixedContract(),nullptr);
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0)); // Full 20 ms history is required.
    for(int i=0;i<20;++i)protectionTick(i%2?-1:1);
    rx=enable;Binary_Task();protectionTick();
    QCOMPARE(velocity.enabled,quint8(1));
    for(int i=0;i<30;++i){
        protectionTick(i%2?-1:1); // Quantized jitter would trip adjacent 1 ms differentiation.
        QCOMPARE(velocity.enabled,quint8(1));
    }
    for(int i=0;i<20;++i)protectionTick();
    protectionTick(100);
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],1u);
    tx.clear();
    deliverLimitAxes(tt::buildProtectionQuery(3,0x5342));
    Binary_AfterControlAxes();
    QCOMPARE(tx,protectionReply(3,0,TT_PROTECTION_ACCELERATION_ENABLED,TT_PROTECTION_ACCELERATION,
                               0,0,1000,0x5342,1073));

    // A dropped sample stops an otherwise healthy, protected axis without creating a derivative.
    for(int i=0;i<22;++i)protectionTick();
    rx=enable;Binary_Task();protectionTick();
    QCOMPARE(velocity.enabled,quint8(1));
    ++tick;Binary_BeforeControlAxes();
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],2u);
    tx.clear();
    deliverLimitAxes(tt::buildProtectionQuery(3,0x5342));
    Binary_AfterControlAxes();
    QCOMPARE(tx,protectionReply(3,0,TT_PROTECTION_ACCELERATION_ENABLED,TT_PROTECTION_FEEDBACK_ALARM,
                               0,0,1000,0x5342));
}

void FirmwareTests::protectionSettingsFlashRestore_data(){
    QTest::addColumn<quint8>("metric");
    QTest::addColumn<quint32>("tripValue");
    QTest::newRow("position-error-at-zero-threshold")<<quint8(TT_PROTECTION_POSITION_ERROR)<<25u;
    QTest::newRow("speed")<<quint8(TT_PROTECTION_SPEED)<<268u;
    QTest::newRow("acceleration")<<quint8(TT_PROTECTION_ACCELERATION)<<1073u;
}
void FirmwareTests::protectionSettingsFlashRestore(){
    QFETCH(quint8,metric);
    QFETCH(quint32,tripValue);
    using Metric=tt::ProtectionType;
    constexpr quint8 positionFlag=TT_PROTECTION_POSITION_ERROR_ENABLED;
    constexpr quint8 speedFlag=TT_PROTECTION_SPEED_ENABLED;
    constexpr quint8 flags=positionFlag|speedFlag|TT_PROTECTION_ACCELERATION_ENABLED;
    constexpr quint16 queryId=0x5342;
    const auto query=tt::buildProtectionQuery(3,queryId);
    const auto checkReply=[&](const QByteArray &request,const QByteArray &expected){
        tx.clear();
        ++encoders[0].sample_seq;
        deliverLimitAxes(request);
        Binary_AfterControlAxes();
        QCOMPARE(tx,expected);
    };
    checkReply(tt::buildProtectionThreshold(1,true,Metric::Speed,42.),
               protectionReply(1,TT_PROTECTION_OK,speedFlag,TT_PROTECTION_NO_ALARM,0,4200));
    checkReply(tt::buildProtectionThreshold(3,true,Metric::PositionError,0.),
               protectionReply(3,TT_PROTECTION_OK,positionFlag,TT_PROTECTION_NO_ALARM));
    checkReply(tt::buildProtectionThreshold(3,true,Metric::Speed,2.),
               protectionReply(3,TT_PROTECTION_OK,positionFlag|speedFlag,TT_PROTECTION_NO_ALARM,0,200));
    checkReply(tt::buildProtectionThreshold(3,true,Metric::Acceleration,10.),
               protectionReply(3,TT_PROTECTION_OK,flags,TT_PROTECTION_NO_ALARM,0,200,1000));

    const auto enable=overshootCommand(0x64);
    const auto tryEnable=[&](){
        rx=enable;
        Binary_Task();
        protectionTick();
    };
    for(int i=0;i<20;++i)protectionTick();
    tryEnable();
    QCOMPARE(velocity.enabled,quint8(1));
    protectionTick(250);
    QCOMPARE(velocity.enabled,quint8(0));
    checkReply(query,protectionReply(3,TT_PROTECTION_OK,flags,TT_PROTECTION_SPEED,0,200,1000,queryId,268));

    // The three C4 changes advanced the revision on CH2 only.
    tx.clear();
    deliverLimitAxes(tt::buildPidStorage(3,4,0x1456,2));
    QCOMPARE(takeStorageReply().result,quint8(5));
    QCOMPARE(pid_mock_erases,0u);
    deliverLimitAxes(tt::buildPidStorage(3,4,0x1457,3));
    tick+=2;
    Binary_PersistenceTask();
    auto saved=takeStorageReply();
    QCOMPARE(saved.result,quint8(0));
    QCOMPARE(saved.format,quint16(2));
    QCOMPARE(saved.savedSections,quint8(8));
    QCOMPARE(saved.loadedSections,quint8(0));
    QVERIFY(pid_mock_programs>0u);

    // Cut power while a speed alarm is latched, retaining only saved settings.
    tick=0;
    velocity={};
    position={};
    velocity0={};
    position0={};
    stopFaultCalls.fill(0);
    std::memset(encoders,0,sizeof(encoders));
    Binary_Init();
    checkReply(query,protectionReply(3,TT_PROTECTION_OK,flags,TT_PROTECTION_NO_ALARM,0,200,1000,queryId));
    checkReply(tt::buildProtectionQuery(1,queryId),
               protectionReply(1,TT_PROTECTION_OK,0,TT_PROTECTION_NO_ALARM,0,0,0,queryId));
    tryEnable();
    QCOMPARE(velocity.enabled,quint8(0));

    encoders[2].online=1;
    encoders[2].status=0xbu;
    tryEnable(); // The first valid sample seeds the protection history.
    QCOMPARE(velocity.enabled,quint8(0));
    for(int i=0;i<18;++i)protectionTick();
    tryEnable(); // 19 continuous intervals are insufficient for acceleration.
    QCOMPARE(velocity.enabled,quint8(0));
    tryEnable(); // Exactly 20 continuous intervals.
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(stopFaultCalls[2],0u);

    if(metric==TT_PROTECTION_POSITION_ERROR){
        deliverLimitAxes(overshootCommand(0x61,10,1));
        position.active=1;
        protectionTick();
        QCOMPARE(velocity.enabled,quint8(1));
        position.ref_pos=.25f;
        protectionTick();
    }else{
        protectionTick(metric==TT_PROTECTION_SPEED?250:100);
    }
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(stopFaultCalls[2],1u);
    checkReply(query,protectionReply(3,TT_PROTECTION_OK,flags,metric,0,200,1000,queryId,tripValue));
}

void FirmwareTests::deviceFeedbackDecodedByHost(){
    const TT_Feedback f={{0x60,0x89,0x71},{100000,35999999,9000000},{2000000,0,-1000000},{-1,2,500}};
    uint8_t out[TT_FEEDBACK_SIZE];TT_EncodeFeedback(out,&f);
    const auto expected=QByteArray::fromHex("a5a50000608971"
                                           "a0860100ff50250240548900"
                                           "80841e0000000000c0bdf0ff"
                                           "ffffffff02000000f4010000df");
    QCOMPARE(QByteArray(reinterpret_cast<const char *>(out),TT_FEEDBACK_SIZE),expected);
    tt::Parser p;const auto result=p.feed(expected);QCOMPARE(result.size(),1);
    const auto t=result[0].telemetry;
    QCOMPARE(t.position[0],1.0);QCOMPARE(t.position[1],359.99999);QCOMPARE(t.position[2],90.0);
    QCOMPARE(t.velocity[0],20.0);QCOMPARE(t.velocity[1],0.0);QCOMPARE(t.velocity[2],-10.0);
    QCOMPARE(t.auxiliary[0],-.00001);QCOMPARE(t.auxiliary[1],.00002);QCOMPARE(t.auxiliary[2],.005);
}
void FirmwareTests::deviceDebugDecodedByHost(){TT_Debug d={};d.tick=123456;d.sequence=42;d.raw_position[2]=8388608;d.velocity[2]=.02f;d.reference_position=90;d.zone=1;d.encoder_status=11;
    d.vmax=7.5f;d.acc=8.25f;d.dec=9.5f;d.jerk=10;d.last_error=2;d.rejected_low_byte=3;uint8_t out[TT_DEBUG_SIZE];TT_EncodeDebug(out,&d);
    tt::Parser p;const QByteArray bytes(reinterpret_cast<char *>(out),TT_DEBUG_SIZE);QVERIFY(p.feed(bytes.left(30)).isEmpty());const auto r=p.feed(bytes.mid(30));QCOMPARE(r.size(),1);QCOMPARE(r[0].kind,tt::Packet::Debug);QCOMPARE(r[0].debug.tick,quint32(123456));QCOMPARE(r[0].debug.zone,quint8(1));QCOMPARE(r[0].debug.referencePosition,90.0);
    QVERIFY(r[0].debug.hasMotionParameters);QCOMPARE(r[0].debug.vmax,7.5);QCOMPARE(r[0].debug.acc,8.25);QCOMPARE(r[0].debug.dec,9.5);QCOMPARE(r[0].debug.jerk,10.0);QCOMPARE(r[0].debug.lastError,quint8(2));QCOMPARE(r[0].debug.rejectedLowByte,quint8(3));}
void FirmwareTests::oneSecondAverage(){
    // 三路每ms按不同刻度增量跨零；反馈应为位移/1s，不把每帧角度当速度。
    const quint32 mask[3]={0x1ffffff,0xffffff,0x1ffffff};
    const quint32 step[3]={100,37,25};
    for(int a=0;a<3;++a)encoders[a].position=mask[a]-1000;
    for(tick=1;tick<=1010;++tick){
        for(int a=0;a<3;++a){encoders[a].position=(encoders[a].position+step[a])&mask[a];++encoders[a].sample_seq;}
        Binary_AfterControl(1);
    }
    tt::Parser p;const auto frames=p.feed(tx);QVERIFY(!frames.isEmpty());tt::Telemetry t;for(const auto &f:frames)if(f.kind==tt::Packet::Feedback)t=f.telemetry;
    for(int a=0;a<3;++a){const double expected=step[a]*1000.0*360.0/(double(mask[a])+1.0);QVERIFY(qAbs(t.velocity[a]-expected)<.00002);}
}
void FirmwareTests::actualPlanningParametersAreReported(){
    QString error;uint8_t mode=1;
    deliver(tt::buildMotionParameter(3,1,5,&error),&mode);deliver(tt::buildMotionParameter(3,2,2.5,&error),&mode);
    deliver(tt::buildMotionParameter(3,3,3.5,&error),&mode);deliver(tt::buildMotionParameter(3,4,4.5,&error),&mode);
    deliver(tt::buildMotionParameter(3,5,11,&error),&mode); // 速度模式acc不能覆盖位置acc。
    velocity.enabled=1;std::array<tt::AxisCommand,3> a;a[2].opcode=0x61;a[2].p1=90;a[2].p2=6;deliver(tt::buildControl(a,fixedContract(),&error),&mode);
    auto invalid=tt::buildMotionParameter(3,2,8,&error);invalid.replace(8,4,QByteArray(4,0));invalid[23]=char(tt::sum(invalid,2,23));deliver(invalid,&mode);
    for(tick=1;tick<=110;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    tt::Parser p;const auto frames=p.feed(tx);bool found=false;
    for(const auto &f:frames)if(f.kind==tt::Packet::Debug){found=true;const auto d=f.debug;QVERIFY(d.hasMotionParameters);QCOMPARE(d.vmax,6.0);QCOMPARE(d.acc,2.5);QCOMPARE(d.dec,3.5);QCOMPARE(d.jerk,4.5);QCOMPARE(d.lastError,quint8(2));}
    QVERIFY(found); // 无D2开启命令，验证新版固件默认回传。
}
void FirmwareTests::initializationFailureRejectsEnableAndMotion(){
    fpgaReady=false;Binary_Init();QString error;uint8_t mode=1;std::array<tt::AxisCommand,3>a;
    a[2].opcode=0x64;deliver(tt::buildControl(a,fixedContract(),&error),&mode);QCOMPARE(velocity.enabled,uint8_t(0));
    velocity.enabled=1;a[2].opcode=0x69;a[2].p1=10;a[2].p2=10;deliver(tt::buildControl(a,fixedContract(),&error),&mode);QCOMPARE(velocity.target_set,0.f);
    // A stop remains executable even when initialization failed.
    a[2].opcode=0x62;deliver(tt::buildControl(a,fixedContract(),&error),&mode);QCOMPARE(velocity.enabled,uint8_t(0));
    for(tick=1;tick<=110;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    tt::Parser parser;bool basic=false,debug=false;
    for(const auto &p:parser.feed(tx)){
        if(p.kind==tt::Packet::Feedback){basic=true;QVERIFY(p.telemetry.status[2]&0x80);}
        if(p.kind==tt::Packet::Debug){debug=true;QCOMPARE(p.debug.lastError,quint8(8));}
    }
    QVERIFY(basic);QVERIFY(debug);
}
void FirmwareTests::accelerationDoesNotReportSteady(){
    QString error;uint8_t mode=1;velocity.enabled=1;std::array<tt::AxisCommand,3>a;a[2].opcode=0x69;a[2].p1=10;a[2].p2=10;
    deliver(tt::buildControl(a,fixedContract(),&error),&mode);velocity.target_ramp=velocity.vel_dps=1;
    for(tick=1;tick<=60;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    tt::Parser parser;for(const auto &p:parser.feed(tx))if(p.kind==tt::Packet::Feedback)QVERIFY(!(p.telemetry.status[2]&0x40));
    tx.clear();velocity.target_ramp=velocity.vel_dps=10;
    for(tick=61;tick<=100;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    for(const auto &p:parser.feed(tx))if(p.kind==tt::Packet::Feedback)QVERIFY(!(p.telemetry.status[2]&0x40));
    tx.clear();for(tick=101;tick<=120;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    bool steady=false;for(const auto &p:parser.feed(tx))if(p.kind==tt::Packet::Feedback)steady=bool(p.telemetry.status[2]&0x40);
    QVERIFY(steady);
    a[2].p1=20;deliver(tt::buildControl(a,fixedContract(),&error),&mode);tx.clear();
    for(tick=121;tick<=140;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    for(const auto &p:parser.feed(tx))if(p.kind==tt::Packet::Feedback)QVERIFY(!(p.telemetry.status[2]&0x40));
}
void FirmwareTests::modeChangeRequiresStoppedAxis(){
    QString error;uint8_t mode=1;velocity.enabled=1;std::array<tt::AxisCommand,3>a;a[2].opcode=0x69;a[2].p1=10;a[2].p2=10;
    deliver(tt::buildControl(a,fixedContract(),&error),&mode);velocity.target_ramp=velocity.vel_dps=5;
    a[2].opcode=0x61;a[2].p1=90;a[2].p2=10;deliver(tt::buildControl(a,fixedContract(),&error),&mode);
    QCOMPARE(mode,uint8_t(1));QCOMPARE(position.target,0.f);
    for(tick=1;tick<=110;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControl(mode);}
    tt::Parser parser;bool rejected=false;for(const auto &p:parser.feed(tx)){
        if(p.kind==tt::Packet::Feedback)QCOMPARE(int(p.telemetry.status[2]&15),1);
        if(p.kind==tt::Packet::Debug)rejected=p.debug.lastError==9;
    }QVERIFY(rejected);
    a[2].opcode=0x69;a[2].p1=0;a[2].p2=10;deliver(tt::buildControl(a,fixedContract(),&error),&mode);
    velocity.target_ramp=velocity.vel_dps=0;
    a[2].opcode=0x61;a[2].p1=90;deliver(tt::buildControl(a,fixedContract(),&error),&mode);
    QCOMPARE(mode,uint8_t(0));QCOMPARE(position.target,90.f);
}
void FirmwareTests::enabledPositionWithResidualCanRealign_data(){QTest::addColumn<int>("axis");QTest::newRow("CH0")<<0;QTest::newRow("CH2")<<2;}
void FirmwareTests::enabledPositionWithResidualCanRealign(){
    QFETCH(int,axis);QString error;std::array<tt::AxisCommand,3>a;auto &v=velocityFor(uint8_t(axis));auto &p=positionFor(uint8_t(axis));
    v.enabled=1;a[axis]={0x61,90,10};deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
    a[axis]={0x65,0,0};deliverAxes(tt::buildControl(a,fixedContract(),&error));++tick;Binary_AfterControlAxes(); // feedback ID becomes parking=9
    p.active=1;p.profile_busy=0;p.err=.001f;v.vel_dps=v.target_ramp=v.target_set=0;
    a[axis]={0x64,0,0};deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(v.enabled,uint8_t(1));
    p.err=.001f;a[axis]={0x63,.002,10};deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QVERIFY(qAbs(p.target-.002f)<1e-8f);QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
}
void FirmwareTests::stationaryPositionCanSelectZeroSpeed_data(){QTest::addColumn<int>("axis");QTest::newRow("CH0")<<0;QTest::newRow("CH2")<<2;}
void FirmwareTests::stationaryPositionCanSelectZeroSpeed(){
    QFETCH(int,axis);QString error;std::array<tt::AxisCommand,3>a;auto &v=velocityFor(uint8_t(axis));auto &p=positionFor(uint8_t(axis));
    const bool cascaded=axis==0||POS_CTRL_CH2_SCURVE_CASCADE_ENABLE;
    v.enabled=1;a[axis]={0x61,90,10};deliverAxes(tt::buildControl(a,fixedContract(),&error));p.active=1;p.err=.001f;
    a[axis]={0x69,0,10};p.profile_busy=1;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
    p.profile_busy=0;v.vel_dps=.2f;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
    v.vel_dps=0;v.target_ramp=cascaded?.2f:.01f;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
    v.target_ramp=0;a[axis].p1=3;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
    a[axis].p1=0;a[axis].p2=0;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(0));
    a[axis].p2=10;v.target_ramp=cascaded?.1f:0;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(Binary_VelocityMode(uint8_t(axis)),uint8_t(1));QCOMPARE(v.enabled,uint8_t(1));QCOMPARE(v.target_set,0.f);
    QCOMPARE(Binary_VelocityMode(uint8_t(axis==0?2:0)),uint8_t(1)); // other axis untouched
}
void FirmwareTests::rollHoldRequiresQualifiedNavigation_data(){
    QTest::addColumn<int>("navigation");
    QTest::addColumn<bool>("accepted");
    QTest::newRow("preparation")<<0<<false;
    QTest::newRow("coarse-alignment")<<1<<false;
    QTest::newRow("fine-alignment")<<2<<true;
    QTest::newRow("standalone-navigation")<<3<<true;
    QTest::newRow("integrated-navigation")<<4<<true;
    QTest::newRow("unrecognized-raw-status")<<0x13<<false;
}

void FirmwareTests::rollHoldRequiresQualifiedNavigation(){
    QFETCH(int,navigation);
    QFETCH(bool,accepted);
    const auto status=quint8(navigation);
    auto &actuator=velocityFor(rollTestAxis);
    const auto start=rollHoldCommand(TT_ROLL_HOLD_START,1);
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);

    for(int n=0;n<98;++n)rollTick(.2f,status);
    rollTick(.2f,status,start);
    auto reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(reply.reason,quint8(TT_ROLL_HOLD_INS_NOT_READY));
    QCOMPARE(reply.navStatus,status);
    QVERIFY(!(reply.flags&TT_ROLL_HOLD_READY));
    QCOMPARE(actuator.enabled,uint8_t(0));

    rollTick(.2f,status,query);
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(bool(reply.flags&TT_ROLL_HOLD_READY),accepted);
    QCOMPARE(reply.axis,int(rollTestAxis));
    QCOMPARE(bool(reply.flags&TT_ROLL_HOLD_AXIS_CH0),rollTestAxis==0);
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);

    rollTick(.2f,status,start);
    rollTick(.2f,status,query);
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(accepted?TT_ROLL_HOLD_ACTIVE:TT_ROLL_HOLD_OFF));
    QCOMPARE(reply.reason,quint8(accepted?TT_ROLL_HOLD_NONE:TT_ROLL_HOLD_INS_NOT_READY));
    QCOMPARE(actuator.enabled,uint8_t(accepted));
    QCOMPARE(velocityFor(rollOtherAxis).enabled,uint8_t(0));
}

void FirmwareTests::rollHoldRejectsMovingAxis(){
    auto &actuator=velocityFor(rollTestAxis);
    const auto start=rollHoldCommand(TT_ROLL_HOLD_START,1);
    for(int n=0;n<100;++n)rollTick(.2f,4);
    actuator.vel_dps=.2f;
    setPosition(rollTestAxis,.01);
    rollTick(.2f,4,start);
    QCOMPARE(takeRollReply().reason,quint8(TT_ROLL_HOLD_CH2_NOT_READY));
    QCOMPARE(actuator.enabled,uint8_t(0));
}

void FirmwareTests::rollHoldCH2ReturnsBeyondFiveDegrees(){
    if(!dualAttitudeEnabled&&rollTestAxis!=2)QSKIP("Requires CH2 stabilization");
    const int attitude=dualAttitudeEnabled?tt::RollHoldPitch:tt::RollHoldRoll;
    const auto start=tt::buildRollHold(TT_ROLL_HOLD_START,2,2,attitude);
    const auto query=tt::buildRollHold(TT_ROLL_HOLD_QUERY);
    const float startAngle=84.3256f;
    setPosition(2,0.0);
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-800000,800000));
    for(int n=0;n<100;++n)attitudeTick(startAngle,startAngle,2);

    attitudeTick(startAngle,startAngle,2,start);
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(velocity.target_set,0.f);
    attitudeTick(startAngle,startAngle,2);
    QCOMPARE(velocity.target_set,.002f);
    for(int n=0;n<510;++n)attitudeTick(startAngle,startAngle,2);
    QCOMPARE(velocity.target_set,1.f);

    setPosition(2,6.0);
    attitudeTick(78.f,78.f,2,query);
    attitudeTick(78.f,78.f,2);
    auto reply=takeAttitudeReplies()[2];
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.reason,quint8(TT_ROLL_HOLD_NONE));
    QCOMPARE(velocity.target_set,1.f);

    setPosition(2,9.0);
    attitudeTick(75.f,75.f,2,query);
    for(int n=0;n<4;++n)attitudeTick(75.f,75.f,2);
    reply=takeAttitudeReplies()[2];
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_FAULT));
    QCOMPARE(reply.reason,quint8(TT_ROLL_HOLD_LIMITS_OR_PROTECTION));
    QCOMPARE(velocity.enabled,quint8(0));
    QCOMPARE(velocity.target_set,0.f);
}

void FirmwareTests::rollHoldCH0ReturnsFromManualPosition_data(){
    QTest::addColumn<float>("startRoll");
    QTest::newRow("positive-roll")<<30.f;
    QTest::newRow("negative-roll")<<-30.f;
}

void FirmwareTests::rollHoldCH0ReturnsFromManualPosition(){
    if(rollTestAxis!=0)QSKIP("Applies to the CH0 bench firmware");
    QFETCH(float,startRoll);
    const double origin=-double(startRoll);
    const double sign=startRoll>0.f?1.0:-1.0;
    setPosition(0,origin);
    for(int n=0;n<100;++n)rollTick(startRoll,4);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity.enabled,quint8(0));

    rollTick(startRoll,4,rollHoldCommand(TT_ROLL_HOLD_START,2));
    rollTick(startRoll,4,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    auto reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.axis,0);
    QCOMPARE(velocity0.enabled,quint8(1));
    QVERIFY(sign*velocity0.target_set>0.f);

    // Advance both mocked feedback sources together, past the old five-degree
    // cutoff and through the mechanical zero. The rate command should return to zero.
    for(int step=1;step<=60;++step){
        const double travel=sign*step*.5;
        setPosition(0,origin+travel);
        for(int n=0;n<25;++n)rollTick(float(startRoll-travel),4);
        QCOMPARE(velocity0.enabled,quint8(1));
    }
    for(int n=0;n<510;++n)rollTick(0.f,4);
    rollTick(0.f,4,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.commandDps,0.0);
    QCOMPARE(velocity.enabled,quint8(0));

    rollTick(0.f,4,rollHoldCommand(TT_ROLL_HOLD_STOP));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(velocity0.enabled,quint8(0));
}

void FirmwareTests::rollHoldCH0KeepsDirectionAcrossAttitudeWrap_data(){
    QTest::addColumn<float>("startRoll");
    QTest::newRow("positive-to-negative-cut")<<179.999f;
    QTest::newRow("negative-to-positive-cut")<<-179.999f;
}

void FirmwareTests::rollHoldCH0KeepsDirectionAcrossAttitudeWrap(){
    if(rollTestAxis!=0)QSKIP("Applies to the CH0 bench firmware");
    QFETCH(float,startRoll);
    const double sign=startRoll>0.f?1.0:-1.0;
    setPosition(0,-startRoll);
    for(int n=0;n<100;++n)rollTick(startRoll);
    rollTick(startRoll,3,rollHoldCommand(TT_ROLL_HOLD_START,2));
    rollTick(startRoll);
    QVERIFY(sign*velocity0.target_set>0.f);

    // Shaft movement and small angle noise may take the measured roll across
    // the +/-180-degree cut before the drive has moved in the selected direction.
    setPosition(0,startRoll);
    rollTick(-startRoll,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    const auto reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QVERIFY(sign*reply.commandDps>0.f);
    QCOMPARE(stopFaultCalls[0],0u);
}

void FirmwareTests::rollHoldCH0ChoosesPermittedReturnPath_data(){
    QTest::addColumn<float>("sign");
    QTest::addColumn<float>("magnitude");
    QTest::newRow("blocked-both-ways-near-upper")<<1.f<<22.f;
    QTest::newRow("blocked-both-ways-near-lower")<<-1.f<<22.f;
    QTest::newRow("alternate-inward-from-upper")<<1.f<<30.f;
    QTest::newRow("alternate-inward-from-lower")<<-1.f<<30.f;
}

void FirmwareTests::rollHoldCH0ChoosesPermittedReturnPath(){
    if(rollTestAxis!=0)QSKIP("Applies to the CH0 bench firmware");
    QFETCH(float,sign);
    QFETCH(float,magnitude);
    constexpr quint8 both=TT_LIMIT_LOWER|TT_LIMIT_UPPER;
    constexpr qint32 bound=17500000;
    const float startRoll=sign*magnitude;
    setPosition(0,sign*160.0);
    rollTick(startRoll,4,limitRequest(TT_LIMIT_SET,1,-bound,bound));
    QVERIFY(tx.contains(limitReply(1,TT_LIMIT_OK,both,TT_LIMIT_NO_ALARM,-bound,bound)));
    tx.clear();

    for(int n=0;n<100;++n)rollTick(startRoll,4);
    rollTick(startRoll,4,rollHoldCommand(TT_ROLL_HOLD_START,2));
    rollTick(startRoll,4,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    const auto reply=takeRollReply();
    if(magnitude==22.f){
        // +160 + 22 = +182, equivalent to -178. Neither endpoint is inside +/-175.
        QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_OFF));
        QCOMPARE(reply.reason,quint8(TT_ROLL_HOLD_LIMITS_OR_PROTECTION));
        QCOMPARE(velocity0.enabled,quint8(0));
        QCOMPARE(velocity0.target_set,0.f);
        return;
    }

    // +160 + 30 = +190. Its equivalent -170 is reachable entirely inside
    // the configured interval by moving inward along the other arc.
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QVERIFY(sign*reply.commandDps<0.f);
    // Test both the inertial angle cut and encoder travel beyond half a turn.
    for(int travel=5;travel<=185;travel+=5){
        const float continuousRoll=magnitude+float(travel);
        const float rawRoll=continuousRoll>=180.f?continuousRoll-360.f:continuousRoll;
        setPosition(0,sign*(160.0-travel));
        rollTick(sign*rawRoll,4);
        QCOMPARE(velocity0.enabled,quint8(1));
        QVERIFY(sign*velocity0.target_set<0.f);
    }
    QCOMPARE(stopFaultCalls[0],0u);
    QCOMPARE(velocity.enabled,quint8(0));
}

void FirmwareTests::rollHoldCH0StopsOnlyAtConfiguredTravelLimit(){
    if(rollTestAxis!=0)QSKIP("Applies to the CH0 bench firmware");
    constexpr float startRoll=30.f;
    constexpr qint32 bound=4000000;
    setPosition(0,-startRoll);
    rollTick(startRoll,4,limitRequest(TT_LIMIT_SET,1,-bound,bound));
    QVERIFY(tx.contains(limitReply(1,TT_LIMIT_OK,TT_LIMIT_LOWER|TT_LIMIT_UPPER,TT_LIMIT_NO_ALARM,-bound,bound)));
    for(int n=0;n<100;++n)rollTick(startRoll);
    rollTick(startRoll,3,rollHoldCommand(TT_ROLL_HOLD_START,2));

    for(int travel=1;travel<=36;++travel){
        setPosition(0,travel-startRoll);
        rollTick(startRoll-travel);
        QCOMPARE(velocity0.enabled,quint8(1));
    }
    for(int n=0;n<550;++n)rollTick(-6.f);
    rollTick(-6.f,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    auto reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.reason,quint8(TT_ROLL_HOLD_NONE));
    QCOMPARE(velocity0.target_set,-1.f);

    for(int shaft=7;shaft<=41;++shaft){
        setPosition(0,shaft);
        rollTick(-float(shaft));
    }
    rollTick(-41.f,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_FAULT));
    QCOMPARE(reply.reason,quint8(TT_ROLL_HOLD_LIMITS_OR_PROTECTION));
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity0.target_set,0.f);
}

void FirmwareTests::attitudeHoldStartsAndRunsBeyondFiveDegrees(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    const auto query=tt::buildRollHold(TT_ROLL_HOLD_QUERY);
    const auto start0=tt::buildRollHold(TT_ROLL_HOLD_START,2,0,tt::RollHoldPitch);
    const auto start2=tt::buildRollHold(TT_ROLL_HOLD_START,2,2,tt::RollHoldRoll);
    for(int n=0;n<110;++n)attitudeTick(24.f,-25.f);
    attitudeTick(24.f,-25.f,3,start0);
    attitudeTick(24.f,-25.f,3,start2);
    QVERIFY(velocity0.enabled&&velocity.enabled);

    for(int travel=1;travel<=8;++travel){
        setPosition(0,-travel);
        setPosition(2,travel);
        attitudeTick(24.f-float(travel),-25.f+float(travel));
        QVERIFY(velocity0.enabled&&velocity.enabled);
    }
    for(int n=0;n<510;++n)attitudeTick(16.f,-17.f);
    QCOMPARE(velocity0.target_set,-1.f);
    QCOMPARE(velocity.target_set,1.f);
    takeAttitudeReplies();

    attitudeTick(181.f,-181.f,3,query);
    attitudeTick(181.f,-181.f);
    const auto replies=takeAttitudeReplies();
    for(int axis:{0,2}){
        QCOMPARE(replies[axis].state,quint8(TT_ROLL_HOLD_FAULT));
        QCOMPARE(replies[axis].reason,quint8(TT_ROLL_HOLD_EXCESSIVE_ANGLE));
        QCOMPARE(velocityFor(axis).enabled,quint8(0));
        QCOMPARE(velocityFor(axis).target_set,0.f);
    }
}

void FirmwareTests::ordinaryCH0MovesWithNavigationUnavailable(){
    setPosition(0,12.0);
    overshootTick(overshootCommand(0x64,0.f,0.f,0)); // no inertial input seen
    QCOMPARE(velocity0.enabled,quint8(1));
    overshootTick(overshootCommand(0x61,20.f,.25f,0));
    QCOMPARE(Binary_VelocityMode(0),quint8(0));
    QCOMPARE(position0.target,20.f);

    rollTick(30.f,0,overshootCommand(0x62,0.f,0.f,0));
    QCOMPARE(velocity0.enabled,quint8(0));
    rollTick(30.f,0,overshootCommand(0x64,0.f,0.f,0)); // INS reports preparation
    rollTick(30.f,0,overshootCommand(0x69,.25f,1.f,0));
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(Binary_VelocityMode(0),quint8(1));
    QCOMPARE(velocity0.target_set,.25f);
    QCOMPARE(velocity.enabled,quint8(0));
}

void FirmwareTests::rollHoldWaitsForDriveEnable(){
    auto &actuator=velocityFor(rollTestAxis);
    auto &other=velocityFor(rollOtherAxis);
    deferEnable[rollTestAxis]=true;
    other.enabled=rollOtherEnabled;
    other.target_set=.25f;
    const auto start=rollHoldCommand(TT_ROLL_HOLD_START,1);
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);
    for(int n=0;n<100;++n)rollTick(.2f,2);

    rollTick(.2f,2,start);
    rollTick(.2f,2,query);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QVERIFY(enablePending[rollTestAxis]);
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);

    enablePending[rollTestAxis]=false;
    actuator.enabled=1;
    rollTick(.2f,2,query);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(actuator.target_set,-.002f);
    QCOMPARE(other.target_set,.25f);

    for(int n=0;n<12;++n)rollTick(.2f,2);
    tt::Parser parser;
    bool activeModeReported=false;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind!=tt::Packet::Feedback)continue;
        QCOMPARE(int(packet.telemetry.status[rollTestAxis]&0x0f),int(TT_ROLL_HOLD_MODE));
        QVERIFY(packet.telemetry.status[rollTestAxis]&0x20);
        QCOMPARE(bool(packet.telemetry.status[rollOtherAxis]&0x20),bool(rollOtherEnabled));
        activeModeReported=true;
    }
    QVERIFY(activeModeReported);
}

void FirmwareTests::rollHoldStopCancelsPendingEnable_data(){
    QTest::addColumn<bool>("dedicatedStop");
    QTest::newRow("dedicated-stop")<<true;
    QTest::newRow("ordinary-axis-stop")<<false;
}

void FirmwareTests::rollHoldStopCancelsPendingEnable(){
    QFETCH(bool,dedicatedStop);
    auto &actuator=velocityFor(rollTestAxis);
    deferEnable[rollTestAxis]=true;
    velocityFor(rollOtherAxis).enabled=rollOtherEnabled;
    for(int n=0;n<100;++n)rollTick(.2f,2);
    rollTick(.2f,2,rollHoldCommand(TT_ROLL_HOLD_START,1));
    QVERIFY(enablePending[rollTestAxis]);

    const auto stop=dedicatedStop?rollHoldCommand(TT_ROLL_HOLD_STOP):overshootCommand(0x62,0,0,rollTestAxis);
    rollTick(.2f,2,stop);
    rollTick(.2f,2,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QVERIFY(!enablePending[rollTestAxis]);
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);
    QCOMPARE(velocityFor(rollOtherAxis).enabled,rollOtherEnabled);
}

void FirmwareTests::rollHoldDisarmsOnInvalidNavigation_data(){
    QTest::addColumn<int>("invalidStatus");
    QTest::addColumn<bool>("arming");
    QTest::newRow("preparation-while-active")<<0<<false;
    QTest::newRow("coarse-while-active")<<1<<false;
    QTest::newRow("unrecognized-while-active")<<0x13<<false;
    QTest::newRow("coarse-while-arming")<<1<<true;
    QTest::newRow("stale-while-arming")<<-1<<true;
}

void FirmwareTests::rollHoldDisarmsOnInvalidNavigation(){
    QFETCH(int,invalidStatus);
    QFETCH(bool,arming);
    auto &actuator=velocityFor(rollTestAxis);
    deferEnable[rollTestAxis]=arming;
    actuator.enabled=arming?0u:1u;
    velocityFor(rollOtherAxis).enabled=rollOtherEnabled;
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);
    for(int n=0;n<100;++n)rollTick(.2f,2);
    rollTick(.2f,2,rollHoldCommand(TT_ROLL_HOLD_START,1));
    QCOMPARE(takeRollReply().state,quint8(arming?TT_ROLL_HOLD_OFF:TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(enablePending[rollTestAxis],arming);

    if(invalidStatus<0){
        for(int age=1;age<5;++age){
            overshootTick();
            QVERIFY(enablePending[rollTestAxis]);
        }
        overshootTick(query);
    }else{
        rollTick(.2f,quint8(invalidStatus),query);
    }
    const auto fault=takeRollReply();
    QCOMPARE(fault.state,quint8(TT_ROLL_HOLD_FAULT));
    QCOMPARE(fault.reason,quint8(TT_ROLL_HOLD_INS_LOST));
    QVERIFY(!(fault.flags&TT_ROLL_HOLD_READY));
    QVERIFY(!enablePending[rollTestAxis]);
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);
    QCOMPARE(velocityFor(rollOtherAxis).enabled,rollOtherEnabled);

    for(int n=0;n<120;++n)rollTick(.2f,2);
    QCOMPARE(actuator.enabled,uint8_t(0));
    QVERIFY(!enablePending[rollTestAxis]);
}

void FirmwareTests::rollHoldControlsDirectionAndRate_data(){
    QTest::addColumn<int>("direction");
    QTest::addColumn<float>("sign");
    QTest::newRow("positive-axis-increases-roll")<<1<<-1.f;
    QTest::newRow("positive-axis-decreases-roll")<<2<<1.f;
}

void FirmwareTests::rollHoldControlsDirectionAndRate(){
    QFETCH(int,direction);
    QFETCH(float,sign);
    auto &actuator=velocityFor(rollTestAxis);
    auto &other=velocityFor(rollOtherAxis);
    actuator.enabled=1;
    other.enabled=rollOtherEnabled;
    other.target_set=.25f;
    for(int n=0;n<100;++n)rollTick(.2f);
    rollTick(.2f,3,rollHoldCommand(TT_ROLL_HOLD_START,direction));
    auto reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.direction,quint8(direction));
    QCOMPARE(Binary_VelocityMode(rollTestAxis),uint8_t(1));
    QCOMPARE(actuator.target_set,0.f);

    rollTick(.2f);
    QCOMPARE(actuator.target_set,sign*.002f);
    for(int n=0;n<110;++n)rollTick(.2f);
    QVERIFY(qAbs(actuator.target_set-sign*.2f)<.000001f);
    rollTick(.2f,3,overshootCommand(0x69,-3.f,10.f,rollTestAxis));
    QVERIFY(qAbs(actuator.target_set-sign*.2f)<.000001f);

    for(int n=0;n<420;++n){
        const auto previous=actuator.target_set;
        rollTick(4.f);
        QVERIFY(qAbs(actuator.target_set-previous)<=.002001f);
        QVERIFY(qAbs(actuator.target_set)<=1.f);
    }
    QCOMPARE(actuator.target_set,sign*1.f);
    rollTick(4.f,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.commandDps,double(sign));
    QCOMPARE(reply.rateLimitDps,1.0);
    QCOMPARE(other.enabled,rollOtherEnabled);
    QCOMPARE(other.target_set,.25f);
}

void FirmwareTests::rollHoldStopsOnStaleInputWithoutRestart(){
    auto &actuator=velocityFor(rollTestAxis);
    actuator.enabled=1;
    velocityFor(rollOtherAxis).enabled=rollOtherEnabled;
    for(int n=0;n<100;++n)rollTick(.4f);
    rollTick(.4f,3,rollHoldCommand(TT_ROLL_HOLD_START,1));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_ACTIVE));

    const auto lastSampleTick=tick;
    for(int age=1;age<20;++age){
        if(age%2)Binary_UpdateRollInput(.4f,3,lastSampleTick);
        overshootTick();
        QCOMPARE(actuator.enabled,uint8_t(1));
    }
    overshootTick();
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);
    QCOMPARE(velocityFor(rollOtherAxis).enabled,rollOtherEnabled);
    QCOMPARE(stopFaultCalls[rollTestAxis],1u);
    const auto fault=takeRollReply();
    QCOMPARE(fault.state,quint8(TT_ROLL_HOLD_FAULT));
    QCOMPARE(fault.reason,quint8(TT_ROLL_HOLD_INS_LOST));

    for(int n=0;n<120;++n)rollTick(.4f);
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);
    rollTick(.4f,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_FAULT));
}

void FirmwareTests::rollHoldStopPreemptsQueuedStarts(){
    auto &actuator=velocityFor(rollTestAxis);
    const auto start=rollHoldCommand(TT_ROLL_HOLD_START,1);
    const auto stop=rollHoldCommand(TT_ROLL_HOLD_STOP);
    actuator.enabled=1;
    velocityFor(rollOtherAxis).enabled=rollOtherEnabled;
    for(int n=0;n<100;++n)rollTick(.5f);
    rollTick(.5f,3,start.repeated(7)+stop);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    for(int n=0;n<7;++n)rollTick(.5f);
    QCOMPARE(actuator.target_set,0.f);

    rollTick(.5f,3,start);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_ACTIVE));
    rollTick(.5f,3,start+overshootCommand(0x62,0,0,rollTestAxis));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(actuator.target_set,0.f);
    QCOMPARE(velocityFor(rollOtherAxis).enabled,rollOtherEnabled);
}

void FirmwareTests::rollHoldIgnoresRequestsForOtherAxis(){
    if(dualAttitudeEnabled)QSKIP("Applies to fixed-axis stabilization");
    auto &actuator=velocityFor(rollTestAxis);
    auto &other=velocityFor(rollOtherAxis);
    other.enabled=rollOtherEnabled;
    const auto previousOtherEnableCalls=enableCalls[rollOtherAxis];
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);
    for(int n=0;n<100;++n)rollTick(.2f);

    rollTick(.2f,3,tt::buildRollHold(TT_ROLL_HOLD_START,1,rollOtherAxis));
    rollTick(.2f,3,query);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(actuator.enabled,uint8_t(0));
    QVERIFY(!enablePending[rollTestAxis]);
    QCOMPARE(other.enabled,rollOtherEnabled);

    rollTick(.2f,3,rollHoldCommand(TT_ROLL_HOLD_START,1));
    rollTick(.2f,3,query);
    auto reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.axis,int(rollTestAxis));
    rollTick(.2f,3,tt::buildRollHold(TT_ROLL_HOLD_START,2,rollOtherAxis));
    rollTick(.2f,3,query);
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.axis,int(rollTestAxis));
    rollTick(.2f,3,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,rollOtherAxis));
    rollTick(.2f,3,query);
    reply=takeRollReply();
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(reply.axis,int(rollTestAxis));
    QCOMPARE(actuator.enabled,uint8_t(1));

    rollTick(.2f,3,rollHoldCommand(TT_ROLL_HOLD_STOP));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(actuator.enabled,uint8_t(0));
    QCOMPARE(other.enabled,rollOtherEnabled);
    QCOMPARE(enableCalls[rollOtherAxis],previousOtherEnableCalls);
}

void FirmwareTests::rollHoldCH0BenchKeepsCH2Disabled(){
    if(dualAttitudeEnabled||rollTestAxis!=0)QSKIP("Applies to fixed CH0 bench firmware");

    const auto start=rollHoldCommand(TT_ROLL_HOLD_START,2);
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);
    const auto previousCH2EnableCalls=enableCalls[2];
    setPosition(2,90.0);
    position.target=90.f;
    for(int n=0;n<100;++n)rollTick(.2f);

    velocity.enabled=1;
    rollTick(.2f,3,start);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(velocity0.enabled,uint8_t(0));
    QCOMPARE(velocity.enabled,uint8_t(1));

    velocity.enabled=0;
    enablePending[2]=true;
    rollTick(.2f,3,start);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(velocity0.enabled,uint8_t(0));
    QVERIFY(!enablePending[0]);
    QVERIFY(enablePending[2]);

    enablePending[2]=false;
    rollTick(.2f,3,start);
    rollTick(.2f,3,query);
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(velocity0.enabled,uint8_t(1));

    rollTick(.2f,3,overshootCommand(0x64,0,0,2));
    rollTick(.2f,3,overshootCommand(0x61,88.f,.25f,2));
    QCOMPARE(velocity.enabled,uint8_t(0));
    QVERIFY(!enablePending[2]);
    QCOMPARE(position.target,90.f);
    QCOMPARE(velocity.target_set,0.f);

    rollTick(.2f,3,rollHoldCommand(TT_ROLL_HOLD_STOP));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(velocity0.enabled,uint8_t(0));
    QCOMPARE(velocity.enabled,uint8_t(0));
    QCOMPARE(enableCalls[2],previousCH2EnableCalls);
}

void FirmwareTests::attitudeHoldBothAxesUseIndependentInputs_data(){
    QTest::addColumn<int>("ch0Attitude");
    QTest::addColumn<float>("ch0Angle");
    QTest::addColumn<float>("ch2Angle");
    QTest::newRow("ch0-roll-ch2-pitch")<<int(tt::RollHoldRoll)<<.2f<<-.4f;
    QTest::newRow("ch0-pitch-ch2-roll")<<int(tt::RollHoldPitch)<<-.4f<<.2f;
}

void FirmwareTests::attitudeHoldBothAxesUseIndependentInputs(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    QFETCH(int,ch0Attitude);
    QFETCH(float,ch0Angle);
    QFETCH(float,ch2Angle);
    const auto ch2Attitude=ch0Attitude==tt::RollHoldRoll?tt::RollHoldPitch:tt::RollHoldRoll;
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);
    const auto startCH0=tt::buildRollHold(TT_ROLL_HOLD_START,1,0,ch0Attitude);
    const auto startCH2=tt::buildRollHold(TT_ROLL_HOLD_START,1,2,ch2Attitude);
    const auto duplicate=tt::buildRollHold(TT_ROLL_HOLD_START,1,2,ch0Attitude);
    const auto stopCH0=tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0);
    const float roll=.2f,pitch=-.4f;

    for(int n=0;n<100;++n)attitudeTick(roll,pitch);
    attitudeTick(roll,pitch,3,startCH0);
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity.enabled,quint8(0));

    attitudeTick(roll,pitch,3,duplicate);
    attitudeTick(roll,pitch);
    auto replies=takeAttitudeReplies();
    QCOMPARE(replies[2].state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(replies[2].reason,quint8(TT_ROLL_HOLD_ATTITUDE_IN_USE));
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity.enabled,quint8(0));

    attitudeTick(roll,pitch,3,startCH2);
    for(int n=0;n<250;++n)attitudeTick(roll,pitch);
    takeAttitudeReplies();
    attitudeTick(roll,pitch,3,query);
    attitudeTick(roll,pitch);
    replies=takeAttitudeReplies();
    QVERIFY(replies[0].flags&TT_ROLL_HOLD_DUAL_AXIS);
    QVERIFY(replies[2].flags&TT_ROLL_HOLD_DUAL_AXIS);
    QCOMPARE(bool(replies[0].flags&TT_ROLL_HOLD_MEASURE_PITCH),ch0Attitude==tt::RollHoldPitch);
    QCOMPARE(bool(replies[2].flags&TT_ROLL_HOLD_MEASURE_PITCH),ch2Attitude==tt::RollHoldPitch);
    QCOMPARE(replies[0].state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(replies[2].state,quint8(TT_ROLL_HOLD_ACTIVE));
    QVERIFY(qAbs(replies[0].rollDeg-ch0Angle)<.000001);
    QVERIFY(qAbs(replies[2].rollDeg-ch2Angle)<.000001);
    QVERIFY(qAbs(velocity0.target_set+ch0Angle)<.000001f);
    QVERIFY(qAbs(velocity.target_set+ch2Angle)<.000001f);

    attitudeTick(roll,pitch,3,stopCH0);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity.enabled,quint8(1));
    QCOMPARE(velocity0.target_set,0.f);
    QVERIFY(qAbs(velocity.target_set+ch2Angle)<.000001f);

    attitudeTick(roll,pitch,3,startCH0);
    QCOMPARE(velocity0.enabled,quint8(1));
    attitudeTick(roll,pitch,1,query); // Coarse navigation is invalid for both sources.
    attitudeTick(roll,pitch,1);
    replies=takeAttitudeReplies();
    for(const auto axis:{0,2}){
        QCOMPARE(replies[axis].state,quint8(TT_ROLL_HOLD_FAULT));
        QCOMPARE(replies[axis].reason,quint8(TT_ROLL_HOLD_INS_LOST));
        QVERIFY(!(replies[axis].flags&TT_ROLL_HOLD_READY));
        QCOMPARE(velocityFor(axis).enabled,quint8(0));
        QCOMPARE(velocityFor(axis).target_set,0.f);
    }

    for(int n=0;n<120;++n)attitudeTick(roll,pitch);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity.enabled,quint8(0));
}

void FirmwareTests::attitudeHoldKeepsIndependentRateLimits(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    const auto startCH0=tt::buildRollHold(TT_ROLL_HOLD_START,2,0,tt::RollHoldRoll,50);
    const auto startCH2=tt::buildRollHold(TT_ROLL_HOLD_START,2,2,tt::RollHoldPitch,1);
    const auto query=rollHoldCommand(TT_ROLL_HOLD_QUERY);
    const float roll=8.f,pitch=-3.f;
    for(int n=0;n<100;++n)attitudeTick(roll,pitch);
    attitudeTick(roll,pitch,3,startCH0);
    attitudeTick(roll,pitch,3,startCH2);
    for(int n=0;n<2550;++n){
        const float previousCH0=velocity0.target_set,previousCH2=velocity.target_set;
        attitudeTick(roll,pitch);
        QVERIFY(velocity0.target_set-previousCH0<=.002001f);
        QVERIFY(previousCH2-velocity.target_set<=.002001f);
        QVERIFY(velocity0.target_set<=5.f);
        QVERIFY(velocity.target_set>=-.1f);
    }
    takeAttitudeReplies();
    attitudeTick(roll,pitch,3,query);
    attitudeTick(roll,pitch);
    const auto replies=takeAttitudeReplies();
    QCOMPARE(replies[0].state,quint8(TT_ROLL_HOLD_ACTIVE));
    QCOMPARE(replies[2].state,quint8(TT_ROLL_HOLD_ACTIVE));
    QVERIFY(replies[0].flags&tt::RollHoldRateConfig);
    QVERIFY(replies[2].flags&tt::RollHoldRateConfig);
    QCOMPARE(replies[0].rateLimitDps,5.0);
    QVERIFY(qAbs(replies[2].rateLimitDps-.1)<.000001);
    QCOMPARE(velocity0.target_set,5.f);
    QVERIFY(qAbs(velocity.target_set+.1f)<.000001f);
    QCOMPARE(replies[0].commandDps,5.0);
    QVERIFY(qAbs(replies[2].commandDps+.1)<.000001);

    // Increasing the speed limit must not change the proportional correction near level.
    for(int n=0;n<2600;++n)attitudeTick(.04f,-.06f);
    QVERIFY(qAbs(velocity0.target_set-.04f)<.000001f);
    QVERIFY(qAbs(velocity.target_set+.06f)<.000001f);

    // A new session with the legacy request returns to the default rate.
    attitudeTick(roll,pitch,3,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
    attitudeTick(roll,pitch,3,tt::buildRollHold(TT_ROLL_HOLD_START,2,0));
    takeAttitudeReplies();
    for(int n=0;n<520;++n)attitudeTick(roll,pitch);
    attitudeTick(roll,pitch,3,query);
    attitudeTick(roll,pitch);
    const auto restarted=takeAttitudeReplies();
    QCOMPARE(restarted[0].rateLimitDps,1.0);
    QCOMPARE(velocity0.target_set,1.f);
    QVERIFY(qAbs(restarted[2].rateLimitDps-.1)<.000001);
    QVERIFY(qAbs(velocity.target_set+.1f)<.000001f);
}

void FirmwareTests::attitudeHoldRejectsInvalidRate(){
    for(int n=0;n<100;++n)rollTick(.4f);
    const auto priorEnableCalls=enableCalls[rollTestAxis];
    QByteArray request=rollHoldCommand(TT_ROLL_HOLD_START,1);
    request[10]=char(51);
    request[11]=char(tt::sum(request,2,11));
    rollTick(.4f,3,request);
    rollTick(.4f,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    QCOMPARE(takeRollReply().state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(velocityFor(rollTestAxis).target_set,0.f);
    QCOMPARE(enableCalls[rollTestAxis],priorEnableCalls);
    QVERIFY(!enablePending[rollTestAxis]);
}

void FirmwareTests::attitudeHoldKeepsIndependentGains(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    const auto query=tt::buildRollHoldGainQuery();
    const auto startCH0=tt::buildRollHold(TT_ROLL_HOLD_START,2,0,tt::RollHoldRoll,50,6);
    const auto startCH2=tt::buildRollHold(TT_ROLL_HOLD_START,2,2,tt::RollHoldPitch,15,18);
    const float roll=2.f,pitch=-.4f;
    for(int n=0;n<100;++n)attitudeTick(roll,pitch);
    attitudeTick(roll,pitch,3,query);
    attitudeTick(roll,pitch);
    const auto ready=takeAttitudeReplies();
    for(int axis:{0,2}){
        QVERIFY(ready[axis].gainSupported);
        QCOMPARE(ready[axis].state,quint8(TT_ROLL_HOLD_OFF));
        QCOMPARE(ready[axis].kpPerSecond,1.0);
    }

    attitudeTick(roll,pitch,3,startCH0);
    attitudeTick(roll,pitch,3,startCH2);
    for(int n=0;n<680;++n)attitudeTick(roll,pitch);
    takeAttitudeReplies();
    attitudeTick(roll,pitch,3,query);
    attitudeTick(roll,pitch);
    const auto active=takeAttitudeReplies();
    for(int axis:{0,2}){
        QVERIFY(active[axis].gainSupported);
        QCOMPARE(active[axis].state,quint8(TT_ROLL_HOLD_ACTIVE));
    }
    QCOMPARE(active[0].kpPerSecond,.6);
    QCOMPARE(active[2].kpPerSecond,1.8);
    QVERIFY(qAbs(active[0].commandDps-1.2)<.000001);
    QVERIFY(qAbs(active[2].commandDps+.72)<.000001);
    QVERIFY(qAbs(velocity0.target_set-1.2f)<.000001f);
    QVERIFY(qAbs(velocity.target_set+.72f)<.000001f);

    for(int n=0;n<800;++n)attitudeTick(.2f,-2.f);
    QVERIFY(qAbs(velocity0.target_set-.12f)<.000001f);
    QCOMPARE(velocity.target_set,-1.5f);

    // A legacy status reader still receives v1, and a legacy start uses the default gain.
    attitudeTick(.2f,-2.f,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    attitudeTick(.2f,-2.f);
    const auto legacy=takeAttitudeReplies();
    for(int axis:{0,2}){
        QVERIFY(!legacy[axis].gainSupported);
        QCOMPARE(legacy[axis].state,quint8(TT_ROLL_HOLD_ACTIVE));
    }
    attitudeTick(.2f,-2.f,3,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
    attitudeTick(.2f,-2.f,3,tt::buildRollHold(TT_ROLL_HOLD_START,2,0));
    for(int n=0;n<120;++n)attitudeTick(.2f,-2.f);
    takeAttitudeReplies();
    attitudeTick(.2f,-2.f,3,query);
    attitudeTick(.2f,-2.f);
    const auto restarted=takeAttitudeReplies();
    for(int axis:{0,2})QVERIFY(restarted[axis].gainSupported);
    QCOMPARE(restarted[0].kpPerSecond,1.0);
    QCOMPARE(restarted[2].kpPerSecond,1.8);
    QVERIFY(qAbs(velocity0.target_set-.2f)<.000001f);
    QCOMPARE(velocity.target_set,-1.5f);
}

void FirmwareTests::attitudeHoldAppliesAndReportsExtendedLimits(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    const float roll=1.5f,pitch=-1.4f;
    for(int n=0;n<100;++n)attitudeTick(roll,pitch);
    const auto start0=tt::buildRollHold(TT_ROLL_HOLD_START,2,0,tt::RollHoldRoll,100,100);
    const auto start2=tt::buildRollHold(TT_ROLL_HOLD_START,2,2,tt::RollHoldPitch,100,100);
    for(int field:{9,10}){
        auto invalid=start0;
        invalid[field]=char(field==9?202:101);
        invalid[11]=char(tt::sum(invalid,2,11));
        attitudeTick(roll,pitch,3,invalid);
        QCOMPARE(velocity0.enabled,quint8(0));
        QVERIFY(!enablePending[0]);
    }
    attitudeTick(roll,pitch,3,start0);
    attitudeTick(roll,pitch,3,start2);
    for(int n=0;n<5100;++n){
        const float prior0=velocity0.target_set,prior2=velocity.target_set;
        attitudeTick(roll,pitch);
        QVERIFY(qAbs(velocity0.target_set-prior0)<=.002001f);
        QVERIFY(qAbs(velocity.target_set-prior2)<=.002001f);
    }
    takeAttitudeReplies();
    attitudeTick(roll,pitch,3,rollHoldCommand(TT_ROLL_HOLD_QUERY));
    attitudeTick(roll,pitch);
    const auto active=takeAttitudeReplies();
    for(int axis:{0,2}){
        QVERIFY(active[axis].extendedRange);
        QCOMPARE(active[axis].state,quint8(TT_ROLL_HOLD_ACTIVE));
        QCOMPARE(active[axis].rateLimitDps,10.0);
        QCOMPARE(active[axis].kpPerSecond,10.0);
    }
    QCOMPARE(active[0].commandDps,10.0);
    QCOMPARE(active[2].commandDps,-10.0);
    attitudeTick(roll,pitch,3,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
    QCOMPARE(velocity0.enabled,quint8(0));
    QVERIFY(velocity.enabled);
}

void FirmwareTests::attitudeHoldAppliesWideLimitsAndReportsInertialAttitude(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    const auto query=tt::buildRollHoldWideQuery();
    const auto start0=tt::buildRollHold(TT_ROLL_HOLD_START,2,0,tt::RollHoldRoll,500,500);
    const auto start2=tt::buildRollHold(TT_ROLL_HOLD_START,2,2,tt::RollHoldPitch,500,500);
    const float gyro[3]={0.f,0.f,0.f};
    constexpr float roll=6.25f,pitch=-5.5f;
    const auto insTick=[&](const QByteArray &command=QByteArray()){
        Binary_UpdateInsFrame(roll,pitch,gyro,4,quint8(tick+1),tick+1);
        overshootTick(command);
    };
    for(int n=0;n<120;++n)insTick();
    tx.clear();
    insTick(query);
    for(int n=0;n<60;++n)insTick();
    tt::Parser parser;
    bool gotAttitude=false;
    for(const auto &packet:parser.feed(tx))if(packet.kind==tt::Packet::InsAttitude){
        const auto &attitude=packet.insAttitude;
        QVERIFY(attitude.valid);
        QCOMPARE(attitude.rollDeg,double(roll));
        QCOMPARE(attitude.pitchDeg,double(pitch));
        QCOMPARE(attitude.sequence,quint8(attitude.tick));
        QCOMPARE(attitude.navStatus,quint8(4));
        gotAttitude=true;
    }
    QVERIFY(gotAttitude);
    tx.clear();
    for(int n=0;n<80;++n)overshootTick();
    bool gotInvalid=false;
    for(const auto &packet:parser.feed(tx))if(packet.kind==tt::Packet::InsAttitude&&!packet.insAttitude.valid)
        gotInvalid=true;
    QVERIFY(gotInvalid);

    for(int n=0;n<110;++n)insTick();
    for(int offset:{10,12}){
        auto invalid=start0;
        const quint16 tooHigh=offset==10?quint16(tt::RollHoldMaxRateTenths+1):quint16(tt::RollHoldMaxKpTenths+1);
        qToLittleEndian<quint16>(tooHigh,reinterpret_cast<uchar*>(invalid.data()+offset));
        invalid[14]=char(tt::sum(invalid,2,14));
        insTick(invalid);
        QCOMPARE(velocity0.enabled,quint8(0));
        QVERIFY(!enablePending[0]);
    }
    insTick(start0);
    insTick(start2);
    for(int n=0;n<26000;++n){
        const float before=velocity0.target_set;
        insTick();
        QVERIFY(qAbs(velocity0.target_set-before)<=.002005f);
    }
    tx.clear();
    insTick(query);
    insTick();
    const auto active=takeAttitudeReplies();
    for(int axis:{0,2}){
        QCOMPARE(active[axis].protocolVersion,quint8(4));
        QCOMPARE(active[axis].state,quint8(TT_ROLL_HOLD_ACTIVE));
        QCOMPARE(active[axis].rateLimitDps,50.0);
        QCOMPARE(active[axis].kpPerSecond,50.0);
    }
    QCOMPARE(active[0].commandDps,50.0);
    QCOMPARE(active[2].commandDps,-50.0);
}

void FirmwareTests::attitudeHoldRejectsInvalidGain_data(){
    QTest::addColumn<int>("kpTenths");
    QTest::newRow("zero")<<0;
    QTest::newRow("one-above-maximum")<<21;
}

void FirmwareTests::attitudeHoldRejectsInvalidGain(){
    QFETCH(int,kpTenths);
    for(int n=0;n<100;++n)rollTick(.4f);
    const auto priorEnableCalls=enableCalls[rollTestAxis];
    auto request=tt::buildRollHold(TT_ROLL_HOLD_START,1,rollTestAxis,tt::RollHoldRoll,10,10);
    QCOMPARE(request.size(),12);
    request[9]=char(kpTenths<<1);
    request[11]=char(tt::sum(request,2,11));
    rollTick(.4f,3,request);
    rollTick(.4f,3,tt::buildRollHoldGainQuery());
    const auto reply=takeRollReply();
    QVERIFY(reply.gainSupported);
    QCOMPARE(reply.state,quint8(TT_ROLL_HOLD_OFF));
    QCOMPARE(velocityFor(rollTestAxis).target_set,0.f);
    QCOMPARE(enableCalls[rollTestAxis],priorEnableCalls);
    QVERIFY(!enablePending[rollTestAxis]);
}

void FirmwareTests::attitudeHoldStopPreemptsOnlySameAxis(){
    if(!dualAttitudeEnabled)QSKIP("Applies to firmware with dual-axis stabilization");
    const auto startCH0=tt::buildRollHold(TT_ROLL_HOLD_START,1,0,tt::RollHoldRoll);
    const auto startCH2=tt::buildRollHold(TT_ROLL_HOLD_START,1,2,tt::RollHoldPitch);
    const auto stopCH0=tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0);
    const float roll=.2f,pitch=-.4f;
    for(int n=0;n<100;++n)attitudeTick(roll,pitch);

    // Stopping idle CH0 must not discard a queued CH2 start.
    attitudeTick(roll,pitch,3,startCH2+stopCH0);
    for(int n=0;n<4;++n)attitudeTick(roll,pitch);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity.enabled,quint8(1));

    attitudeTick(roll,pitch,3,startCH0+stopCH0);
    for(int n=0;n<4;++n)attitudeTick(roll,pitch);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity.enabled,quint8(1));

    attitudeTick(roll,pitch,3,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,2));
    QCOMPARE(velocity.enabled,quint8(0));
}

void FirmwareTests::rawPositionScaleAndHostParsing(){
    // Exercise channels independently: CH0/CH2 use 25 bits, CH1 retains 24 bits.
    const quint32 counts[2][6]={{0,1,8388608,16777216,25165824,33554431},
                                {0,1,4194304,8388608,12582912,16777215}};
    const double expected[2][6]={{0,.00001,90,180,270,359.99999},
                                 {0,.00002,90,180,270,359.99998}};
    tt::Parser parser;
    for(int axis=0;axis<3;++axis)for(int n=0;n<6;++n){
        const int row=axis==1?1:0;
        tx.clear();for(auto &e:encoders){e.position=0;++e.sample_seq;}
        encoders[axis].position=counts[row][n];
        tick+=10;Binary_AfterControl(1);
        bool seen=false;for(const auto &packet:parser.feed(tx))if(packet.kind==tt::Packet::Feedback){
            seen=true;
            for(int ch=0;ch<3;++ch)
                QVERIFY(qAbs(packet.telemetry.position[ch]-(ch==axis?expected[row][n]:0.0))<.0000001);
        }
        QVERIFY(seen);
    }
}
void FirmwareTests::simultaneousAxisControlAndEnable(){
    QString error;std::array<tt::AxisCommand,3>a;
    encoders[0].position=4194304;encoders[2].position=8388608;
    a[0].opcode=0x64;deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(velocity0.enabled,uint8_t(1));QCOMPARE(velocity.enabled,uint8_t(0));
    QCOMPARE(position0.target,45.f);QCOMPARE(position.target,0.f);
    a[2].opcode=0x64;deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(velocity0.enabled,uint8_t(1));QCOMPARE(velocity.enabled,uint8_t(1));QCOMPARE(position.target,90.f);
    a[0].opcode=a[2].opcode=0x69;a[0].p1=11;a[0].p2=3;a[2].p1=-7;a[2].p2=5;
    deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(velocity0.target_set,11.f);QCOMPARE(velocity.target_set,-7.f);
    QCOMPARE(commandedAcceleration0,3.f);QCOMPARE(commandedAcceleration,5.f);
    QCOMPARE(Binary_VelocityMode(0),uint8_t(1));QCOMPARE(Binary_VelocityMode(2),uint8_t(1));
    a={};a[0].opcode=0x65;deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(velocity0.enabled,uint8_t(0));QCOMPARE(velocity0.target_set,0.f);
    QCOMPARE(velocity.enabled,uint8_t(1));QCOMPARE(velocity.target_set,-7.f);
}
void FirmwareTests::simultaneousAxisPositionTargets(){
    QString error;velocity0.enabled=velocity.enabled=1;
    encoders[0].position=4194304;encoders[2].position=8388608;
    std::array<tt::AxisCommand,3>a;a[0].opcode=0x63;a[0].p1=-15;a[0].p2=2;
    a[2].opcode=0x63;a[2].p1=30;a[2].p2=6;
    deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(position0.target,30.f);QCOMPARE(position.target,120.f);
    QCOMPARE(position0.vmax,2.f);QCOMPARE(position.vmax,6.f);
    QCOMPARE(Binary_VelocityMode(0),uint8_t(0));QCOMPARE(Binary_VelocityMode(2),uint8_t(0));
    a={};a[0].opcode=0x69;a[0].p1=1;a[0].p2=4;
    deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(Binary_VelocityMode(0),uint8_t(1));QCOMPARE(Binary_VelocityMode(2),uint8_t(0));
    QCOMPARE(position.target,120.f);QCOMPARE(velocity.target_set,0.f);
}
void FirmwareTests::axisParametersAndPidRemainIndependent(){
    QString error;
    for(int selector=1;selector<=5;++selector){
        deliverAxes(tt::buildMotionParameter(1,selector,selector+1,&error));
        deliverAxes(tt::buildMotionParameter(3,selector,selector+11,&error));
    }
    QCOMPARE(position0.vmax,2.f);QCOMPARE(position0.acc,3.f);QCOMPARE(position0.dec,4.f);QCOMPARE(position0.jerk,5.f);
    QCOMPARE(position.vmax,12.f);QCOMPARE(position.acc,13.f);QCOMPARE(position.dec,14.f);QCOMPARE(position.jerk,15.f);
    QCOMPARE(commandedAcceleration0,6.f);QCOMPARE(commandedAcceleration,16.f);
    deliverAxes(tt::buildFinePid(1,false,.001,.02,.003,&error));
    deliverAxes(tt::buildFinePid(3,false,.004,.05,.006,&error));
    deliverAxes(tt::buildFinePid(1,true,1,2,3,&error));
    deliverAxes(tt::buildFinePid(3,true,4,5,6,&error));
    QCOMPARE(velocityPid[0][0],.001f);QCOMPARE(velocityPid[0][1],.02f);QCOMPARE(velocityPid[0][2],.003f);
    QCOMPARE(velocityPid[2][0],.004f);QCOMPARE(velocityPid[2][1],.05f);QCOMPARE(velocityPid[2][2],.006f);
    for(int i=0;i<3;++i){QCOMPARE(positionPid[0][i],float(i+1));QCOMPARE(positionPid[2][i],float(i+4));}
    // Unsupported CH1 extension must not alter either supported axis.
    deliverAxes(tt::buildMotionParameter(2,2,99,&error));
    QCOMPARE(position0.acc,3.f);QCOMPARE(position.acc,13.f);
}
void FirmwareTests::stopPreservesOtherAxisQueuedMotion(){
    QString error;velocity0.enabled=velocity.enabled=1;
    std::array<tt::AxisCommand,3>a;a[0].opcode=a[2].opcode=0x69;a[0].p2=3;a[2].p2=5;
    // Fill all seven regular queue slots, then use the independent stop mailbox.
    for(int i=1;i<=7;++i){a[0].p1=i;a[2].p1=-i;rx=tt::buildControl(a,fixedContract(),&error);Binary_Task();}
    a={};a[0].opcode=0x62;rx=tt::buildControl(a,fixedContract(),&error);Binary_Task();
    for(int i=1;i<=7;++i){
        Binary_BeforeControlAxes();QCOMPARE(velocity0.enabled,uint8_t(0));QCOMPARE(velocity0.target_set,0.f);
        QCOMPARE(velocity.enabled,uint8_t(1));QCOMPARE(velocity.target_set,float(-i));
    }
    QCOMPARE(commandedAcceleration0,0.f);QCOMPARE(commandedAcceleration,5.f);
}
void FirmwareTests::rejectedFrameChangesNeitherAxis(){
    QString error;velocity.enabled=1;velocity.target_set=2;
    std::array<tt::AxisCommand,3>a;a[0].opcode=a[2].opcode=0x69;a[0].p1=10;a[2].p1=20;a[0].p2=a[2].p2=5;
    deliverAxes(tt::buildControl(a,fixedContract(),&error));
    QCOMPARE(velocity0.enabled,uint8_t(0));QCOMPARE(velocity0.target_set,0.f);
    QCOMPARE(velocity.enabled,uint8_t(1));QCOMPARE(velocity.target_set,2.f);
    QCOMPARE(commandedAcceleration0,0.f);QCOMPARE(commandedAcceleration,0.f);
}
void FirmwareTests::axisDebugReportsOwnParametersAndErrors(){
    QString error;std::array<tt::AxisCommand,3>a;a[0].opcode=0x69;a[0].p1=10;a[0].p2=5;
    deliverAxes(tt::buildControl(a,fixedContract(),&error)); // CH0 is disabled: error 4 belongs to CH0.
    position0.target=40;position0.acc=3.25f;position.target=80;position.acc=8.5f;
    velocity0.vel_dps=1.5f;velocity.vel_dps=-2.5f;velocity0.out_v=.25f;velocity.out_v=-.5f;
    velocity.enabled=1;
    for(tick=1;tick<=120;++tick){for(auto &e:encoders)++e.sample_seq;Binary_AfterControlAxes();}
    tt::Parser parser;bool seen0=false,seen2=false,seenFeedback=false;
    for(const auto &packet:parser.feed(tx)){
        if(packet.kind==tt::Packet::Debug){
            const auto d=packet.debug;
            if(d.axis==0){seen0=true;QCOMPARE(d.target,40.0);QCOMPARE(d.acc,3.25);QCOMPARE(d.lastError,quint8(4));QCOMPARE(d.enabled,quint8(0));}
            else if(d.axis==2){seen2=true;QCOMPARE(d.target,80.0);QCOMPARE(d.acc,8.5);QCOMPARE(d.lastError,quint8(0));QCOMPARE(d.enabled,quint8(1));}
            else QFAIL("Debug packet identifies unsupported control axis");
        }else if(packet.kind==tt::Packet::Feedback){
            seenFeedback=true;QCOMPARE(packet.telemetry.auxiliary[0],.25);QCOMPARE(packet.telemetry.auxiliary[2],-.5);
            QVERIFY(!(packet.telemetry.status[0]&0x20));QVERIFY(packet.telemetry.status[2]&0x20);
        }
    }
    QVERIFY(seen0);QVERIFY(seen2);QVERIFY(seenFeedback);
}
void FirmwareTests::axisDebugWirePreservesLegacyPayload(){
    TT_Debug d={};d.tick=123;d.sequence=7;d.target=45;d.reference_position=44.5f;d.acc=2.5f;d.enabled=1;d.last_error=4;
    uint8_t legacy[TT_DEBUG_SIZE],axisBytes[TT_DEBUG_AXIS_SIZE];TT_EncodeDebug(legacy,&d);
    for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
        TT_EncodeDebugAxis(axisBytes,&d,axis);
        QCOMPARE(axisBytes[3],uint8_t(3));QCOMPARE(axisBytes[4],uint8_t(89));QCOMPARE(axisBytes[5],uint8_t(0));QCOMPARE(axisBytes[87],axis);
        for(int i=0;i<87;++i)if(i!=3&&i!=4)QCOMPARE(axisBytes[i],legacy[i]);
        uint8_t checksum=0;for(int i=2;i<88;++i)checksum=uint8_t(checksum+axisBytes[i]);QCOMPARE(axisBytes[88],checksum);
        tt::Parser parser;const QByteArray bytes(reinterpret_cast<const char *>(axisBytes),TT_DEBUG_AXIS_SIZE);
        QVERIFY(parser.feed(bytes.left(88)).isEmpty());const auto packets=parser.feed(bytes.right(1));
        QCOMPARE(packets.size(),1);QCOMPARE(packets[0].debug.axis,axis);QCOMPARE(packets[0].debug.target,45.0);QCOMPARE(packets[0].debug.acc,2.5);
    }
    tt::Parser parser;const auto packets=parser.feed(QByteArray(reinterpret_cast<const char *>(legacy),TT_DEBUG_SIZE));
    QCOMPARE(packets.size(),1);QCOMPARE(packets[0].debug.axis,quint8(2));
}
void FirmwareTests::stopCancelsOnlyItsOwnQueuedParameters(){
    QString error;
    rx=tt::buildMotionParameter(1,2,99,&error)+tt::buildMotionParameter(3,2,8,&error);Binary_Task();
    std::array<tt::AxisCommand,3>a;a[0].opcode=0x62;rx=tt::buildControl(a,fixedContract(),&error);Binary_Task();
    Binary_BeforeControlAxes();Binary_BeforeControlAxes();
    QCOMPARE(position0.acc,0.f);QCOMPARE(position.acc,8.f);
}

void FirmwareTests::pidStorageOnlineSaveAndBootLoad(){
    QString error;deliverAxes(tt::buildFinePid(1,false,.4,.44,0,&error));
    deliverAxes(tt::buildFinePid(1,true,5,0,15,&error));
    deliverAxes(tt::buildFinePid(3,false,.2,.3,0,&error));
    QCOMPARE(pid_mock_erases,0u);QCOMPARE(velocityPid[0][0],.4f);
    deliverAxes(tt::buildPidStorage(1,1,0x12345678,2));
    QCOMPARE(pid_mock_erases,0u);Binary_PersistenceTask();QCOMPARE(pid_mock_erases,0u);
    mainProgressTick=0;flashActiveAtMainProgress=false;
    tick=2;Binary_PersistenceTask();QVERIFY(pid_mock_programs>0u);
    QCOMPARE(mainProgressTick,quint32(2));
    QVERIFY(flashActiveAtMainProgress);
    QCOMPARE(Binary_PersistenceActive(),quint8(0));
    Binary_AfterControlAxes();tt::Parser parser;auto packets=parser.feed(tx);bool found=false;
    for(const auto &p:packets)if(p.kind==tt::Packet::Storage){found=true;QCOMPARE(p.storage.token,quint32(0x12345678));QCOMPARE(p.storage.axis,quint8(0));QCOMPARE(p.storage.result,quint8(0));QCOMPARE(p.storage.operation,quint8(1));QCOMPARE(p.storage.savedMask,quint8(1));QCOMPARE(p.storage.loadedMask,quint8(0));QCOMPARE(p.storage.savedSections,quint8(1));QCOMPARE(p.storage.loadedSections,quint8(0));QCOMPARE(p.storage.pid[0],double(.4f));QCOMPARE(p.storage.pid[5],15.);}
    QVERIFY(found);
    // Simulate controller default initialization before a reboot. Unsaved CH2 must stay default.
    std::memset(velocityPid,0,sizeof(velocityPid));std::memset(positionPid,0,sizeof(positionPid));Binary_Init();
    QCOMPARE(velocityPid[0][0],.4f);QCOMPARE(velocityPid[0][1],.44f);QCOMPARE(positionPid[0][2],15.f);QCOMPARE(velocityPid[2][0],0.f);
    QCOMPARE(velocity0.enabled,uint8_t(0));QCOMPARE(velocity.enabled,uint8_t(0));
    PIDStore_Status st;PIDStore_GetStatus(&st);QCOMPARE(st.loaded_mask,uint8_t(1));QCOMPARE(st.boot_generation,uint32_t(1));
}
void FirmwareTests::directionFlashSaveAndBootLoad(){
    auto configure=[&](quint8 operation,quint8 sign){
        deliverLimitAxes(directionRequest(operation,3,sign));
        Binary_AfterControlAxes();
        tx.clear();
    };
    configure(0xc8,2);
    QVERIFY(!FPGA_IO_DirectionsMatchedAxis(2));
    deliverAxes(tt::buildPidStorage(3,5,1,1));
    QCOMPARE(takeStorageReply().result,quint8(3));
    QCOMPARE(pid_mock_erases,0u);
    configure(0xc9,1);
    QVERIFY(FPGA_IO_DirectionsMatchedAxis(2));
    encoders[2].position=24000u;
    deliverLimitAxes(zeroRequest());
    Binary_AfterControlAxes();
    QCOMPARE(encoders[2].mechanical_zero,24000u);
    deliverLimitAxes(tt::buildProtectionThreshold(3,true,tt::ProtectionType::Speed,2.));
    Binary_AfterControlAxes();
    deliverAxes(tt::buildFinePid(3,false,.4,.44,0,nullptr));
    QCOMPARE(velocityPid[2][0],.4f);
    tx.clear();
    deliverAxes(tt::buildPidStorage(3,5,2,5));
    tick+=2;
    Binary_PersistenceTask();
    const auto saved=takeStorageReply();
    QCOMPARE(saved.result,quint8(0));
    QCOMPARE(saved.savedSections,quint8(16));
    QVERIFY(pid_mock_programs>0u);

    // Reset FPGA state as at power-on, while retaining only the Flash slots.
    daDirection=defaultDaDirection;
    measurementDirection=defaultMeasurementDirection;
    encoders[2].direction_reversed=0;
    encoders[2].mechanical_zero=0;
    velocityPid[2][0]=0.f;
    Binary_Init();
    QCOMPARE(daDirection[0],quint8(1));
    QCOMPARE(measurementDirection[0],quint8(1));
    QVERIFY(FPGA_IO_DirectionsMatchedAxis(2));
    QCOMPARE(encoders[2].mechanical_zero,0u);
    QCOMPARE(velocityPid[2][0],0.f);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity.enabled,quint8(0));
    deliverLimitAxes(directionQuery(3,0x5342));
    Binary_AfterControlAxes();
    QCOMPARE(tx,directionReply(3,TT_DIRECTION_OK,0,2,1,false,0x5342));
    tx.clear();
    deliverLimitAxes(tt::buildProtectionQuery(3,0x5342));
    Binary_AfterControlAxes();
    QCOMPARE(tx,protectionReply(3,TT_PROTECTION_OK,0,TT_PROTECTION_NO_ALARM,0,0,0,0x5342));
    tx.clear();
    deliverLimitAxes(tt::buildPidStorage(3,0,3));
    const auto queried=takeStorageReply();
    QCOMPARE(queried.savedSections,quint8(16));
    QCOMPARE(queried.loadedSections,quint8(16));
}
void FirmwareTests::mechanicalZeroAndAngleLimitsFlashRestore_data(){
    QTest::addColumn<int>("startupAngleSteps");
    QTest::addColumn<bool>("upperEnabled");
    QTest::addColumn<quint16>("firstSequence");
    QTest::newRow("exact-zero")<<0<<true<<quint16(0);
    QTest::newRow("at-upper-bound")<<1<<true<<quint16(50000);
    QTest::newRow("beyond-upper-bound")<<2<<true<<quint16(61);
    QTest::newRow("beyond-lower-only-bound")<<-2<<false<<quint16(1000);
}
void FirmwareTests::mechanicalZeroAndAngleLimitsFlashRestore(){
    QFETCH(int,startupAngleSteps);
    QFETCH(bool,upperEnabled);
    QFETCH(quint16,firstSequence);
    constexpr quint32 mask=FPGA_IO_ENC_CONTROL_POSITION_MASK;
    constexpr quint32 countsPerStep=1048576u; // Exactly 11.25 degrees.
    constexpr quint32 referenceZero=3u*countsPerStep;
#if FPGA_IO_CH2_BISS18_NORMALIZE
    constexpr quint32 rawAtZero=(FPGA_IO_CH2_ZERO_COUNT-referenceZero)&mask;
    constexpr quint32 normalizedRaw=(rawAtZero>>FPGA_IO_BISS_TO_CONTROL_SHIFT)<<FPGA_IO_BISS_TO_CONTROL_SHIFT;
    constexpr quint32 baseZero=(FPGA_IO_CH2_ZERO_COUNT-normalizedRaw)&mask;
#else
    constexpr quint32 baseZero=referenceZero;
#endif
    constexpr qint32 lower=-1125000;
    const qint32 upper=upperEnabled?1125000:0;
    const quint8 flags=upperEnabled?TT_LIMIT_LOWER|TT_LIMIT_UPPER:TT_LIMIT_LOWER;
    const auto checkReply=[&](const QByteArray &request,const QByteArray &expected){
        tx.clear();
        deliverLimitAxes(request);
        Binary_AfterControlAxes();
        QVERIFY(tx.contains(expected));
    };

    encoders[0].position=countsPerStep;
    checkReply(zeroRequest(1),zeroReply(1,TT_ZERO_OK));
    encoders[2].position=baseZero;
    checkReply(zeroRequest(),zeroReply(3,TT_ZERO_OK));
    checkReply(directionRequest(0xc8,3,2),directionReply(3,TT_DIRECTION_OK,0xc8,2,2,true));
    checkReply(directionRequest(0xc9,3,1),directionReply(3,TT_DIRECTION_OK,0xc9,2,1,false));
    QCOMPARE(encoders[2].mechanical_zero,(0u-baseZero)&mask);
    checkReply(tt::buildAngleLimitBound(3,true,tt::AngleLimitBound::Lower,-11.25),
               limitReply(3,TT_LIMIT_OK,TT_LIMIT_LOWER,TT_LIMIT_NO_ALARM,lower,0,0));
    if(upperEnabled){
        checkReply(tt::buildAngleLimitBound(3,true,tt::AngleLimitBound::Upper,11.25),
                   limitReply(3,TT_LIMIT_OK,flags,TT_LIMIT_NO_ALARM,lower,upper,0));
    }

    // Both directions and zero must be saved before the limits can use them.
    tx.clear();
    const quint32 revision=upperEnabled?5u:4u;
    deliverLimitAxes(tt::buildPidStorage(3,3,0x1456,revision));
    QCOMPARE(takeStorageReply().result,quint8(7));
    QCOMPARE(pid_mock_erases,0u);
    const auto saveSection=[&](int operation,quint8 sections){
        deliverLimitAxes(tt::buildPidStorage(3,operation,quint32(operation),revision));
        tick+=2;
        Binary_PersistenceTask();
        const auto saved=takeStorageReply();
        QCOMPARE(saved.result,quint8(0));
        QCOMPARE(saved.savedSections,sections);
        QCOMPARE(saved.loadedSections,quint8(0));
    };
    saveSection(5,16);
    saveSection(2,18);
    saveSection(3,22);
    QVERIFY(pid_mock_programs>0u);

    // Restart at a different physical position if the axis moved while off.
    // This synthetic count is in the build's default direction before restoration.
    tick=0;
    velocity={};
    position={};
    daDirection=defaultDaDirection;
    measurementDirection=defaultMeasurementDirection;
    std::memset(encoders,0,sizeof(encoders));
    const quint32 relativeCount=quint32(qint64(startupAngleSteps)*countsPerStep)&mask;
    encoders[2].position=(baseZero-relativeCount)&mask;
    Binary_Init();
    QCOMPARE(encoders[0].mechanical_zero,0u);
    QCOMPARE(encoders[2].mechanical_zero,(0u-baseZero)&mask);
    QCOMPARE(daDirection[2],quint8(2));
    QCOMPARE(measurementDirection[2],quint8(1));
    QCOMPARE(velocity.enabled,quint8(0));

    // An online indication alone is insufficient. Even a first good sample
    // delayed past the continuity window must still establish the limit state.
    encoders[2].online=1;
    encoders[2].status=3;
    const auto enable=overshootCommand(0x64);
    deliverAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));
    for(int i=0;i<25;++i){
        ++tick;
        Binary_BeforeControlAxes();
    }
    deliverAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));

    encoders[2].status=0xbu;
    encoders[2].sample_seq=firstSequence;
    Binary_BeforeControlAxes();
    QCOMPARE(FPGA_IO_ENC_Position(2),relativeCount);
    QCOMPARE(velocity.enabled,quint8(0));
    const quint8 alarm=startupAngleSteps>0?TT_LIMIT_UPPER_ALARM:
        startupAngleSteps<0?TT_LIMIT_LOWER_ALARM:TT_LIMIT_NO_ALARM;
    checkReply(limitRequest(TT_LIMIT_QUERY),limitReply(3,TT_LIMIT_OK,flags,alarm,lower,upper));
    tx.clear();
    deliverLimitAxes(tt::buildPidStorage(3,0,0x1457));
    const auto queried=takeStorageReply();
    QCOMPARE(queried.savedSections,quint8(22));
    QCOMPARE(queried.loadedSections,quint8(22));
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(1));
    if(alarm!=TT_LIMIT_NO_ALARM){
        const float outward=alarm==TT_LIMIT_UPPER_ALARM?1.f:-1.f;
        deliverLimitAxes(overshootCommand(0x69,outward,10));
        QCOMPARE(velocity.target_set,0.f);
        deliverLimitAxes(overshootCommand(0x69,-outward,10));
        QCOMPARE(velocity.target_set,-outward);
        setPosition(2,0);
        checkReply(limitRequest(TT_LIMIT_QUERY),limitReply(3,TT_LIMIT_OK,flags,TT_LIMIT_NO_ALARM,lower,upper));
        QCOMPARE(velocity.enabled,quint8(1));
    }
}
#if FPGA_IO_CH0_BISS18_NORMALIZE || FPGA_IO_CH2_BISS18_NORMALIZE
void FirmwareTests::biss18KeepsFlashZeroInNativeCounts_data(){
    QTest::addColumn<quint8>("axis");
    QTest::addColumn<quint8>("direction");
#if FPGA_IO_CH0_BISS18_NORMALIZE
    QTest::newRow("CH0-forward")<<quint8(0)<<quint8(1);
    QTest::newRow("CH0-reversed")<<quint8(0)<<quint8(2);
#endif
#if FPGA_IO_CH2_BISS18_NORMALIZE
    QTest::newRow("CH2-forward")<<quint8(2)<<quint8(1);
    QTest::newRow("CH2-reversed")<<quint8(2)<<quint8(2);
#endif
}

void FirmwareTests::biss18KeepsFlashZeroInNativeCounts(){
    QFETCH(quint8,axis);QFETCH(quint8,direction);
    constexpr quint32 mask=FPGA_IO_ENC_CONTROL_POSITION_MASK;
    constexpr quint32 originalNative=FPGA_IO_BISS_POSITION_MASK;
    constexpr quint32 reboundNative=73u;
    const quint32 origin=axis==2u?FPGA_IO_CH2_ZERO_COUNT:0u;
    const quint8 wireAxis=axis+1u;
    const auto orientedOffset=[=](quint32 count,quint8 measurement){
        return (measurement==1u?count-origin:origin-count)&mask;
    };
    const quint8 da=direction==defaultMeasurementDirection[axis]?
        defaultDaDirection[axis]:quint8(3u-defaultDaDirection[axis]);

    PIDStore_AxisSettings settings{};
    settings.directions={da,direction};
    settings.mechanical_zero=orientedOffset(originalNative,direction);
    settings.zero_measurement=direction;
    QCOMPARE(PIDStore_SaveSection(axis,PID_STORE_SECTION_DIRECTIONS,nullptr,&settings),int(PID_STORE_OK));
    QCOMPARE(PIDStore_SaveSection(axis,PID_STORE_SECTION_ZERO,nullptr,&settings),int(PID_STORE_OK));

    constexpr quint32 originalControl=originalNative<<FPGA_IO_BISS_TO_CONTROL_SHIFT;
    constexpr quint32 reboundControl=reboundNative<<FPGA_IO_BISS_TO_CONTROL_SHIFT;
    auto &encoder=encoders[axis];
    encoder.position=orientedOffset(originalControl,defaultMeasurementDirection[axis]);
    Binary_Init();
    QCOMPARE(measurementDirection[axis],direction);
    QCOMPARE(daDirection[axis],da);
    QCOMPARE(FPGA_IO_ENC_Position(axis),0u);
    QCOMPARE(encoder.mechanical_zero,orientedOffset(originalControl,direction));
    deliverAxes(tt::buildPidStorage(wireAxis,0,101));
    QCOMPARE(takeStorageReply().loadedSections,quint8(18));

    encoder.position=(orientedOffset(reboundControl,direction)-encoder.mechanical_zero)&mask;
    ++encoder.sample_seq;
    deliverAxes(zeroRequest(wireAxis));
    Binary_AfterControlAxes();
    QVERIFY(tx.contains(zeroReply(wireAxis,TT_ZERO_OK)));
    tx.clear();
    QCOMPARE(encoder.mechanical_zero,orientedOffset(reboundControl,direction));

    const auto save=[&](quint8 section,quint32 revision){
        ++encoder.sample_seq;
        deliverAxes(tt::buildPidStorage(wireAxis,section,quint32(section),revision));
        tick+=2;
        Binary_PersistenceTask();
        return takeStorageReply();
    };
    QCOMPARE(save(PID_STORE_SECTION_ZERO,1).result,quint8(0));
    QVERIFY(PIDStore_GetAxisSettings(axis,&settings));
    QCOMPARE(settings.mechanical_zero,orientedOffset(reboundNative,direction));
    QCOMPARE(settings.zero_measurement,direction);

    constexpr qint32 bound=20000; // 0.2 degrees from the newly bound zero.
    deliverAxes(limitRequest(TT_LIMIT_SET,wireAxis,-bound,bound));
    Binary_AfterControlAxes();
    QVERIFY(tx.contains(limitReply(wireAxis,TT_LIMIT_OK,TT_LIMIT_LOWER|TT_LIMIT_UPPER,TT_LIMIT_NO_ALARM,-bound,bound)));
    tx.clear();
    QCOMPARE(save(PID_STORE_SECTION_LIMITS,2).result,quint8(0));
    QVERIFY(PIDStore_GetAxisSettings(axis,&settings));
    QCOMPARE(settings.limit_zero,orientedOffset(reboundNative,direction));
    QCOMPARE(settings.limit_measurement,direction);

    encoder={};
    encoder.position=orientedOffset(reboundControl,defaultMeasurementDirection[axis]);
    daDirection=defaultDaDirection;
    measurementDirection=defaultMeasurementDirection;
    Binary_Init();
    QCOMPARE(FPGA_IO_ENC_Position(axis),0u);
    QCOMPARE(encoder.mechanical_zero,orientedOffset(reboundControl,direction));
    deliverAxes(tt::buildPidStorage(wireAxis,0,102));
    QCOMPARE(takeStorageReply().loadedSections,quint8(22));
}

void FirmwareTests::biss18RejectsIncompatibleFlashZero_data(){
    QTest::addColumn<quint8>("axis");
#if FPGA_IO_CH0_BISS18_NORMALIZE
    QTest::newRow("CH0")<<quint8(0);
#endif
#if FPGA_IO_CH2_BISS18_NORMALIZE
    QTest::newRow("CH2")<<quint8(2);
#endif
}

void FirmwareTests::biss18RejectsIncompatibleFlashZero(){
    QFETCH(quint8,axis);
    const quint8 wireAxis=axis+1u;
    const quint32 origin=axis==2u?FPGA_IO_CH2_ZERO_COUNT:0u;
    const quint32 invalidRaw=FPGA_IO_BISS_POSITION_MASK+1u+(origin==FPGA_IO_BISS_POSITION_MASK+1u);
    PIDStore_AxisSettings settings{};
    settings.zero_measurement=defaultMeasurementDirection[axis];
    settings.mechanical_zero=(settings.zero_measurement==1u?invalidRaw-origin:origin-invalidRaw)&
        FPGA_IO_ENC_CONTROL_POSITION_MASK;
    QCOMPARE(PIDStore_SaveSection(axis,PID_STORE_SECTION_ZERO,nullptr,&settings),int(PID_STORE_OK));
    const auto programs=pid_mock_programs;
    Binary_Init();
    QCOMPARE(encoders[axis].mechanical_zero,0u);
    QCOMPARE(pid_mock_programs,programs);
    deliverAxes(tt::buildPidStorage(wireAxis,0,103));
    const auto flash=takeStorageReply();
    QCOMPARE(flash.savedSections,quint8(2));
    QCOMPARE(flash.loadedSections,quint8(0));

    const auto enable=overshootCommand(0x64,0.f,0.f,axis);
    deliverAxes(enable);
    QCOMPARE(velocityFor(axis).enabled,quint8(0));
    constexpr quint32 controlRaw=73u<<FPGA_IO_BISS_TO_CONTROL_SHIFT;
    encoders[axis].position=(settings.zero_measurement==1u?controlRaw-origin:origin-controlRaw)&
        FPGA_IO_ENC_CONTROL_POSITION_MASK;
    deliverAxes(zeroRequest(wireAxis));
    Binary_AfterControlAxes();
    QVERIFY(tx.contains(zeroReply(wireAxis,TT_ZERO_OK)));
    deliverAxes(enable);
    QCOMPARE(velocityFor(axis).enabled,quint8(1));
}
#endif

void FirmwareTests::savedLimitsProtectTheirCoordinateBasis(){
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-2000000,2000000));
    Binary_AfterControlAxes();
    tx.clear();
    const auto save=[&](int operation,quint32 revision){
        deliverLimitAxes(tt::buildPidStorage(3,operation,quint32(operation),revision));
        tick+=2;
        Binary_PersistenceTask();
        return takeStorageReply();
    };
    QCOMPARE(save(3,1).result,quint8(0)); // Defaults are the effective persisted basis.
    const auto programs=pid_mock_programs;
    deliverLimitAxes(limitRequest(TT_LIMIT_DISABLE));
    Binary_AfterControlAxes();
    tx.clear();
    setPosition(2,11.25);
    deliverLimitAxes(zeroRequest());
    Binary_AfterControlAxes();
    tx.clear();
    QCOMPARE(encoders[2].mechanical_zero,1048576u);
    QCOMPARE(save(2,3).result,quint8(7));
    QCOMPARE(pid_mock_programs,programs);

    deliverLimitAxes(directionRequest(0xc8,3,2));
    Binary_AfterControlAxes();
    tx.clear();
    deliverLimitAxes(directionRequest(0xc9,3,1));
    Binary_AfterControlAxes();
    tx.clear();
    QVERIFY(FPGA_IO_DirectionsMatchedAxis(2));
    QCOMPARE(save(5,5).result,quint8(7));
    QCOMPARE(pid_mock_programs,programs);

    QCOMPARE(save(3,5).result,quint8(0)); // Persist the disabled limits first.
    QCOMPARE(save(5,5).result,quint8(0));
    QCOMPARE(save(2,5).result,quint8(0));
    deliverLimitAxes(limitRequest(TT_LIMIT_SET,3,-3000000,3000000));
    Binary_AfterControlAxes();
    tx.clear();
    const auto saved=save(3,6);
    QCOMPARE(saved.result,quint8(0));
    QCOMPARE(saved.savedSections,quint8(22));
}
void FirmwareTests::missingDisabledLimitRecordBlocksMismatchedZero(){
    PIDStore_AxisSettings settings{};
    settings.lower=-2000000;settings.upper=2000000;
    settings.limit_flags=TT_LIMIT_LOWER|TT_LIMIT_UPPER;
    settings.limit_measurement=2u; // CH2 factory measurement direction at zero offset.
    QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_LIMITS,nullptr,&settings),int(PID_STORE_OK));
    const PIDStore_AxisSettings disabled{};
    QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_LIMITS,nullptr,&disabled),int(PID_STORE_OK));
    settings.mechanical_zero=FPGA_IO_CH2_BISS18_NORMALIZE?
        (FPGA_IO_CH2_ZERO_COUNT-12345u)&FPGA_IO_ENC_CONTROL_POSITION_MASK:1048576u;
    settings.zero_measurement=2u;
    QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_ZERO,nullptr,&settings),int(PID_STORE_OK));

    PIDStore_Status store{};PIDStore_GetStatus(&store);
    // Lose the appended disable record while retaining its older bounds and newer zero.
    pid_mock_bad_read_word[store.slot]=int(2u*PID_STORE_JOURNAL_ENTRY_BYTES/32u);
    Binary_Init();
    const auto enable=overshootCommand(0x64);
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));
    deliverLimitAxes(tt::buildPidStorage(3,0,121));
    const auto status=takeStorageReply();
    QCOMPARE(status.savedSections,quint8(6));
    QCOMPARE(status.loadedSections,quint8(2));
}
void FirmwareTests::failedZeroRestoreRequiresReferencingAgain(){
    const float pid[6]={.4f,25.f,0.f,5.f,0.f,15.f};
    const PIDStore_AxisSettings settings{{2,2},12345u,-1000000,1000000,TT_LIMIT_LOWER|TT_LIMIT_UPPER};
    // CH2 here was commissioned as DA+/measurement−. The saved pair is incompatible.
    QCOMPARE(PIDStore_SaveAxisSettings(2,pid,&settings),int(PID_STORE_OK));
    Binary_Init();
    QCOMPARE(encoders[2].mechanical_zero,0u);
    const auto enable=overshootCommand(0x64);
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));

    deliverLimitAxes(tt::buildAngleLimitBound(3,false,tt::AngleLimitBound::Upper,0));
    Binary_AfterControlAxes();
    deliverLimitAxes(tt::buildAngleLimitBound(3,false,tt::AngleLimitBound::Lower,0));
    Binary_AfterControlAxes();
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(0));

    deliverLimitAxes(zeroRequest());
    QCOMPARE(fpgaZeroCalls[2],1u);
    deliverLimitAxes(enable);
    QCOMPARE(velocity.enabled,quint8(1));
}
void FirmwareTests::pidStorageGuardsAndFailedSave(){
    auto request=[&](quint32 revision){deliverAxes(tt::buildPidStorage(1,1,99,revision));};
    auto reply=[&](){tx.clear();Binary_AfterControlAxes();tt::Parser p;for(const auto &r:p.feed(tx))if(r.kind==tt::Packet::Storage)return int(r.storage.result);return -1;};
    request(1);QCOMPARE(reply(),5);QCOMPARE(pid_mock_erases,0u);
    velocity.enabled=1;request(0);QCOMPARE(reply(),2);velocity.enabled=0;
    velocity0.enabled=1;request(0);QCOMPARE(reply(),2);velocity0.enabled=0;
    velocity0.vel_dps=.2f;request(0);QCOMPARE(reply(),2);velocity0.vel_dps=0;
    deliverAxes(tt::buildCaptureCommand(1,0));request(0);QCOMPARE(reply(),2);Binary_Init();
    float oldPid[6]={.1f,.02f,0,5,0,15};QCOMPARE(PIDStore_SaveAxis(0,oldPid),int(PID_STORE_OK));
    QString error;deliverAxes(tt::buildFinePid(1,false,.4,.44,0,&error));
    pid_mock_fail_next_program=1;request(1);tick+=2;Binary_PersistenceTask();QCOMPARE(reply(),4);
    QCOMPARE(velocityPid[0][0],.4f); // Runtime update is independent of persistence failure.
    Binary_Init();QCOMPARE(velocityPid[0][0],.1f);QCOMPARE(velocityPid[0][1],.02f);
}
void FirmwareTests::pidStorageMaintenanceDoesNotReplayCommands(){
    QString error;deliverAxes(tt::buildFinePid(1,false,.4,.44,0,&error));
    deliverAxes(tt::buildPidStorage(1,1,7,1));
    deliverAxes(tt::buildFinePid(1,false,9,9,9,&error));QCOMPARE(velocityPid[0][0],.4f);
    std::array<tt::AxisCommand,3> a;a[0].opcode=0x64;deliverAxes(tt::buildControl(a,fixedContract(),&error));QCOMPARE(velocity0.enabled,uint8_t(0));
    // A full unparsed enable frame received during programming must also be discarded.
    rx=QByteArray(9800,'x')+tt::buildControl(a,fixedContract(),&error);tick=2;Binary_PersistenceTask();for(int n=0;n<64;++n){Binary_Task();Binary_BeforeControlAxes();}QCOMPARE(velocity0.enabled,uint8_t(0));
    QVERIFY(pid_mock_programs>0u);QCOMPARE(takeStorageReply().result,quint8(0));
    const auto programs=pid_mock_programs;
    const auto erases=pid_mock_erases;
    deliverAxes(tt::buildPidStorage(1,1,8,1));tick+=2;Binary_PersistenceTask();
    QCOMPARE(takeStorageReply().result,quint8(1));
    QCOMPARE(pid_mock_programs,programs);
    QCOMPARE(pid_mock_erases,erases);
}
void FirmwareTests::pidStorageWireValidation(){
    auto request=tt::buildPidStorage(3,1,0x12345678,0x89abcdef);QCOMPARE(request.size(),20);
    QCOMPARE(request.left(19).toHex(),QByteArray("a5a5d6011400030178563412efcdab89000000"));
    TT_Parser device;TT_Event event;TT_ParserInit(&device);int count=0;
    for(char b:request)count+=TT_Feed(&device,quint8(b),&event);QCOMPARE(count,1);QCOMPARE(event.storage_token,uint32_t(0x12345678));QCOMPARE(event.storage_revision,uint32_t(0x89abcdef));
    TT_StorageStatus status={};status.axis=2;status.token=7;status.saved_mask=5;status.slot=1;status.pid[0]=.4f;status.revision=3;
    uint8_t bytes[TT_STORAGE_SIZE];TT_EncodeStorage(bytes,&status);QByteArray frame(reinterpret_cast<char *>(bytes),sizeof(bytes));
    for(int split=0;split<=frame.size();++split){tt::Parser p;auto r=p.feed(frame.left(split));r+=p.feed(frame.mid(split));QCOMPARE(r.size(),1);QCOMPARE(r[0].kind,tt::Packet::Storage);QCOMPARE(r[0].storage.pid[0],double(.4f));QCOMPARE(r[0].storage.revision,quint32(3));}
    for(int offset:{6,7,16,17,18,19,20,21,22,60,61,62}){auto bad=frame;bad[offset]=char(0xfe);bad[63]=char(tt::sum(bad,2,63));tt::Parser p;QCOMPARE(p.feed(bad+frame).size(),1);}
    auto bad=frame;bad.replace(24,4,QByteArray::fromHex("0000c07f"));bad[63]=char(tt::sum(bad,2,63));tt::Parser p;QCOMPARE(p.feed(bad+frame).size(),1);
    request[16]=1;request[19]=char(tt::sum(request,2,19));TT_ParserInit(&device);count=0;for(char b:request)count+=TT_Feed(&device,quint8(b),&event);QCOMPARE(count,0);
}

void FirmwareTests::displayFrameRoundtripAndChecksums(){
    TT_Display d={};d.tick=123456;d.position[0]=2000000000u;d.position[1]=3599999900u;
    d.velocity[0]=3.25f;d.velocity[1]=-.125f;d.status[0]=0x70;d.status[1]=0x29;d.sequence=255;
    uint8_t bytes[TT_DISPLAY_SIZE];TT_EncodeDisplay(bytes,&d);
    const QByteArray frame(reinterpret_cast<const char *>(bytes),sizeof(bytes));
    for(int n=0;n<=frame.size();++n){tt::Parser p;auto packets=p.feed(frame.left(n));packets+=p.feed(frame.mid(n));
        QCOMPARE(packets.size(),1);QCOMPARE(packets[0].kind,tt::Packet::Display);
        QCOMPARE(packets[0].display.position[0],200.);QVERIFY(qAbs(packets[0].display.position[2]-359.99999)<1e-9);
        QCOMPARE(packets[0].display.velocity[0],3.25);QCOMPARE(packets[0].display.tick,quint32(123456));}
    auto bad=frame;bad[20]=char(quint8(bad[20])^1);tt::Parser p;
    QCOMPARE(p.feed(bad+frame).size(),1);QVERIFY(p.stats().badChecksums>0);
}
void FirmwareTests::displayAverageIsWrapSafeAndOutputOnly(){
    TT_DisplayAverage f={};const uint32_t modulo=1u<<25;
    for(int k=0;k<10;++k)TT_DisplayAverageUpdate(&f,(modulo-5+uint32_t(k))&(modulo-1),uint16_t(k),float(k),1);
    QVERIFY(TT_DisplayAverageAngle(&f)>3599999000u);QCOMPARE(f.speed_sum/10,4.5);
    const auto angle=TT_DisplayAverageAngle(&f);
    TT_DisplayAverageUpdate(&f,123,9,100,1);QCOMPARE(TT_DisplayAverageAngle(&f),angle);
    TT_DisplayAverageUpdate(&f,modulo/4,12,2,1);QCOMPARE(f.count,uint8_t(1));QCOMPARE(TT_DisplayAverageAngle(&f),uint32_t(900000000));
}

void FirmwareTests::controlBoardStatusStreamsAt100HzAnd1HzWithZeroWrapAndLimits(){
    const auto parse=[](const QByteArray &bytes){
        QCOMPARE(bytes.size(),int(TT_CONTROL_BOARD_STATUS_SIZE));
        QCOMPARE(quint8(bytes[0]),quint8(0xaa));
        QCOMPARE(quint8(bytes[1]),quint8(0xaa));
        QCOMPARE(quint8(bytes[2]),quint8(0xdd));
        quint8 checksum=0;
        for(int i=2;i<14;++i)checksum=quint8(checksum+quint8(bytes[i]));
        QCOMPARE(quint8(bytes[14]),checksum);
    };
    const auto readI32=[](const QByteArray &bytes,int offset){
        return qint32(qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(bytes.constData()+offset)));
    };

    // Debug port (RS422_2) busy must never block RS422_3 (100 Hz) or RS422_1 (1 Hz) status output.
    uartBusy=true;
    // Ordinary motion enable (not stabilizing) must report 0 on bytes 3 & 4.
    velocity0.enabled=1;
    velocity.enabled=0;
    // Inner CH0 = 2.0000 deg (e.g. 365 deg minus 3 deg mechanical zero wrapped to [0, 360)),
    // Outer CH2 = 358.0000 deg (e.g. 1 deg minus 3 deg wrapped to [0, 360)).
    setPosition(0,2.0);
    setPosition(2,358.0);
    digitalSnapshot={uint8_t((1u<<1)|(1u<<5)),0u,0u,1u}; // DIN1=1 (inner unlocked), DIN5=1 (outer unlocked)

    for(quint32 ms=1;ms<=1000;++ms){
        tick=ms;
        Binary_AfterControlAxes();
    }
    QCOMPARE(insStatusTx.size(),100*int(TT_CONTROL_BOARD_STATUS_SIZE));
    // RS422_1: production default disables 1 kHz EB 90 31 and emits only 1 Hz AA AA DD (15 B).
    QCOMPARE(netStatusTx.size(),int(TT_CONTROL_BOARD_STATUS_SIZE));
    const QByteArray firstIns=insStatusTx.left(int(TT_CONTROL_BOARD_STATUS_SIZE));
    const QByteArray firstNet=netStatusTx.right(int(TT_CONTROL_BOARD_STATUS_SIZE));
    parse(firstIns);
    QCOMPARE(firstNet,firstIns);
    QCOMPARE(quint8(firstIns[3]),quint8(0));
    QCOMPARE(quint8(firstIns[4]),quint8(0));
    // All four +/-25 deg limits OK (bits 0..3 = 1), both locks unlocked (bits 4..5 = 1) -> 0x3F.
    QCOMPARE(quint8(firstIns[5]),quint8(0x3f));
    QVERIFY(qAbs(readI32(firstIns,6)-20000)<=1);
    QVERIFY(qAbs(readI32(firstIns,10)-3580000)<=1);

    // Engage stabilization on CH0 -> byte3 becomes 1 while CH2 remains 0.
    velocity0.enabled=0;
    velocity.enabled=0;
    for(int n=0;n<110;++n)attitudeTick(0.5f,0.0f,3u);
    attitudeTick(0.5f,0.0f,3u,tt::buildRollHold(TT_ROLL_HOLD_START,1,0));
    QVERIFY(velocity0.enabled);
    insStatusTx.clear();
    const quint32 nextSlot=((tick/10u)+1u)*10u;
    while(tick<nextSlot)attitudeTick(0.5f,0.0f,3u);
    QCOMPARE(insStatusTx.size(),int(TT_CONTROL_BOARD_STATUS_SIZE));
    parse(insStatusTx);
    QCOMPARE(quint8(insStatusTx[3]),quint8(1));
    QCOMPARE(quint8(insStatusTx[4]),quint8(0));

    // Check near-360 wrap (must emit 0, never 3600000), +/-25 deg limit alarm bits, and lock bits.
    // Stop CH0 stabilization; ordinary motion enable on CH2 still reports byte4 = 0.
    attitudeTick(0.5f,0.0f,3u,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
    insStatusTx.clear();
    velocity0.enabled=0;
    velocity.enabled=1;
    encoders[0].position=(1u<<25)-1u; // 359.999989 deg -> wraps to 0.0000 deg, within +/-25 deg.
    setPosition(2,25.5); // Outer CH2 >= +25 deg -> outer upper limit triggered (bit2 = 0).
    digitalSnapshot={uint8_t(1u<<1),0u,0u,1u}; // DIN1=1 (inner unlocked), DIN5=0 (outer locked)
    tick+=10u;
    Binary_AfterControlAxes();
    QCOMPARE(insStatusTx.size(),int(TT_CONTROL_BOARD_STATUS_SIZE));
    parse(insStatusTx);
    QCOMPARE(quint8(insStatusTx[3]),quint8(0));
    QCOMPARE(quint8(insStatusTx[4]),quint8(0));
    // bit0=1 (inner upper ok), bit1=1 (inner lower ok), bit2=0 (outer upper alarm),
    // bit3=1 (outer lower ok), bit4=1 (inner unlocked), bit5=0 (outer locked) -> 0x1b.
    QCOMPARE(quint8(insStatusTx[5]),quint8(0x1b));
    QCOMPARE(readI32(insStatusTx,6),qint32(0));
    QVERIFY(qAbs(readI32(insStatusTx,10)-255000)<=1);

    // Check inner lower limit (334.5 deg == -25.5 deg <= -25 deg -> bit1 = 0) and outer lower limit.
    insStatusTx.clear();
    setPosition(0,334.5);
    setPosition(2,334.0);
    digitalSnapshot={0u,0u,0u,1u}; // Both locked (bits 4..5 = 0).
    tick+=10u;
    Binary_AfterControlAxes();
    QCOMPARE(insStatusTx.size(),int(TT_CONTROL_BOARD_STATUS_SIZE));
    parse(insStatusTx);
    // bit0=1 (inner upper ok), bit1=0 (inner lower alarm), bit2=1 (outer upper ok),
    // bit3=0 (outer lower alarm), bits 4..5=0 (both locked) -> 0x05.
    QCOMPARE(quint8(insStatusTx[5]),quint8(0x05));
    QVERIFY(qAbs(readI32(insStatusTx,6)-3345000)<=1);
    QVERIFY(qAbs(readI32(insStatusTx,10)-3340000)<=1);
}

void FirmwareTests::hardwareResetButtonDebouncesAndRecoversStabilization(){
    // DIN1=1 (CH0 unlocked), DIN5=1 (CH2 unlocked), DIN3=0 (reset switch NC idle).
    const uint8_t idleMask=uint8_t((1u<<1)|(1u<<5));
    const uint8_t resetMask=uint8_t(idleMask|(1u<<3));

    // 1) Stuck-high DIN3 from boot (disconnected switch) must NOT trigger reset.
    digitalSnapshot={resetMask,0u,0u,1u};
    for(int n=0;n<120;++n)attitudeTick(0.5f,0.0f,3u);
    // Enable auto-start and start CH0 stabilization to verify unlock alone does NOT auto-re-engage.
    overshootTick(tt::buildStabilizationCageLimit(1,0.0,0.0,nullptr,2));
    attitudeTick(0.5f,0.0f,3u,tt::buildRollHold(TT_ROLL_HOLD_START,1,0));
    QVERIFY(velocity0.enabled);

    // 2) Lock CH0 (DIN1=0) -> stabilization exits cleanly, no watchdog latched, auto-reengage suppressed.
    digitalSnapshot={uint8_t(1u<<5),0u,0u,1u};
    attitudeTick(0.5f,0.0f,3u);
    QCOMPARE(velocity0.enabled,quint8(0));
    QCOMPARE(velocity0.watchdog,quint8(0));

    // 3) Unlock CH0 and hold idle DIN3=0 for 300 ms (past boot delay/retry): MUST stay disabled until Reset!
    digitalSnapshot={idleMask,0u,0u,1u};
    for(int n=0;n<300;++n)attitudeTick(0.5f,0.0f,3u);
    QCOMPARE(velocity0.enabled,quint8(0));

    // 4) Short 40 ms glitch on DIN3=1 must NOT trigger reset.
    digitalSnapshot={resetMask,0u,0u,1u};
    for(int n=0;n<40;++n)attitudeTick(0.5f,0.0f,3u);
    QCOMPARE(velocity0.enabled,quint8(0));
    digitalSnapshot={idleMask,0u,0u,1u};
    attitudeTick(0.5f,0.0f,3u);

    // 5) Continuous 50 ms DIN3=1 triggers reset and automatically re-engages CH0 stabilization.
    digitalSnapshot={resetMask,0u,0u,1u};
    for(int n=0;n<50;++n)attitudeTick(0.5f,0.0f,3u);
    QCOMPARE(velocity0.enabled,quint8(1));
    QCOMPARE(velocity0.watchdog,quint8(0));

    // 6) While DIN3 remains held high, stopping CH0 must NOT re-trigger until DIN3 returns low.
    attitudeTick(0.5f,0.0f,3u,tt::buildRollHold(TT_ROLL_HOLD_STOP,0,0));
    QCOMPARE(velocity0.enabled,quint8(0));
    for(int n=0;n<60;++n)attitudeTick(0.5f,0.0f,3u);
    QCOMPARE(velocity0.enabled,quint8(0));
}

void FirmwareTests::c5GyroFilterConfiguresAndPersistsInFlash(){
    const auto takeFilterReply=[this](tt::FilterStatus *out){
        for(int i=0;i<16;++i)Binary_AfterControlAxes();
        tt::Parser parser;
        bool found=false;
        for(const auto &pkt:parser.feed(tx)){
            if(pkt.kind==tt::Packet::GyroFilter){*out=pkt.gyroFilter;found=true;}
        }
        tx.clear();
        return found;
    };

    // 1) Configure CH0 LPF = 80 Hz and Notch = 50 Hz via exact 20-byte C5 frames.
    const QByteArray c5Lpf=tt::buildFilterConfig(1,true,tt::FilterLowPass,80u);
    QCOMPARE(c5Lpf.size(),20);
    QCOMPARE(quint8(c5Lpf[2]),quint8(0xc5));
    QCOMPARE(quint8(c5Lpf[6]),quint8(1));
    QCOMPARE(quint8(c5Lpf[7]),quint8(1));
    QCOMPARE(quint8(c5Lpf[8]),quint8(1));
    overshootTick(c5Lpf);
    tt::FilterStatus rep{};
    QVERIFY(takeFilterReply(&rep));
    QCOMPARE(rep.axis,quint8(0));
    QCOMPARE(rep.result,quint8(0));
    QVERIFY(rep.lpfEnabled);
    QVERIFY(!rep.notchEnabled);
    QCOMPARE(rep.lpfFreqHz,80u);

    overshootTick(tt::buildFilterConfig(1,true,tt::FilterNotch,50u));
    QVERIFY(takeFilterReply(&rep));
    QCOMPARE(rep.result,quint8(0));
    QVERIFY(rep.lpfEnabled);
    QVERIFY(rep.notchEnabled);
    QCOMPARE(rep.lpfFreqHz,80u);
    QCOMPARE(rep.notchFreqHz,50u);

    // 2) Out-of-range frequency (>450 Hz when enabled) is rejected cleanly without changing active config.
    overshootTick(tt::buildFilterConfig(1,true,tt::FilterLowPass,500u));
    QVERIFY(takeFilterReply(&rep));
    QCOMPARE(rep.result,quint8(TT_FILTER_INVALID_RANGE));
    QCOMPARE(rep.lpfFreqHz,80u);

    // 3) Verify Flash bit-packing round-trip for gyro_lpf_hz / gyro_notch_hz in PID_STORE_SECTION_ROLL_HOLD.
    {
        const float pid[6]={0.2f,15.f,0.f,5.f,0.f,15.f};
        PIDStore_AxisSettings s{};
        s.roll_hold_tuning.rate_limit_tenths=600u;
        s.roll_hold_tuning.kp_tenths=300u;
        s.roll_hold_tuning.near_boost_tenths=300u;
        s.roll_hold_tuning.accel_tenths=1800u;
        s.roll_hold_tuning.brake_tenths=1800u;
        s.roll_hold_tuning.brake_slew_tenths=1800u;
        s.roll_hold_tuning.preview_ms=10u;
        s.roll_hold_tuning.engage_speed_tenths=50u;
        s.roll_hold_tuning.saved_direction=2u;
        s.roll_hold_tuning.cage_recover_s=60u;
        s.roll_hold_tuning.auto_start=1u;
        s.roll_hold_tuning.gyro_lpf_hz=80u;
        s.roll_hold_tuning.gyro_notch_hz=50u;
        QCOMPARE(PIDStore_SaveSection(0u,PID_STORE_SECTION_ROLL_HOLD,pid,&s),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_AxisSettings loaded{};
        QVERIFY(PIDStore_GetAxisSettings(0u,&loaded));
        QCOMPARE(loaded.roll_hold_tuning.gyro_lpf_hz,uint16_t(80u));
        QCOMPARE(loaded.roll_hold_tuning.gyro_notch_hz,uint16_t(50u));
        QCOMPARE(loaded.roll_hold_tuning.rate_limit_tenths,uint16_t(600u));
        QCOMPARE(loaded.roll_hold_tuning.kp_tenths,uint16_t(300u));
        QCOMPARE(loaded.roll_hold_tuning.auto_start,uint8_t(1u));
        QCOMPARE(loaded.roll_hold_tuning.cage_recover_s,uint16_t(60u));
    }

    // 4) E7 query & disable LPF via C5 enabled=0.
    overshootTick(tt::buildFilterQuery(1,0x42u));
    QVERIFY(takeFilterReply(&rep));
    QCOMPARE(rep.requestId,quint16(0x42u));
    QVERIFY(rep.lpfEnabled);
    QVERIFY(rep.notchEnabled);
    overshootTick(tt::buildFilterConfig(1,false,tt::FilterLowPass,0u));
    QVERIFY(takeFilterReply(&rep));
    QCOMPARE(rep.result,quint8(0));
    QVERIFY(!rep.lpfEnabled);
    QVERIFY(rep.notchEnabled);
}

QTEST_GUILESS_MAIN(FirmwareTests)
#include "firmware_tests.moc"
