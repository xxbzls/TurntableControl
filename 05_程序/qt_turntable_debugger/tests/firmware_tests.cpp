#include "protocol.h"
#include <QtTest>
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
QByteArray rx,tx;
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
bool fpgaReady,fpgaFault;
VelCtrl_Status_t &velocityFor(uint8_t axis){return axis==0?velocity0:velocity;}
PosCtrl_Status_t &positionFor(uint8_t axis){return axis==0?position0:position;}
tt::ControlContract fixedContract(){tt::ControlContract c;c.length=32;c.negative=tt::NegativeEncoding::TwosComplement;return c;}
void deliver(const QByteArray &b,uint8_t *mode){rx=b;Binary_Task();Binary_BeforeControl(mode);}
void deliverAxes(const QByteArray &b){rx=b;Binary_Task();Binary_BeforeControlAxes();}
}
extern "C" {
uint16_t Uart_rxData_get(int,uint8_t *b,uint16_t size){const auto n=qMin(int(size),rx.size());std::memcpy(b,rx.constData(),size_t(n));rx.remove(0,n);return uint16_t(n);}
int Uart_tx_busy(int){return 0;}
void Uart_send(int,uint8_t *b,uint16_t size){tx+=QByteArray(reinterpret_cast<const char *>(b),size);}
uint32_t App_Timer1_GetTick(){return tick;}
void App_Watchdog_ReportMainProgress(){
    mainProgressTick=tick;
    flashActiveAtMainProgress=Binary_PersistenceActive()!=0;
}
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t ch){return &encoders[ch];}
uint32_t FPGA_IO_ENC_Position(uint8_t ch){return encoders[ch].position;}
uint8_t FPGA_IO_Ready(){return fpgaReady?1u:0u;}
uint8_t FPGA_IO_Fault(){return fpgaFault?1u:0u;}
uint8_t VelCtrl_FeedbackFreshAxis(uint8_t axis){return FPGA_IO_ENC_FeedbackValid(&encoders[axis]);}
uint8_t VelCtrl_FeedbackHeldAxis(uint8_t){return 0u;}
void VelCtrl_GetConfigAxis(uint8_t a,VelCtrl_Config_t *c){*c={};c->kp=velocityPid[a][0];c->ki=velocityPid[a][1];c->kd=velocityPid[a][2];c->acceleration=a==0?commandedAcceleration0:commandedAcceleration;c->jerk=rateJerks[a];c->shape=rateShapes[a];c->lpf_alpha=.5;c->i_limit=5;}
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
int VelCtrl_EnableAxis(uint8_t a,uint8_t e){velocityFor(a).enabled=e;return 0;}
int VelCtrl_SetAccelerationAxis(uint8_t a,float v){if(v<.001f||v>100000)return -1;(a==0?commandedAcceleration0:commandedAcceleration)=v;return 0;}
void PosCtrl_SetTargetPosAxis(uint8_t a,float v){positionFor(a).target=v;}
int PosCtrl_SetVMaxAxis(uint8_t a,float v){if(v<.001f||v>2000)return -1;positionFor(a).vmax=v;return 0;}
int PosCtrl_SetAccAxis(uint8_t a,float v){if(v<.001f||v>100000)return -1;positionFor(a).acc=v;return 0;}
int PosCtrl_SetDecAxis(uint8_t a,float v){if(v<.001f||v>100000)return -1;positionFor(a).dec=v;return 0;}
int PosCtrl_SetJerkAxis(uint8_t a,float v){if(v<.001f||v>10000000)return -1;positionFor(a).jerk=v;return 0;}
int PosCtrl_SetPidPAxis(uint8_t a,float p,float i,float d){positionPid[a][0]=p;positionPid[a][1]=i;positionPid[a][2]=d;return 0;}
int VelCtrl_SetPidAxis(uint8_t a,float p,float i,float d){velocityPid[a][0]=p;velocityPid[a][1]=i;velocityPid[a][2]=d;return 0;}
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
    void init(){PIDFlashMock_Reset();rx.clear();tx.clear();velocity={};position={};velocity0={};position0={};std::memset(velocityPid,0,sizeof(velocityPid));std::memset(positionPid,0,sizeof(positionPid));std::memset(encoders,0,sizeof(encoders));for(auto &e:encoders){e.online=1;e.status=0xb;}tick=0;commandedAcceleration=commandedAcceleration0=0;fpgaReady=true;fpgaFault=false;Binary_Init();}
    void pidStorageOnlineSaveAndBootLoad();
    void pidStorageGuardsAndFailedSave();
    void pidStorageMaintenanceDoesNotReplayCommands();
    void pidStorageWireValidation();
    void manualCaptureWrapExportAndGuards();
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
void FirmwareTests::holdCaptureWaitsForArrival_data(){
    QTest::addColumn<quint32>("triggerPosition");
    QTest::addColumn<bool>("arrivedAtTrigger");
    QTest::newRow("positive-angle")<<quint32(16)<<true;
    QTest::newRow("negative-angle-wrap")<<quint32(POS_CTRL_ENC_MODULO-16)<<true;
    QTest::newRow("dropout-within-threshold")<<quint32(15)<<false;
}
void FirmwareTests::holdCaptureWaitsForArrival(){
    QFETCH(quint32,triggerPosition);
    QFETCH(bool,arrivedAtTrigger);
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
    encoders[0].position=16;
    advance(10050);
    QCOMPARE(actual().captureState,quint8(1));

    position0.profile_busy=0;
    advance(6000);
    position0.in_position=0;
    advance(1);
    position0.in_position=1;
    advance(9999);
    QCOMPARE(actual().captureState,quint8(1));
    // With a 25-bit encoder 15 counts is below 0.6 arcsec and 16 above.
    encoders[0].position=15;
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
    uint8_t data[TT_CAPTURE_MAX_FRAME];const unsigned len=TT_EncodeCapture(data,&params,7,0,4,1,samples,4);QCOMPARE(len,unsigned(297));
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
    tick=2;Binary_PersistenceTask();QCOMPARE(pid_mock_erases,1u);QCOMPARE(pid_mock_programs,4u);
    QCOMPARE(mainProgressTick,quint32(2));
    QVERIFY(flashActiveAtMainProgress);
    QCOMPARE(Binary_PersistenceActive(),quint8(0));
    Binary_AfterControlAxes();tt::Parser parser;auto packets=parser.feed(tx);bool found=false;
    for(const auto &p:packets)if(p.kind==tt::Packet::Storage){found=true;QCOMPARE(p.storage.token,quint32(0x12345678));QCOMPARE(p.storage.axis,quint8(0));QCOMPARE(p.storage.result,quint8(0));QCOMPARE(p.storage.operation,quint8(1));QCOMPARE(p.storage.savedMask,quint8(1));QCOMPARE(p.storage.loadedMask,quint8(0));QCOMPARE(p.storage.pid[0],double(.4f));QCOMPARE(p.storage.pid[5],15.);}
    QVERIFY(found);
    // Simulate controller default initialization before a reboot. Unsaved CH2 must stay default.
    std::memset(velocityPid,0,sizeof(velocityPid));std::memset(positionPid,0,sizeof(positionPid));Binary_Init();
    QCOMPARE(velocityPid[0][0],.4f);QCOMPARE(velocityPid[0][1],.44f);QCOMPARE(positionPid[0][2],15.f);QCOMPARE(velocityPid[2][0],0.f);
    QCOMPARE(velocity0.enabled,uint8_t(0));QCOMPARE(velocity.enabled,uint8_t(0));
    PIDStore_Status st;PIDStore_GetStatus(&st);QCOMPARE(st.loaded_mask,uint8_t(1));QCOMPARE(st.boot_generation,uint32_t(1));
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
    pid_mock_fail_word=2;request(1);tick+=2;Binary_PersistenceTask();QCOMPARE(reply(),4);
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
    QCOMPARE(pid_mock_erases,1u);Binary_AfterControlAxes();
    deliverAxes(tt::buildPidStorage(1,1,8,1));tick+=2;Binary_PersistenceTask();QCOMPARE(pid_mock_erases,1u); // Same PID doesn't wear Flash.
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

QTEST_GUILESS_MAIN(FirmwareTests)
#include "firmware_tests.moc"
