#pragma once
#include <QByteArray>
#include <QString>
#include <QVector>
#include <array>
#include <limits>

namespace tt {
enum class Profile { Document, H743 };
enum class NegativeEncoding { Unknown, TwosComplement, OnesComplement };
struct ControlContract {
    int length = 0; // 0=未确认；32/35仅为待确认的两种布局候选。
    NegativeEncoding negative = NegativeEncoding::Unknown;
};
struct AxisCommand { quint8 opcode = 0x00; double p1 = 0; double p2 = 0; };
struct DebugData {
    quint8 axis=2; // D0 v1/v2固定CH2；v3显式携带CH0或CH2。
    quint32 tick=0, sequence=0;
    std::array<quint32,3> rawPosition{{0,0,0}};
    std::array<double,3> velocity{{0,0,0}};
    double target=0,command=0,referencePosition=0,referenceVelocity=0,output=0;
    bool hasMotionParameters=false;
    double vmax=0,acc=0,dec=0,jerk=0;
    quint8 zone=0,busy=0,inPosition=0,watchdog=0,enabled=0,lastError=0,rejectedLowByte=0;
    quint16 encoderStatus=0,encoderErrors=0,sampleSequence=0;
};
struct DisplayData {
    quint32 tick=0;
    quint8 sequence=0;
    std::array<double,3> position{{0,0,0}},velocity{{0,0,0}};
    std::array<quint8,3> status{{0,0,0}};
};
struct Telemetry {
    std::array<double,3> position{{0,0,0}};
    std::array<double,3> velocity{{0,0,0}};
    std::array<double,3> auxiliary{{0,0,0}};
    std::array<bool,3> hasVelocity{{false,false,false}};
    std::array<quint8,3> status{{0,0,0}};
    bool hasStatus = false;
    bool legacy = false;
    quint8 source = 0;
    quint32 counter = 0;
    quint32 din = 0;
    quint32 encoderErrors = 0;
    double speedCommand = 0;
    double positionTarget = 0;
};
struct ActualParameters {
    quint8 axis=0,shape=0,captureState=0,captureAxis=255,lastError=0,enabled=0;
    quint32 tick=0,revision=0,captureId=0;
    quint16 captureCount=0,capacity=0,sampleHz=0;
    std::array<double,14> value{};
};
struct PidStorageStatus {
    quint8 axis=0,result=0,savedMask=0,loadedMask=0,busy=0,health=0,slot=255,operation=0,badSlots=0;
    quint32 token=0,generation=0,bootGeneration=0,halError=0,revision=0;
    std::array<double,6> pid{};
    quint16 format=1;
    quint8 savedSections=0,loadedSections=0;
};
enum class MechanicalZeroResult : quint8 {
    Success = 0,
    InvalidAxis = 1,
    NotStopped = 2,
    FeedbackInvalid = 3,
    Busy = 4,
    LimitsActive = 5
};
struct MechanicalZeroAck {
    quint8 axis=0; // D8 回显 C7 轴号，1=CH0，3=CH2。
    MechanicalZeroResult result=MechanicalZeroResult::InvalidAxis;
    quint16 requestId=0;
};
enum class AngleLimitOperation : quint8 { Query=0, Apply=1, Disable=2 };
enum class AngleLimitBound : quint8 { Upper=1, Lower=2 };
enum class AngleLimitResult : quint8 {
    Success=0, InvalidAxis=1, InvalidRange=2, NotStopped=3, FeedbackInvalid=4, Busy=5
};
enum class AngleLimitAlarm : quint8 { None=0, Lower=1, Upper=2 };
enum AngleLimitFlag : quint8 { AngleLimitLowerEnabled=1, AngleLimitUpperEnabled=2 };
struct AngleLimitStatus {
    quint8 axis=0; // DA 回显 D9 轴号，1=CH0，3=CH2。
    AngleLimitResult result=AngleLimitResult::InvalidAxis;
    quint8 flags=0;
    AngleLimitAlarm alarm=AngleLimitAlarm::None;
    double lower=0, upper=0;
    quint16 requestId=0; // 0 表示主板主动上报。
};
enum class ProtectionType : quint8 { None=0, PositionError=1, Speed=2, Acceleration=3, Feedback=4 };
enum class ProtectionResult : quint8 {
    Success=0, InvalidAxis=1, InvalidRange=2, NotStopped=3, FeedbackInvalid=4, Busy=5
};
enum ProtectionFlag : quint8 {
    ProtectionPositionErrorEnabled=1, ProtectionSpeedEnabled=2, ProtectionAccelerationEnabled=4
};
struct ProtectionStatus {
    quint8 axis=0, flags=0;
    ProtectionResult result=ProtectionResult::InvalidAxis;
    ProtectionType alarm=ProtectionType::None;
    std::array<double,3> threshold{}; // 位置误差、速度、加速度。
    quint16 requestId=0; // 0 表示 C4 应答或主板主动上报。
    double tripValue=0; // 触发时的读数，无报警或反馈异常时为 0。
};
enum class Direction : quint8 { Unknown=0, Positive=1, Negative=2 };
enum class DirectionKind : quint8 { Query=0, DaOutput=0xc8, Measurement=0xc9 };
enum class DirectionResult : quint8 {
    Success=0, InvalidAxis=1, InvalidDirection=2, NotStopped=3, FeedbackInvalid=4, Busy=5, LimitsActive=6
};
struct DirectionStatus {
    quint8 axis=0; // DE 回显轴号，1=CH0，3=CH2。
    DirectionResult result=DirectionResult::InvalidAxis;
    DirectionKind operation=DirectionKind::Query;
    Direction da=Direction::Unknown, measurement=Direction::Unknown;
    bool rearmBlocked=false;
    quint16 requestId=0; // 0 表示装订应答或主板主动上报。
};
enum class OvershootState : quint8 { None=0, Tracking=1, Complete=2, Interrupted=3, FeedbackGap=4 };
struct OvershootStatus {
    quint8 axis=0; // DF 轴号，1=CH0，3=CH2。
    OvershootState state=OvershootState::None;
    quint32 moveId=0;
    double target=0; // 度，单圈范围 [0,360)。
    double peakArcseconds=0;
};
enum RollHoldStatusFlag : quint8 {
    RollHoldReady = 1u << 0,
    RollHoldHasSample = 1u << 1,
    RollHoldAxisCH0 = 1u << 2,
    RollHoldSelectableAxis = 1u << 3,
    RollHoldDualAxis = 1u << 4,
    RollHoldMeasurePitch = 1u << 5,
    RollHoldRateConfig = 1u << 6,
    RollHoldTuningRejected = 1u << 7
};
constexpr int RollHoldDefaultRateTenths=10;
constexpr int RollHoldLegacyMaxRateTenths=50;
constexpr int RollHoldV3MaxRateTenths=100;
constexpr int RollHoldMaxRateTenths=2000;
constexpr int RollHoldDefaultKpTenths=10;
constexpr int RollHoldLegacyMaxKpTenths=20;
constexpr int RollHoldV3MaxKpTenths=100;
constexpr int RollHoldMaxKpTenths=1000;
constexpr int RollHoldTuningMaxTenths=5000;
constexpr int RollHoldPreviewMaxMs=20;
constexpr int RollHoldDefaultEngageSpeedTenths=50;
constexpr int RollHoldMaxEngageSpeedTenths=500;
enum RollHoldAttitude : quint8 { RollHoldRoll, RollHoldPitch };
struct RollHoldTuning {
    int rateTenths=0,kpTenths=0,boostTenths=0,accelTenths=0,brakeTenths=0,slewTenths=0;
    int previewMs=0;
    int engageSpeedTenths=0;
    bool operator==(const RollHoldTuning &other) const {
        return rateTenths==other.rateTenths&&kpTenths==other.kpTenths&&
            boostTenths==other.boostTenths&&accelTenths==other.accelTenths&&
            brakeTenths==other.brakeTenths&&slewTenths==other.slewTenths&&
            previewMs==other.previewMs&&engageSpeedTenths==other.engageSpeedTenths;
    }
    bool operator!=(const RollHoldTuning &other) const { return !(*this==other); }
};
struct RollHoldStatus {
    quint8 state=0,reason=0,navStatus=0,flags=0,direction=0;
    quint32 tick=0;
    double rollDeg=0,commandDps=0; // rollDeg carries the angle selected by attitude.
    int axis=2; // 正在执行或上次选择的稳定控制轴，CH0 或 CH2。
    quint8 attitude=RollHoldRoll;
    double rateLimitDps=1.0;
    bool gainSupported=false;
    bool extendedRange=false;
    quint8 protocolVersion=1;
    double kpPerSecond=1.0;
    RollHoldTuning tuning; // E1 v5 and later. Preview time is available since v6.
};
struct InsAttitudeStatus {
    quint32 tick=0;
    double rollDeg=0,pitchDeg=0;
    quint8 sequence=0,navStatus=0;
    bool valid=false;
    bool hasLinkStats=false;
    quint32 rxFrames=0,checksumErrors=0,sequenceGaps=0,duplicates=0;
};
struct DigitalIoStatus {
    quint8 dinFiltered=0,dinActive=0,doutApplied=0;
    bool valid=false;
    quint32 tick=0;
};
struct StabPidStatus {
    quint8 axis=0; // 0=CH0, 2=CH2
    bool custom=false; // true=已独立设置稳台速度环 PID，false=沿用运动控制速度环 PID
    quint8 cageLimitDeg=25; // 稳台软限位回零角（°），默认 25°
    quint16 cageRecoverSeconds=60; // 稳台软限位自动恢复时间（s），默认 60s
    bool autoStartEnabled=false; // 上电自动稳台统一开关（已开启）
    bool autoStartWaiting=false; // 本轴正等待惯导/解锁以自动进入稳台
    bool axisLocked=false; // 本轴机械锁紧有效（CH0 DIN1=0 / CH2 DIN5=0）
    bool autoStartSuppressed=false; // 本轴自动稳台已被人工退出/硬故障暂停
    bool telemetry1kEnabled=false; // RS422-1 1kHz 高速记录输出开关（上电默认关闭）
    double kp=0,ki=0,kd=0;
    quint16 revision=0;
};
struct DirProbeStatus {
    quint8 axis=0; // 0=CH0, 2=CH2
    quint8 state=0; // 0=idle,1=running,2=matched,3=reversed,4=no_motion,5=rejected,6=aborted
    quint8 daDir=0,measDir=0,insDir=0; // insDir: 0=未知,1=正向使姿态角增大,2=正向使姿态角减小
    quint16 elapsedMs=0,requestId=0;
    double deltaDeg=0,peakV=0;
};
enum FilterType { FilterLowPass=1, FilterNotch=2 };
struct FilterStatus {
    quint8 axis=0; // 0=CH0, 2=CH2
    quint8 result=0; // 0=OK, 1=INVALID_AXIS, 2=INVALID_RANGE
    bool lpfEnabled=false;
    bool notchEnabled=false;
    quint32 lpfFreqHz=0;
    quint32 notchFreqHz=0;
    quint16 requestId=0;
};
struct PlatformTelemetryFrame {
    quint32 tick=0;
    double rollDeg=0,pitchDeg=0;
    std::array<double,3> gyroDps{};
    std::array<double,2> encoderDeg{}; // [0]=CH0, [1]=CH2
    std::array<double,2> daVolts{}; // [0]=CH0, [1]=CH2
    quint8 navStatus=0,insSequence=0,flags=0,counter=0;
};
struct CaptureSample {
    quint32 tick=0,rawPosition=0;
    quint16 sequence=0,flags=0;
    std::array<double,10> value{};
};
struct CaptureChunk {
    bool ins=false;
    quint8 axis=0,shape=0;
    quint32 id=0,revision=0,oldestTick=0;
    quint16 first=0,total=0,period=0,trigger=65535;
    bool hasParameters=false;
    std::array<double,14> parameters{};
    QVector<CaptureSample> samples;
};
struct Packet {
    enum Kind { Feedback, Parameters, Text, Debug, Actual, Capture, Storage, Display, MechanicalZero, AngleLimit, Protection, AxisDirection, Overshoot, RollHold, DigitalStatus, InsAttitude, StabPid, DirProbe, GyroFilter, PlatformTelemetry } kind = Text;
    ActualParameters actual;
    PidStorageStatus storage;
    CaptureChunk capture;
    Telemetry telemetry;
    DebugData debug;
    DisplayData display;
    MechanicalZeroAck mechanicalZero;
    AngleLimitStatus angleLimit;
    ProtectionStatus protection;
    DirectionStatus direction;
    OvershootStatus overshoot;
    RollHoldStatus rollHold;
    InsAttitudeStatus insAttitude;
    DigitalIoStatus digitalStatus;
    StabPidStatus stabPid;
    DirProbeStatus dirProbe;
    FilterStatus gyroFilter;
    PlatformTelemetryFrame platformTelemetry;
    QByteArray raw;
    QString text;
    quint8 parameterId = 0;
};
struct ParseStats {
    quint64 bytes = 0, frames = 0, badChecksums = 0, discarded = 0;
    quint64 parameterFrames = 0, debugFrames=0, displayFrames=0, textLines = 0, counterGaps = 0, counterResets = 0;
};
class Parser {
public:
    explicit Parser(Profile profile = Profile::Document) : m_profile(profile) {}
    void reset(Profile profile);
    QVector<Packet> feed(const QByteArray &bytes);
    const ParseStats &stats() const { return m_stats; }
private:
    void discard(int size);
    Profile m_profile;
    QByteArray m_buffer;
    ParseStats m_stats;
    bool m_haveCounter = false;
    quint32 m_lastCounter = 0;
};

quint8 sum(const QByteArray &data, int begin, int end);
QByteArray buildControl(const std::array<AxisCommand,3> &commands,
                        const ControlContract &contract, QString *error);
QByteArray buildEncoderConfig(int channel, int protocol, int bits, int divider,
                             quint32 period, bool automatic, QString *error);
QByteArray legacyNumberCommand(const QString &name, double value, QString *error);
QByteArray legacyPid(bool positionLoop, double p, double i, double d, QString *error);
QByteArray buildPid(int axis,bool positionLoop,double p,double i,double d,QString *error);
QByteArray buildFinePid(int axis,bool positionLoop,double p,double i,double d,QString *error);
QByteArray buildDirectPositionPid(double p,double i,double d,QString *error);
QByteArray buildStabilizationVelocityPid(int axis,double p,double i,double d,QString *error);
QByteArray buildStabilizationCageLimit(int axis,double deg,double recoverSeconds,QString *error,int autoStartCmd=0);
QByteArray buildTelemetry1kSwitch(bool enabled,QString *error);
QByteArray buildMotionParameter(int axis,int parameter,double value,QString *error);
QByteArray buildDebugSwitch(bool enabled,int rate);
QByteArray buildParameterQuery(int axis);
QByteArray buildPidStorage(int axis,int operation,quint32 token,quint32 expectedRevision=0,
                           bool extended=false);
QByteArray buildMechanicalZero(int axis,quint16 requestId);
QByteArray buildAngleLimit(int axis,AngleLimitOperation operation,quint16 requestId,
                           double lower=0.,double upper=0.);
QByteArray buildAngleLimitBound(int axis,bool enabled,AngleLimitBound bound,double angle);
QByteArray buildProtectionThreshold(int axis,bool enabled,ProtectionType type,double value);
QByteArray buildProtectionQuery(int axis,quint16 requestId);
QByteArray buildDirectionConfig(int axis,DirectionKind kind,Direction direction);
QByteArray buildDirectionQuery(int axis,quint16 requestId);
QByteArray buildDirectionProbe(int axis,int action,quint16 requestId);
QByteArray buildFilterConfig(int axis,bool enabled,FilterType type,quint32 freqHz);
QByteArray buildFilterQuery(int axis,quint16 requestId=0);
QByteArray buildRollHold(int action,int direction=0,int axis=2,int attitude=RollHoldRoll,
                         int rateTenths=0,int kpTenths=0);
QByteArray buildRollHoldGainQuery(bool extendedRange=false);
QByteArray buildRollHoldWideQuery();
QByteArray buildRollHoldTuningQuery(bool withPreview=false,bool withEngageLimit=false);
QByteArray buildRollHoldTuningUpdate(int axis,const RollHoldTuning &tuning,bool withPreview=false,
                                     bool withEngageLimit=false);
QByteArray buildRollHoldTuningStart(int direction,int axis,int attitude,const RollHoldTuning &tuning,
                                  bool withPreview=false,bool withEngageLimit=false);
QByteArray buildDigitalStatusQuery();
enum CaptureMode { CaptureManual, CaptureRateSettled, CaptureCh0Hold, CaptureIns };
QByteArray buildCaptureCommand(int axis,int operation,quint32 id=0,quint16 index=0,int mode=CaptureRateSettled);
QString statusText(quint8 status);
QString rejectionCodeText(quint8 code);
double wrap180(double angle);
// 仅用于离线演示和测试；不打开串口、不触发硬件。
QByteArray demoFeedback(Profile profile, const Telemetry &sample);

// RS422-1（921600 bps）1000Hz 记录帧 EB 90 31（49 字节，小端，字节2~47累加和校验）。
// 同一串口每秒夹带一帧 AA AA DD（15 字节）控制板状态帧。
constexpr int Telemetry1kSize=49;
constexpr int ControlBoardStatusSize=15;
struct Telemetry1kFrame {
    quint8 counter=0,navStatus=0,insSequence=0,flags=0;
    quint32 tick=0;
    std::array<double,3> gyroDps{{0,0,0}};
    double rollDeg=0,pitchDeg=0;
    std::array<double,2> encoderDeg{{0,0}}; // [0]=CH0，[1]=CH2，单圈 [0,360)。
    std::array<double,2> daVolts{{0,0}};
    bool insValid() const { return flags&1u; }
    bool ch0Enabled() const { return flags&2u; }
    bool ch2Enabled() const { return flags&4u; }
};
struct Telemetry1kStats {
    quint64 bytes=0,frames=0,boardFrames=0,badChecksums=0,discarded=0,counterGaps=0,lostFrames=0;
};
class Telemetry1kParser {
public:
    void reset();
    QVector<Telemetry1kFrame> feed(const QByteArray &bytes);
    const Telemetry1kStats &stats() const { return m_stats; }
private:
    QByteArray m_buffer;
    Telemetry1kStats m_stats;
    bool m_haveCounter=false;
    quint8 m_lastCounter=0;
};
QByteArray encodeTelemetry1k(const Telemetry1kFrame &frame); // 测试与演示用。
}
