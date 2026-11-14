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
};
struct CaptureSample {
    quint32 tick=0,rawPosition=0;
    quint16 sequence=0,flags=0;
    std::array<double,10> value{};
};
struct CaptureChunk {
    quint8 axis=0,shape=0;
    quint32 id=0,revision=0,oldestTick=0;
    quint16 first=0,total=0,period=0,trigger=65535;
    bool hasParameters=false;
    std::array<double,14> parameters{};
    QVector<CaptureSample> samples;
};
struct Packet {
    enum Kind { Feedback, Parameters, Text, Debug, Actual, Capture, Storage, Display } kind = Text;
    ActualParameters actual;
    PidStorageStatus storage;
    CaptureChunk capture;
    Telemetry telemetry;
    DebugData debug;
    DisplayData display;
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
QByteArray buildMotionParameter(int axis,int parameter,double value,QString *error);
QByteArray buildDebugSwitch(bool enabled,int rate);
QByteArray buildParameterQuery(int axis);
QByteArray buildPidStorage(int axis,int operation,quint32 token,quint32 expectedRevision=0);
enum CaptureMode { CaptureManual, CaptureRateSettled, CaptureCh0Hold };
QByteArray buildCaptureCommand(int axis,int operation,quint32 id=0,quint16 index=0,int mode=CaptureRateSettled);
QString statusText(quint8 status);
QString rejectionCodeText(quint8 code);
double wrap180(double angle);
// 仅用于离线演示和测试；不打开串口、不触发硬件。
QByteArray demoFeedback(Profile profile, const Telemetry &sample);
}
