#include "protocol.h"
#include <QtEndian>
#include <cmath>
#include <cstring>

namespace tt {
namespace {
constexpr int angleLimitRequestSize=20;
constexpr int angleLimitStatusSize=24;
constexpr int protectionQuerySize=12;
constexpr int protectionStatusSize=32;
constexpr quint32 protectionThresholdMax=100000; // 0.01 units.
constexpr int directionConfigSize=20;
constexpr int directionQuerySize=12;
constexpr int directionStatusSize=16;
constexpr int overshootStatusSize=24;
constexpr int digitalQuerySize=12;
constexpr int digitalStatusSize=16;
constexpr int rollHoldTuningRequestSize=23;
constexpr int rollHoldTuningStatusSize=36;
constexpr int rollHoldPreviewRequestSize=24;
constexpr int rollHoldPreviewStatusSize=37;
constexpr int rollHoldEngageRequestSize=26;
constexpr int rollHoldEngageStatusSize=39;

bool validRollHoldTuning(const RollHoldTuning &tuning,bool withPreview,bool withEngageLimit) {
    return tuning.rateTenths>0&&tuning.rateTenths<=RollHoldMaxRateTenths&&
           tuning.kpTenths>0&&tuning.kpTenths<=RollHoldMaxKpTenths&&
           tuning.boostTenths>=0&&tuning.boostTenths<=RollHoldTuningMaxTenths&&
           tuning.accelTenths>=0&&tuning.accelTenths<=RollHoldTuningMaxTenths&&
           tuning.brakeTenths>=0&&tuning.brakeTenths<=RollHoldTuningMaxTenths&&
           tuning.slewTenths>=0&&tuning.slewTenths<=RollHoldTuningMaxTenths&&
           (!withPreview||(tuning.previewMs>=0&&tuning.previewMs<=RollHoldPreviewMaxMs))&&
           (!withEngageLimit||(tuning.engageSpeedTenths>=0&&tuning.engageSpeedTenths<=RollHoldMaxEngageSpeedTenths));
}

bool validDirection(Direction direction) {
    return direction==Direction::Positive||direction==Direction::Negative;
}

bool directionConfigKind(DirectionKind kind) {
    return kind==DirectionKind::DaOutput||kind==DirectionKind::Measurement;
}

double readScaled(const QByteArray &b, int offset) {
    const quint32 u = qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(b.constData()+offset));
    const qint64 signedValue = (u & 0x80000000u) ? qint64(u)-0x100000000LL : qint64(u);
    return double(signedValue)/100000.0;
}
void putU32LE(QByteArray &b, int offset, quint32 value) {
    qToLittleEndian<quint32>(value, reinterpret_cast<uchar *>(b.data()+offset));
}
bool scaled(double value, NegativeEncoding encoding, quint32 *out) {
    if (!std::isfinite(value)) return false;
    const double n = std::round(value*100000.0);
    const double minimum = encoding == NegativeEncoding::OnesComplement ? -2147483647.0 : -2147483648.0;
    if (n < minimum || n > 2147483647.0) return false;
    const qint64 integer = qint64(n);
    *out = encoding == NegativeEncoding::OnesComplement && integer < 0
        ? ~quint32(-integer) : quint32(integer);
    return true;
}
bool textPrefix(const char *data, int len) {
    static const char *const prefixes[] = {"OK", "ERR,", "STA,", "PMOT,", "POSN,", "[ENC]", "["};
    for (const char *p : prefixes) {
        const int plen = int(std::strlen(p));
        const int n = len < plen ? len : plen;
        if (n > 0 && std::memcmp(data, p, size_t(n)) == 0) return true;
    }
    return false;
}
bool legacyFrame(const char *data, int len, Telemetry *t) {
    static const uchar tail[4] = {0x00, 0x00, 0x80, 0x7f};
    if (len < 44 || std::memcmp(data + 40, tail, 4) != 0) return false;
    float f[10];
    for (int i=0;i<10;++i) {
        const quint32 u=qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(data+i*4));
        std::memcpy(&f[i],&u,4);
        if (!std::isfinite(f[i])) return false;
    }
    if (f[3]<0 || f[3]>16777215 || std::floor(f[3])!=f[3] || f[4]<0 || f[4]>255 ||
        f[9]<0 || f[9]>65535) return false;
    for (int i=0;i<3;++i) {
        if (f[i]<0 || f[i]>=360.001f) return false;
        t->position[i]=f[i];
    }
    t->legacy=true;
    t->counter=quint32(f[3]); t->din=quint32(f[4]);
    t->speedCommand=f[5]; t->velocity[2]=f[6]; t->hasVelocity[2]=true;
    t->auxiliary[2]=f[7]; t->positionTarget=f[8]; t->encoderErrors=quint32(f[9]);
    return true;
}
}
double wrap180(double a) { a=std::fmod(a+180.0,360.0); if(a<0)a+=360.0; return a-180.0; }
quint8 sum(const QByteArray &b, int begin, int end) {
    quint8 result=0; for(int i=begin;i<end;++i) result=quint8(result+quint8(b.at(i))); return result;
}
void Parser::reset(Profile p) { m_profile=p; m_buffer.clear(); m_stats={}; m_haveCounter=false; m_lastCounter=0; }
void Parser::discard(int n) { m_buffer.remove(0,n); m_stats.discarded+=quint64(n); }
QVector<Packet> Parser::feed(const QByteArray &bytes) {
    m_stats.bytes+=quint64(bytes.size()); m_buffer+=bytes;
    QVector<Packet> result;
    // 有界接收缓冲。正常串口块远小于此值，异常输入也不能无限占用内存。
    if(m_buffer.size()>1024*1024) discard(m_buffer.size()-65536);
    static const QByteArray headerMagic=QByteArray::fromHex("a5a5");
    int pos=0;
    auto avail=[&]{return m_buffer.size()-pos;};
    auto drop=[&](int n){pos+=n;m_stats.discarded+=quint64(n);};
    auto byteAt=[&](int offset){return quint8(m_buffer.at(pos+offset));};
    auto ptrAt=[&](int offset){return reinterpret_cast<const uchar *>(m_buffer.constData()+pos+offset);};
    while(pos<m_buffer.size()) {
        if(m_profile==Profile::Document) {
            const int header=m_buffer.indexOf(headerMagic,pos);
            if(header<0) { const int keep=quint8(m_buffer.at(m_buffer.size()-1))==0xa5?1:0; drop(avail()-keep); break; }
            if(header>pos) drop(header-pos);
            if(avail()<3) break;
            const quint8 type=byteAt(2);
            const bool versioned=type==0xd0||type==0xd4||type==0xd5||type==0xd6||type==0xd7||type==0xd8||type==0xda||type==0xdc||type==0xde||type==0xdf||type==0xe1||type==0xe3||type==0xe4||type==0xe5||type==0xe6||type==0xe8||type==0xe9;
            int size=type==0xba?75:((type==0 || type==1)?44:0);
            if(type==0xd0){
                if(avail()<6)break;
                const quint8 version=byteAt(3);
                const quint16 length=qFromLittleEndian<quint16>(ptrAt(4));
                if((version==1&&length==72)||(version==2&&length==88)||(version==3&&length==89))size=int(length);
            }
            if(type==0xd7){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==32)size=32;
            }
            if(type==0xd8){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==11)size=11;
            }
            if(type==0xda){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==angleLimitStatusSize)
                    size=angleLimitStatusSize;
            }
            if(type==0xdc){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==protectionStatusSize)
                    size=protectionStatusSize;
            }
            if(type==0xde){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==directionStatusSize)
                    size=directionStatusSize;
            }
            if(type==0xdf){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==overshootStatusSize)
                    size=overshootStatusSize;
            }
            if(type==0xe1){
                if(avail()<6)break;
                const quint8 version=byteAt(3);
                const int n=qFromLittleEndian<quint16>(ptrAt(4));
                if((version==1&&n==24)||(version==2&&n==25)||(version==3&&n==26)||(version==4&&n==28)||
                   (version==5&&n==rollHoldTuningStatusSize)||
                   (version==6&&n==rollHoldPreviewStatusSize)||
                   (version==7&&n==rollHoldEngageStatusSize))size=n;
            }
            if(type==0xe4){
                if(avail()<6)break;
                const quint8 version=byteAt(3);
                const int n=qFromLittleEndian<quint16>(ptrAt(4));
                if((version==1&&n==22)||(version==2&&n==38))
                    size=n;
            }
            if(type==0xe3){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==digitalStatusSize)
                    size=digitalStatusSize;
            }
            if(type==0xe5){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==24)
                    size=24;
            }
            if(type==0xe6){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==24)
                    size=24;
            }
            if(type==0xe8){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==24)
                    size=24;
            }
            if(type==0xe9){
                if(avail()<6)break;
                if(byteAt(3)==1&&qFromLittleEndian<quint16>(ptrAt(4))==52)
                    size=52;
            }
            if(type==0xd4||type==0xd5||type==0xd6){
                if(avail()<6)break;
                const int n=qFromLittleEndian<quint16>(ptrAt(4));
                if(byteAt(3)==2&&((type==0xd4&&n==88)||(type==0xd5&&n>=85&&n<=297)||(type==0xd6&&n==64)))size=n;
            }
            if(size==0) { drop(1); continue; }
            if(avail()<size) break;
            const QByteArray raw=m_buffer.mid(pos,size);
            if(sum(raw,versioned?2:0,size-1)!=quint8(raw.at(size-1))) { ++m_stats.badChecksums; drop(1); continue; }
            // 数据反馈第4字节为保留0，拒绝碰巧校验相等的未知帧。
            if(type!=0xba && !versioned && raw.at(3)!=0) { drop(1); continue; }
            Packet p; p.raw=raw;
            if(type==0xe3){
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                if((data[6]|data[7]|data[8])>0x3f||data[9]>1||data[14]!=0){
                    drop(1);continue;
                }
                auto &status=p.digitalStatus;
                status.dinFiltered=data[6];
                status.dinActive=data[7];
                status.doutApplied=data[8];
                status.valid=data[9]!=0;
                status.tick=qFromLittleEndian<quint32>(data+10);
                p.kind=Packet::DigitalStatus;++m_stats.parameterFrames;
            }else if(type==0xe5){
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                const auto readFloat=[data](int offset){
                    const quint32 bits=qFromLittleEndian<quint32>(data+offset);
                    float value;std::memcpy(&value,&bits,sizeof(value));return double(value);
                };
                const double kp=readFloat(8),ki=readFloat(12),kd=readFloat(16);
                if((data[6]!=0&&data[6]!=2)||(data[7]&~0x3fu)!=0||(data[22]!=0&&(data[22]<5||data[22]>65))||
                   !std::isfinite(kp)||!std::isfinite(ki)||!std::isfinite(kd)){
                    drop(1);continue;
                }
                p.stabPid.axis=data[6];
                p.stabPid.custom=(data[7]&0x01u)!=0;
                p.stabPid.autoStartEnabled=(data[7]&0x02u)!=0;
                p.stabPid.autoStartWaiting=(data[7]&0x04u)!=0;
                p.stabPid.axisLocked=(data[7]&0x08u)!=0;
                p.stabPid.autoStartSuppressed=(data[7]&0x10u)!=0;
                p.stabPid.telemetry1kEnabled=(data[7]&0x20u)!=0;
                p.stabPid.cageLimitDeg=data[22]>=5?data[22]:25;
                const quint16 recS=qFromLittleEndian<quint16>(data+20);
                p.stabPid.cageRecoverSeconds=(recS>=1&&recS<=600)?recS:60;
                p.stabPid.kp=kp;p.stabPid.ki=ki;p.stabPid.kd=kd;
                p.stabPid.revision=recS;
                p.kind=Packet::StabPid;++m_stats.parameterFrames;
            }else if(type==0xe6){
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                const auto readFloat=[data](int offset){
                    const quint32 bits=qFromLittleEndian<quint32>(data+offset);
                    float value;std::memcpy(&value,&bits,sizeof(value));return double(value);
                };
                const double deltaDeg=readFloat(8),peakV=readFloat(12);
                if((data[6]!=0&&data[6]!=2)||data[7]>6||data[22]>2||
                   !std::isfinite(deltaDeg)||!std::isfinite(peakV)){
                    drop(1);continue;
                }
                p.dirProbe.axis=data[6];p.dirProbe.state=data[7];
                p.dirProbe.deltaDeg=deltaDeg;p.dirProbe.peakV=peakV;
                p.dirProbe.elapsedMs=qFromLittleEndian<quint16>(data+16);
                p.dirProbe.daDir=data[18];p.dirProbe.measDir=data[19];
                p.dirProbe.insDir=data[22];
                p.dirProbe.requestId=qFromLittleEndian<quint16>(data+20);
                p.kind=Packet::DirProbe;++m_stats.parameterFrames;
            }else if(type==0xe8){
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                if((data[6]!=1&&data[6]!=3)||data[7]>2||(data[8]&~3u)!=0){
                    drop(1);continue;
                }
                p.gyroFilter.axis=quint8(data[6]-1);
                p.gyroFilter.result=data[7];
                p.gyroFilter.lpfEnabled=(data[8]&1u)!=0;
                p.gyroFilter.notchEnabled=(data[8]&2u)!=0;
                p.gyroFilter.lpfFreqHz=qFromLittleEndian<quint32>(data+10);
                p.gyroFilter.notchFreqHz=qFromLittleEndian<quint32>(data+14);
                p.gyroFilter.requestId=qFromLittleEndian<quint16>(data+18);
                p.kind=Packet::GyroFilter;++m_stats.parameterFrames;
            }else if(type==0xe9){
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                const auto readFloat=[data](int offset){
                    const quint32 bits=qFromLittleEndian<quint32>(data+offset);
                    float value;std::memcpy(&value,&bits,sizeof(value));return double(value);
                };
                auto &f=p.platformTelemetry;
                f.tick=qFromLittleEndian<quint32>(data+6);
                f.rollDeg=readFloat(10);f.pitchDeg=readFloat(14);
                f.gyroDps[0]=readFloat(18);f.gyroDps[1]=readFloat(22);f.gyroDps[2]=readFloat(26);
                f.encoderDeg[0]=qFromLittleEndian<quint32>(data+30)*1e-7;
                f.encoderDeg[1]=qFromLittleEndian<quint32>(data+34)*1e-7;
                f.daVolts[0]=readFloat(38);f.daVolts[1]=readFloat(42);
                f.navStatus=data[46];f.insSequence=data[47];f.flags=data[48];f.counter=data[49];
                if(!std::isfinite(f.rollDeg)||!std::isfinite(f.pitchDeg)||
                   !std::isfinite(f.gyroDps[0])||!std::isfinite(f.gyroDps[1])||!std::isfinite(f.gyroDps[2])||
                   !std::isfinite(f.daVolts[0])||!std::isfinite(f.daVolts[1])||data[50]!=0){
                    drop(1);continue;
                }
                p.kind=Packet::PlatformTelemetry;++m_stats.displayFrames;
            }else if(type==0xe4){
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                auto &status=p.insAttitude;
                const quint32 rollBits=qFromLittleEndian<quint32>(data+10);
                const quint32 pitchBits=qFromLittleEndian<quint32>(data+14);
                float roll,pitch;
                std::memcpy(&roll,&rollBits,sizeof(roll));
                std::memcpy(&pitch,&pitchBits,sizeof(pitch));
                if(data[20]>1||!std::isfinite(roll)||!std::isfinite(pitch)){
                    drop(1);continue;
                }
                status.tick=qFromLittleEndian<quint32>(data+6);
                status.rollDeg=roll;status.pitchDeg=pitch;
                status.sequence=data[18];status.navStatus=data[19];status.valid=data[20]!=0;
                if(data[3]==2&&size==38){
                    status.hasLinkStats=true;
                    status.rxFrames=qFromLittleEndian<quint32>(data+21);
                    status.checksumErrors=qFromLittleEndian<quint32>(data+25);
                    status.sequenceGaps=qFromLittleEndian<quint32>(data+29);
                    status.duplicates=qFromLittleEndian<quint32>(data+33);
                }
                p.kind=Packet::InsAttitude;++m_stats.displayFrames;
            }else if(type==0xe1){
                auto &d=p.rollHold;
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                const auto readFloat=[data](int offset){
                    const quint32 bits=qFromLittleEndian<quint32>(data+offset);
                    float value;
                    std::memcpy(&value,&bits,sizeof(value));
                    return double(value);
                };
                d.state=data[6];d.reason=data[7];d.tick=qFromLittleEndian<quint32>(data+8);
                d.rollDeg=readFloat(12);d.commandDps=readFloat(16);
                d.navStatus=data[20];d.flags=data[21];d.direction=data[22];
                d.protocolVersion=data[3];
                d.extendedRange=d.protocolVersion>=3;
                const bool tuning=d.protocolVersion>=5;
                const bool withPreview=d.protocolVersion>=6;
                const bool withEngageLimit=d.protocolVersion>=7;
                const bool wide=d.protocolVersion>=4;
                const unsigned knownFlags=RollHoldReady|RollHoldHasSample|RollHoldAxisCH0|RollHoldSelectableAxis|
                                          RollHoldDualAxis|RollHoldMeasurePitch|RollHoldRateConfig|
                                          (tuning?unsigned(RollHoldTuningRejected):0u);
                if(d.flags&RollHoldRateConfig){
                    const int rateTenths=wide?qFromLittleEndian<quint16>(data+25):(d.extendedRange?data[24]:data[22]>>2);
                    const int maxRate=wide?RollHoldMaxRateTenths:
                        (d.extendedRange?RollHoldV3MaxRateTenths:RollHoldLegacyMaxRateTenths);
                    if(rateTenths==0||rateTenths>maxRate){
                        drop(1);continue;
                    }
                    if(!d.extendedRange)d.direction=data[22]&3u;
                    d.rateLimitDps=rateTenths/10.0;
                    if(tuning)d.tuning.rateTenths=rateTenths;
                }else if(d.extendedRange){drop(1);continue;}
                if(d.state>2||d.reason>11||(d.flags&~knownFlags)||d.direction>2||
                   !std::isfinite(d.rollDeg)||!std::isfinite(d.commandDps)){
                    drop(1);continue;
                }
                d.axis=(d.flags&RollHoldAxisCH0)?0:2;
                d.attitude=(d.flags&RollHoldMeasurePitch)?RollHoldPitch:RollHoldRoll;
                if(data[3]>=2){
                    const int kpTenths=wide?qFromLittleEndian<quint16>(data+23):data[23];
                    const int maxKp=wide?RollHoldMaxKpTenths:
                        (d.extendedRange?RollHoldV3MaxKpTenths:RollHoldLegacyMaxKpTenths);
                    if(kpTenths==0||kpTenths>maxKp){drop(1);continue;}
                    d.gainSupported=true;
                    d.kpPerSecond=kpTenths/10.0;
                    if(tuning)d.tuning.kpTenths=kpTenths;
                }
                if(tuning){
                    d.tuning.boostTenths=qFromLittleEndian<quint16>(data+27);
                    d.tuning.accelTenths=qFromLittleEndian<quint16>(data+29);
                    d.tuning.brakeTenths=qFromLittleEndian<quint16>(data+31);
                    d.tuning.slewTenths=qFromLittleEndian<quint16>(data+33);
                    if(withPreview)d.tuning.previewMs=data[35];
                    if(withEngageLimit)d.tuning.engageSpeedTenths=qFromLittleEndian<quint16>(data+36);
                    if(!validRollHoldTuning(d.tuning,withPreview,withEngageLimit)){drop(1);continue;}
                }
                p.kind=Packet::RollHold;++m_stats.parameterFrames;
            }else if(type==0xdf){
                auto &d=p.overshoot;
                const auto *data=reinterpret_cast<const uchar *>(raw.constData());
                d.axis=data[6];
                d.state=OvershootState(data[7]);
                const quint32 target=qFromLittleEndian<quint32>(data+12);
                if((d.axis!=1&&d.axis!=3)||d.state>OvershootState::FeedbackGap||target>=36000000u||
                   data[20]!=0||data[21]!=0||data[22]!=0){
                    drop(1);continue;
                }
                d.moveId=qFromLittleEndian<quint32>(data+8);
                d.target=target/100000.;
                d.peakArcseconds=qFromLittleEndian<quint32>(data+16)*3600./10000000.;
                p.kind=Packet::Overshoot;++m_stats.parameterFrames;
            }else if(type==0xde){
                auto &d=p.direction;
                d.axis=quint8(raw[6]);
                d.result=DirectionResult(quint8(raw[7]));
                d.operation=DirectionKind(quint8(raw[8]));
                d.da=Direction(quint8(raw[9]));
                d.measurement=Direction(quint8(raw[10]));
                d.rearmBlocked=raw[11]!=0;
                d.requestId=qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(raw.constData()+12));
                const bool knownAxis=d.axis==1||d.axis==3;
                const bool validSigns=knownAxis?(validDirection(d.da)&&validDirection(d.measurement)):
                    (d.result==DirectionResult::InvalidAxis&&d.da==Direction::Unknown&&
                     d.measurement==Direction::Unknown&&!d.rearmBlocked);
                const bool validOperation=d.operation==DirectionKind::Query||
                    (directionConfigKind(d.operation)&&d.requestId==0);
                if(!validSigns||!validOperation||d.result>DirectionResult::LimitsActive||quint8(raw[11])>1||raw[14]!=0){
                    drop(1);continue;
                }
                p.kind=Packet::AxisDirection;++m_stats.parameterFrames;
            }else if(type==0xdc){
                auto &d=p.protection;
                d.axis=quint8(raw[6]);
                d.result=ProtectionResult(quint8(raw[7]));
                d.flags=quint8(raw[8]);
                d.alarm=ProtectionType(quint8(raw[9]));
                constexpr int allowedFlags=ProtectionPositionErrorEnabled|ProtectionSpeedEnabled|ProtectionAccelerationEnabled;
                bool valid=d.result<=ProtectionResult::Busy&&d.alarm<=ProtectionType::Feedback&&
                    !(d.flags&~allowedFlags)&&(d.axis==1||d.axis==3||d.result==ProtectionResult::InvalidAxis)&&
                    raw[28]==0&&raw[29]==0&&raw[30]==0;
                for(unsigned i=0;i<d.threshold.size();++i){
                    const quint32 count=qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(raw.constData()+10+4*i));
                    valid=valid&&count<=protectionThresholdMax;
                    d.threshold[i]=count/100.;
                }
                const quint32 trip=qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(raw.constData()+24));
                if(d.alarm==ProtectionType::None||d.alarm==ProtectionType::Feedback)valid=valid&&trip==0;
                if(!valid){drop(1);continue;}
                d.requestId=qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(raw.constData()+22));
                d.tripValue=trip/100.;
                p.kind=Packet::Protection;++m_stats.parameterFrames;
            }else if(type==0xda){
                auto &d=p.angleLimit;
                d.axis=quint8(raw[6]);
                d.result=AngleLimitResult(quint8(raw[7]));
                d.flags=quint8(raw[8]);
                d.alarm=AngleLimitAlarm(quint8(raw[9]));
                d.lower=readScaled(raw,10);
                d.upper=readScaled(raw,14);
                d.requestId=qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(raw.constData()+18));
                const int both=AngleLimitLowerEnabled|AngleLimitUpperEnabled;
                if(d.result>AngleLimitResult::Busy||d.alarm>AngleLimitAlarm::Upper||(d.flags&~both)||
                   ((d.axis!=1&&d.axis!=3)&&d.result!=AngleLimitResult::InvalidAxis)||
                   d.lower<=-180.||d.lower>0.||d.upper<0.||d.upper>=180.||
                   (d.flags==both&&d.lower>=d.upper)||raw[20]!=0||raw[21]!=0||raw[22]!=0){
                    drop(1);continue;
                }
                p.kind=Packet::AngleLimit;++m_stats.parameterFrames;
            }else if(type==0xd8){
                auto &d=p.mechanicalZero;
                d.axis=quint8(raw[6]);
                d.result=MechanicalZeroResult(quint8(raw[7]));
                if(d.result>MechanicalZeroResult::LimitsActive||
                   ((d.axis!=1&&d.axis!=3)&&d.result!=MechanicalZeroResult::InvalidAxis)){
                    drop(1);continue;
                }
                d.requestId=qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(raw.constData()+8));
                p.kind=Packet::MechanicalZero;++m_stats.parameterFrames;
            }else if(type==0xd7){
                auto u32=[&](int o){return qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(raw.constData()+o));};
                auto f32=[&](int o){quint32 u=u32(o);float f;std::memcpy(&f,&u,4);return double(f);};
                auto &d=p.display;d.tick=u32(8);d.sequence=quint8(raw[30]);
                d.position[0]=u32(12)*1.e-7;d.position[2]=u32(16)*1.e-7;
                d.velocity[0]=f32(20);d.velocity[2]=f32(24);d.status[0]=quint8(raw[28]);d.status[2]=quint8(raw[29]);
                if(quint8(raw[6])!=5||raw[7]!=0||d.position[0]>=360||d.position[2]>=360||!std::isfinite(d.velocity[0])||!std::isfinite(d.velocity[2])){drop(1);continue;}
                p.kind=Packet::Display;++m_stats.displayFrames;
            }else if(type==0xd4||type==0xd5||type==0xd6){
                auto u32=[&](int o){return qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(raw.constData()+o));};
                auto u16=[&](int o){return qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(raw.constData()+o));};
                auto f32=[&](int o){quint32 u=u32(o);float f;std::memcpy(&f,&u,4);return double(f);};
                bool valid=quint8(raw[6])==0||quint8(raw[6])==2;
                if(type==0xd6){
                    auto &d=p.storage;d.axis=quint8(raw[6]);d.result=quint8(raw[7]);d.token=u32(8);d.generation=u32(12);
                    d.savedMask=quint8(raw[16]);d.loadedMask=quint8(raw[17]);d.busy=quint8(raw[18]);d.health=quint8(raw[19]);d.slot=quint8(raw[20]);d.operation=quint8(raw[21]);
                    d.bootGeneration=u32(48);d.halError=u32(52);d.revision=u32(56);d.badSlots=quint8(raw[60]);
                    d.format=u16(22);d.savedSections=quint8(raw[61]);d.loadedSections=quint8(raw[62]);
                    const bool scoped=d.format==2||d.format==3;
                    const int maxOperation=d.format==3?6:(scoped?5:1);
                    const unsigned sectionMask=d.format==3?0x3fu:(scoped?0x1fu:0u);
                    valid=valid&&(scoped||d.format==1)&&d.result<=(scoped?7:6)&&
                          !(d.savedMask&~5)&&!(d.loadedMask&~5)&&d.busy<=1&&d.health<=4&&
                          (d.slot<=1||d.slot==255)&&d.operation<=maxOperation&&d.badSlots<=3&&
                          !((d.savedSections|d.loadedSections)&~sectionMask);
                    for(int i=0;i<6;++i){d.pid[i]=f32(24+i*4);valid=valid&&std::isfinite(d.pid[i])&&d.pid[i]>=0&&d.pid[i]<=10000;}
                    p.kind=Packet::Storage;
                }else if(type==0xd4){
                    auto &d=p.actual;d.axis=quint8(raw[6]);d.tick=u32(8);d.revision=u32(12);
                    for(int i=0;i<14;++i){d.value[i]=f32(16+i*4);valid=valid&&std::isfinite(d.value[i]);}
                    d.shape=quint8(raw[72]);d.captureState=quint8(raw[73]);d.captureCount=u16(74);d.captureId=u32(76);
                    d.capacity=u16(80);d.sampleHz=u16(82);d.enabled=quint8(raw[84]);d.captureAxis=quint8(raw[85]);d.lastError=quint8(raw[86]);
                    valid=valid&&raw[7]==0&&d.shape<=1&&d.captureState<=3&&d.captureCount<=2048&&d.capacity==2048&&d.sampleHz==1000&&d.enabled<=1&&(d.captureAxis==0||d.captureAxis==2||d.captureAxis==255);
                    p.kind=Packet::Actual;
                }else{
                    auto &d=p.capture;d.axis=quint8(raw[6]);d.id=u32(8);d.first=u16(12);int count=quint8(raw[14]);
                    d.ins=raw[7]==4;
                    d.hasParameters=(quint8(raw[15])&1)!=0;d.shape=(quint8(raw[15])>>1)&1;
                    d.total=u16(16);d.period=u16(18);d.revision=u32(20);d.trigger=u16(24);d.oldestTick=u32(28);
                    int offset=d.hasParameters?88:32;
                    valid=valid&&(raw[7]==3||d.ins)&&d.id!=0&&count>=1&&count<=4&&d.total>=1&&d.total<=2048&&d.first+count<=d.total&&d.period==1&&
                        (d.trigger==65535||d.trigger<d.total)&&d.hasParameters==(d.first==0)&&quint8(raw[15])<=3&&raw[26]==0&&raw[27]==0&&size==offset+52*count+1;
                    if(!valid){drop(1);continue;}
                    if(d.hasParameters)for(int i=0;i<14;++i){d.parameters[i]=f32(32+i*4);valid=valid&&std::isfinite(d.parameters[i]);}
                    for(int i=0;i<count;++i){int b=offset+i*52;CaptureSample r;r.tick=u32(b);r.rawPosition=u32(b+4);r.sequence=u16(b+8);r.flags=u16(b+10);
                        valid=valid&&r.tick==quint32(d.oldestTick+d.first+i)&&r.rawPosition<33554432u;
                        for(int j=0;j<10;++j){r.value[j]=f32(b+12+j*4);valid=valid&&std::isfinite(r.value[j]);}d.samples.append(r);}
                    p.kind=Packet::Capture;
                }
                if(!valid){drop(1);continue;}
                ++m_stats.parameterFrames;
            }else if(type==0xd0) {
                auto read32=[&](int offset){return qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(raw.constData()+offset));};
                auto read16=[&](int offset){return qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(raw.constData()+offset));};
                auto readFloat=[&](int offset){quint32 u=read32(offset);float f;std::memcpy(&f,&u,4);return double(f);};
                auto &d=p.debug;
                if(size==89){d.axis=quint8(raw.at(87));if(d.axis!=0&&d.axis!=2){drop(1);continue;}}
                d.tick=read32(6);d.sequence=read32(10);
                bool finite=true;
                for(int a=0;a<3;++a){d.rawPosition[a]=read32(14+a*4);d.velocity[a]=readFloat(26+a*4);finite=finite&&std::isfinite(d.velocity[a]);}
                d.target=readFloat(38);d.command=readFloat(42);d.referencePosition=readFloat(46);d.referenceVelocity=readFloat(50);d.output=readFloat(54);
                for(double v:{d.target,d.command,d.referencePosition,d.referenceVelocity,d.output})finite=finite&&std::isfinite(v);
                if(size>=88){d.hasMotionParameters=true;d.vmax=readFloat(71);d.acc=readFloat(75);d.dec=readFloat(79);d.jerk=readFloat(83);
                    for(double v:{d.vmax,d.acc,d.dec,d.jerk})finite=finite&&std::isfinite(v);}
                if(!finite){drop(1);continue;}
                d.zone=quint8(raw.at(58));d.busy=quint8(raw.at(59));d.inPosition=quint8(raw.at(60));d.watchdog=quint8(raw.at(61));d.enabled=quint8(raw.at(62));
                d.encoderStatus=read16(63);d.encoderErrors=read16(65);d.sampleSequence=read16(67);d.lastError=quint8(raw.at(69));d.rejectedLowByte=quint8(raw.at(70));
                p.kind=Packet::Debug;++m_stats.debugFrames;
            }else if(type==0xba) {
                p.kind=Packet::Parameters; p.parameterId=quint8(raw.at(3)); ++m_stats.parameterFrames;
            } else {
                p.kind=Packet::Feedback; auto &t=p.telemetry; t.source=type; t.hasStatus=true;
                for(int i=0;i<3;++i) {
                    t.status[i]=quint8(raw.at(4+i)); t.position[i]=readScaled(raw,7+i*4);
                    t.velocity[i]=readScaled(raw,19+i*4); t.hasVelocity[i]=true;
                    t.auxiliary[i]=readScaled(raw,31+i*4);
                }
                ++m_stats.frames;
            }
            result.append(p); pos+=size;
        } else {
            Telemetry t;
            const char *cur=m_buffer.constData()+pos;
            const int rem=avail();
            if(legacyFrame(cur,rem,&t)) {
                Packet p; p.kind=Packet::Feedback; p.telemetry=t; p.raw=m_buffer.mid(pos,44);
                if(m_haveCounter) {
                    const quint32 delta=(t.counter-m_lastCounter)&0xffffffu;
                    if(delta>1 && delta<0x800000u) m_stats.counterGaps+=delta-1;
                    else if(delta==0 || delta>=0x800000u) ++m_stats.counterResets;
                }
                m_lastCounter=t.counter; m_haveCounter=true;
                ++m_stats.frames; result.append(p); pos+=44; continue;
            }
            if(textPrefix(cur,rem)) {
                const int newlineAbs=m_buffer.indexOf('\n',pos);
                const int newline=newlineAbs>=0?newlineAbs-pos:-1;
                // 二进制里也可能出现ASCII前缀，最长只等待固件单行上限附近。
                if(newline<0 && rem<512) break;
                if(newline>=0 && newline<512) {
                    const QByteArray line=m_buffer.mid(pos,newline+1);
                    bool printable=true;
                    for(char c:line) if((quint8(c)<32 && c!='\r' && c!='\n' && c!='\t') || quint8(c)>126) printable=false;
                    if(printable) {
                        Packet p; p.kind=Packet::Text; p.raw=line; p.text=QString::fromLatin1(line).trimmed();
                        ++m_stats.textLines; result.append(p); pos+=newline+1; continue;
                    }
                }
            }
            if(rem<44) break;
            drop(1);
        }
    }
    if(pos>0) m_buffer.remove(0,pos);
    return result;
}
QByteArray buildControl(const std::array<AxisCommand,3> &commands, const ControlContract &c, QString *error) {
    if(error) error->clear();
    auto fail=[&](const QString &why) { if(error)*error=why; return QByteArray(); };
    if(c.length!=32 && c.length!=35) return fail(QStringLiteral("控制帧长度未确认（文档35字节与表格32字节冲突）"));
    if(c.negative==NegativeEncoding::Unknown) return fail(QStringLiteral("负数编码未确认（反码/补码）"));
    QByteArray b(c.length,0); b[0]=char(0xa5); b[1]=char(0xa5);
    const QList<quint8> legal={0x00,0x61,0x69,0x67,0x64,0x65,0x62,0x63,0x68,0x70};
    for(int axis=0;axis<3;++axis) {
        const auto &a=commands[axis]; quint32 p1,p2;
        if(!legal.contains(a.opcode)) return fail(QStringLiteral("未知控制指令标记"));
        if(!scaled(a.p1,c.negative,&p1) || !scaled(a.p2,c.negative,&p2)) return fail(QStringLiteral("参数非有限数或乘100000后超出32位范围"));
        const int offset=2+axis*9; b[offset]=char(a.opcode);
        putU32LE(b,offset+1,p1); putU32LE(b,offset+5,p2);
    }
    // 32候选：29..30保留，31校验；35候选：29..33保留，34校验。
    // 35布局只是候选，不宣称来自原文；发送前必须在界面明确确认合同。
    b[b.size()-1]=char(sum(b,0,b.size()-1)); return b;
}
QByteArray buildEncoderConfig(int ch,int proto,int bits,int div,quint32 period,bool automatic,QString *error) {
    if(error)error->clear();
    if(ch<0 || ch>2 || (proto!=1 && proto!=3) || bits<1 || bits>32 ||
        (proto==1 && bits!=24) || div<0 || div>65535 || (automatic && period==0)) {
        if(error)*error=QStringLiteral("C1配置非法：检查通道、协议、位数、分频及自动采样周期"); return {};
    }
    QByteArray b(20,0); b[0]=char(0xa5); b[1]=char(0xa5); b[2]=char(0xc1); b[3]=1;
    qToLittleEndian<quint16>(20,reinterpret_cast<uchar *>(b.data()+4));
    b[6]=char(ch); b[7]=char(proto); b[8]=char(bits);
    qToLittleEndian<quint16>(quint16(div),reinterpret_cast<uchar *>(b.data()+9));
    qToLittleEndian<quint32>(period,reinterpret_cast<uchar *>(b.data()+11)); b[15]=automatic?1:0;
    quint8 x=0; for(int i=2;i<=16;++i)x^=quint8(b.at(i)); b[17]=char(x); b[18]=char(0xaa); b[19]=char(0xbb); return b;
}
QByteArray legacyNumberCommand(const QString &name,double value,QString *error) {
    if(error)error->clear();
    double low=0,high=0;
    if(name=="PSEL") { low=0;high=360; }
    else if(name=="VSEL") { low=-2000;high=2000; }
    else if(name=="PVMAX") { low=.001;high=2000; }
    else if(name=="PACC" || name=="PDEC") { low=.001;high=100000; }
    else if(name=="PJERK") { low=.001;high=10000000; }
    else { if(error)*error=QStringLiteral("未知ASCII数值命令");return {}; }
    if(!std::isfinite(value) || value<low || value>high) { if(error)*error=QStringLiteral("数值超出固件范围");return {}; }
    return "$set,"+name.toLatin1()+","+QByteArray::number(value,'f',6)+"\n";
}
QByteArray legacyPid(bool pos,double p,double i,double d,QString *error) {
    if(error)error->clear();
    if(!std::isfinite(p)||!std::isfinite(i)||!std::isfinite(d)||p<0||i<0||d<0) {
        if(error)*error=QStringLiteral("PID参数必须为非负有限数");return {};
    }
    return QByteArray(pos?"$set,PIDP,":"$set,PIDV,")+QByteArray::number(p,'f',6)+","+
        QByteArray::number(i,'f',6)+","+QByteArray::number(d,'f',6)+"\n";
}
QByteArray buildParameterQuery(int axis){
    if(axis!=1&&axis!=3)return {};QByteArray b(12,0);b[0]=b[1]=char(0xa5);b[2]=char(0xd4);b[3]=1;b[4]=12;b[6]=char(axis);b[11]=char(sum(b,2,11));return b;
}
QByteArray buildPidStorage(int axis,int operation,quint32 token,quint32 expectedRevision,bool extended){
    if((axis!=1&&axis!=3)||operation<0||operation>6)return {};
    QByteArray b(20,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xd6);b[3]=(extended||operation==6)?2:1;
    b[4]=20;b[6]=char(axis);b[7]=char(operation);
    qToLittleEndian<quint32>(token,reinterpret_cast<uchar *>(b.data()+8));qToLittleEndian<quint32>(expectedRevision,reinterpret_cast<uchar *>(b.data()+12));b[19]=char(sum(b,2,19));return b;
}
QByteArray buildMechanicalZero(int axis,quint16 requestId){
    if(axis!=1&&axis!=3)return {};
    QByteArray b(20,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xc7);b[3]=1;b[4]=20;
    b[6]=char(axis);b[7]=1;b[8]=1; // 生效、机械初值设置。
    qToLittleEndian<quint16>(requestId,reinterpret_cast<uchar *>(b.data()+9));
    b[13]=1; // 将当前读数设为机械零。
    b[15]=char(sum(b,2,15));
    return b;
}
QByteArray buildAngleLimit(int axis,AngleLimitOperation operation,quint16 requestId,double lower,double upper){
    if((axis!=1&&axis!=3)||requestId==0||operation>AngleLimitOperation::Disable)return {};
    qint32 lowerTicks=0,upperTicks=0;
    if(operation==AngleLimitOperation::Apply){
        if(!(lower> -180.&&lower<=0.&&upper>=0.&&upper<180.&&lower<upper))return {};
        lowerTicks=qint32(std::lround(lower*100000.));
        upperTicks=qint32(std::lround(upper*100000.));
        // Quantization must not collapse the interval or move a bound onto ±180°.
        if(lowerTicks<=-18000000||upperTicks>=18000000||lowerTicks>=upperTicks)return {};
    }else if(lower!=0.||upper!=0.){
        return {};
    }
    QByteArray b(angleLimitRequestSize,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xd9);b[3]=1;b[4]=angleLimitRequestSize;
    b[6]=char(axis);b[7]=char(operation);
    putU32LE(b,8,quint32(lowerTicks));putU32LE(b,12,quint32(upperTicks));
    qToLittleEndian<quint16>(requestId,reinterpret_cast<uchar *>(b.data()+16));
    b[19]=char(sum(b,2,19));
    return b;
}
QByteArray buildAngleLimitBound(int axis,bool enabled,AngleLimitBound bound,double angle){
    const bool lower=bound==AngleLimitBound::Lower;
    if((axis!=1&&axis!=3)||(!lower&&bound!=AngleLimitBound::Upper))return {};

    quint32 wireAngle=0;
    if(enabled){
        if(!(lower?(angle>-180.&&angle<=0.):(angle>=0.&&angle<180.)))return {};
        const quint64 ticks=quint64(std::lround(std::abs(angle)*100000.));
        if(ticks>=18000000u)return {};
        // C3 decodes each bound inward to 1e-5°. Round its wire phase outward
        // by less than one phase count so the configured angle survives decoding.
        constexpr quint64 phasePerTurn=quint64(1)<<32;
        constexpr quint64 ticksPerTurn=36000000u;
        const quint32 phase=quint32((ticks*phasePerTurn+ticksPerTurn-1u)/ticksPerTurn);
        wireAngle=lower?0u-phase:phase;
    }
    QByteArray b(20,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xc3);b[3]=1;b[4]=20;
    b[6]=char(axis);b[7]=enabled?1:0;b[8]=char(bound);
    putU32LE(b,9,wireAngle);
    b[15]=char(sum(b,2,15));
    return b;
}
QByteArray buildProtectionThreshold(int axis,bool enabled,ProtectionType type,double value){
    if((axis!=1&&axis!=3)||type<ProtectionType::PositionError||type>ProtectionType::Acceleration)return {};
    quint32 threshold=0;
    if(enabled){
        if(!(value>=0.&&value<=protectionThresholdMax/100.))return {};
        threshold=quint32(std::lround(value*100.));
    }
    QByteArray b(20,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xc4);b[3]=1;b[4]=20;
    b[6]=char(axis);b[7]=enabled?1:0;b[8]=char(type);
    putU32LE(b,9,threshold);
    b[15]=char(sum(b,2,15));
    return b;
}
QByteArray buildProtectionQuery(int axis,quint16 requestId){
    if((axis!=1&&axis!=3)||requestId==0)return {};
    QByteArray b(protectionQuerySize,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xdb);b[3]=1;b[4]=protectionQuerySize;
    b[6]=char(axis);
    qToLittleEndian<quint16>(requestId,reinterpret_cast<uchar *>(b.data()+7));
    b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildDirectionConfig(int axis,DirectionKind kind,Direction direction){
    if((axis!=1&&axis!=3)||!directionConfigKind(kind)||!validDirection(direction))return {};
    QByteArray b(directionConfigSize,0);
    b[0]=b[1]=char(0xa5);b[2]=char(kind);b[3]=1;b[4]=directionConfigSize;
    b[6]=char(axis);b[7]=char(direction);
    b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildDirectionQuery(int axis,quint16 requestId){
    if((axis!=1&&axis!=3)||requestId==0)return {};
    QByteArray b(directionQuerySize,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xdd);b[3]=1;b[4]=directionQuerySize;
    b[6]=char(axis);
    qToLittleEndian<quint16>(requestId,reinterpret_cast<uchar *>(b.data()+7));
    b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildDirectionProbe(int axis,int action,quint16 requestId){
    if((axis!=1&&axis!=3)||action<0||action>2)return {};
    QByteArray b(12,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xe6);b[3]=1;b[4]=12;
    b[6]=char(axis);b[7]=char(action);
    qToLittleEndian<quint16>(requestId,reinterpret_cast<uchar *>(b.data()+8));
    b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildFilterConfig(int axis,bool enabled,FilterType type,quint32 freqHz){
    if((axis!=1&&axis!=3)||(type!=FilterLowPass&&type!=FilterNotch)||freqHz>10000u)return {};
    QByteArray b(20,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xc5);b[3]=1;b[4]=20;
    b[6]=char(axis);b[7]=char(enabled?1:0);b[8]=char(type);
    qToLittleEndian<quint32>(freqHz,reinterpret_cast<uchar *>(b.data()+9));
    b[15]=char(sum(b,2,15));
    return b;
}
QByteArray buildFilterQuery(int axis,quint16 requestId){
    if(axis!=1&&axis!=3)return {};
    QByteArray b(12,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xe7);b[3]=1;b[4]=12;
    b[6]=char(axis);
    qToLittleEndian<quint16>(requestId,reinterpret_cast<uchar *>(b.data()+7));
    b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildRollHold(int action,int direction,int axis,int attitude,int rateTenths,int kpTenths){
    if((axis!=0&&axis!=2)||action<0||action>2||(action==1?(direction!=1&&direction!=2):direction!=0)||
       (attitude!=RollHoldRoll&&(action!=1||attitude!=RollHoldPitch))||
       rateTenths<0||rateTenths>RollHoldMaxRateTenths||kpTenths<0||kpTenths>RollHoldMaxKpTenths||
       (action!=1&&(rateTenths!=0||kpTenths!=0)))return {};
    const bool wide=rateTenths>RollHoldV3MaxRateTenths||kpTenths>RollHoldV3MaxKpTenths;
    const bool extended=rateTenths>RollHoldLegacyMaxRateTenths||kpTenths>RollHoldLegacyMaxKpTenths;
    if(extended&&kpTenths==0)kpTenths=RollHoldDefaultKpTenths;
    QByteArray b(wide?15:12,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xe0);b[3]=wide?4:(extended?3:(kpTenths==0?1:2));b[4]=char(b.size());
    b[6]=char(action);b[7]=char(direction);b[8]=char(action!=0&&axis==0);
    if(wide){
        b[9]=char(attitude);
        qToLittleEndian<quint16>(quint16(rateTenths),reinterpret_cast<uchar *>(b.data()+10));
        qToLittleEndian<quint16>(quint16(kpTenths),reinterpret_cast<uchar *>(b.data()+12));
    }else{
        b[9]=char((kpTenths<<1)|attitude);b[10]=char(rateTenths);
    }
    b[b.size()-1]=char(sum(b,2,b.size()-1));
    return b;
}
QByteArray buildRollHoldGainQuery(bool extendedRange){
    QByteArray b=buildRollHold(0);
    b[3]=extendedRange?3:2;b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildRollHoldWideQuery(){
    QByteArray b(15,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xe0);b[3]=4;b[4]=char(b.size());
    b[14]=char(sum(b,2,14));
    return b;
}
static QByteArray rollHoldTuningRequest(int action,int direction,int axis,int attitude,
                                       const RollHoldTuning &tuning,bool withPreview,bool withEngageLimit){
    const bool usePreview=withPreview||withEngageLimit;
    const int size=withEngageLimit?rollHoldEngageRequestSize:(usePreview?rollHoldPreviewRequestSize:rollHoldTuningRequestSize);
    QByteArray b(size,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xe0);b[3]=withEngageLimit?7:(usePreview?6:5);b[4]=char(b.size());
    b[6]=char(action);b[7]=char(direction);b[8]=char(axis==0);b[9]=char(attitude);
    auto *payload=reinterpret_cast<uchar *>(b.data());
    qToLittleEndian<quint16>(quint16(tuning.rateTenths),payload+10);
    qToLittleEndian<quint16>(quint16(tuning.kpTenths),payload+12);
    qToLittleEndian<quint16>(quint16(tuning.boostTenths),payload+14);
    qToLittleEndian<quint16>(quint16(tuning.accelTenths),payload+16);
    qToLittleEndian<quint16>(quint16(tuning.brakeTenths),payload+18);
    qToLittleEndian<quint16>(quint16(tuning.slewTenths),payload+20);
    if(usePreview)b[22]=char(tuning.previewMs);
    if(withEngageLimit)qToLittleEndian<quint16>(quint16(tuning.engageSpeedTenths),payload+23);
    b[b.size()-1]=char(sum(b,2,b.size()-1));
    return b;
}
QByteArray buildRollHoldTuningQuery(bool withPreview,bool withEngageLimit){
    return rollHoldTuningRequest(0,0,2,RollHoldRoll,{},withPreview,withEngageLimit);
}
QByteArray buildRollHoldTuningUpdate(int axis,const RollHoldTuning &tuning,bool withPreview,bool withEngageLimit){
    if((axis!=0&&axis!=2)||!validRollHoldTuning(tuning,withPreview||withEngageLimit,withEngageLimit))return {};
    return rollHoldTuningRequest(3,0,axis,RollHoldRoll,tuning,withPreview,withEngageLimit);
}
QByteArray buildRollHoldTuningStart(int direction,int axis,int attitude,const RollHoldTuning &tuning,
                                    bool withPreview,bool withEngageLimit){
    if((axis!=0&&axis!=2)||(direction!=1&&direction!=2)||
       (attitude!=RollHoldRoll&&attitude!=RollHoldPitch)||
       !validRollHoldTuning(tuning,withPreview||withEngageLimit,withEngageLimit))return {};
    return rollHoldTuningRequest(1,direction,axis,attitude,tuning,withPreview,withEngageLimit);
}
QByteArray buildDigitalStatusQuery(){
    QByteArray b(digitalQuerySize,0);
    b[0]=b[1]=char(0xa5);b[2]=char(0xe2);b[3]=1;b[4]=digitalQuerySize;
    b[11]=char(sum(b,2,11));
    return b;
}
QByteArray buildCaptureCommand(int axis,int op,quint32 id,quint16 index,int mode){
    if((axis!=1&&axis!=3)||op<0||op>3||mode<CaptureManual||mode>CaptureIns||index>=2048)return {};
    if(op==0&&mode==CaptureCh0Hold&&axis!=1)return {};
    QByteArray b(20,0);b[0]=b[1]=char(0xa5);b[2]=char(0xd5);b[3]=1;b[4]=20;b[6]=char(axis);b[7]=char(op);
    qToLittleEndian<quint32>(id,reinterpret_cast<uchar *>(b.data()+8));qToLittleEndian<quint16>(index,reinterpret_cast<uchar *>(b.data()+12));
    b[14]=char(mode);b[19]=char(sum(b,2,19));return b;
}
QString rejectionCodeText(quint8 code) {
    if(code==8)return QStringLiteral("8 · FPGA未就绪或已触发联锁");
    if(code==18)return QStringLiteral("18 · CH2超速保护（已撤使能）");
    if(code==19)return QStringLiteral("19 · 本轴角度限位已触发，或已拒绝越界指令");
    if(code==20)return QStringLiteral("20 · 限位位置反馈中断");
    if(code==21)return QStringLiteral("21 · 本轴防护已触发，请查看防护报警");
    if(code==22)return QStringLiteral("22 · DA 与测角方向不匹配，已禁止重新使能");
    if(code==23)return QStringLiteral("23 · 横滚稳定联锁禁止本轴指令");
    if(code==24)return QStringLiteral("24 · 稳台保护停车");
    if(code==25)return QStringLiteral("25 · 机构已锁紧（CH0 DIN1=0 / CH2 DIN5=0），已禁止使能");
    if(code==26)return QStringLiteral("26 · 正反馈/方向反了急停保护（已撤使能）");
    return QString::number(code);
}
QString statusText(quint8 s) {
    const QStringList modes={QStringLiteral("位置"),QStringLiteral("速率"),QStringLiteral("摇摆"),QStringLiteral("阶跃"),
        QStringLiteral("仿真"),QStringLiteral("位置方波"),QStringLiteral("位置三角波"),QStringLiteral("速率梯形波"),QStringLiteral("找零"),QStringLiteral("停车"),
        QStringLiteral("横滚稳定")};
    const int mode=s&15;
    QString progress;
    if(mode==0)progress=s&64?QStringLiteral("已到位"):QStringLiteral("未到位");
    else if(mode==1)progress=s&64?QStringLiteral("已稳速"):QStringLiteral("加减速中");
    else if(mode==2)progress=s&64?QStringLiteral("已达目标幅值和频率"):QStringLiteral("起摇中");
    else if(mode==10)progress=QStringLiteral("姿态外环运行");
    else progress=QStringLiteral("第7位=%1（该模式未定义）").arg(s&64?1:0);
    return QStringLiteral("%1 | %2 | %3 | %4 | %5").arg(mode<modes.size()?modes[mode]:QStringLiteral("未知模式%1").arg(mode))
        .arg(s&16?QStringLiteral("运动"):QStringLiteral("停止"))
        .arg(s&32?QStringLiteral("闭环"):QStringLiteral("未闭环"))
        .arg(progress)
        .arg(s&128?QStringLiteral("报警"):QStringLiteral("正常"));
}
QByteArray buildPid(int axis,bool pos,double p,double i,double d,QString *error){
    if(error)error->clear();
    if(axis<1||axis>3||!std::isfinite(p)||!std::isfinite(i)||!std::isfinite(d)||p<0||i<0||d<0||p>10000||i>10000||d>10000){if(error)*error=QStringLiteral("PID轴号或参数越界");return {};}
    QByteArray b(24,0);b[0]=b[1]=char(0xa5);b[2]=char(0xc6);b[3]=1;b[4]=24;b[6]=char(axis);b[7]=pos?1:2;
    const double values[3]={p,i,d};for(int n=0;n<3;++n){if(std::abs(values[n]*100-std::round(values[n]*100))>1e-6){if(error)*error=QStringLiteral("C6的0.01分辨率不能表达该PID；配套H743可使用D3浮点PID扩展");return {};}putU32LE(b,8+n*4,quint32(std::round(values[n]*100.0)));}
    b[23]=char(sum(b,2,23));return b;
}
QByteArray buildFinePid(int axis,bool pos,double p,double i,double d,QString *error){
    QString ignored; if(legacyPid(pos,p,i,d,&ignored).isEmpty()||axis<1||axis>3||p>10000||i>10000||d>10000){if(error)*error=QStringLiteral("D3 PID参数或轴号越界");return {};}
    if(error)error->clear();QByteArray b(24,0);b[0]=b[1]=char(0xa5);b[2]=char(0xd3);b[3]=1;b[4]=24;b[6]=char(axis);b[7]=pos?1:2;
    const double v[3]={p,i,d};for(int n=0;n<3;++n){float f=float(v[n]);quint32 u;std::memcpy(&u,&f,4);qToLittleEndian<quint32>(u,reinterpret_cast<uchar *>(b.data()+8+n*4));}b[23]=char(sum(b,2,23));return b;
}
QByteArray buildDirectPositionPid(double p,double i,double d,QString *error){
    if(p<=0){if(error)*error=QStringLiteral("位置直驱P必须大于0，单位V/°");return {};}
    QByteArray b=buildFinePid(1,true,p,i,d,error);
    if(!b.isEmpty()){b[7]=3;b[23]=char(sum(b,2,23));}return b;
}
QByteArray buildStabilizationVelocityPid(int axis,double p,double i,double d,QString *error){
    QByteArray b=buildFinePid(axis,false,p,i,d,error);
    if(!b.isEmpty()){b[7]=4;b[23]=char(sum(b,2,23));}return b;
}
QByteArray buildStabilizationCageLimit(int axis,double deg,double recoverSeconds,QString *error,int autoStartCmd){
    if(autoStartCmd<0||autoStartCmd>2){if(error)*error=QStringLiteral("上电自动稳台指令无效");return {};}
    if(deg!=0.0&&(deg<5.0||deg>65.0)){if(error)*error=QStringLiteral("稳台软限位回零角须在 5° ~ 65° 之间");return {};}
    if(recoverSeconds!=0.0&&(recoverSeconds<1.0||recoverSeconds>600.0)){if(error)*error=QStringLiteral("稳台软限位恢复时间须在 1 ~ 600 s 之间");return {};}
    if(deg==0.0&&recoverSeconds==0.0&&autoStartCmd==0){if(error)*error=QStringLiteral("未指定稳台配置项");return {};}
    QByteArray b=buildFinePid(axis,false,deg,recoverSeconds,double(autoStartCmd),error);
    if(!b.isEmpty()){b[7]=5;b[23]=char(sum(b,2,23));}return b;
}
QByteArray buildTelemetry1kSwitch(bool enabled,QString *error){
    QByteArray b=buildFinePid(1,false,enabled?1.0:0.0,0.0,0.0,error);
    if(!b.isEmpty()){b[7]=6;b[23]=char(sum(b,2,23));}return b;
}
QByteArray buildMotionParameter(int axis,int parameter,double value,QString *error){
    if(error)error->clear();double high=parameter==1?2000:((parameter==4||parameter==6)?10000000:100000);
    if(axis<1||axis>3||parameter<1||parameter>7||!std::isfinite(value)||(parameter==7?(value!=0&&value!=1):(value<.001||value>high))){if(error)*error=QStringLiteral("D1运动参数越界");return {};}
    QByteArray b(24,0);b[0]=b[1]=char(0xa5);b[2]=char(0xd1);b[3]=1;b[4]=24;b[6]=char(axis);b[7]=char(parameter);
    float f=float(value);quint32 u;std::memcpy(&u,&f,4);qToLittleEndian<quint32>(u,reinterpret_cast<uchar *>(b.data()+8));b[23]=char(sum(b,2,23));return b;
}
QByteArray buildDebugSwitch(bool enabled,int rate){if(rate<1||rate>30)return {};QByteArray b(12,0);b[0]=b[1]=char(0xa5);b[2]=char(0xd2);b[3]=1;b[4]=12;b[6]=enabled?1:0;b[7]=char(rate);b[8]=char(0xd7);b[11]=char(sum(b,2,11));return b;}
QByteArray demoFeedback(Profile p,const Telemetry &t) {
    if(p==Profile::Document) {
        QByteArray b(44,0);b[0]=char(0xa5);b[1]=char(0xa5);b[2]=char(t.source);
        for(int i=0;i<3;++i) {
            b[4+i]=char(t.status[i]); quint32 u;
            scaled(t.position[i],NegativeEncoding::TwosComplement,&u);putU32LE(b,7+i*4,u);
            scaled(t.velocity[i],NegativeEncoding::TwosComplement,&u);putU32LE(b,19+i*4,u);
            scaled(t.auxiliary[i],NegativeEncoding::TwosComplement,&u);putU32LE(b,31+i*4,u);
        }
        b[43]=char(sum(b,0,43));return b;
    }
    const float f[10]={float(t.position[0]),float(t.position[1]),float(t.position[2]),float(t.counter&0xffffff),float(t.din),
        float(t.speedCommand),float(t.velocity[2]),float(t.auxiliary[2]),float(t.positionTarget),float(t.encoderErrors)};
    QByteArray b(44,0);
    for(int i=0;i<10;++i){quint32 u;std::memcpy(&u,&f[i],4);qToLittleEndian<quint32>(u,reinterpret_cast<uchar *>(b.data()+i*4));}
    b.replace(40,4,QByteArray::fromHex("0000807f"));return b;
}
}

namespace tt {
namespace {
float readF32(const uchar *p){quint32 u=qFromLittleEndian<quint32>(p);float f;std::memcpy(&f,&u,4);return f;}
void putF32(QByteArray &b,int offset,float f){quint32 u;std::memcpy(&u,&f,4);qToLittleEndian<quint32>(u,reinterpret_cast<uchar *>(b.data()+offset));}
}
void Telemetry1kParser::reset(){m_buffer.clear();m_stats={};m_haveCounter=false;m_lastCounter=0;}
QVector<Telemetry1kFrame> Telemetry1kParser::feed(const QByteArray &bytes){
    QVector<Telemetry1kFrame> out;
    m_stats.bytes+=quint64(bytes.size());
    m_buffer+=bytes;
    const uchar *d=reinterpret_cast<const uchar *>(m_buffer.constData());
    const int size=m_buffer.size();
    int pos=0;
    while(size-pos>=3){
        if(d[pos]==0xebu&&d[pos+1]==0x90u&&d[pos+2]==0x31u){
            if(size-pos<Telemetry1kSize)break;
            quint8 s=0;for(int k=2;k<48;++k)s=quint8(s+d[pos+k]);
            if(d[pos+3]!=Telemetry1kSize||s!=d[pos+48]){++m_stats.badChecksums;++m_stats.discarded;++pos;continue;}
            const uchar *p=d+pos;
            Telemetry1kFrame f;
            f.counter=p[4];f.navStatus=p[5];f.insSequence=p[6];f.flags=p[7];
            f.tick=qFromLittleEndian<quint32>(p+8);
            for(int i=0;i<3;++i)f.gyroDps[i]=readF32(p+12+4*i);
            f.rollDeg=readF32(p+24);f.pitchDeg=readF32(p+28);
            f.encoderDeg[0]=qFromLittleEndian<quint32>(p+32)*1e-7;
            f.encoderDeg[1]=qFromLittleEndian<quint32>(p+36)*1e-7;
            f.daVolts[0]=readF32(p+40);f.daVolts[1]=readF32(p+44);
            if(m_haveCounter&&quint8(m_lastCounter+1u)!=f.counter){
                ++m_stats.counterGaps;
                m_stats.lostFrames+=quint8(f.counter-m_lastCounter-1u);
            }
            m_haveCounter=true;m_lastCounter=f.counter;
            ++m_stats.frames;out.append(f);
            pos+=Telemetry1kSize;continue;
        }
        if(d[pos]==0xaau&&d[pos+1]==0xaau&&d[pos+2]==0xddu){
            if(size-pos<ControlBoardStatusSize)break;
            quint8 s=0;for(int k=2;k<14;++k)s=quint8(s+d[pos+k]);
            if(s==d[pos+14]){++m_stats.boardFrames;pos+=ControlBoardStatusSize;continue;}
            ++m_stats.badChecksums;
        }
        ++m_stats.discarded;++pos;
    }
    if(pos>0)m_buffer.remove(0,pos);
    if(m_buffer.size()>4096){m_stats.discarded+=quint64(m_buffer.size());m_buffer.clear();}
    return out;
}
QByteArray encodeTelemetry1k(const Telemetry1kFrame &f){
    QByteArray b(Telemetry1kSize,0);
    b[0]=char(0xeb);b[1]=char(0x90);b[2]=char(0x31);b[3]=char(Telemetry1kSize);
    b[4]=char(f.counter);b[5]=char(f.navStatus);b[6]=char(f.insSequence);b[7]=char(f.flags);
    qToLittleEndian<quint32>(f.tick,reinterpret_cast<uchar *>(b.data()+8));
    for(int i=0;i<3;++i)putF32(b,12+4*i,float(f.gyroDps[i]));
    putF32(b,24,float(f.rollDeg));putF32(b,28,float(f.pitchDeg));
    for(int i=0;i<2;++i)qToLittleEndian<quint32>(quint32(std::llround(f.encoderDeg[i]*1e7)),reinterpret_cast<uchar *>(b.data()+32+4*i));
    putF32(b,40,float(f.daVolts[0]));putF32(b,44,float(f.daVolts[1]));
    b[48]=char(sum(b,2,48));
    return b;
}
}
