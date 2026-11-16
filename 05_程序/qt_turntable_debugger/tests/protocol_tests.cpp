#include "protocol.h"
#include <QtTest>
#include <QtEndian>
#include <cmath>

class ProtocolTests:public QObject {
    Q_OBJECT
private slots:
    void documentKnownVector();
    void documentFragmentation();
    void documentResync();
    void parameterReply();
    void statusFlags();
    void statusProgressMatchesMode();
    void controlContracts();
    void controlNegativeEncoding();
    void controlBounds();
    void fixedPidKnownVector();
    void encoderKnownVector();
    void encoderValidation();
    void legacyMixedStream();
    void legacyCounterWrapAndReset();
    void legacyInvalidAndRecovery();
    void legacyCommands();
    void bufferBounded();
    void debugVersionsAndFragmentation();
    void debugRejectsInvalidFrames();
    void debugAxisVersionsStayCompatible();
    void debugSwitchRateBounds();
};
void ProtocolTests::documentKnownVector(){
    // Independent wire vector, including the checksum and negative I32 fields.
    const auto b=QByteArray::fromHex("a5a500006031a0"
                                    "a08601006079feff80a81201"
                                    "400d0300c0f2fcff00000000"
                                    "64000000c80000009cffffff75");
    QCOMPARE(b.size(),44);
    tt::Parser p;const auto r=p.feed(b);QCOMPARE(r.size(),1);const auto t=r[0].telemetry;
    QCOMPARE(t.position[0],1.0);QCOMPARE(t.position[1],-1.0);QCOMPARE(t.position[2],180.0);
    QCOMPARE(t.velocity[0],2.0);QCOMPARE(t.velocity[1],-2.0);QCOMPARE(t.velocity[2],0.0);
    QCOMPARE(t.auxiliary[0],.001);QCOMPARE(t.auxiliary[1],.002);QCOMPARE(t.auxiliary[2],-.001);
    QVERIFY(t.hasStatus);QCOMPARE(t.status[2],quint8(0xa0));
    QCOMPARE(tt::demoFeedback(tt::Profile::Document,t),b);
}
void ProtocolTests::documentFragmentation(){
    tt::Telemetry t;t.position={{1,2,3}};const auto b=tt::demoFeedback(tt::Profile::Document,t);
    for(int split=0;split<=b.size();++split){tt::Parser p;auto r=p.feed(b.left(split));r+=p.feed(b.mid(split));QCOMPARE(r.size(),1);QCOMPARE(r[0].telemetry.position[2],3.0);}
    tt::Parser p;int count=0;for(char c:b)count+=p.feed(QByteArray(1,c)).size();QCOMPARE(count,1);
}
void ProtocolTests::documentResync(){
    tt::Telemetry t;t.position[0]=45;const auto good=tt::demoFeedback(tt::Profile::Document,t);
    QByteArray bad=good;bad[20]=char(quint8(bad.at(20))^0x10);
    tt::Parser p;const auto r=p.feed(QByteArray::fromHex("01a501a5")+bad+good+good);
    QCOMPARE(r.size(),2);QCOMPARE(p.stats().frames,quint64(2));QVERIFY(p.stats().badChecksums>=1);QVERIFY(p.stats().discarded>0);
}
void ProtocolTests::parameterReply(){
    QByteArray b(75,0);b[0]=b[1]=char(0xa5);b[2]=char(0xba);b[3]=char(0xe7);b[74]=char(tt::sum(b,0,74));
    tt::Parser p;QVERIFY(p.feed(b.left(50)).isEmpty());const auto r=p.feed(b.mid(50));QCOMPARE(r.size(),1);QCOMPARE(r[0].kind,tt::Packet::Parameters);QCOMPARE(r[0].parameterId,quint8(0xe7));QCOMPARE(r[0].raw.size(),75);
}
void ProtocolTests::statusFlags(){
    const auto s=tt::statusText(0xf1);QVERIFY(s.contains(QStringLiteral("速率")));QVERIFY(s.contains(QStringLiteral("运动")));QVERIFY(s.contains(QStringLiteral("闭环")));QVERIFY(s.contains(QStringLiteral("报警")));
    QCOMPARE(tt::wrap180(1-359),2.0);QCOMPARE(tt::wrap180(359-1),-2.0);
}
void ProtocolTests::statusProgressMatchesMode(){
    const QStringList low={QStringLiteral("未到位"),QStringLiteral("加减速中"),QStringLiteral("起摇中")};
    const QStringList high={QStringLiteral("已到位"),QStringLiteral("已稳速"),QStringLiteral("已达目标幅值和频率")};
    for(int mode=0;mode<3;++mode){
        const auto clear=tt::statusText(quint8(mode));const auto set=tt::statusText(quint8(mode|0xf0));
        QVERIFY(clear.contains(low[mode]));QVERIFY(clear.contains(QStringLiteral("停止")));QVERIFY(clear.contains(QStringLiteral("未闭环")));QVERIFY(clear.contains(QStringLiteral("正常")));
        QVERIFY(set.contains(high[mode]));QVERIFY(set.contains(QStringLiteral("运动")));QVERIFY(set.contains(QStringLiteral("闭环")));QVERIFY(set.contains(QStringLiteral("报警")));
    }
    for(int mode:{3,4,5,6,7,8,9,15}){
        QVERIFY(tt::statusText(quint8(mode)).contains(QStringLiteral("第7位=0（该模式未定义）")));
        QVERIFY(tt::statusText(quint8(mode|64)).contains(QStringLiteral("第7位=1（该模式未定义）")));
    }
}
void ProtocolTests::controlContracts(){
    QString e;std::array<tt::AxisCommand,3>a;tt::ControlContract c;
    QVERIFY(tt::buildControl(a,c,&e).isEmpty());QVERIFY(!e.isEmpty());c.length=32;QVERIFY(tt::buildControl(a,c,&e).isEmpty());c.negative=tt::NegativeEncoding::TwosComplement;
    a[2].opcode=0x61;a[2].p1=10;
    auto b=tt::buildControl(a,c,&e);QCOMPARE(b.size(),32);QCOMPARE(b.mid(21,4),QByteArray::fromHex("40420f00"));QCOMPARE(quint8(b.at(31)),tt::sum(b,0,31));
    QCOMPARE(quint8(b.at(2)),quint8(0x00));QCOMPARE(quint8(b.at(11)),quint8(0x00));QCOMPARE(quint8(b.at(20)),quint8(0x61));
    c.length=35;b=tt::buildControl(a,c,&e);QCOMPARE(b.size(),35);QCOMPARE(b.mid(29,5),QByteArray(5,0));QCOMPARE(quint8(b.at(34)),tt::sum(b,0,34));
}
void ProtocolTests::controlNegativeEncoding(){
    QString e;std::array<tt::AxisCommand,3>a;a[0].opcode=0x69;a[0].p2=-10;tt::ControlContract c;c.length=32;c.negative=tt::NegativeEncoding::OnesComplement;
    QCOMPARE(tt::buildControl(a,c,&e).mid(7,4),QByteArray::fromHex("bfbdf0ff"));
    c.negative=tt::NegativeEncoding::TwosComplement;QCOMPARE(tt::buildControl(a,c,&e).mid(7,4),QByteArray::fromHex("c0bdf0ff"));
}
void ProtocolTests::controlBounds(){
    QString e;std::array<tt::AxisCommand,3>a;tt::ControlContract c;c.length=32;c.negative=tt::NegativeEncoding::TwosComplement;
    a[1].p1=std::numeric_limits<double>::quiet_NaN();QVERIFY(tt::buildControl(a,c,&e).isEmpty());a[1].p1=30000;QVERIFY(tt::buildControl(a,c,&e).isEmpty());
    a[1].p1=.00001;auto b=tt::buildControl(a,c,&e);QCOMPARE(b.mid(12,4),QByteArray::fromHex("01000000"));a[1].opcode=0xff;QVERIFY(tt::buildControl(a,c,&e).isEmpty());
}
void ProtocolTests::fixedPidKnownVector(){
    QString error;
    const auto expected=QByteArray::fromHex("a5a5c60118000302d20400002e16000006120f0000000025");
    QCOMPARE(tt::buildPid(3,false,12.34,56.78,9876.54,&error),expected);
    QVERIFY(error.isEmpty());
}
void ProtocolTests::encoderKnownVector(){
    QString e;const auto b=tt::buildEncoderConfig(2,3,25,24,50000,true,&e);QCOMPARE(b.size(),20);QVERIFY(e.isEmpty());
    QCOMPARE(b.left(17),QByteArray::fromHex("a5a5c1011400020319180050c300000100"));
    quint8 x=0;for(int i=2;i<17;++i)x^=quint8(b.at(i));QCOMPARE(quint8(b.at(17)),x);QCOMPARE(b.right(2),QByteArray::fromHex("aabb"));
}
void ProtocolTests::encoderValidation(){QString e;
    QVERIFY(tt::buildEncoderConfig(0,1,25,24,50000,true,&e).isEmpty());QVERIFY(tt::buildEncoderConfig(3,3,25,24,50000,true,&e).isEmpty());
    QVERIFY(tt::buildEncoderConfig(0,3,25,24,0,true,&e).isEmpty());QVERIFY(!tt::buildEncoderConfig(0,3,25,24,0,false,&e).isEmpty());
}
void ProtocolTests::legacyMixedStream(){
    tt::Telemetry t;t.position={{1,2,3}};t.velocity[2]=-2.5;t.auxiliary[2]=-.125;
    t.speedCommand=1.25;t.positionTarget=3.5;t.counter=100;t.din=5;t.encoderErrors=9;
    // Legacy stream is still little-endian float32, ending with an Inf marker.
    const auto b=QByteArray::fromHex("0000803f00000040000040400000c8420000a0400000a03f"
                                    "000020c0000000be00006040000010410000807f");
    QCOMPARE(tt::demoFeedback(tt::Profile::H743,t),b);
    tt::Parser p(tt::Profile::H743);QVector<tt::Packet> r;
    const QByteArray mixed=b+"OK\r\n"+b+"PMOT,vmax=10.0,zone=1\r\n";
    for(char c:mixed)r+=p.feed(QByteArray(1,c));QCOMPARE(r.size(),4);QCOMPARE(r[1].text,QString("OK"));QCOMPARE(r[2].telemetry.velocity[2],-2.5);
    QCOMPARE(r[0].telemetry.speedCommand,1.25);QCOMPARE(r[0].telemetry.auxiliary[2],-.125);
    QCOMPARE(r[0].telemetry.positionTarget,3.5);QCOMPARE(r[0].telemetry.counter,quint32(100));
    QCOMPARE(r[0].telemetry.din,quint32(5));QCOMPARE(r[0].telemetry.encoderErrors,quint32(9));
    QVERIFY(!r[0].telemetry.hasVelocity[0]);QVERIFY(r[0].telemetry.hasVelocity[2]);QCOMPARE(p.stats().textLines,quint64(2));
}
void ProtocolTests::legacyCounterWrapAndReset(){
    tt::Parser p(tt::Profile::H743);tt::Telemetry t;
    for(quint32 counter:{0xfffffeu,0xffffffu,0u,3u,1u}){t.counter=counter;QCOMPARE(p.feed(tt::demoFeedback(tt::Profile::H743,t)).size(),1);}
    QCOMPARE(p.stats().counterGaps,quint64(2));QCOMPARE(p.stats().counterResets,quint64(1));
}
void ProtocolTests::legacyInvalidAndRecovery(){
    tt::Parser p(tt::Profile::H743);tt::Telemetry t;auto b=tt::demoFeedback(tt::Profile::H743,t);auto bad=b;bad.replace(0,4,QByteArray::fromHex("0000c07f"));
    const auto r=p.feed(QByteArray::fromHex("fefdfc")+bad+b);QCOMPARE(r.size(),1);QVERIFY(p.stats().discarded>=47);
}
void ProtocolTests::legacyCommands(){QString e;
    QCOMPARE(tt::legacyNumberCommand("PSEL",.0003,&e),QByteArray("$set,PSEL,0.000300\n"));
    QCOMPARE(tt::legacyNumberCommand("PACC",20,&e),QByteArray("$set,PACC,20.000000\n"));
    QVERIFY(tt::legacyNumberCommand("VSEL",2001,&e).isEmpty());QVERIFY(tt::legacyNumberCommand("PSEL",-1,&e).isEmpty());
    QVERIFY(tt::legacyNumberCommand("PACC",0,&e).isEmpty());QVERIFY(tt::legacyNumberCommand("XXX",0,&e).isEmpty());
    QCOMPARE(tt::legacyPid(false,.001,.02,0,&e),QByteArray("$set,PIDV,0.001000,0.020000,0.000000\n"));
    QVERIFY(tt::legacyPid(true,0,-1,0,&e).isEmpty());
}
void ProtocolTests::bufferBounded(){tt::Parser p;QVERIFY(p.feed(QByteArray(2*1024*1024,'x')).isEmpty());QVERIFY(p.stats().discarded>=2*1024*1024);
    tt::Telemetry t;QCOMPARE(p.feed(tt::demoFeedback(tt::Profile::Document,t)).size(),1);}
namespace {
QByteArray debugVector(int version){
    const int size=version==1?72:(version==3?89:88);QByteArray b(size,0);b[0]=b[1]=char(0xa5);b[2]=char(0xd0);b[3]=char(version);b[4]=char(size);
    if(version>=2){b.replace(71,4,QByteArray::fromHex("0000a03f"));b.replace(75,4,QByteArray::fromHex("00002040"));b.replace(79,4,QByteArray::fromHex("00007040"));b.replace(83,4,QByteArray::fromHex("00009040"));}
    b[size-1]=char(tt::sum(b,2,size-1));return b;
}
}
void ProtocolTests::debugVersionsAndFragmentation(){
    const auto old=debugVector(1),current=debugVector(2);
    for(int split=0;split<=current.size();++split){tt::Parser p;auto frames=p.feed(current.left(split));frames+=p.feed(current.mid(split));QCOMPARE(frames.size(),1);
        const auto d=frames[0].debug;QVERIFY(d.hasMotionParameters);QCOMPARE(d.vmax,1.25);QCOMPARE(d.acc,2.5);QCOMPARE(d.dec,3.75);QCOMPARE(d.jerk,4.5);}
    tt::Parser p;QVector<tt::Packet> frames;for(char c:old+current+old)frames+=p.feed(QByteArray(1,c));QCOMPARE(frames.size(),3);
    QVERIFY(!frames[0].debug.hasMotionParameters);QVERIFY(frames[1].debug.hasMotionParameters);QVERIFY(!frames[2].debug.hasMotionParameters);
}
void ProtocolTests::debugRejectsInvalidFrames(){
    const auto good=debugVector(2);QList<QByteArray> bad;
    auto version=good;version[3]=3;bad<<version;
    auto length=good;length[4]=char(255);bad<<length;
    auto checksum=good;checksum[75]=1;bad<<checksum;
    auto nan=good;nan.replace(75,4,QByteArray::fromHex("0000c07f"));nan[87]=char(tt::sum(nan,2,87));bad<<nan;
    for(const auto &b:bad){tt::Parser p;const auto frames=p.feed(b+good);QCOMPARE(frames.size(),1);QVERIFY(frames[0].debug.hasMotionParameters);QCOMPARE(frames[0].debug.acc,2.5);}
}
void ProtocolTests::debugAxisVersionsStayCompatible(){
    for(int axis:{0,2}){
        auto v3=debugVector(3);v3[87]=char(axis);v3[88]=char(tt::sum(v3,2,88));
        for(int split=0;split<=v3.size();++split){tt::Parser p;auto frames=p.feed(v3.left(split));frames+=p.feed(v3.mid(split));
            QCOMPARE(frames.size(),1);QCOMPARE(frames[0].debug.axis,quint8(axis));QVERIFY(frames[0].debug.hasMotionParameters);QCOMPARE(frames[0].debug.jerk,4.5);}
    }
    auto invalid=debugVector(3);invalid[87]=1;invalid[88]=char(tt::sum(invalid,2,88));
    tt::Parser p;const auto frames=p.feed(invalid+debugVector(1)+debugVector(3)+debugVector(2));QCOMPARE(frames.size(),3);
    QCOMPARE(frames[0].debug.axis,quint8(2));QCOMPARE(frames[1].debug.axis,quint8(0));QCOMPARE(frames[2].debug.axis,quint8(2));
}
void ProtocolTests::debugSwitchRateBounds(){
    for(int rate:{1,20,30}){const auto b=tt::buildDebugSwitch(true,rate);QCOMPARE(b.size(),12);QCOMPARE(quint8(b.at(7)),quint8(rate));QCOMPARE(quint8(b.at(11)),tt::sum(b,2,11));}
    for(int rate:{0,31,50})QVERIFY(tt::buildDebugSwitch(true,rate).isEmpty());
}
QTEST_GUILESS_MAIN(ProtocolTests)
#include "protocol_tests.moc"
