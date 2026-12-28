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
    void mechanicalZeroKnownVectors();
    void mechanicalZeroAckFragmentation();
    void mechanicalZeroAckValidation();
    void angleLimitKnownVectors();
    void angleLimitRequestValidation();
    void angleLimitReplyFragmentation();
    void angleLimitReplyValidation();
    void angleLimitBoundKnownVectors();
    void angleLimitBoundPrecision();
    void angleLimitBoundValidation();
    void protectionThresholdKnownVectors();
    void protectionThresholdValidation();
    void protectionQueryKnownVectors();
    void protectionReplyFragmentation();
    void protectionReplyValidation();
    void directionRequestKnownVectors();
    void directionRequestValidation();
    void directionReplyFragmentation();
    void directionReplyValidation();
    void overshootReportFragmentation();
    void overshootStatesAndResync();
    void overshootParserReset();
    void rollHoldRequestVectors();
    void rollHoldStatusAndRecovery();
    void rollHoldTuningRequestVectors();
    void rollHoldTuningStatusAndRecovery();
    void pidStorageRequestVectors();
    void pidStorageStatusAndRecovery();
    void digitalStatusQueryVector();
    void digitalStatusReplyFragmentation();
    void digitalStatusReplyValidation();
    void telemetry1kMixedStreamAndGaps();
};

void ProtocolTests::pidStorageRequestVectors(){
    constexpr quint32 token=0x01020304;
    constexpr quint32 revision=0x78563412;
    QCOMPARE(tt::buildPidStorage(3,0,token),
             QByteArray::fromHex("a5a5d601140003000403020100000000000000f8"));
    QCOMPARE(tt::buildPidStorage(1,5,token,revision),
             QByteArray::fromHex("a5a5d6011400010504030201123456780000000f"));
    QCOMPARE(tt::buildPidStorage(3,0,token,0,true),
             QByteArray::fromHex("a5a5d602140003000403020100000000000000f9"));
    QCOMPARE(tt::buildPidStorage(3,6,token,revision),
             QByteArray::fromHex("a5a5d60214000306040302011234567800000013"));
    QVERIFY(tt::buildPidStorage(2,6,token,revision).isEmpty());
    QVERIFY(tt::buildPidStorage(3,7,token,revision,true).isEmpty());
}

void ProtocolTests::pidStorageStatusAndRecovery(){
    const auto legacy=QByteArray::fromHex(
        "a5a5d60240000000040302010900000005050001010101000000003f0000c03f"
        "0000204000006040000090400000b04008000000000000001234567800000053");
    const auto scoped=QByteArray::fromHex(
        "a5a5d60240000000040302010900000005050001010502000000003f0000c03f"
        "0000204000006040000090400000b040080000000000000012345678001f1f96");
    const auto extended=QByteArray::fromHex(
        "a5a5d60240000200040302010900000005050001010603000000003f0000c03f"
        "0000204000006040000090400000b040080000000000000012345678003f20bb");
    for(int split=1;split<extended.size();++split){
        tt::Parser parser;
        QVERIFY(parser.feed(extended.left(split)).isEmpty());
        const auto packets=parser.feed(extended.mid(split));
        QCOMPARE(packets.size(),1);
        QCOMPARE(packets[0].kind,tt::Packet::Storage);
        const auto &status=packets[0].storage;
        QCOMPARE(status.axis,quint8(2));
        QCOMPARE(status.operation,quint8(6));
        QCOMPARE(status.format,quint16(3));
        QCOMPARE(status.token,quint32(0x01020304));
        QCOMPARE(status.revision,quint32(0x78563412));
        QCOMPARE(status.savedSections,quint8(0x3f));
        QCOMPARE(status.loadedSections,quint8(0x20));
        QCOMPARE(status.pid[5],5.5);
    }
    const auto invalid=[](QByteArray frame,int offset,char value){
        frame[offset]=value;
        frame[63]=char(tt::sum(frame,2,63));
        return frame;
    };
    tt::Parser parser;
    const auto packets=parser.feed(invalid(legacy,62,1)+invalid(scoped,61,0x20)+
                                   invalid(scoped,21,6)+invalid(extended,62,0x40)+
                                   invalid(extended,21,7)+legacy+scoped+extended);
    QCOMPARE(packets.size(),3);
    QCOMPARE(packets[0].storage.format,quint16(1));
    QCOMPARE(packets[1].storage.format,quint16(2));
    QCOMPARE(packets[1].storage.savedSections,quint8(0x1f));
    QCOMPARE(packets[2].storage.format,quint16(3));
}

void ProtocolTests::digitalStatusQueryVector(){
    QCOMPARE(tt::buildDigitalStatusQuery(),QByteArray::fromHex("a5a5e2010c000000000000ef"));
}
void ProtocolTests::digitalStatusReplyFragmentation(){
    const auto frame=QByteArray::fromHex("a5a5e3011000152a370178563412007f");
    for(int split=1;split<frame.size();++split){
        tt::Parser parser;
        QVERIFY(parser.feed(frame.left(split)).isEmpty());
        const auto frames=parser.feed(frame.mid(split));
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::DigitalStatus);
        const auto &status=frames[0].digitalStatus;
        QVERIFY(status.valid);
        QCOMPARE(status.dinFiltered,quint8(0x15));
        QCOMPARE(status.dinActive,quint8(0x2a));
        QCOMPARE(status.doutApplied,quint8(0x37));
        QCOMPARE(status.tick,quint32(0x12345678));
        QCOMPARE(parser.stats().parameterFrames,quint64(1));
        QCOMPARE(parser.stats().frames,quint64(0));
    }
}
void ProtocolTests::digitalStatusReplyValidation(){
    const auto frame=QByteArray::fromHex("a5a5e3011000152a370178563412007f");
    const auto noSample=QByteArray::fromHex("a5a5e301100000000000785634120008");
    const auto rejectAndRecover=[&](const QByteArray &bad){
        tt::Parser parser;
        const auto frames=parser.feed(bad+noSample);
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::DigitalStatus);
        QVERIFY(!frames[0].digitalStatus.valid);
        QCOMPARE(frames[0].digitalStatus.tick,quint32(0x12345678));
        QCOMPARE(frames[0].raw,noSample);
    };
    const QPair<int,int> malformedFields[]={
        {3,2},{4,15},{5,1},{6,0x40},{7,0x80},{8,0xff},{9,2},{14,1}
    };
    for(const auto &field:malformedFields){
        auto bad=frame;
        bad[field.first]=char(field.second);
        bad[15]=char(tt::sum(bad,2,15));
        rejectAndRecover(bad);
    }
    auto badChecksum=frame;
    badChecksum[15]=0;
    rejectAndRecover(badChecksum);
}

void ProtocolTests::rollHoldRequestVectors(){
    QCOMPARE(tt::buildRollHold(0),QByteArray::fromHex("a5a5e0010c000000000000ed"));
    QCOMPARE(tt::buildRollHold(0,0,0),tt::buildRollHold(0,0,2));
    QCOMPARE(tt::buildRollHold(1,1),QByteArray::fromHex("a5a5e0010c000101000000ef"));
    QCOMPARE(tt::buildRollHold(1,2),QByteArray::fromHex("a5a5e0010c000102000000f0"));
    QCOMPARE(tt::buildRollHold(2),QByteArray::fromHex("a5a5e0010c000200000000ef"));
    QCOMPARE(tt::buildRollHold(1,1,0),QByteArray::fromHex("a5a5e0010c000101010000f0"));
    QCOMPARE(tt::buildRollHold(1,2,0),QByteArray::fromHex("a5a5e0010c000102010000f1"));
    QCOMPARE(tt::buildRollHold(2,0,0),QByteArray::fromHex("a5a5e0010c000200010000f0"));
    QCOMPARE(tt::buildRollHold(1,1,2,tt::RollHoldPitch),QByteArray::fromHex("a5a5e0010c000101000100f0"));
    QCOMPARE(tt::buildRollHold(1,2,0,tt::RollHoldPitch),QByteArray::fromHex("a5a5e0010c000102010100f2"));
    QCOMPARE(tt::buildRollHold(1,1,2,tt::RollHoldRoll,1),QByteArray::fromHex("a5a5e0010c000101000001f0"));
    QCOMPARE(tt::buildRollHold(1,2,0,tt::RollHoldPitch,50),QByteArray::fromHex("a5a5e0010c00010201013224"));
    QCOMPARE(tt::buildRollHoldGainQuery(),QByteArray::fromHex("a5a5e0020c000000000000ee"));
    QCOMPARE(tt::buildRollHoldGainQuery(true),QByteArray::fromHex("a5a5e0030c000000000000ef"));
    QCOMPARE(tt::buildRollHoldWideQuery(),QByteArray::fromHex("a5a5e0040f000000000000000000f3"));
    QCOMPARE(tt::buildRollHold(1,1,2,tt::RollHoldRoll,1,1),QByteArray::fromHex("a5a5e0020c000101000201f3"));
    QCOMPARE(tt::buildRollHold(1,2,0,tt::RollHoldPitch,50,20),QByteArray::fromHex("a5a5e0020c0001020129324d"));
    QCOMPARE(tt::buildRollHold(1,2,0,tt::RollHoldPitch,100,100),QByteArray::fromHex("a5a5e0030c00010201c96420"));
    QCOMPARE(tt::buildRollHold(1,2,0,tt::RollHoldPitch,500,500),QByteArray::fromHex("a5a5e0040f0001020101f401f401e2"));
    QCOMPARE(tt::buildRollHold(1,2,0,tt::RollHoldPitch,100),tt::buildRollHold(1,2,0,tt::RollHoldPitch,100,10));
    QVERIFY(tt::buildRollHold(-1).isEmpty());
    QVERIFY(tt::buildRollHold(3).isEmpty());
    QVERIFY(tt::buildRollHold(1).isEmpty());
    QVERIFY(tt::buildRollHold(1,3).isEmpty());
    QVERIFY(tt::buildRollHold(2,1).isEmpty());
    QVERIFY(tt::buildRollHold(1,2,1).isEmpty());
    QVERIFY(tt::buildRollHold(2,0,3).isEmpty());
    QVERIFY(tt::buildRollHold(0,0,2,tt::RollHoldPitch).isEmpty());
    QVERIFY(tt::buildRollHold(2,0,0,tt::RollHoldPitch).isEmpty());
    QVERIFY(tt::buildRollHold(1,2,0,2).isEmpty());
    QVERIFY(tt::buildRollHold(1,2,0,tt::RollHoldRoll,-1).isEmpty());
    QVERIFY(tt::buildRollHold(1,2,0,tt::RollHoldRoll,tt::RollHoldMaxRateTenths+1).isEmpty());
    QVERIFY(tt::buildRollHold(0,0,2,tt::RollHoldRoll,10).isEmpty());
    QVERIFY(tt::buildRollHold(2,0,0,tt::RollHoldRoll,10).isEmpty());
    QVERIFY(tt::buildRollHold(1,1,0,tt::RollHoldRoll,1,-1).isEmpty());
    QVERIFY(tt::buildRollHold(1,1,0,tt::RollHoldRoll,1,tt::RollHoldMaxKpTenths+1).isEmpty());
    QVERIFY(tt::buildRollHold(0,0,2,tt::RollHoldRoll,0,10).isEmpty());
    QVERIFY(tt::buildRollHold(2,0,0,tt::RollHoldRoll,0,10).isEmpty());
}
void ProtocolTests::rollHoldTuningRequestVectors(){
    tt::RollHoldTuning tuning;
    tuning.rateTenths=451;
    tuning.kpTenths=258;
    tuning.boostTenths=301;
    tuning.accelTenths=302;
    tuning.brakeTenths=201;
    tuning.slewTenths=499;
    QCOMPARE(tt::buildRollHoldTuningQuery(),
             QByteArray::fromHex("a5a5e005170000000000000000000000000000000000fc"));
    QCOMPARE(tt::buildRollHoldTuningUpdate(0,tuning),
             QByteArray::fromHex("a5a5e005170003000100c30102012d012e01c900f301e1"));
    QCOMPARE(tt::buildRollHoldTuningUpdate(2,tuning),
             QByteArray::fromHex("a5a5e005170003000000c30102012d012e01c900f301e0"));
    QCOMPARE(tt::buildRollHoldTuningStart(2,0,tt::RollHoldPitch,tuning),
             QByteArray::fromHex("a5a5e005170001020101c30102012d012e01c900f301e2"));
    QCOMPARE(tt::buildRollHoldTuningQuery(true),
             QByteArray::fromHex("a5a5e00618000000000000000000000000000000000000fe"));
    QCOMPARE(tt::buildRollHoldTuningUpdate(0,tuning,true),
             QByteArray::fromHex("a5a5e006180003000100c30102012d012e01c900f30100e3"));
    tuning.previewMs=tt::RollHoldPreviewMaxMs;
    QCOMPARE(tt::buildRollHoldTuningUpdate(2,tuning,true),
             QByteArray::fromHex("a5a5e006180003000000c30102012d012e01c900f30114f6"));
    tuning.previewMs=12;
    QCOMPARE(tt::buildRollHoldTuningStart(2,0,tt::RollHoldPitch,tuning,true),
             QByteArray::fromHex("a5a5e006180001020101c30102012d012e01c900f3010cf0"));
    QCOMPARE(tt::buildRollHoldTuningStart(2,0,tt::RollHoldPitch,tuning),
             QByteArray::fromHex("a5a5e005170001020101c30102012d012e01c900f301e2"));
    for(const int previewMs:{-1,tt::RollHoldPreviewMaxMs+1}){
        auto invalid=tuning;
        invalid.previewMs=previewMs;
        QVERIFY(tt::buildRollHoldTuningUpdate(2,invalid,true).isEmpty());
        QVERIFY(tt::buildRollHoldTuningStart(2,0,tt::RollHoldPitch,invalid,true).isEmpty());
    }
    const auto v7Query=tt::buildRollHoldTuningQuery(true,true);
    QCOMPARE(v7Query.size(),26);
    QCOMPARE(quint8(v7Query[3]),quint8(7));
    QCOMPARE(quint8(v7Query[25]),tt::sum(v7Query,2,25));
    tuning.engageSpeedTenths=tt::RollHoldDefaultEngageSpeedTenths;
    const auto v7Update=tt::buildRollHoldTuningUpdate(0,tuning,true,true);
    QCOMPARE(v7Update.size(),26);
    QCOMPARE(quint8(v7Update[3]),quint8(7));
    QCOMPARE(qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(v7Update.constData()+23)),quint16(50));
    QCOMPARE(quint8(v7Update[25]),tt::sum(v7Update,2,25));
    const auto v7Start=tt::buildRollHoldTuningStart(2,0,tt::RollHoldPitch,tuning,true,true);
    QCOMPARE(v7Start.size(),26);
    QCOMPARE(quint8(v7Start[3]),quint8(7));
    QCOMPARE(qFromLittleEndian<quint16>(reinterpret_cast<const uchar *>(v7Start.constData()+23)),quint16(50));
    for(const int engageTenths:{-1,tt::RollHoldMaxEngageSpeedTenths+1}){
        auto invalid=tuning;
        invalid.engageSpeedTenths=engageTenths;
        QVERIFY(tt::buildRollHoldTuningUpdate(2,invalid,true,true).isEmpty());
        QVERIFY(tt::buildRollHoldTuningStart(2,0,tt::RollHoldPitch,invalid,true,true).isEmpty());
    }
    tuning.engageSpeedTenths=0;
    QVERIFY(!tt::buildRollHoldTuningUpdate(2,tuning,true,true).isEmpty());
    tuning.engageSpeedTenths=tt::RollHoldMaxEngageSpeedTenths;
    QVERIFY(!tt::buildRollHoldTuningUpdate(2,tuning,true,true).isEmpty());
    QVERIFY(tt::buildRollHoldTuningStart(0,0,tt::RollHoldRoll,tuning).isEmpty());
    QVERIFY(tt::buildRollHoldTuningStart(1,0,2,tuning).isEmpty());
    QVERIFY(tt::buildRollHoldTuningUpdate(1,tuning).isEmpty());
    for(auto field:{&tt::RollHoldTuning::rateTenths,&tt::RollHoldTuning::kpTenths,
                   &tt::RollHoldTuning::boostTenths,&tt::RollHoldTuning::accelTenths,
                   &tt::RollHoldTuning::brakeTenths,&tt::RollHoldTuning::slewTenths}){
        auto invalid=tuning;
        invalid.*field=-1;
        QVERIFY(tt::buildRollHoldTuningUpdate(2,invalid).isEmpty());
        invalid.*field=tt::RollHoldTuningMaxTenths+1;
        QVERIFY(tt::buildRollHoldTuningUpdate(2,invalid).isEmpty());
    }
    tuning.rateTenths=0;
    QVERIFY(tt::buildRollHoldTuningUpdate(2,tuning).isEmpty());
    tuning.rateTenths=1;
    tuning.boostTenths=0;
    tuning.accelTenths=0;
    tuning.brakeTenths=0;
    tuning.slewTenths=0;
    QVERIFY(!tt::buildRollHoldTuningUpdate(2,tuning).isEmpty());
}
void ProtocolTests::rollHoldTuningStatusAndRecovery(){
    const auto frame=QByteArray::fromHex("a5a5e1052400010078563412000020c00000003e047f020201c3012d012e01c900f301a3");
    for(int split=1;split<frame.size();++split){
        tt::Parser parser;
        QVERIFY(parser.feed(frame.left(split)).isEmpty());
        const auto packets=parser.feed(frame.mid(split));
        QCOMPARE(packets.size(),1);
        QCOMPARE(packets[0].kind,tt::Packet::RollHold);
        const auto &status=packets[0].rollHold;
        QCOMPARE(status.protocolVersion,quint8(5));
        QCOMPARE(status.axis,0);
        QCOMPARE(status.rateLimitDps,45.1);
        QCOMPARE(status.kpPerSecond,25.8);
        QCOMPARE(status.tuning.rateTenths,451);
        QCOMPARE(status.tuning.kpTenths,258);
        QCOMPARE(status.tuning.boostTenths,301);
        QCOMPARE(status.tuning.accelTenths,302);
        QCOMPARE(status.tuning.brakeTenths,201);
        QCOMPARE(status.tuning.slewTenths,499);
        QCOMPARE(status.tuning.previewMs,0);
    }
    const auto preview=QByteArray::fromHex("a5a5e1062500010078563412000020c00000003e047f020201c3012d012e01c900f3010cb1");
    for(int split=1;split<preview.size();++split){
        tt::Parser parser;
        QVERIFY(parser.feed(preview.left(split)).isEmpty());
        const auto packets=parser.feed(preview.mid(split));
        QCOMPARE(packets.size(),1);
        QCOMPARE(packets[0].kind,tt::Packet::RollHold);
        const auto &status=packets[0].rollHold;
        QCOMPARE(status.protocolVersion,quint8(6));
        QCOMPARE(status.axis,0);
        QCOMPARE(status.tuning.rateTenths,451);
        QCOMPARE(status.tuning.slewTenths,499);
        QCOMPARE(status.tuning.previewMs,12);
    }
    const auto rejected=QByteArray::fromHex("a5a5e1052400010078563412000020c00000003e04fb020201c301000000000000000005");
    tt::Parser parser;
    const auto rejection=parser.feed(rejected);
    QCOMPARE(rejection.size(),1);
    QCOMPARE(rejection[0].rollHold.axis,2);
    QVERIFY(rejection[0].rollHold.flags&tt::RollHoldTuningRejected);
    QCOMPARE(rejection[0].rollHold.tuning.accelTenths,0);
    auto badLength=frame;
    badLength[4]=char(28);
    auto badChecksum=frame;
    badChecksum[20]=char(3);
    auto badSlew=frame;
    qToLittleEndian<quint16>(tt::RollHoldTuningMaxTenths+1,reinterpret_cast<uchar *>(badSlew.data()+33));
    badSlew[35]=char(tt::sum(badSlew,2,35));
    const auto wide=QByteArray::fromHex("a5a5e1041c00010078563412000020c00000003e047b02f401f4019f");
    const auto previewRejected=QByteArray::fromHex("a5a5e1062500010078563412000020c00000003e04fb020201c3010000000000000000141b");
    auto badPreviewLength=preview;
    badPreviewLength[4]=char(36);
    auto badPreviewChecksum=preview;
    badPreviewChecksum[35]=0;
    auto badPreviewTime=preview;
    badPreviewTime[35]=char(tt::RollHoldPreviewMaxMs+1);
    badPreviewTime[36]=char(tt::sum(badPreviewTime,2,36));
    auto disabledPreview=preview;
    disabledPreview[35]=0;
    disabledPreview[36]=char(tt::sum(disabledPreview,2,36));
    const auto recovered=parser.feed(badLength+badChecksum+badSlew+badPreviewLength+badPreviewChecksum+
                                     badPreviewTime+wide+frame+previewRejected+disabledPreview);
    QCOMPARE(recovered.size(),4);
    QCOMPARE(recovered[0].rollHold.protocolVersion,quint8(4));
    QCOMPARE(recovered[1].rollHold.protocolVersion,quint8(5));
    QCOMPARE(recovered[2].rollHold.protocolVersion,quint8(6));
    QCOMPARE(recovered[2].rollHold.axis,2);
    QVERIFY(recovered[2].rollHold.flags&tt::RollHoldTuningRejected);
    QCOMPARE(recovered[2].rollHold.tuning.previewMs,tt::RollHoldPreviewMaxMs);
    QCOMPARE(recovered[3].rollHold.protocolVersion,quint8(6));
    QCOMPARE(recovered[3].rollHold.tuning.previewMs,0);

    QByteArray v7=preview;
    v7.resize(39);
    v7[3]=char(7);
    v7[4]=char(39);
    v7[35]=char(12);
    qToLittleEndian<quint16>(75,reinterpret_cast<uchar *>(v7.data()+36));
    v7[38]=char(tt::sum(v7,2,38));
    auto badV7Engage=v7;
    qToLittleEndian<quint16>(tt::RollHoldMaxEngageSpeedTenths+1,reinterpret_cast<uchar *>(badV7Engage.data()+36));
    badV7Engage[38]=char(tt::sum(badV7Engage,2,38));
    tt::Parser v7Parser;
    const auto v7Packets=v7Parser.feed(badV7Engage+v7);
    QCOMPARE(v7Packets.size(),1);
    QCOMPARE(v7Packets[0].rollHold.protocolVersion,quint8(7));
    QCOMPARE(v7Packets[0].rollHold.tuning.previewMs,12);
    QCOMPARE(v7Packets[0].rollHold.tuning.engageSpeedTenths,75);
}
void ProtocolTests::rollHoldStatusAndRecovery(){
    const auto frame=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e04030236");
    const auto ch0=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e0407023a");
    const auto selectableCh2=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e040b023e");
    const auto selectableCh0=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e040f0242");
    const auto dualRoll=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e041f0252");
    const auto dualPitch=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e043b026e");
    const auto minRate=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e045f0696");
    const auto maxRate=QByteArray::fromHex("a5a5e1011800010078563412000020c00000003e047bca76");
    const auto minGain=QByteArray::fromHex("a5a5e1021900010078563412000020c00000003e045f060199");
    const auto maxGain=QByteArray::fromHex("a5a5e1021900010078563412000020c00000003e047bca148c");
    for(const auto &axisFrame:{frame,ch0,selectableCh2,selectableCh0,dualRoll,dualPitch,minRate,maxRate,minGain,maxGain}){
        const quint8 flags=quint8(axisFrame[21]);
        for(int split=0;split<=axisFrame.size();++split){
            tt::Parser parser;
            auto packets=parser.feed(axisFrame.left(split));
            packets+=parser.feed(axisFrame.mid(split));
            QCOMPARE(packets.size(),1);
            QCOMPARE(packets[0].kind,tt::Packet::RollHold);
            const auto &d=packets[0].rollHold;
            QCOMPARE(d.state,quint8(1));
            QCOMPARE(d.reason,quint8(0));
            QCOMPARE(d.tick,quint32(0x12345678));
            QCOMPARE(d.rollDeg,-2.5);
            QCOMPARE(d.commandDps,.125);
            QCOMPARE(d.navStatus,quint8(4));
            QCOMPARE(d.flags,flags);
            QCOMPARE(d.direction,quint8(2));
            QCOMPARE(d.axis,(flags&tt::RollHoldAxisCH0)?0:2);
            QCOMPARE(d.attitude,quint8((flags&tt::RollHoldMeasurePitch)?tt::RollHoldPitch:tt::RollHoldRoll));
            QCOMPARE(d.rateLimitDps,(axisFrame==minRate||axisFrame==minGain)?0.1:(axisFrame==maxRate||axisFrame==maxGain)?5.0:1.0);
            QCOMPARE(d.gainSupported,axisFrame==minGain||axisFrame==maxGain);
            QCOMPARE(d.kpPerSecond,axisFrame==minGain?0.1:axisFrame==maxGain?2.0:1.0);
        }
    }
    const auto extended=QByteArray::fromHex("a5a5e1031a00010078563412000020c00000003e047b0264647a");
    for(int split=0;split<=extended.size();++split){
        tt::Parser parser;
        auto packets=parser.feed(extended.left(split));
        packets+=parser.feed(extended.mid(split));
        QCOMPARE(packets.size(),1);
        const auto &status=packets[0].rollHold;
        QVERIFY(status.extendedRange&&status.gainSupported);
        QCOMPARE(status.rateLimitDps,10.0);
        QCOMPARE(status.kpPerSecond,10.0);
        QCOMPARE(status.direction,quint8(2));
    }
    for(int n:{63,64}){
        auto rateFrame=extended;
        rateFrame[24]=char(n);
        rateFrame[25]=char(tt::sum(rateFrame,2,25));
        tt::Parser parser;
        const auto packets=parser.feed(rateFrame);
        QCOMPARE(packets.size(),1);
        QCOMPARE(packets[0].rollHold.rateLimitDps,n/10.0);
    }
    for(int field:{23,24}){
        auto tooHigh=extended;
        tooHigh[field]=char(101);
        tooHigh[25]=char(tt::sum(tooHigh,2,25));
        tt::Parser parser;
        QVERIFY(parser.feed(tooHigh).isEmpty());
    }
    const auto wide=QByteArray::fromHex("a5a5e1041c00010078563412000020c00000003e047b02f401f4019f");
    for(int split=0;split<=wide.size();++split){
        tt::Parser parser;
        auto packets=parser.feed(wide.left(split));
        packets+=parser.feed(wide.mid(split));
        QCOMPARE(packets.size(),1);
        QCOMPARE(packets[0].rollHold.protocolVersion,quint8(4));
        QCOMPARE(packets[0].rollHold.rateLimitDps,50.0);
        QCOMPARE(packets[0].rollHold.kpPerSecond,50.0);
    }
    for(int field:{23,25}){
        auto tooHigh=wide;
        const quint16 over=field==23?quint16(tt::RollHoldMaxKpTenths+1):quint16(tt::RollHoldMaxRateTenths+1);
        qToLittleEndian<quint16>(over,reinterpret_cast<uchar*>(tooHigh.data()+field));
        tooHigh[27]=char(tt::sum(tooHigh,2,27));
        tt::Parser parser;
        QVERIFY(parser.feed(tooHigh).isEmpty());
    }
    const auto attitudeFrame=QByteArray::fromHex("a5a5e401160078563412000020c00000803eff0401b1");
    for(int split=0;split<=attitudeFrame.size();++split){
        tt::Parser parser;
        auto packets=parser.feed(attitudeFrame.left(split));
        packets+=parser.feed(attitudeFrame.mid(split));
        QCOMPARE(packets.size(),1);
        QCOMPARE(packets[0].kind,tt::Packet::InsAttitude);
        const auto &attitude=packets[0].insAttitude;
        QCOMPARE(attitude.tick,quint32(0x12345678));
        QCOMPARE(attitude.rollDeg,-2.5);
        QCOMPARE(attitude.pitchDeg,.25);
        QCOMPARE(attitude.sequence,quint8(255));
        QCOMPARE(attitude.navStatus,quint8(4));
        QVERIFY(attitude.valid);
    }
    auto badChecksum=frame;
    badChecksum[20]=char(3);
    auto badFlag=frame;
    badFlag[21]=char(0x83);
    badFlag[23]=char(tt::sum(badFlag,2,23));
    auto badReason=frame;
    badReason[7]=char(11); // 9/10 为编码器工作区拒绝与限位归零保持，11 起无效。
    badReason[23]=char(tt::sum(badReason,2,23));
    auto badValue=frame;
    badValue.replace(12,4,QByteArray::fromHex("0000807f"));
    badValue[23]=char(tt::sum(badValue,2,23));
    auto zeroRate=minRate;
    zeroRate[22]=char(2);
    zeroRate[23]=char(tt::sum(zeroRate,2,23));
    auto excessiveRate=maxRate;
    excessiveRate[22]=char((51<<2)|2);
    excessiveRate[23]=char(tt::sum(excessiveRate,2,23));
    auto badDirection=maxRate;
    badDirection[22]=char((50<<2)|3);
    badDirection[23]=char(tt::sum(badDirection,2,23));
    auto zeroGain=minGain;
    zeroGain[23]=char(0);
    zeroGain[24]=char(tt::sum(zeroGain,2,24));
    auto excessiveGain=maxGain;
    excessiveGain[23]=char(21);
    excessiveGain[24]=char(tt::sum(excessiveGain,2,24));
    auto badGainLength=frame;
    badGainLength[3]=char(2);
    badGainLength[23]=char(tt::sum(badGainLength,2,23));
    tt::Parser parser;
    QCOMPARE(parser.feed(badChecksum+badFlag+badReason+badValue+zeroRate+excessiveRate+badDirection+
                         zeroGain+excessiveGain+badGainLength+frame).size(),1);
    QCOMPARE(parser.stats().badChecksums,quint64(1));
    const auto conflict=QByteArray::fromHex("a5a5e1011800000878563412000020c00000003e043b0275");
    const auto packets=parser.feed(conflict);
    QCOMPARE(packets.size(),1);
    QCOMPARE(packets[0].kind,tt::Packet::RollHold);
    QCOMPARE(packets[0].rollHold.reason,quint8(8));
    QVERIFY(tt::statusText(0x2a).contains(QStringLiteral("横滚稳定")));
}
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
void ProtocolTests::mechanicalZeroKnownVectors(){
    QCOMPARE(tt::buildMechanicalZero(1,0x1234),
             QByteArray::fromHex("a5a5c70114000101013412000001002600000000"));
    QCOMPARE(tt::buildMechanicalZero(3,0xffff),
             QByteArray::fromHex("a5a5c7011400030101ffff00000100e000000000"));
    for(int axis:{-1,0,2,4})
        QVERIFY(tt::buildMechanicalZero(axis,0x1234).isEmpty());
}
void ProtocolTests::mechanicalZeroAckFragmentation(){
    const auto ack=QByteArray::fromHex("a5a5d8010b00010034122b");
    for(int split=0;split<=ack.size();++split){
        tt::Parser p;
        auto frames=p.feed(ack.left(split));
        frames+=p.feed(ack.mid(split));
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::MechanicalZero);
        QCOMPARE(frames[0].raw,ack);
        QCOMPARE(frames[0].mechanicalZero.axis,quint8(1));
        QCOMPARE(quint8(frames[0].mechanicalZero.result),quint8(tt::MechanicalZeroResult::Success));
        QCOMPARE(frames[0].mechanicalZero.requestId,quint16(0x1234));
    }
}
void ProtocolTests::mechanicalZeroAckValidation(){
    const auto invalidAxis=QByteArray::fromHex("a5a5d8010b000201cdab5f");
    const auto busy=QByteArray::fromHex("a5a5d8010b000304efbe98");
    const auto badChecksum=QByteArray::fromHex("a5a5d8010b000304efbe99");
    const auto badAxis=QByteArray::fromHex("a5a5d8010b000200cdab5e");
    const auto limitsActive=QByteArray::fromHex("a5a5d8010b000305efbe99");
    const auto badResult=QByteArray::fromHex("a5a5d8010b000306efbe9a");
    const auto badLength=QByteArray::fromHex("a5a5d8010c000304efbe99");
    const auto badVersion=QByteArray::fromHex("a5a5d8020b000304efbe99");

    tt::Parser p;
    const auto feedback=tt::demoFeedback(tt::Profile::Document,{});
    const auto frames=p.feed(badChecksum+badAxis+badResult+badLength+badVersion+invalidAxis+feedback+busy+limitsActive);
    QCOMPARE(frames.size(),4);
    QCOMPARE(p.stats().badChecksums,quint64(1));
    QCOMPARE(frames[0].kind,tt::Packet::MechanicalZero);
    QCOMPARE(frames[0].mechanicalZero.axis,quint8(2));
    QCOMPARE(quint8(frames[0].mechanicalZero.result),quint8(tt::MechanicalZeroResult::InvalidAxis));
    QCOMPARE(frames[0].mechanicalZero.requestId,quint16(0xabcd));
    QCOMPARE(frames[1].kind,tt::Packet::Feedback);
    QCOMPARE(frames[2].kind,tt::Packet::MechanicalZero);
    QCOMPARE(frames[2].mechanicalZero.axis,quint8(3));
    QCOMPARE(quint8(frames[2].mechanicalZero.result),quint8(tt::MechanicalZeroResult::Busy));
    QCOMPARE(frames[2].mechanicalZero.requestId,quint16(0xbeef));
    QCOMPARE(frames[3].kind,tt::Packet::MechanicalZero);
    QCOMPARE(quint8(frames[3].mechanicalZero.result),quint8(tt::MechanicalZeroResult::LimitsActive));
}
void ProtocolTests::angleLimitKnownVectors(){
    using Op=tt::AngleLimitOperation;
    QCOMPARE(tt::buildAngleLimit(1,Op::Query,0x1234),
             QByteArray::fromHex("a5a5d90114000100000000000000000034120035"));
    QCOMPARE(tt::buildAngleLimit(3,Op::Apply,0xbeef,-30.5,45.75),
             QByteArray::fromHex("a5a5d90114000301f075d1ff18cf4500efbe0000"));
    QCOMPARE(tt::buildAngleLimit(3,Op::Disable,0xffff),
             QByteArray::fromHex("a5a5d901140003020000000000000000ffff00f1"));
}
void ProtocolTests::angleLimitRequestValidation(){
    using Op=tt::AngleLimitOperation;
    for(int axis:{-1,0,2,4})
        QVERIFY(tt::buildAngleLimit(axis,Op::Query,1).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op::Query,0).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op(3),1).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op::Query,1,-10,10).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op::Disable,1,-10,10).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op::Apply,1,std::numeric_limits<double>::quiet_NaN(),10).isEmpty());
    for(double lower:{-180.,-179.999999,0.1})
        QVERIFY(tt::buildAngleLimit(1,Op::Apply,1,lower,10).isEmpty());
    for(double upper:{180.,179.999999,-0.1})
        QVERIFY(tt::buildAngleLimit(1,Op::Apply,1,-10,upper).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op::Apply,1,0,0).isEmpty());
    QVERIFY(tt::buildAngleLimit(1,Op::Apply,1,-0.000001,0.000001).isEmpty());
    QVERIFY(!tt::buildAngleLimit(1,Op::Apply,1,0,0.00001).isEmpty());
    QVERIFY(!tt::buildAngleLimit(1,Op::Apply,1,-0.00001,0).isEmpty());
}
void ProtocolTests::angleLimitReplyFragmentation(){
    const auto ack=QByteArray::fromHex("a5a5da01180003000301f075d1ff18cf4500efbe00000008");
    for(int split=0;split<=ack.size();++split){
        tt::Parser p;
        auto frames=p.feed(ack.left(split));
        frames+=p.feed(ack.mid(split));
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::AngleLimit);
        QCOMPARE(frames[0].raw,ack);
        const auto &d=frames[0].angleLimit;
        QCOMPARE(d.axis,quint8(3));
        QCOMPARE(quint8(d.result),quint8(tt::AngleLimitResult::Success));
        QCOMPARE(d.flags,quint8(tt::AngleLimitLowerEnabled|tt::AngleLimitUpperEnabled));
        QCOMPARE(quint8(d.alarm),quint8(tt::AngleLimitAlarm::Lower));
        QCOMPARE(d.lower,-30.5);
        QCOMPARE(d.upper,45.75);
        QCOMPARE(d.requestId,quint16(0xbeef));
    }
}
void ProtocolTests::angleLimitReplyValidation(){
    const auto unsolicited=QByteArray::fromHex("a5a5da011800010002020000000040548900000000000015");
    const auto invalidAxis=QByteArray::fromHex("a5a5da01180002010000000000000000000021430000005a");
    const auto badResult=QByteArray::fromHex("a5a5da01180001060202000000004054890000000000001b");
    const auto badFlags=QByteArray::fromHex("a5a5da011800010004020000000040548900000000000017");
    const auto badAlarm=QByteArray::fromHex("a5a5da011800010002030000000040548900000000000016");
    const auto badReserved=QByteArray::fromHex("a5a5da011800010002020000000040548900000001000016");
    const auto badVersion=QByteArray::fromHex("a5a5da021800010002020000000040548900000000000016");
    auto badChecksum=unsolicited;
    badChecksum[23]=0;
    tt::Parser p;
    const auto frames=p.feed(badResult+badFlags+badAlarm+badReserved+badVersion+badChecksum+unsolicited+invalidAxis);
    QCOMPARE(frames.size(),2);
    QCOMPARE(p.stats().badChecksums,quint64(1));
    QCOMPARE(frames[0].kind,tt::Packet::AngleLimit);
    QCOMPARE(frames[0].angleLimit.axis,quint8(1));
    QCOMPARE(frames[0].angleLimit.flags,quint8(tt::AngleLimitUpperEnabled));
    QCOMPARE(quint8(frames[0].angleLimit.alarm),quint8(tt::AngleLimitAlarm::Upper));
    QCOMPARE(frames[0].angleLimit.upper,90.);
    QCOMPARE(frames[0].angleLimit.requestId,quint16(0));
    QCOMPARE(frames[1].kind,tt::Packet::AngleLimit);
    QCOMPARE(frames[1].angleLimit.axis,quint8(2));
    QCOMPARE(quint8(frames[1].angleLimit.result),quint8(tt::AngleLimitResult::InvalidAxis));
    QCOMPARE(frames[1].angleLimit.requestId,quint16(0x4321));
}
void ProtocolTests::angleLimitBoundKnownVectors(){
    using Bound=tt::AngleLimitBound;
    QCOMPARE(tt::buildAngleLimitBound(1,true,Bound::Upper,90.),
             QByteArray::fromHex("a5a5c30114000101010000004000001b00000000"));
    QCOMPARE(tt::buildAngleLimitBound(3,true,Bound::Lower,-12.50001),
             QByteArray::fromHex("a5a5c30114000301024f711cf70000b100000000"));
    QCOMPARE(tt::buildAngleLimitBound(3,false,Bound::Lower,-12.50001),
             QByteArray::fromHex("a5a5c3011400030002000000000000dd00000000"));
    QCOMPARE(tt::buildAngleLimitBound(3,true,Bound::Upper,179.99999),
             QByteArray::fromHex("a5a5c301140003010189ffff7f0000e300000000"));
    QCOMPARE(tt::buildAngleLimitBound(1,true,Bound::Lower,-179.99999),
             QByteArray::fromHex("a5a5c3011400010102770000800000d300000000"));
}
void ProtocolTests::angleLimitBoundPrecision(){
    using Bound=tt::AngleLimitBound;
    for(int n:{0,1,2,100,749999,1250001,9000000,17999999}){
        for(int sign:{-1,1}){
            const int ticks=n*sign;
            const Bound bound=sign<0?Bound::Lower:Bound::Upper;
            const auto request=tt::buildAngleLimitBound(1,true,bound,ticks/100000.);
            QCOMPARE(request.size(),20);
            const quint32 bits=qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(request.constData()+9));
            const qint64 phase=bits&0x80000000u?qint64(bits)-0x100000000LL:qint64(bits);
            // The firmware truncates correctly signed phase inward to 1e-5°.
            QCOMPARE(phase*36000000LL/0x100000000LL,qint64(ticks));
            if(n==0)QCOMPARE(bits,quint32(0));
        }
    }
}
void ProtocolTests::angleLimitBoundValidation(){
    using Bound=tt::AngleLimitBound;
    for(int axis:{-1,0,2,4})
        QVERIFY(tt::buildAngleLimitBound(axis,true,Bound::Upper,1.).isEmpty());
    QVERIFY(tt::buildAngleLimitBound(1,true,Bound(0),0.).isEmpty());
    QVERIFY(tt::buildAngleLimitBound(1,false,Bound(3),0.).isEmpty());
    QVERIFY(tt::buildAngleLimitBound(1,true,Bound::Lower,0.00001).isEmpty());
    QVERIFY(tt::buildAngleLimitBound(1,true,Bound::Upper,-0.00001).isEmpty());
    QVERIFY(tt::buildAngleLimitBound(1,true,Bound::Lower,-180.).isEmpty());
    QVERIFY(tt::buildAngleLimitBound(1,true,Bound::Upper,179.999999).isEmpty());
    const double nan=std::numeric_limits<double>::quiet_NaN();
    QVERIFY(tt::buildAngleLimitBound(1,true,Bound::Upper,nan).isEmpty());
    QCOMPARE(tt::buildAngleLimitBound(1,false,Bound::Upper,nan),
             tt::buildAngleLimitBound(1,false,Bound::Upper,0.));
}
void ProtocolTests::protectionThresholdKnownVectors(){
    using Type=tt::ProtectionType;
    QCOMPARE(tt::buildProtectionThreshold(1,true,Type::PositionError,.25),
             QByteArray::fromHex("a5a5c4011400010101190000000000f500000000"));
    QCOMPARE(tt::buildProtectionThreshold(1,true,Type::PositionError,0.),
             QByteArray::fromHex("a5a5c4011400010101000000000000dc00000000"));
    QCOMPARE(tt::buildProtectionThreshold(3,true,Type::Speed,123.45),
             QByteArray::fromHex("a5a5c40114000301023930000000004800000000"));
    QCOMPARE(tt::buildProtectionThreshold(3,true,Type::Acceleration,1000.),
             QByteArray::fromHex("a5a5c4011400030103a086010000000700000000"));
    QCOMPARE(tt::buildProtectionThreshold(3,false,Type::Acceleration,1000.),
             QByteArray::fromHex("a5a5c4011400030003000000000000df00000000"));
}
void ProtocolTests::protectionThresholdValidation(){
    using Type=tt::ProtectionType;
    for(int axis:{-1,0,2,4})
        QVERIFY(tt::buildProtectionThreshold(axis,true,Type::Speed,1.).isEmpty());
    QVERIFY(tt::buildProtectionThreshold(1,true,Type(0),1.).isEmpty());
    QVERIFY(tt::buildProtectionThreshold(1,false,Type::Feedback,1.).isEmpty());
    for(double value:{-.01,1000.01,std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::infinity()})
        QVERIFY(tt::buildProtectionThreshold(1,true,Type::Acceleration,value).isEmpty());
    QVERIFY(!tt::buildProtectionThreshold(1,true,Type::PositionError,.01).isEmpty());
}
void ProtocolTests::protectionQueryKnownVectors(){
    QCOMPARE(tt::buildProtectionQuery(1,0x1234),QByteArray::fromHex("a5a5db010c0001341200002f"));
    QCOMPARE(tt::buildProtectionQuery(3,0xffff),QByteArray::fromHex("a5a5db010c0003ffff0000e9"));
    QVERIFY(tt::buildProtectionQuery(1,0).isEmpty());
    QVERIFY(tt::buildProtectionQuery(2,1).isEmpty());
}
void ProtocolTests::protectionReplyFragmentation(){
    const auto frame=QByteArray::fromHex("a5a5dc012000030005031900000039300000a0860100efbe8a87010000000070");
    for(int split=0;split<=frame.size();++split){
        tt::Parser p;
        auto frames=p.feed(frame.left(split));
        frames+=p.feed(frame.mid(split));
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::Protection);
        const auto &d=frames[0].protection;
        QCOMPARE(d.axis,quint8(3));
        QCOMPARE(quint8(d.result),quint8(tt::ProtectionResult::Success));
        QCOMPARE(d.flags,quint8(tt::ProtectionPositionErrorEnabled|tt::ProtectionAccelerationEnabled));
        QCOMPARE(quint8(d.alarm),quint8(tt::ProtectionType::Acceleration));
        QCOMPARE(d.threshold[0],.25);
        QCOMPARE(d.threshold[1],123.45); // Retained value is not an enabled bit.
        QCOMPARE(d.threshold[2],1000.);
        QCOMPARE(d.requestId,quint16(0xbeef));
        QCOMPARE(d.tripValue,1002.34);
        QCOMPARE(frames[0].raw,frame);
    }
}
void ProtocolTests::protectionReplyValidation(){
    const auto unsolicited=QByteArray::fromHex("a5a5dc0120000100020000000000393000000000000000000000000000000069");
    const auto feedbackAlarm=QByteArray::fromHex("a5a5dc012000010002040000000039300000000000000000000000000000006d");
    const auto invalidAxis=QByteArray::fromHex("a5a5dc0120000201000000000000000000000000000021430000000000000064");
    const auto badResult=QByteArray::fromHex("a5a5dc012000010602000000000039300000000000000000000000000000006f");
    const auto badFlags=QByteArray::fromHex("a5a5dc012000010008000000000039300000000000000000000000000000006f");
    const auto badAlarm=QByteArray::fromHex("a5a5dc012000010002050000000039300000000000000000000000000000006e");
    const auto badTrip=QByteArray::fromHex("a5a5dc0120000100020400000000393000000000000000001900000000000086");
    const auto badThreshold=QByteArray::fromHex("a5a5dc0120000100020000000000a18601000000000000000000000000000028");
    const auto badVersion=QByteArray::fromHex("a5a5dc022000010002000000000039300000000000000000000000000000006a");
    const auto oldLayout=QByteArray::fromHex("a5a5dc011c0001000200000000003930000000000000000000000065");
    const auto badReserved=QByteArray::fromHex("a5a5dc012000010002000000000039300000000000000000000000000100006a");
    auto badChecksum=unsolicited;
    badChecksum[31]=0;
    tt::Parser p;
    const auto frames=p.feed(badResult+badFlags+badAlarm+badTrip+badThreshold+badVersion+oldLayout+
                             badReserved+badChecksum+unsolicited+invalidAxis+feedbackAlarm);
    QCOMPARE(frames.size(),3);
    QCOMPARE(p.stats().badChecksums,quint64(1));
    QCOMPARE(frames[0].kind,tt::Packet::Protection);
    QCOMPARE(frames[0].protection.axis,quint8(1));
    QCOMPARE(frames[0].protection.flags,quint8(tt::ProtectionSpeedEnabled));
    QCOMPARE(quint8(frames[0].protection.alarm),quint8(tt::ProtectionType::None));
    QCOMPARE(frames[0].protection.requestId,quint16(0));
    QCOMPARE(frames[1].kind,tt::Packet::Protection);
    QCOMPARE(frames[1].protection.axis,quint8(2));
    QCOMPARE(quint8(frames[1].protection.result),quint8(tt::ProtectionResult::InvalidAxis));
    QCOMPARE(frames[1].protection.requestId,quint16(0x4321));
    QCOMPARE(frames[2].kind,tt::Packet::Protection);
    QCOMPARE(quint8(frames[2].protection.alarm),quint8(tt::ProtectionType::Feedback));
    QCOMPARE(frames[2].protection.tripValue,0.);
}
void ProtocolTests::directionRequestKnownVectors(){
    using Direction=tt::Direction;
    using Kind=tt::DirectionKind;
    QCOMPARE(tt::buildDirectionConfig(1,Kind::DaOutput,Direction::Negative),
             QByteArray::fromHex("a5a5c80114000102000000e00000000000000000"));
    QCOMPARE(tt::buildDirectionConfig(3,Kind::Measurement,Direction::Positive),
             QByteArray::fromHex("a5a5c90114000301000000e20000000000000000"));
    QCOMPARE(tt::buildDirectionQuery(1,0x1234),QByteArray::fromHex("a5a5dd010c00013412000031"));
    QCOMPARE(tt::buildDirectionQuery(3,0xbeef),QByteArray::fromHex("a5a5dd010c0003efbe00009a"));
}
void ProtocolTests::directionRequestValidation(){
    using Direction=tt::Direction;
    using Kind=tt::DirectionKind;
    for(int axis:{-1,0,2,4}){
        QVERIFY(tt::buildDirectionConfig(axis,Kind::Measurement,Direction::Positive).isEmpty());
        QVERIFY(tt::buildDirectionQuery(axis,1).isEmpty());
    }
    QVERIFY(tt::buildDirectionQuery(3,0).isEmpty());
    QVERIFY(tt::buildDirectionConfig(1,Kind::Query,Direction::Positive).isEmpty());
    QVERIFY(tt::buildDirectionConfig(1,Kind(0xca),Direction::Positive).isEmpty());
    QVERIFY(tt::buildDirectionConfig(1,Kind::DaOutput,Direction::Unknown).isEmpty());
    QVERIFY(tt::buildDirectionConfig(1,Kind::DaOutput,Direction(3)).isEmpty());
}
void ProtocolTests::directionReplyFragmentation(){
    const auto query=QByteArray::fromHex("a5a5de011000030000010200efbe00a2");
    for(int split=0;split<=query.size();++split){
        tt::Parser p;
        auto frames=p.feed(query.left(split));
        frames+=p.feed(query.mid(split));
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::AxisDirection);
        QCOMPARE(frames[0].raw,query);
        const auto &d=frames[0].direction;
        QCOMPARE(d.axis,quint8(3));
        QCOMPARE(quint8(d.result),quint8(tt::DirectionResult::Success));
        QCOMPARE(quint8(d.operation),quint8(tt::DirectionKind::Query));
        QCOMPARE(quint8(d.da),quint8(tt::Direction::Positive));
        QCOMPARE(quint8(d.measurement),quint8(tt::Direction::Negative));
        QCOMPARE(d.requestId,quint16(0xbeef));
        QVERIFY(!d.rearmBlocked);
    }
}
void ProtocolTests::directionReplyValidation(){
    const auto unsolicited=QByteArray::fromHex("a5a5de011000010000010100000000f2");
    const auto busy=QByteArray::fromHex("a5a5de0110000105c8010101000000c0");
    const auto limits=QByteArray::fromHex("a5a5de0110000306c9010200000000c4");
    const auto invalidAxis=QByteArray::fromHex("a5a5de01100002010000000034120038");
    const auto invalidDirection=QByteArray::fromHex("a5a5de0110000302c9010201000000c1");
    const auto badResult=QByteArray::fromHex("a5a5de011000010700010200000000fa");
    const auto badOperation=QByteArray::fromHex("a5a5de0110000100ca010200000000bd");
    const auto badDa=QByteArray::fromHex("a5a5de011000010000000200000000f2");
    const auto badMeasurement=QByteArray::fromHex("a5a5de011000010000010300000000f4");
    const auto badBlocked=QByteArray::fromHex("a5a5de011000010000010202000000f5");
    const auto badConfigId=QByteArray::fromHex("a5a5de0110000100c8010201070000c3");
    const auto badAxisSigns=QByteArray::fromHex("a5a5de0110000201000101003412003a");
    const auto badAxisBlocked=QByteArray::fromHex("a5a5de01100002010000000134120039");
    const auto badReserved=QByteArray::fromHex("a5a5de011000010000010200000001f4");
    const auto badVersion=QByteArray::fromHex("a5a5de021000010000010200000000f4");
    const auto badLength=QByteArray::fromHex("a5a5de010f00010000010200000000f2");
    auto badChecksum=unsolicited;
    badChecksum[15]=0;
    tt::Parser p;
    const auto frames=p.feed(badResult+badOperation+badDa+badMeasurement+badBlocked+
                             badConfigId+badAxisSigns+badAxisBlocked+badReserved+badVersion+
                             badLength+badChecksum+unsolicited+busy+limits+invalidAxis+invalidDirection);
    QCOMPARE(frames.size(),5);
    QCOMPARE(p.stats().badChecksums,quint64(1));
    for(const auto &f:frames)QCOMPARE(f.kind,tt::Packet::AxisDirection);
    QCOMPARE(quint8(frames[0].direction.operation),quint8(tt::DirectionKind::Query));
    QCOMPARE(frames[0].direction.requestId,quint16(0));
    QCOMPARE(quint8(frames[1].direction.result),quint8(tt::DirectionResult::Busy));
    QCOMPARE(quint8(frames[1].direction.operation),quint8(tt::DirectionKind::DaOutput));
    QVERIFY(frames[1].direction.rearmBlocked);
    QCOMPARE(quint8(frames[2].direction.result),quint8(tt::DirectionResult::LimitsActive));
    QCOMPARE(quint8(frames[2].direction.operation),quint8(tt::DirectionKind::Measurement));
    QCOMPARE(frames[3].direction.axis,quint8(2));
    QCOMPARE(quint8(frames[3].direction.result),quint8(tt::DirectionResult::InvalidAxis));
    QCOMPARE(quint8(frames[3].direction.da),quint8(tt::Direction::Unknown));
    QCOMPARE(frames[3].direction.requestId,quint16(0x1234));
    QCOMPARE(quint8(frames[4].direction.result),quint8(tt::DirectionResult::InvalidDirection));
    QCOMPARE(quint8(frames[4].direction.measurement),quint8(tt::Direction::Negative));
}
void ProtocolTests::overshootReportFragmentation(){
    const auto complete=QByteArray::fromHex("a5a5df01180003025634abff943f1602d2040000000000f2");
    for(int split=0;split<=complete.size();++split){
        tt::Parser p;
        auto frames=p.feed(complete.left(split));
        frames+=p.feed(complete.mid(split));
        QCOMPARE(frames.size(),1);
        QCOMPARE(frames[0].kind,tt::Packet::Overshoot);
        QCOMPARE(frames[0].raw,complete);
        const auto &d=frames[0].overshoot;
        QCOMPARE(d.axis,quint8(3));
        QCOMPARE(quint8(d.state),quint8(tt::OvershootState::Complete));
        QCOMPARE(d.moveId,quint32(0xffab3456u));
        QCOMPARE(d.target,350.125);
        QCOMPARE(d.peakArcseconds,.44424);
        QCOMPARE(p.stats().frames,quint64(0));
    }
}
void ProtocolTests::overshootStatesAndResync(){
    const auto none=QByteArray::fromHex("a5a5df0118000300000000000000000000000000000000fb");
    const auto tracking=QByteArray::fromHex("a5a5df011800010111000000ff5025020a0000000000008b");
    const auto interrupted=QByteArray::fromHex("a5a5df011800010311000000ff50250225000000000000a8");
    const auto feedbackGap=QByteArray::fromHex("a5a5df011800030401000000000000006b0000000000006b");
    const auto badState=QByteArray::fromHex("a5a5df0118000105010000000000000000000000000000ff");
    const auto badAxis=QByteArray::fromHex("a5a5df011800020401000000000000006b0000000000006a");
    const auto badTarget=QByteArray::fromHex("a5a5df011800010201000000005125026b000000000000df");
    const auto badReserved=QByteArray::fromHex("a5a5df011800030401000000000000006b0000000001006c");
    const auto badLength=QByteArray::fromHex("a5a5df011900030401000000000000006b0000000000006c");
    const auto badVersion=QByteArray::fromHex("a5a5df021800030401000000000000006b0000000000006c");
    auto badChecksum=tracking;
    badChecksum[23]=0;
    const auto feedback=tt::demoFeedback(tt::Profile::Document,{});
    const auto zeroAck=QByteArray::fromHex("a5a5d8010b00010034122b");
    tt::Parser p;
    const auto frames=p.feed(badChecksum+none+badState+badAxis+badTarget+badReserved+badLength+
                             badVersion+tracking+feedback+interrupted+zeroAck+feedbackGap);
    QCOMPARE(frames.size(),6);
    QCOMPARE(p.stats().badChecksums,quint64(1));
    QCOMPARE(p.stats().frames,quint64(1));
    QCOMPARE(frames[0].kind,tt::Packet::Overshoot);
    QCOMPARE(quint8(frames[0].overshoot.state),quint8(tt::OvershootState::None));
    QCOMPARE(frames[0].overshoot.peakArcseconds,0.);
    QCOMPARE(frames[1].kind,tt::Packet::Overshoot);
    QCOMPARE(quint8(frames[1].overshoot.state),quint8(tt::OvershootState::Tracking));
    QCOMPARE(frames[1].overshoot.axis,quint8(1));
    QCOMPARE(frames[1].overshoot.target,359.99999);
    QCOMPARE(frames[2].kind,tt::Packet::Feedback);
    QCOMPARE(frames[3].kind,tt::Packet::Overshoot);
    QCOMPARE(quint8(frames[3].overshoot.state),quint8(tt::OvershootState::Interrupted));
    QCOMPARE(frames[3].overshoot.moveId,frames[1].overshoot.moveId);
    QCOMPARE(frames[3].overshoot.peakArcseconds,.01332);
    QCOMPARE(frames[4].kind,tt::Packet::MechanicalZero);
    QCOMPARE(frames[5].kind,tt::Packet::Overshoot);
    QCOMPARE(quint8(frames[5].overshoot.state),quint8(tt::OvershootState::FeedbackGap));
    QCOMPARE(frames[5].overshoot.axis,quint8(3));
}
void ProtocolTests::overshootParserReset(){
    const auto complete=QByteArray::fromHex("a5a5df01180003025634abff943f1602d2040000000000f2");
    tt::Parser p;
    QVERIFY(p.feed(complete.left(12)).isEmpty());
    p.reset(tt::Profile::Document);
    QVERIFY(p.feed(complete.mid(12)).isEmpty());
    QCOMPARE(p.stats().parameterFrames,quint64(0));
    QCOMPARE(p.feed(complete).size(),1);
    QCOMPARE(p.stats().parameterFrames,quint64(1));
}
void ProtocolTests::telemetry1kMixedStreamAndGaps(){
    tt::Telemetry1kFrame a;
    a.counter=254;a.navStatus=4;a.insSequence=11;a.flags=7;a.tick=1000;
    a.gyroDps={{12.5,-3.25,0.75}};a.rollDeg=1.5;a.pitchDeg=-2.25;
    a.encoderDeg={{10.1234567,350.7654321}};a.daVolts={{1.25,-0.5}};
    auto b=a;b.counter=255;b.tick=1001;
    auto c=a;c.counter=2;c.tick=1004; // 跳变丢失 0、1 两帧。
    QByteArray board(15,0);
    board[0]=char(0xaa);board[1]=char(0xaa);board[2]=char(0xdd);
    board[3]=1;board[4]=1;board[5]=0x3f;
    board[14]=char(tt::sum(board,2,14));
    auto bad=tt::encodeTelemetry1k(a);bad[48]=char(quint8(bad[48])^0xffu);
    const QByteArray stream=QByteArray::fromHex("1122")+tt::encodeTelemetry1k(a)+board+bad+
        tt::encodeTelemetry1k(b)+tt::encodeTelemetry1k(c);
    tt::Telemetry1kParser p;
    QVector<tt::Telemetry1kFrame> got;
    for(int i=0;i<stream.size();i+=7)got+=p.feed(stream.mid(i,7));
    QCOMPARE(got.size(),3);
    QCOMPARE(got[0].counter,quint8(254));
    QCOMPARE(got[0].gyroDps[0],12.5);QCOMPARE(got[0].gyroDps[1],-3.25);QCOMPARE(got[0].gyroDps[2],0.75);
    QCOMPARE(got[0].rollDeg,1.5);QCOMPARE(got[0].pitchDeg,-2.25);
    QVERIFY(std::abs(got[0].encoderDeg[0]-10.1234567)<1e-6);
    QVERIFY(std::abs(got[0].encoderDeg[1]-350.7654321)<1e-6);
    QCOMPARE(got[0].daVolts[0],1.25);QCOMPARE(got[0].daVolts[1],-0.5);
    QCOMPARE(p.stats().boardFrames,quint64(1));
    QCOMPARE(p.stats().badChecksums,quint64(1));
    QCOMPARE(p.stats().counterGaps,quint64(1));
    QCOMPARE(p.stats().lostFrames,quint64(2));
}
QTEST_GUILESS_MAIN(ProtocolTests)
#include "protocol_tests.moc"
