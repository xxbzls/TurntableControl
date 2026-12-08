#include <QtTest>
#include <cmath>
#include <limits>
extern "C" {
#include "pid_store.h"
#include "pid_flash_mock.h"
#include "turntable_wire.h"
}
class PidStoreTests:public QObject{
    Q_OBJECT
    static void compareAxisSettings(uint8_t axis,const PIDStore_AxisSettings &expected){
        PIDStore_AxisSettings loaded{};
        QVERIFY(PIDStore_GetAxisSettings(axis,&loaded));
        QCOMPARE(loaded.directions.da,expected.directions.da);
        QCOMPARE(loaded.directions.measurement,expected.directions.measurement);
        QCOMPARE(loaded.mechanical_zero,expected.mechanical_zero);
        QCOMPARE(loaded.zero_measurement,expected.zero_measurement?expected.zero_measurement:
                 expected.directions.measurement);
        QCOMPARE(loaded.lower,expected.lower);
        QCOMPARE(loaded.upper,expected.upper);
        QCOMPARE(loaded.limit_flags,expected.limit_flags);
        QCOMPARE(loaded.protection_flags,expected.protection_flags);
        for(int i=0;i<3;++i)
            QCOMPARE(loaded.protection_threshold[i],expected.protection_threshold[i]);
    }
private slots:
    void init(){PIDFlashMock_Reset();PIDStore_Init();}
    void emptyBootDoesNotErase(){PIDStore_Status s;PIDStore_GetStatus(&s);QCOMPARE(s.health,uint8_t(PID_STORE_HEALTH_EMPTY));QCOMPARE(s.saved_mask,uint8_t(0));QCOMPARE(pid_mock_erases,0u);float pid[6];QVERIFY(!PIDStore_LoadAxis(0,pid));}
    void perAxisSaveAndBootLoad(){
        const float a[6]={.4f,.44f,0,5,0,15},b[6]={.1f,.2f,0,2,0,3};float out[6];
        QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_OK));PIDStore_Status s;PIDStore_GetStatus(&s);QCOMPARE(s.loaded_mask,uint8_t(0));QCOMPARE(s.saved_mask,uint8_t(1));
        QCOMPARE(PIDStore_SaveAxis(2,b),int(PID_STORE_OK));PIDStore_Init();PIDStore_GetStatus(&s);QCOMPARE(s.loaded_mask,uint8_t(5));QCOMPARE(s.boot_generation,quint32(2));
        QVERIFY(PIDStore_LoadAxis(0,out));for(int i=0;i<6;++i)QCOMPARE(out[i],a[i]);QVERIFY(PIDStore_LoadAxis(2,out));for(int i=0;i<6;++i)QCOMPARE(out[i],b[i]);
    }
    void sameValuesAvoidErase(){float a[6]={.4f,.44f,0,5,0,15};QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_OK));const auto erases=pid_mock_erases,programs=pid_mock_programs;a[2]=-0.f;QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_UNCHANGED));QCOMPARE(pid_mock_erases,erases);QCOMPARE(pid_mock_programs,programs);}
    void invalidDataDoesNotTouchFlash(){float a[6]={.4f,.44f,0,5,0,15};for(float bad:{-1.f,10001.f,std::numeric_limits<float>::infinity(),std::numeric_limits<float>::quiet_NaN()}){a[1]=bad;QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_INVALID));}QCOMPARE(PIDStore_SaveAxis(1,a),int(PID_STORE_INVALID));QCOMPARE(pid_mock_erases,0u);}
    void interruptedWordFallsBack_data(){QTest::addColumn<int>("word");for(int i=0;i<4;++i)QTest::newRow(qPrintable(QString::number(i)))<<i;}
    void interruptedWordFallsBack(){
        QFETCH(int,word);float a[6]={.4f,.44f,0,5,0,15},b[6]={.5f,.6f,0,6,0,16},out[6];
        QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_OK));pid_mock_fail_word=word;QCOMPARE(PIDStore_SaveAxis(0,b),int(PID_STORE_IO_ERROR));
        pid_mock_fail_word=-1;PIDStore_Init();QVERIFY(PIDStore_LoadAxis(0,out));for(int i=0;i<6;++i)QCOMPARE(out[i],a[i]);PIDStore_Status s;PIDStore_GetStatus(&s);QCOMPARE(s.generation,quint32(1));
    }
    void failedEraseKeepsOldRecord(){float a[6]={.4f,.44f,0,5,0,15},out[6];QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_OK));a[0]=.5f;pid_mock_fail_erase=1;QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_IO_ERROR));PIDStore_Init();QVERIFY(PIDStore_LoadAxis(0,out));QCOMPARE(out[0],.4f);}
    void crcAndEccRejectLatestRecord_data(){QTest::addColumn<bool>("ecc");QTest::newRow("software-crc")<<false;QTest::newRow("ecc-before-cpu-read")<<true;}
    void crcAndEccRejectLatestRecord(){QFETCH(bool,ecc);float a[6]={.4f,.44f,0,5,0,15},out[6];QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_OK));a[0]=.5f;QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_OK));if(ecc)pid_mock_bad_read_mask=2;else PIDFlashMock_Record(1)[5]^=1;PIDStore_Init();QVERIFY(PIDStore_LoadAxis(0,out));QCOMPARE(out[0],.4f);}
    void invalidLayoutNeverWrites(){pid_mock_layout_valid=0;PIDStore_Init();float a[6]={.4f,.44f,0,5,0,15};QCOMPARE(PIDStore_SaveAxis(0,a),int(PID_STORE_LAYOUT_ERROR));QCOMPARE(pid_mock_erases,0u);}
    void legacyRecordMigratesWithUnchangedGains(){
        const float ch0[6]={.4f,.44f,0,5,0,15},ch2[6]={.1f,.2f,0,2,0,3};
        const PIDStore_Directions pair{2,2};
        PIDStore_Directions loaded{};
        PIDStore_Status status{};
        float values[6];
        QCOMPARE(PIDStore_SaveAxis(0,ch0),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxis(2,ch2),int(PID_STORE_OK));
        PIDStore_GetStatus(&status);
        QCOMPARE(PIDFlashMock_Record(status.slot)[1],uint32_t(1));
        QCOMPARE(PIDFlashMock_Record(status.slot)[17],uint32_t(0));
        QCOMPARE(PIDFlashMock_Record(status.slot)[18],uint32_t(0));

        PIDStore_Init();
        QVERIFY(PIDStore_LoadAxis(0,values));
        for(int i=0;i<6;++i)QCOMPARE(values[i],ch0[i]);
        QVERIFY(PIDStore_LoadAxis(2,values));
        for(int i=0;i<6;++i)QCOMPARE(values[i],ch2[i]);
        QVERIFY(!PIDStore_GetDirectionsAxis(0,&loaded));
        QVERIFY(!PIDStore_GetDirectionsAxis(2,&loaded));
        PIDStore_AxisSettings settings{};
        QVERIFY(!PIDStore_GetAxisSettings(0,&settings));
        QVERIFY(!PIDStore_GetAxisSettings(2,&settings));

        QCOMPARE(PIDStore_SaveAxisConfig(0,ch0,&pair),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(3));
        QCOMPARE(status.loaded_mask,uint8_t(5));
        const auto *record=PIDFlashMock_Record(status.slot);
        QCOMPARE(record[1],uint32_t(2));
        QCOMPARE(record[17],uint32_t(0x0202));
        QCOMPARE(record[18],uint32_t(0));
        QVERIFY(PIDStore_LoadAxis(0,values));
        for(int i=0;i<6;++i)QCOMPARE(values[i],ch0[i]);
        QVERIFY(PIDStore_LoadAxis(2,values));
        for(int i=0;i<6;++i)QCOMPARE(values[i],ch2[i]);
        QVERIFY(PIDStore_GetDirectionsAxis(0,&loaded));
        QCOMPARE(loaded.da,pair.da);
        QCOMPARE(loaded.measurement,pair.measurement);
        QVERIFY(!PIDStore_GetDirectionsAxis(2,&loaded));
    }
    void directionPairsStaySeparateAndUnchangedSaveAvoidsErase(){
        const float ch0[6]={.4f,.44f,0,5,0,15},ch2[6]={.1f,.2f,0,2,0,3};
        const PIDStore_Directions daCh0{2,2},daCh2{1,2},reversedCh2{2,1};
        QCOMPARE(PIDStore_SaveAxisConfig(0,ch0,&daCh0),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisConfig(2,ch2,&daCh2),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisConfig(2,ch2,&reversedCh2),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(3));
        const auto *record=PIDFlashMock_Record(status.slot);
        QCOMPARE(record[17],uint32_t(0x0202));
        QCOMPARE(record[18],uint32_t(0x0102));
        PIDStore_Directions loaded{};
        QVERIFY(PIDStore_GetDirectionsAxis(0,&loaded));
        QCOMPARE(loaded.da,daCh0.da);
        QCOMPARE(loaded.measurement,daCh0.measurement);
        QVERIFY(PIDStore_GetDirectionsAxis(2,&loaded));
        QCOMPARE(loaded.da,reversedCh2.da);
        QCOMPARE(loaded.measurement,reversedCh2.measurement);
        QVERIFY(!PIDStore_GetDirectionsAxis(1,&loaded));
        const auto erases=pid_mock_erases,programs=pid_mock_programs;
        QCOMPARE(PIDStore_SaveAxisConfig(0,ch0,&daCh0),int(PID_STORE_UNCHANGED));
        QCOMPARE(PIDStore_SaveAxisConfig(2,ch2,&reversedCh2),int(PID_STORE_UNCHANGED));
        QCOMPARE(pid_mock_erases,erases);
        QCOMPARE(pid_mock_programs,programs);
    }
    void invalidDirectionConfigDoesNotTouchFlash(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        const float invalidPid[6]={.4f,-1.f,0,5,0,15};
        const PIDStore_Directions valid{1,1};
        const PIDStore_Directions invalidDirections[]={{0,1},{3,1},{1,0},{1,3}};
        for(const auto &pair:invalidDirections)
            QCOMPARE(PIDStore_SaveAxisConfig(0,pid,&pair),int(PID_STORE_INVALID));
        QCOMPARE(PIDStore_SaveAxisConfig(1,pid,&valid),int(PID_STORE_INVALID));
        QCOMPARE(PIDStore_SaveAxisConfig(2,invalidPid,&valid),int(PID_STORE_INVALID));
        QCOMPARE(pid_mock_erases,0u);
        QCOMPARE(pid_mock_programs,0u);
    }
    void interruptedDirectionConfigFallsBack_data(){
        QTest::addColumn<bool>("hasDirections");
        QTest::addColumn<int>("word");
        for(bool hasDirections:{false,true})
            for(int word=0;word<4;++word)
                QTest::newRow(qPrintable(QString("v%1-word%2").arg(hasDirections?2:1).arg(word)))<<hasDirections<<word;
    }
    void interruptedDirectionConfigFallsBack(){
        QFETCH(bool,hasDirections);
        QFETCH(int,word);
        const float a[6]={.4f,.44f,0,5,0,15},b[6]={.1f,.2f,0,2,0,3},changed[6]={.5f,.6f,0,6,0,16};
        const PIDStore_Directions oldCh0{1,1},oldCh2{1,2},changedCh0{2,2};
        QCOMPARE(hasDirections?PIDStore_SaveAxisConfig(0,a,&oldCh0):PIDStore_SaveAxis(0,a),int(PID_STORE_OK));
        QCOMPARE(hasDirections?PIDStore_SaveAxisConfig(2,b,&oldCh2):PIDStore_SaveAxis(2,b),int(PID_STORE_OK));
        pid_mock_fail_word=word;
        QCOMPARE(PIDStore_SaveAxisConfig(0,changed,&changedCh0),int(PID_STORE_IO_ERROR));

        pid_mock_fail_word=-1;
        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(2));
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],a[i]);
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],b[i]);
        PIDStore_Directions directions{};
        QCOMPARE(PIDStore_GetDirectionsAxis(0,&directions)!=0,hasDirections);
        if(hasDirections){
            QCOMPARE(directions.da,oldCh0.da);
            QCOMPARE(directions.measurement,oldCh0.measurement);
        }
        QCOMPARE(PIDStore_GetDirectionsAxis(2,&directions)!=0,hasDirections);
        if(hasDirections){
            QCOMPARE(directions.da,oldCh2.da);
            QCOMPARE(directions.measurement,oldCh2.measurement);
        }
    }
    void directionWordCoveredByCrc(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        const PIDStore_Directions first{1,1},latest{2,2};
        QCOMPARE(PIDStore_SaveAxisConfig(0,pid,&first),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisConfig(0,pid,&latest),int(PID_STORE_OK));
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        PIDFlashMock_Record(status.slot)[17]=0x0101; // Structurally valid pair, wrong CRC.
        PIDStore_Init();
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(1));
        PIDStore_Directions loaded{};
        QVERIFY(PIDStore_GetDirectionsAxis(0,&loaded));
        QCOMPARE(loaded.da,first.da);
        QCOMPARE(loaded.measurement,first.measurement);
    }
    void settingsMigrationRetainsV2DirectionsAndGains(){
        const float ch0[6]={.4f,.44f,0,5,0,15},ch2[6]={.1f,.2f,0,2,0,3};
        const PIDStore_Directions ch0Directions{2,2},ch2Directions{1,2};
        const PIDStore_AxisSettings ch0Settings{ch0Directions,18765432u,-1234567,3456789,3};
        QCOMPARE(PIDStore_SaveAxisConfig(0,ch0,&ch0Directions),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisConfig(2,ch2,&ch2Directions),int(PID_STORE_OK));

        PIDStore_Init();
        PIDStore_AxisSettings settings{};
        QVERIFY(PIDStore_GetAxisSettings(0,&settings));
        QCOMPARE(PIDStore_LoadedSections(0),quint8(17));
        QVERIFY(PIDStore_GetAxisSettings(2,&settings));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(17));
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&ch0Settings),int(PID_STORE_OK));

        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(3));
        QCOMPARE(status.loaded_mask,uint8_t(5));
        QCOMPARE(PIDFlashMock_Record(status.slot)[1],uint32_t(3));
        compareAxisSettings(0,ch0Settings);
        QVERIFY(PIDStore_GetAxisSettings(2,&settings));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(17));
        PIDStore_Directions directions{};
        QVERIFY(PIDStore_GetDirectionsAxis(2,&directions));
        QCOMPARE(directions.da,ch2Directions.da);
        QCOMPARE(directions.measurement,ch2Directions.measurement);

        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],ch0[i]);
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],ch2[i]);
    }
    void axisSettingsStaySeparateAndUnchangedSaveAvoidsErase(){
        const float ch0[6]={.4f,.44f,0,5,0,15},ch2[6]={.1f,.2f,0,2,0,3};
        const PIDStore_AxisSettings first{{1,1},0u,-17999999,17999999,3};
        const PIDStore_AxisSettings second{{2,1},0x01ffffffu,0,6543210,2};
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&first),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisSettings(2,ch2,&second),int(PID_STORE_OK));
        PIDStore_Init();
        compareAxisSettings(0,first);
        compareAxisSettings(2,second);

        const auto erases=pid_mock_erases,programs=pid_mock_programs;
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&first),int(PID_STORE_UNCHANGED));
        QCOMPARE(PIDStore_SaveAxisSettings(2,ch2,&second),int(PID_STORE_UNCHANGED));
        QCOMPARE(pid_mock_erases,erases);
        QCOMPARE(pid_mock_programs,programs);

        auto lowerOnly=first;
        lowerOnly.upper=0;
        lowerOnly.limit_flags=1;
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&lowerOnly),int(PID_STORE_OK));
        PIDStore_Init();
        compareAxisSettings(0,lowerOnly);
        compareAxisSettings(2,second);
    }
    void invalidAxisSettingsDoNotTouchFlash(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        const PIDStore_AxisSettings valid{{1,1},1u,-100,100,3};
        const PIDStore_AxisSettings invalid[]={
            {{1,1},0x02000000u,-100,100,3}, // Offset outside the 25-bit range.
            {{0,1},1u,-100,100,3},
            {{1,1},1u,0,0,4},             // Unknown limit flag.
            {{1,1},1u,-100,100,1},        // Upper bound disabled but nonzero.
            {{1,1},1u,-100,100,2},        // Lower bound disabled but nonzero.
            {{1,1},1u,-18000000,0,1},
            {{1,1},1u,0,18000000,2},
            {{1,1},1u,1,0,1},
            {{1,1},1u,0,-1,2},
            {{1,1},1u,0,0,3}              // Both active bounds must enclose an interval.
        };
        for(const auto &settings:invalid)
            QCOMPARE(PIDStore_SaveAxisSettings(0,pid,&settings),int(PID_STORE_INVALID));
        QCOMPARE(PIDStore_SaveAxisSettings(1,pid,&valid),int(PID_STORE_INVALID));
        QCOMPARE(pid_mock_erases,0u);
        QCOMPARE(pid_mock_programs,0u);
    }
    void interruptedAxisSettingsFallsBack_data(){
        QTest::addColumn<bool>("hasSettings");
        QTest::addColumn<int>("word");
        QTest::newRow("v2-settings-word")<<false<<2;
        QTest::newRow("v2-commit-word")<<false<<3;
        QTest::newRow("v3-settings-word")<<true<<2;
        QTest::newRow("v3-commit-word")<<true<<3;
    }
    void interruptedAxisSettingsFallsBack(){
        QFETCH(bool,hasSettings);
        QFETCH(int,word);
        const float a[6]={.4f,.44f,0,5,0,15},b[6]={.1f,.2f,0,2,0,3},changed[6]={.5f,.6f,0,6,0,16};
        const PIDStore_AxisSettings oldCh0{{1,1},200u,-700000,0,1};
        const PIDStore_AxisSettings oldCh2{{1,2},700u,0,800000,2};
        const PIDStore_AxisSettings changedCh0{{2,2},300u,-300000,100000,3};
        QCOMPARE(hasSettings?PIDStore_SaveAxisSettings(0,a,&oldCh0):
                 PIDStore_SaveAxisConfig(0,a,&oldCh0.directions),int(PID_STORE_OK));
        QCOMPARE(hasSettings?PIDStore_SaveAxisSettings(2,b,&oldCh2):
                 PIDStore_SaveAxisConfig(2,b,&oldCh2.directions),int(PID_STORE_OK));
        pid_mock_fail_word=word;
        QCOMPARE(PIDStore_SaveAxisSettings(0,changed,&changedCh0),int(PID_STORE_IO_ERROR));

        pid_mock_fail_word=-1;
        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(2));
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],a[i]);
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],b[i]);
        if(hasSettings){
            compareAxisSettings(0,oldCh0);
            compareAxisSettings(2,oldCh2);
        }else{
            PIDStore_AxisSettings settings{};
            QVERIFY(PIDStore_GetAxisSettings(0,&settings));
            QCOMPARE(PIDStore_LoadedSections(0),quint8(17));
            QVERIFY(PIDStore_GetAxisSettings(2,&settings));
            QCOMPARE(PIDStore_LoadedSections(2),quint8(17));
            PIDStore_Directions directions{};
            QVERIFY(PIDStore_GetDirectionsAxis(0,&directions));
            QCOMPARE(directions.da,oldCh0.directions.da);
            QCOMPARE(directions.measurement,oldCh0.directions.measurement);
            QVERIFY(PIDStore_GetDirectionsAxis(2,&directions));
            QCOMPARE(directions.da,oldCh2.directions.da);
            QCOMPARE(directions.measurement,oldCh2.directions.measurement);
        }
    }
    void protectionMigrationAndDisablePreserveBothAxes(){
        const float ch0[6]={.4f,.44f,0,5,0,15},ch2[6]={.1f,.2f,0,2,0,3};
        const PIDStore_AxisSettings oldCh0{{2,2},100u,-500000,600000,3,{0u,0u,0u},0};
        const PIDStore_AxisSettings oldCh2{{1,2},200u,0,700000,2,{0u,0u,0u},0};
        const PIDStore_AxisSettings zeroEnabled{{2,2},100u,-500000,600000,3,{0u,0u,0u},1};
        const PIDStore_AxisSettings topAndAccel{{1,2},200u,0,700000,2,{0u,100000u,17u},6};
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&oldCh0),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisSettings(2,ch2,&oldCh2),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        QCOMPARE(PIDFlashMock_Record(status.slot)[1],uint32_t(3));
        compareAxisSettings(0,oldCh0);
        compareAxisSettings(2,oldCh2);

        // Even an enabled zero threshold must migrate the unchanged PID/settings to V4.
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&zeroEnabled),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(3));
        const auto *record=PIDFlashMock_Record(status.slot);
        QCOMPARE(record[1],uint32_t(4));
        QCOMPARE(record[2],uint32_t(160));
        QCOMPARE(record[23],uint32_t(0x80000000u));
        for(int i=24;i<=28;++i)QCOMPARE(record[i],uint32_t(0));
        compareAxisSettings(0,zeroEnabled);
        compareAxisSettings(2,oldCh2);

        QCOMPARE(PIDStore_SaveAxisSettings(2,ch2,&topAndAccel),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_GetStatus(&status);
        record=PIDFlashMock_Record(status.slot);
        QCOMPARE(record[23],uint32_t(0x80000000u));
        QCOMPARE(record[26],uint32_t(0));
        QCOMPARE(record[27],uint32_t(0x80000000u|100000u));
        QCOMPARE(record[28],uint32_t(0x80000000u|17u));
        compareAxisSettings(0,zeroEnabled);
        compareAxisSettings(2,topAndAccel);
        const auto erases=pid_mock_erases,programs=pid_mock_programs;
        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&zeroEnabled),int(PID_STORE_UNCHANGED));
        QCOMPARE(PIDStore_SaveAxisSettings(2,ch2,&topAndAccel),int(PID_STORE_UNCHANGED));
        QCOMPARE(pid_mock_erases,erases);
        QCOMPARE(pid_mock_programs,programs);

        QCOMPARE(PIDStore_SaveAxisSettings(0,ch0,&oldCh0),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_GetStatus(&status);
        QCOMPARE(PIDFlashMock_Record(status.slot)[1],uint32_t(4));
        compareAxisSettings(0,oldCh0);
        compareAxisSettings(2,topAndAccel);

        QCOMPARE(PIDStore_SaveAxisSettings(2,ch2,&oldCh2),int(PID_STORE_OK));
        PIDStore_Init();
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(6));
        QCOMPARE(PIDFlashMock_Record(status.slot)[1],uint32_t(3));
        QCOMPARE(PIDFlashMock_Record(status.slot)[2],uint32_t(128));
        compareAxisSettings(0,oldCh0);
        compareAxisSettings(2,oldCh2);
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],ch0[i]);
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],ch2[i]);
    }
    void invalidProtectionSettingsDoNotTouchFlash(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        const PIDStore_AxisSettings invalid[]={
            {{1,1},0u,0,0,0,{0u,0u,0u},8},
            {{1,1},0u,0,0,0,{1u,0u,0u},0},
            {{1,1},0u,0,0,0,{0u,1u,0u},1},
            {{1,1},0u,0,0,0,{100001u,0u,0u},1},
            {{1,1},0u,0,0,0,{0u,0u,100001u},4}
        };
        for(const auto &settings:invalid)
            QCOMPARE(PIDStore_SaveAxisSettings(0,pid,&settings),int(PID_STORE_INVALID));
        QCOMPARE(pid_mock_erases,0u);
        QCOMPARE(pid_mock_programs,0u);
    }
    void interruptedProtectionSaveFallsBack_data(){
        QTest::addColumn<bool>("v4Baseline");
        QTest::addColumn<int>("word");
        for(bool v4Baseline:{false,true})
            for(int word=0;word<5;++word)
                QTest::newRow(qPrintable(QString("v%1-word%2").arg(v4Baseline?4:3).arg(word)))<<v4Baseline<<word;
    }
    void interruptedProtectionSaveFallsBack(){
        QFETCH(bool,v4Baseline);
        QFETCH(int,word);
        const float a[6]={.4f,.44f,0,5,0,15},b[6]={.1f,.2f,0,2,0,3},changed[6]={.5f,.6f,0,6,0,16};
        PIDStore_AxisSettings oldCh0{{1,1},200u,-700000,0,1,{0u,0u,0u},0};
        PIDStore_AxisSettings oldCh2{{1,2},700u,0,800000,2,{0u,0u,0u},0};
        if(v4Baseline){
            oldCh0.protection_flags=1; // Zero is enabled on CH0.
            oldCh2.protection_flags=4;
            oldCh2.protection_threshold[2]=500u;
        }
        const PIDStore_AxisSettings changedCh0{{2,2},300u,-300000,100000,3,{0u,1700u,0u},2};
        QCOMPARE(PIDStore_SaveAxisSettings(0,a,&oldCh0),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxisSettings(2,b,&oldCh2),int(PID_STORE_OK));
        pid_mock_fail_word=word;
        QCOMPARE(PIDStore_SaveAxisSettings(0,changed,&changedCh0),int(PID_STORE_IO_ERROR));

        pid_mock_fail_word=-1;
        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        QCOMPARE(status.generation,uint32_t(2));
        QCOMPARE(PIDFlashMock_Record(status.slot)[1],uint32_t(v4Baseline?4:3));
        compareAxisSettings(0,oldCh0);
        compareAxisSettings(2,oldCh2);
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],a[i]);
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        for(int i=0;i<6;++i)QCOMPARE(loaded[i],b[i]);
    }
    void interruptedProtectionDisableKeepsActiveZero(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        const PIDStore_AxisSettings zeroEnabled{{1,1},0u,0,0,0,{0u,0u,0u},1};
        auto disabled=zeroEnabled;
        disabled.protection_flags=0;
        QCOMPARE(PIDStore_SaveAxisSettings(0,pid,&zeroEnabled),int(PID_STORE_OK));
        pid_mock_fail_word=3; // The V3 commit word for the attempted downgrade.
        QCOMPARE(PIDStore_SaveAxisSettings(0,pid,&disabled),int(PID_STORE_IO_ERROR));
        pid_mock_fail_word=-1;
        PIDStore_Init();
        compareAxisSettings(0,zeroEnabled);
    }

    void journalSavesOnlyRequestedSections(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        PIDStore_AxisSettings settings{{2,1},12121u,-1000000,2000000,3,{0u,20u,0u},3,2};
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PROTECTION,pid,&settings),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SavedSections(2),quint8(8));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(0));
        const auto erases=pid_mock_erases;
        const auto programs=pid_mock_programs;
        QCOMPARE(PIDStore_SaveSection(0,PID_STORE_SECTION_PID,pid,&settings),int(PID_STORE_OK));
        QCOMPARE(pid_mock_programs,programs+2u);
        QCOMPARE(pid_mock_erases,erases);
        QCOMPARE(PIDStore_SaveSection(0,PID_STORE_SECTION_ZERO,nullptr,&settings),int(PID_STORE_OK));
        settings.mechanical_zero=54321u;
        settings.directions.da=1u;
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PROTECTION,pid,&settings),int(PID_STORE_UNCHANGED));

        PIDStore_Init();
        QCOMPARE(PIDStore_LoadedSections(0),quint8(3));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(8));
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        QCOMPARE(loaded[0],pid[0]);
        QVERIFY(!PIDStore_LoadAxis(2,loaded));
        PIDStore_AxisSettings saved{};
        QVERIFY(PIDStore_GetAxisSettings(0,&saved));
        QCOMPARE(saved.mechanical_zero,12121u);
        QCOMPARE(saved.zero_measurement,quint8(2));
        QCOMPARE(saved.directions.da,quint8(0));
        QCOMPARE(saved.limit_flags,quint8(0));
        QCOMPARE(saved.protection_flags,quint8(0));
        QVERIFY(PIDStore_GetAxisSettings(2,&saved));
        QCOMPARE(saved.protection_flags,quint8(3));
        QCOMPARE(saved.protection_threshold[0],0u);
        QCOMPARE(saved.protection_threshold[1],20u);
        QCOMPARE(saved.mechanical_zero,0u);
        QCOMPARE(saved.zero_measurement,quint8(0));
        QCOMPARE(saved.limit_flags,quint8(0));
        QCOMPARE(saved.directions.da,quint8(0));
    }

    void journalMigratesLegacySnapshot(){
        const float oldPid[6]={.4f,.44f,0,5,0,15};
        const PIDStore_AxisSettings old{{1,2},1234u,-1000000,2000000,3,{0u,20u,0u},3};
        QCOMPARE(PIDStore_SaveAxisSettings(2,oldPid,&old),int(PID_STORE_OK));
        PIDStore_Init();
        const float newPid[6]={.5f,.33f,0,6,0,12};
        QCOMPARE(PIDStore_SaveSection(0,PID_STORE_SECTION_PID,newPid,nullptr),int(PID_STORE_OK));
        PIDStore_Init();
        QCOMPARE(PIDStore_LoadedSections(0),quint8(1));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(31));
        compareAxisSettings(2,old);
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        QCOMPARE(loaded[0],oldPid[0]);
        QVERIFY(PIDStore_LoadAxis(0,loaded));
        QCOMPARE(loaded[0],newPid[0]);
    }

    void journalTornAppendKeepsPreviousSection_data(){
        QTest::addColumn<int>("wordInCell");
        QTest::newRow("body")<<0;
        QTest::newRow("seal")<<1;
    }
    void journalTornAppendKeepsPreviousSection(){
        QFETCH(int,wordInCell);
        PIDStore_AxisSettings original{};
        original.protection_flags=TT_PROTECTION_SPEED_ENABLED;
        original.protection_threshold[1]=120u;
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PROTECTION,nullptr,&original),int(PID_STORE_OK));
        auto changed=original;
        changed.protection_threshold[1]=240u;
        pid_mock_fail_word=int(2u*PID_STORE_JOURNAL_ENTRY_BYTES/32u)+wordInCell;
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PROTECTION,nullptr,&changed),int(PID_STORE_IO_ERROR));
        pid_mock_fail_word=-1;
        PIDStore_Init();
        PIDStore_AxisSettings saved{};
        QCOMPARE(PIDStore_LoadedSections(2),quint8(8));
        QVERIFY(PIDStore_GetAxisSettings(2,&saved));
        QCOMPARE(saved.protection_threshold[1],120u);
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PROTECTION,nullptr,&changed),int(PID_STORE_OK));
        PIDStore_Init();
        QVERIFY(PIDStore_GetAxisSettings(2,&saved));
        QCOMPARE(saved.protection_threshold[1],240u);
    }

    void journalResumesAfterAnUnreadableCell(){
        const float pid[6]={.4f,.44f,0,5,0,15};
        PIDStore_AxisSettings settings{};
        settings.zero_measurement=2u;
        settings.mechanical_zero=999u;
        settings.directions={2,1};
        QCOMPARE(PIDStore_SaveSection(0,PID_STORE_SECTION_PID,pid,nullptr),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_ZERO,nullptr,&settings),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_DIRECTIONS,nullptr,&settings),int(PID_STORE_OK));
        PIDStore_Status before{};
        PIDStore_GetStatus(&before);
        QVERIFY(before.slot<2u);
        pid_mock_bad_read_word[before.slot]=int(2u*PID_STORE_JOURNAL_ENTRY_BYTES/32u);
        PIDStore_Init();
        QCOMPARE(PIDStore_LoadedSections(0),quint8(1));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(16));
        PIDStore_Directions directions{};
        QVERIFY(PIDStore_GetDirectionsAxis(2,&directions));
        QCOMPARE(directions.da,quint8(2));
        QCOMPARE(directions.measurement,quint8(1));
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_ZERO,nullptr,&settings),int(PID_STORE_OK));
        PIDStore_Init();
        QCOMPARE(PIDStore_LoadedSections(2),quint8(18));
    }

    void journalRotationKeepsSnapshot_data(){
        QTest::addColumn<int>("failedWord");
        QTest::newRow("complete")<<-1;
        QTest::newRow("first-cell-body")<<2;
        QTest::newRow("first-cell-seal")<<3;
        QTest::newRow("last-cell-body")<<4;
        QTest::newRow("last-cell-seal")<<5;
        QTest::newRow("activation-body")<<0;
        QTest::newRow("activation-seal")<<1;
    }
    void journalRotationKeepsSnapshot(){
        QFETCH(int,failedWord);
        PIDStore_AxisSettings settings{};
        settings.protection_flags=TT_PROTECTION_SPEED_ENABLED;
        settings.protection_threshold[1]=140u;
        QCOMPARE(PIDStore_SaveSection(0,PID_STORE_SECTION_PROTECTION,nullptr,&settings),int(PID_STORE_OK));
        const auto erases=pid_mock_erases;
        float pid[6]={0.f,.44f,0,5,0,15};
        for(unsigned i=1;i<PID_STORE_JOURNAL_CAPACITY;++i){
            pid[0]=float(i);
            QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PID,pid,nullptr),int(PID_STORE_OK));
        }
        QCOMPARE(pid_mock_erases,erases);
        PIDStore_Status before{};
        PIDStore_GetStatus(&before);
        const float previous=pid[0];
        pid[0]+=1.f;
        pid_mock_fail_word=failedWord;
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PID,pid,nullptr),
                 failedWord>=0?int(PID_STORE_IO_ERROR):int(PID_STORE_OK));
        pid_mock_fail_word=-1;
        PIDStore_Init();
        PIDStore_Status status{};
        PIDStore_GetStatus(&status);
        float loaded[6];
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        QCOMPARE(loaded[0],failedWord>=0?previous:pid[0]);
        if(failedWord>=0){
            QCOMPARE(status.slot,before.slot);
            QCOMPARE(status.generation,before.generation);
            QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PID,pid,nullptr),int(PID_STORE_OK));
            PIDStore_Init();
        }
        PIDStore_GetStatus(&status);
        QVERIFY(status.slot!=before.slot);
        QCOMPARE(PIDStore_LoadedSections(0),quint8(8));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(1));
        QVERIFY(PIDStore_LoadAxis(2,loaded));
        QCOMPARE(loaded[0],pid[0]);
        PIDStore_AxisSettings saved{};
        QVERIFY(PIDStore_GetAxisSettings(0,&saved));
        QCOMPARE(saved.protection_threshold[1],140u);
    }

    void stabilizationSettingsSurviveRebootAndJournalRotation(){
        const uint8_t section=PID_STORE_SECTION_ROLL_HOLD;
        const uint8_t stabilizationBit=1u<<(section-1u);
        float ch0Pid[6]={.35f,25.f,0.f,5.f,0.f,80.f};
        const float ch2Pid[6]={.31f,25.02f,0.f,5.f,0.f,65.f};
        QCOMPARE(PIDStore_SaveAxis(0,ch0Pid),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveAxis(2,ch2Pid),int(PID_STORE_OK));
        PIDStore_AxisSettings ch0{},ch2{};
        ch2.protection_flags=TT_PROTECTION_SPEED_ENABLED;
        ch2.protection_threshold[1]=140u;
        QCOMPARE(PIDStore_SaveSection(2,PID_STORE_SECTION_PROTECTION,nullptr,&ch2),int(PID_STORE_OK));
        ch0.roll_hold_tuning={250,240,50,151,152,153,12,85};
        ch2.roll_hold_tuning={300,230,60,161,162,163,PID_STORE_PREVIEW_DEFAULT,PID_STORE_ENGAGE_SPEED_DEFAULT};
        QCOMPARE(PIDStore_SaveSection(0,section,nullptr,&ch0),int(PID_STORE_OK));
        QCOMPARE(PIDStore_SaveSection(2,section,nullptr,&ch2),int(PID_STORE_OK));
        QCOMPARE(PIDStore_LoadedSections(0)&stabilizationBit,0);
        const auto programs=pid_mock_programs;
        QCOMPARE(PIDStore_SaveSection(2,section,nullptr,&ch2),int(PID_STORE_UNCHANGED));
        QCOMPARE(pid_mock_programs,programs);

        PIDStore_Init();
        QCOMPARE(PIDStore_LoadedSections(0),quint8(stabilizationBit|1u));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(stabilizationBit|9u));
        const auto erases=pid_mock_erases;
        for(unsigned i=0;i<PID_STORE_JOURNAL_CAPACITY&&pid_mock_erases==erases;++i){
            ch0Pid[0]+=1.f;
            QCOMPARE(PIDStore_SaveSection(0,PID_STORE_SECTION_PID,ch0Pid,nullptr),int(PID_STORE_OK));
        }
        QCOMPARE(pid_mock_erases,erases+1u);
        PIDStore_Init();
        QCOMPARE(PIDStore_LoadedSections(0),quint8(stabilizationBit|1u));
        QCOMPARE(PIDStore_LoadedSections(2),quint8(stabilizationBit|9u));
        float pid[6];
        QVERIFY(PIDStore_LoadAxis(2,pid));
        QCOMPARE(pid[0],ch2Pid[0]);
        QVERIFY(PIDStore_LoadAxis(0,pid));
        QCOMPARE(pid[0],ch0Pid[0]);
        for(uint8_t axis:{uint8_t(0),uint8_t(2)}){
            PIDStore_AxisSettings settings{};
            QVERIFY(PIDStore_GetAxisSettings(axis,&settings));
            const auto &actual=settings.roll_hold_tuning;
            const auto &expected=(axis==0?ch0:ch2).roll_hold_tuning;
            QCOMPARE(actual.rate_limit_tenths,expected.rate_limit_tenths);
            QCOMPARE(actual.kp_tenths,expected.kp_tenths);
            QCOMPARE(actual.near_boost_tenths,expected.near_boost_tenths);
            QCOMPARE(actual.accel_tenths,expected.accel_tenths);
            QCOMPARE(actual.brake_tenths,expected.brake_tenths);
            QCOMPARE(actual.brake_slew_tenths,expected.brake_slew_tenths);
            QCOMPARE(actual.preview_ms,expected.preview_ms);
            QCOMPARE(actual.engage_speed_tenths,expected.engage_speed_tenths);
            QCOMPARE(settings.protection_threshold[1],axis==0?0u:140u);
        }
    }

    void interruptedStabilizationSaveLeavesPreviousValue(){
        const uint8_t section=PID_STORE_SECTION_ROLL_HOLD;
        PIDStore_AxisSettings settings{};
        settings.roll_hold_tuning={250,250,50,150,150,150,0};
        QCOMPARE(PIDStore_SaveSection(0,section,nullptr,&settings),int(PID_STORE_OK));
        settings.roll_hold_tuning.preview_ms=21;
        QCOMPARE(PIDStore_SaveSection(0,section,nullptr,&settings),int(PID_STORE_INVALID));
        settings.roll_hold_tuning.preview_ms=20;
        settings.roll_hold_tuning.engage_speed_tenths=TT_ROLL_HOLD_ENGAGE_SPEED_MAX_TENTHS+1u;
        QCOMPARE(PIDStore_SaveSection(0,section,nullptr,&settings),int(PID_STORE_INVALID));
        settings.roll_hold_tuning.engage_speed_tenths=75u;
        pid_mock_fail_word=5;
        QCOMPARE(PIDStore_SaveSection(0,section,nullptr,&settings),int(PID_STORE_IO_ERROR));
        pid_mock_fail_word=-1;
        PIDStore_Init();
        PIDStore_AxisSettings saved{};
        QVERIFY(PIDStore_GetAxisSettings(0,&saved));
        QCOMPARE(saved.roll_hold_tuning.preview_ms,quint8(0));
        QCOMPARE(PIDStore_SaveSection(0,section,nullptr,&settings),int(PID_STORE_OK));
        PIDStore_Init();
        QVERIFY(PIDStore_GetAxisSettings(0,&saved));
        QCOMPARE(saved.roll_hold_tuning.preview_ms,quint8(20));
        QCOMPARE(saved.roll_hold_tuning.engage_speed_tenths,quint16(75));
    }
};
QTEST_GUILESS_MAIN(PidStoreTests)
#include "pid_store_tests.moc"
