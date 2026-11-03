#include <QtTest>
#include <cmath>
#include <limits>
extern "C" {
#include "pid_store.h"
#include "pid_flash_mock.h"
}
class PidStoreTests:public QObject{
    Q_OBJECT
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
};
QTEST_GUILESS_MAIN(PidStoreTests)
#include "pid_store_tests.moc"
