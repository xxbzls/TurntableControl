#include "mainwindow.h"
#include "debugdashboard.h"
#include <QTabWidget>
#include <QtTest>
#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QLabel>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTabBar>
#include <QRegularExpression>
#include <cmath>

class GuiTests:public QObject {
    Q_OBJECT
private slots:
    void displayOneSecondWindowAnd100HzCurves();
    void displayDoesNotSatisfyMotionFeedbackGate();
    void dashboardSingleTurnAnglesMatchNumeric_data();
    void dashboardSingleTurnAnglesMatchNumeric();
    void positionPlotDoesNotConnectWrapBoundary();
    void positionPlotFollowsAfterClickOrExpiredHistory();
    void pidStorageCapabilityAndAxisIsolation();
    void pidStorageTimeoutAndSafety();
    void dashboardSeparatesMotionAndTuning();
    void dashboardCascadeHoldIsNotMicrostep();
    void dashboardReadbackIsActualAndStaleAware();
    void dashboardVelocityStatisticsExcludeRamps();
    void dashboardStatisticsResetOnChanges();
    void dashboardPositionStatisticsRequireArrival();
    void dashboardCountsArrivalDropoutsPerTarget();
    void dashboardDeviceClockAndAxesAreIndependent();
    void dashboardUnknownModeCannotPassStatistics();
    void actualPidReadbackAndAxisIsolation();
    void captureCsvAtomicExportAndSessionValidation();
    void captureArmOnlySendsDiagnosticRequest();
    void startsDisconnected();
    void ambiguousBinaryBlocked();
    void unsupportedContractsArePreviewOnly();
    void sessionContractKeepsSafetyCommandsAvailable();
    void motionRequiresFreshClosedLoopFeedback();
    void rawMotionCannotBypassFeedbackGate();
    void ch2AllowsCommandsAboveFiveDegreesPerSecond();
    void ch2OverspeedProtectionIsVisible();
    void motionIsNeverQueuedForLaterReplay();
    void priorityCommandsRespectPartialFrameBoundaries();
    void partialWriteTimeoutCancelsUrgentAndMotionQueue();
    void demoNoSerialWrites();
    void profilesHaveDifferentFeedback();
    void staleFeedbackVisible();
    void recordsOnlyAvailableFeedback();
    void csvSaveDialogKeepsUiTimerRunning();
    void debugSeparatesTrackingAndFinalError();
    void nonProtocolParametersAreOptional();
    void standardButtonsSendCombinedProtocolFields();
    void legacyControlsFollowProtocol();
    void planningReadbackIsActualAndFresh();
    void planningCsvSupportsOldAndNewFrames();
    void axisInputsAndPidStaySeparate();
    void axisFeedbackAndDebugStaySeparate();
    void axisCommandsAndFeedbackGatesStaySeparate();
    void prioritySafetyKeepsOtherAxisWork();
    void allAxisStopCancelsBothAxesWork();
    void prioritySafetyPreservesPendingFrameBoundaries();
};
void GuiTests::csvSaveDialogKeepsUiTimerRunning(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    QSignalSpy timer(&w.m_uiTimer,&QTimer::timeout);
    bool usesQtDialog=false;
    QTimer::singleShot(250,&w,[&]{
        if(auto *dialog=w.findChild<QFileDialog *>()){
            usesQtDialog=dialog->testOption(QFileDialog::DontUseNativeDialog);
            dialog->reject();
        }
    });
    // Allow a failed assertion to finish on Windows even if the call loses its explicit flag.
    const bool previous=QCoreApplication::testAttribute(Qt::AA_DontUseNativeDialogs);
    QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    w.m_record->click();
    QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs,previous);
    QVERIFY(usesQtDialog);
    QVERIFY(timer.count()>=2);
    QVERIFY(!w.m_csv.isOpen());
}
void GuiTests::dashboardSeparatesMotionAndTuning(){
    MainWindow w;QVERIFY(w.m_dashboard);QCOMPARE(w.findChild<QTabWidget *>("dataViews")->currentIndex(),0);
    auto *standard=w.findChild<QWidget *>("standardControlPage");auto *tuning=w.findChild<QWidget *>("tuningPage");
    QVERIFY(!standard->isAncestorOf(w.m_p));QVERIFY(tuning->isAncestorOf(w.m_p));QVERIFY(standard->isAncestorOf(w.m_pos));
    w.startDemo();w.m_demoTimer.stop();tt::ActualParameters actual;actual.axis=0;actual.value[0]=.4;actual.value[1]=.44;
    w.ingestParameters(actual);QCOMPARE(w.m_p->value(),.001);w.m_log->clear();
    w.findChild<QPushButton *>("copyActualPid")->click();QCOMPARE(w.m_p->value(),.4);QCOMPARE(w.m_i->value(),.44);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QCOMPARE(w.m_txBytes,quint64(0));
    w.m_p->setValue(.2);w.m_axes[0].lastActual-=2.1;w.findChild<QPushButton *>("copyActualPid")->click();QCOMPARE(w.m_p->value(),.2);
    w.m_pidLoop->setCurrentIndex(1);QVERIFY(!w.m_i->isEnabled());w.m_pidLoop->setCurrentIndex(0);QVERIFY(w.m_i->isEnabled());
    w.findChild<QTabWidget *>("motionTaskTabs")->setCurrentIndex(1);w.m_axisTabs->setCurrentIndex(1);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(!w.m_serial.isOpen());
}
void GuiTests::dashboardReadbackIsActualAndStaleAware(){
    DebugDashboard dashboard;auto *table=dashboard.findChild<QTableWidget *>("dashboardActualParameters");
    QCOMPARE(table->item(0,0)->text(),QStringLiteral("—"));
    tt::ActualParameters actual;actual.axis=0;actual.value[0]=.4;actual.value[1]=.44;actual.value[4]=.4;actual.revision=7;
    dashboard.ingestParameters(actual,1);dashboard.refresh(1,true);QCOMPARE(table->item(0,0)->text(),QString("0.400000"));QCOMPARE(table->item(1,1)->text(),QStringLiteral("预留"));
    dashboard.setAxis(2);dashboard.refresh(1,true);QCOMPARE(table->item(0,0)->text(),QStringLiteral("—"));
    dashboard.setAxis(0);dashboard.refresh(4,true);QCOMPARE(table->item(0,0)->text(),QString("0.400000"));
    QVERIFY(dashboard.findChild<QLabel *>("dashboardParameterStatus")->text().contains(QStringLiteral("历史")));
}
void GuiTests::dashboardCascadeHoldIsNotMicrostep(){
    DebugDashboard dashboard;tt::DebugData d;d.axis=0;d.enabled=1;d.zone=2;d.tick=100;
    tt::Telemetry t;t.hasStatus=true;t.status[0]=0x60;
    dashboard.ingestTelemetry(t,1);dashboard.ingestDebug(d,1);dashboard.refresh(1,true);
    QVERIFY(dashboard.m_liveStatus->text().contains(QStringLiteral("串级保持")));
    QVERIFY(dashboard.m_liveStatus->text().contains(QStringLiteral("积分冻结")));
    QVERIFY(!dashboard.m_liveStatus->text().contains(QStringLiteral("微步")));
    d.zone=1;d.tick=150;dashboard.ingestDebug(d,1.05);dashboard.refresh(1.05,true);
    QVERIFY(dashboard.m_liveStatus->text().contains(QStringLiteral("末端微步")));
}
void GuiTests::dashboardVelocityStatisticsExcludeRamps(){
    DebugDashboard dashboard;tt::Telemetry t;t.hasStatus=true;t.status[0]=0x31;tt::DebugData d;d.axis=0;d.enabled=1;
    for(int i=0;i<=100;++i){const double now=i*.05;dashboard.ingestTelemetry(t,now);d.tick=i*50;
        d.command=i<20?i*.1:3;d.velocity[0]=i<60?2.:3.+(i%2?.005:-.005);dashboard.ingestDebug(d,now);}
    dashboard.refresh(5,true);auto *stats=dashboard.findChild<QTableWidget *>("dashboardStatistics");
    QVERIFY(std::abs(stats->item(0,3)->text().toDouble()-.005)<1.e-6);
    QVERIFY(std::abs(stats->item(0,1)->text().toDouble()-.005)<1.e-5);
    QVERIFY(dashboard.findChild<QLabel *>("dashboardStatisticsNote")->text().contains(QStringLiteral("抽样")));
    dashboard.refresh(5.45,true);QCOMPARE(stats->item(0,3)->text(),QString("0.005000"));
    // A fresh D0 must not keep statistics alive after basic state is stale.
    for(int i=101;i<=109;++i){d.tick=i*50;dashboard.ingestDebug(d,i*.05);}
    dashboard.refresh(5.55,true);QCOMPARE(stats->item(0,0)->text(),QStringLiteral("—"));
    dashboard.refresh(6,true);QCOMPARE(stats->item(0,0)->text(),QStringLiteral("—"));
}
void GuiTests::dashboardStatisticsResetOnChanges(){
    DebugDashboard dashboard;tt::Telemetry t;t.hasStatus=true;t.status[0]=0x31;tt::DebugData d;d.axis=0;d.enabled=1;d.command=3;d.velocity[0]=3;
    for(int i=0;i<=80;++i){dashboard.ingestTelemetry(t,i*.05);d.tick=i*50;dashboard.ingestDebug(d,i*.05);}
    dashboard.refresh(4,true);auto *stats=dashboard.findChild<QTableWidget *>("dashboardStatistics");QCOMPARE(stats->item(0,3)->text(),QString("0.000000"));
    d.tick=4050;d.command=4;dashboard.ingestDebug(d,4.05);dashboard.refresh(4.05,true);QCOMPARE(stats->item(0,3)->text(),QStringLiteral("—"));
    for(int i=82;i<=150;++i){dashboard.ingestTelemetry(t,i*.05);d.tick=i*50;d.velocity[0]=4;dashboard.ingestDebug(d,i*.05);}
    dashboard.refresh(7.5,true);QCOMPARE(stats->item(0,3)->text(),QString("0.000000"));
    tt::ActualParameters actual;actual.axis=0;actual.revision=1;dashboard.ingestParameters(actual,7.5);actual.revision=2;dashboard.ingestParameters(actual,7.5);
    d.tick=7550;dashboard.ingestDebug(d,7.55);dashboard.refresh(7.55,true);QCOMPARE(stats->item(0,3)->text(),QStringLiteral("—"));
    d.tick=5;dashboard.ingestDebug(d,7.6);dashboard.refresh(7.6,true);QCOMPARE(stats->item(0,3)->text(),QStringLiteral("—"));
}
void GuiTests::dashboardPositionStatisticsRequireArrival(){
    DebugDashboard dashboard;tt::Telemetry t;t.hasStatus=true;t.status[0]=0x20;tt::DebugData d;d.axis=0;d.enabled=1;d.target=10;d.referencePosition=10;
    d.rawPosition[0]=quint32(std::llround((10.-.0002)*33554432./360.));
    for(int i=0;i<5;++i){dashboard.ingestTelemetry(t,i*.05);d.tick=i*50;dashboard.ingestDebug(d,i*.05);}
    dashboard.refresh(.2,true);auto *stats=dashboard.findChild<QTableWidget *>("dashboardStatistics");QCOMPARE(stats->item(0,0)->text(),QStringLiteral("—"));
    d.inPosition=1;for(int i=5;i<9;++i){dashboard.ingestTelemetry(t,i*.05);d.tick=i*50;dashboard.ingestDebug(d,i*.05);}
    dashboard.refresh(.4,true);QVERIFY(std::abs(stats->item(0,0)->text().toDouble()-.0002)<.000012);
    d.inPosition=0;d.tick=450;dashboard.ingestDebug(d,.45);dashboard.refresh(.45,true);QCOMPARE(stats->item(0,0)->text(),QStringLiteral("—"));
}
void GuiTests::dashboardCountsArrivalDropoutsPerTarget(){
    DebugDashboard dashboard;
    auto *count=dashboard.findChild<QLabel *>("dashboardPositionDropouts");
    QVERIFY(count);
    tt::Telemetry t;t.hasStatus=true;t.status[0]=t.status[2]=0x20;
    tt::DebugData d;d.axis=0;d.enabled=1;d.target=40;
    auto sample=[&](quint32 tick,bool arrived){
        d.tick=tick;d.inPosition=arrived;
        dashboard.ingestTelemetry(t,tick*.001);
        dashboard.ingestDebug(d,tick*.001);
        dashboard.refresh(tick*.001,true);
    };
    const QString waiting=QStringLiteral("等待连续到位 10 秒");
    sample(100,false);QVERIFY(count->text().contains(waiting));
    for(quint32 tick=200;tick<=2100;tick+=100)sample(tick,true);
    sample(2200,false);QVERIFY(count->text().contains(waiting)); // Arrival interrupted after 2 s.
    for(quint32 tick=2300;tick<=12000;tick+=100)sample(tick,true);
    for(quint32 tick=12600;tick<=22500;tick+=100)sample(tick,true);
    QVERIFY(count->text().contains(waiting)); // Feedback gap restarted qualification.
    sample(22600,true);QVERIFY(count->text().endsWith(" 0"));
    sample(22700,false);QVERIFY(count->text().endsWith(" 1"));
    sample(22700,true);sample(22800,false);QVERIFY(count->text().endsWith(" 1"));
    sample(22900,true);sample(23500,false); // No drop inferred across a feedback gap.
    QVERIFY(count->text().endsWith(" 1"));
    sample(23600,true);sample(23700,false);QVERIFY(count->text().endsWith(" 2"));
    dashboard.setAxis(2);dashboard.refresh(23.7,true);QVERIFY(count->text().contains(QStringLiteral("—")));
    dashboard.setAxis(0);dashboard.refresh(23.7,true);QVERIFY(count->text().endsWith(" 2"));
    d.target=41;d.busy=1;sample(23800,false);QVERIFY(count->text().contains(waiting));
    d.busy=0;sample(23900,true);QVERIFY(count->text().contains(waiting));
    sample(24000,false);QVERIFY(count->text().contains(waiting));
    dashboard.reset();QVERIFY(count->text().contains(QStringLiteral("—")));
}
void GuiTests::dashboardDeviceClockAndAxesAreIndependent(){
    DebugDashboard dashboard;tt::Telemetry t;t.hasStatus=true;t.status[0]=t.status[2]=0x31;dashboard.ingestTelemetry(t,0);
    tt::DebugData d;d.axis=0;d.enabled=1;d.command=3;d.velocity[0]=3;d.tick=0xffffffceu;
    dashboard.ingestDebug(d,0);d.tick=0;dashboard.ingestDebug(d,.05);dashboard.refresh(.05,true);
    tt::ActualParameters actual;actual.axis=0;actual.revision=1;dashboard.ingestParameters(actual,.05);actual.revision=2;dashboard.ingestParameters(actual,.05);
    d.tick=50;dashboard.ingestDebug(d,.1);QCOMPARE(dashboard.m_axes[0].plots.last().time,.1);d.axis=2;d.rawPosition[2]=8388608;d.tick=100;dashboard.ingestDebug(d,.1);
    dashboard.setAxis(2);dashboard.refresh(.1,true);QCOMPARE(dashboard.findChild<QLabel *>("dashboardValue0")->text(),QString("90.000000"));
    dashboard.setAxis(0);dashboard.refresh(.1,true);QCOMPARE(dashboard.findChild<QLabel *>("dashboardValue0")->text(),QString("0.000000"));
    dashboard.clearSelected();dashboard.refresh(.1,true);QCOMPARE(dashboard.findChild<QLabel *>("dashboardValue0")->text(),QStringLiteral("—"));
}
void GuiTests::dashboardUnknownModeCannotPassStatistics(){
    DebugDashboard dashboard;dashboard.setTask(1);tt::DebugData d;d.axis=0;d.enabled=1;d.command=3;d.velocity[0]=3;
    for(int i=0;i<=60;++i){d.tick=i*50;dashboard.ingestDebug(d,i*.05);}
    dashboard.refresh(3,true);QCOMPARE(dashboard.findChild<QTableWidget *>("dashboardStatistics")->item(0,3)->text(),QStringLiteral("—"));
}
void GuiTests::actualPidReadbackAndAxisIsolation(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();const double pending=w.m_p->value();
    tt::ActualParameters d;d.axis=0;d.value[0]=.125;d.value[1]=.02;d.shape=1;d.revision=37;w.ingestParameters(d);
    QCOMPARE(w.m_p->value(),pending);QVERIFY(w.m_actualValues->text().contains("0.125000"));QVERIFY(w.m_actualValues->text().contains("37"));
    w.m_axis->setCurrentIndex(2);QVERIFY(w.m_actualValues->text().contains(QStringLiteral("尚未收到")));QCOMPARE(w.m_rateShape->currentIndex(),1);
    d.axis=2;d.value[0]=.005;d.revision=9;w.ingestParameters(d);QVERIFY(w.m_actualValues->text().contains("0.005000"));
    w.m_axis->setCurrentIndex(0);QVERIFY(w.m_actualValues->text().contains("0.125000"));QCOMPARE(w.m_rateShape->currentIndex(),1);
    w.m_axes[0].lastActual=-3;w.refreshRateTest();QVERIFY(w.m_actualValues->text().contains(QStringLiteral("尚未收到")));
}
void GuiTests::captureCsvAtomicExportAndSessionValidation(){
    MainWindow w;QTemporaryDir dir;QVERIFY(dir.isValid());const QString path=dir.path()+"/capture.csv";
    auto prepare=[&]{w.m_captureFile.setFileName(path);QVERIFY(w.m_captureFile.open(QIODevice::WriteOnly));w.m_exporting=true;w.m_exportAxis=0;w.m_exportId=7;w.m_exportNext=0;w.m_exportTotal=4;};
    prepare();tt::CaptureChunk c;c.axis=0;c.id=8;c.total=4;c.hasParameters=true;c.parameters[0]=.001;c.samples.resize(4);
    w.ingestCapture(c);QVERIFY(w.m_exporting);QCOMPARE(w.m_exportNext,quint16(0));QVERIFY(!QFile::exists(path));
    c.id=7;c.revision=12;c.samples[0].value[1]=3.125;c.trigger=1;c.shape=1;
    w.ingestCapture(c);QVERIFY(!w.m_exporting);QVERIFY(QFile::exists(path));QFile f(path);QVERIFY(f.open(QIODevice::ReadOnly));auto bytes=f.readAll();f.close();QVERIFY(bytes.contains("3.125"));QVERIFY(bytes.contains("0.001"));QCOMPARE(bytes.count('\n'),4);
    // A cancelled/invalid transfer must preserve the previous completed CSV.
    prepare();c.first=1;w.ingestCapture(c);QVERIFY(!w.m_exporting);QVERIFY(f.open(QIODevice::ReadOnly));QCOMPARE(f.readAll(),bytes);f.close();
    prepare();w.m_exportRetries=3;QMetaObject::invokeMethod(&w.m_captureTimer,"timeout",Qt::DirectConnection);QVERIFY(!w.m_exporting);QVERIFY(f.open(QIODevice::ReadOnly));QCOMPARE(f.readAll(),bytes);
}
void GuiTests::captureArmOnlySendsDiagnosticRequest(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();tt::ActualParameters d;d.axis=0;w.ingestParameters(d);
    w.captureAction(0);const auto log=w.m_log->toPlainText();QVERIFY(log.contains("A5 A5 D5 01 14 00 01 00"));QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
    w.m_exporting=true;w.sendBinaryAction(0x64,0,0,QStringLiteral("test"));QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("导出中")));w.m_exporting=false;
}
void GuiTests::startsDisconnected(){MainWindow w;QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.profile(),tt::Profile::Document);
    QCOMPARE(w.m_axis->currentIndex(),0);QCOMPARE(w.m_axisTabs->currentIndex(),0);QVERIFY(w.m_axisTabs->isEnabled());
    for(auto *value:{w.m_vel,w.m_velAcc,w.m_vmax,w.m_acc,w.m_dec,w.m_jerk})QCOMPARE(value->value(),10.0);
    QVERIFY(w.m_contractConfirmed->isChecked());QCOMPARE(w.contract().length,32);QCOMPARE(w.contract().negative,tt::NegativeEncoding::TwosComplement);QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_samples.isEmpty());QVERIFY(w.m_queue.isEmpty());}
void GuiTests::ambiguousBinaryBlocked(){MainWindow w;w.m_length->setCurrentIndex(0);w.sendNumber("PSEL",w.m_pos);QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("未确认")));
    w.sendBinaryAction(0x64,0,0,QStringLiteral("测试"));QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
    w.m_length->setCurrentIndex(1);w.m_negative->setCurrentIndex(1);w.m_contractConfirmed->setChecked(true);w.m_negative->setCurrentIndex(2);QVERIFY(!w.m_contractConfirmed->isChecked());}
void GuiTests::unsupportedContractsArePreviewOnly(){
    for(int candidate=0;candidate<4;++candidate){MainWindow w;
        if(candidate==0)w.m_length->setCurrentIndex(2);
        if(candidate==1)w.m_negative->setCurrentIndex(2);
        if(candidate==2)w.m_posMap->setCurrentIndex(2);
        if(candidate==3)w.m_velMap->setCurrentIndex(1);
        w.m_contractConfirmed->setChecked(true);w.m_mappingConfirmed->setChecked(true);
        QVERIFY(w.m_preview->toPlainText().contains(QStringLiteral("候选预览")));
        if(candidate==0)QVERIFY(w.m_preview->toPlainText().contains(QStringLiteral("35字节")));
        w.connectSerial();QVERIFY(!w.m_serial.isOpen());QVERIFY(!w.m_sessionLocked);
        QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("不能连接发送")));
        w.startDemo();QVERIFY(!w.m_demo); // 演示的发送路径也执行相同合同校验。
        w.m_demo=true;w.m_log->clear();w.sendBinaryAction(0x62,0,0,QStringLiteral("停车"));
        QVERIFY(!w.m_log->toPlainText().contains("TX"));QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
    }
}
void GuiTests::sessionContractKeepsSafetyCommandsAvailable(){
    MainWindow w;w.m_axis->setCurrentIndex(2);w.startDemo();w.m_demoTimer.stop();QVERIFY(w.m_sessionLocked);
    for(auto *combo:{w.m_profileBox,w.m_length,w.m_negative,w.m_posMap,w.m_velMap})QVERIFY(!combo->isEnabled());
    QVERIFY(!w.m_contractConfirmed->isEnabled());QVERIFY(!w.m_mappingConfirmed->isEnabled());
    // 禁用控件仍可被程序修改，不能让候选覆盖连接时确认过的合同。
    w.m_profileBox->setCurrentIndex(1);w.m_length->setCurrentIndex(2);w.m_negative->setCurrentIndex(2);
    w.m_posMap->setCurrentIndex(2);w.m_velMap->setCurrentIndex(1);
    QVERIFY(!w.m_contractConfirmed->isChecked());QVERIFY(!w.m_mappingConfirmed->isChecked());QCOMPARE(w.profile(),tt::Profile::Document);
    w.m_log->clear();w.findChild<QPushButton *>("stopCommand")->click();
    auto raw=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());QCOMPARE(raw.size(),32);
    for(int offset:{2,20})QCOMPARE(quint8(raw.at(offset)),quint8(0x62));QCOMPARE(quint8(raw.at(11)),quint8(0));QCOMPARE(quint8(raw.at(31)),tt::sum(raw,0,31));
    w.m_log->clear();w.findChild<QPushButton *>("disableCommand")->click();
    raw=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(20)),quint8(0x65));
    tt::Telemetry t;t.status[2]=0x20;w.receive(tt::demoFeedback(tt::Profile::Document,t));
    w.m_pos->setValue(90);w.m_vmax->setValue(2);w.m_log->clear();w.sendNumber("PSEL",w.m_pos);
    raw=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());QCOMPARE(raw.size(),32);
    QCOMPARE(raw.mid(21,4),QByteArray::fromHex("40548900"));QCOMPARE(raw.mid(25,4),QByteArray::fromHex("400d0300"));
    QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
    w.disconnectSerial();QVERIFY(!w.m_sessionLocked);
    for(auto *combo:{w.m_profileBox,w.m_length,w.m_negative,w.m_posMap,w.m_velMap})QVERIFY(combo->isEnabled());
    QVERIFY(w.m_contractConfirmed->isEnabled());QVERIFY(w.m_mappingConfirmed->isEnabled());
    w.m_profileBox->setCurrentIndex(0);w.m_demo=true;w.m_log->clear();w.sendBinaryAction(0x62,0,0,QStringLiteral("停车"));
    QVERIFY(!w.m_log->toPlainText().contains("TX")); // 断开后不得盲目沿用或采用未确认候选。
}
void GuiTests::motionRequiresFreshClosedLoopFeedback(){
    MainWindow w;w.m_axis->setCurrentIndex(2);w.startDemo();w.m_demoTimer.stop();w.m_log->clear();
    auto *pos=w.findChild<QPushButton *>("sendPositionCommand");auto *vel=w.findChild<QPushButton *>("sendVelocityCommand");
    pos->click();QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("反馈缺失")));
    tt::Telemetry t;t.status[2]=9;w.receive(tt::demoFeedback(tt::Profile::Document,t));w.m_log->clear();vel->click();
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("尚未收到CH2已闭环")));
    t.status[2]=0x20;w.receive(tt::demoFeedback(tt::Profile::Document,t));w.m_log->clear();pos->click();QVERIFY(w.m_log->toPlainText().contains("TX"));
    w.findChild<QPushButton *>("enableCommand")->click();w.m_log->clear();pos->click();QVERIFY(!w.m_log->toPlainText().contains("TX"));
    // 使能需要主板后续控制周期，前两拍未闭环不能缓存或重放运动。
    t.status[2]=9;for(int beat=0;beat<2;++beat){w.receive(tt::demoFeedback(tt::Profile::Document,t));w.m_log->clear();vel->click();QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_queue.isEmpty());}
    t.status[2]=0x20;w.m_log->clear();w.receive(tt::demoFeedback(tt::Profile::Document,t));QVERIFY(!w.m_log->toPlainText().contains("TX"));
    vel->click();QVERIFY(w.m_log->toPlainText().contains("TX"));
    w.m_lastFeedback-=.501;w.m_log->clear();pos->click();QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("超时")));
    for(const char *name:{"stopCommand","disableCommand"}){w.m_log->clear();w.findChild<QPushButton *>(name)->click();QVERIFY(w.m_log->toPlainText().contains("TX"));}
    QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
}
void GuiTests::rawMotionCannotBypassFeedbackGate(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();auto *raw=w.findChild<QPushButton *>("sendRawCommand");
    for(int opcode:{0x61,0x63,0x67,0x68,0x69,0x70}){w.m_rawOpcode[2]->setCurrentIndex(w.m_rawOpcode[2]->findData(opcode));w.m_log->clear();raw->click();QVERIFY(!w.m_log->toPlainText().contains("TX"));}
    tt::Telemetry t;t.status[2]=0x20;w.receive(tt::demoFeedback(tt::Profile::Document,t));
    w.m_rawOpcode[0]->setCurrentIndex(w.m_rawOpcode[0]->findData(0x62));w.m_log->clear();raw->click();
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("不能与停车")));QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.m_rawOpcode[0]->setCurrentIndex(0);w.m_rawOpcode[2]->setCurrentIndex(w.m_rawOpcode[2]->findData(0x65));w.m_lastFeedback-=1;
    w.m_log->clear();raw->click();QVERIFY(w.m_log->toPlainText().contains("TX"));QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::ch2AllowsCommandsAboveFiveDegreesPerSecond(){
    MainWindow w;
    w.m_axis->setCurrentIndex(2);
    w.startDemo();w.m_demoTimer.stop();
    tt::Telemetry telemetry;telemetry.status[2]=0x20;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    auto frame=[&]{return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());};
    auto *raw=w.findChild<QPushButton *>("sendRawCommand");

    w.m_vmax->setValue(10);w.m_log->clear();w.sendNumber("PSEL",w.m_pos);
    QCOMPARE(frame().mid(25,4),QByteArray::fromHex("40420f00"));
    w.m_vel->setValue(-10);w.m_log->clear();w.sendNumber("VSEL",w.m_vel);
    QCOMPARE(frame().mid(21,4),QByteArray::fromHex("c0bdf0ff"));

    for(int opcode:{0x61,0x63,0x69}){
        w.m_rawOpcode[2]->setCurrentIndex(w.m_rawOpcode[2]->findData(opcode));
        w.m_rawP1[2]->setValue(10);w.m_rawP2[2]->setValue(10);
        w.m_log->clear();raw->click();
        const auto sent=frame();
        QCOMPARE(sent.size(),32);
        QCOMPARE(quint8(sent.at(20)),quint8(opcode));
        QCOMPARE(sent.mid(opcode==0x69?21:25,4),QByteArray::fromHex("40420f00"));
    }

    const auto vmax=tt::buildMotionParameter(3,1,10,nullptr);
    QVERIFY(!vmax.isEmpty());
    w.m_log->clear();w.send(vmax,QStringLiteral("CH2 vmax"));
    QCOMPARE(frame(),vmax);
    QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::ch2OverspeedProtectionIsVisible(){
    MainWindow w;w.m_axis->setCurrentIndex(2);w.startDemo();w.m_demoTimer.stop();
    tt::Telemetry telemetry;telemetry.status[2]=0x89;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    tt::ActualParameters parameters;parameters.axis=2;parameters.lastError=18;w.ingestParameters(parameters);
    tt::DebugData debug;debug.axis=2;debug.lastError=18;w.ingestDebug(debug);
    w.updateUi();
    const auto message=QStringLiteral("CH2超速保护（已撤使能）");
    QVERIFY(w.m_actualValues->text().contains(message));
    QVERIFY(w.m_debugLabel->text().contains(message));
    QVERIFY(w.m_dashboard->m_liveStatus->text().contains(message));
}
void GuiTests::motionIsNeverQueuedForLaterReplay(){
    MainWindow w;w.m_axis->setCurrentIndex(2);w.startDemo();w.m_demoTimer.stop();tt::Telemetry t;t.status[2]=0x20;w.receive(tt::demoFeedback(tt::Profile::Document,t));
    w.m_waiting=true;w.m_pending={QByteArray("pending"),QStringLiteral("已有发送")};w.m_log->clear();w.sendNumber("PSEL",w.m_pos);
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("不排队")));QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_queue.isEmpty());
    w.m_waiting=false;w.m_pending={};w.m_log->clear();w.receive(tt::demoFeedback(tt::Profile::Document,t));QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.sendNumber("PSEL",w.m_pos);QVERIFY(w.m_log->toPlainText().contains("TX"));QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::priorityCommandsRespectPartialFrameBoundaries(){
    for(bool legacy:{false,true})for(bool openLoop:{false,true}){
        MainWindow w;w.m_profileBox->setCurrentIndex(legacy?1:0);QString error;
        std::array<tt::AxisCommand,3> command;command[2].opcode=0x61;command[2].p1=90;command[2].p2=2;
        const auto first=legacy?QByteArray("$set,PSEL,90.000000\n"):tt::buildControl(command,w.contract(),&error);
        command[2].opcode=openLoop?0x65:0x62;command[2].p1=command[2].p2=0;
        const auto urgent=legacy?QByteArray(openLoop?"$set,ENABLE,0\n":"$set,ESTOP\n"):tt::buildControl(command,w.contract(),&error);
        for(int offset:{0,1,7,first.size()-1,first.size()}){
            w.m_queue.clear();w.m_queue.enqueue({first,QStringLiteral("应取消的运动")});
            w.m_pending={first,QStringLiteral("已开始提交的帧")};w.m_waiting=true;w.m_priorityAfterPending=false;w.m_writeOffset=offset;w.m_txTimer.start();
            QVERIFY(w.queueTx(urgent,QStringLiteral("优先停车/开环"),true));QCOMPARE(w.m_queue.size(),1);QCOMPARE(w.m_queue.head().bytes,urgent);
            const bool partial=offset>0&&offset<first.size();
            if(partial){
                QVERIFY(w.m_waiting);QCOMPARE(w.m_pending.bytes,first);QCOMPARE(w.m_writeOffset,qint64(offset));QVERIFY(w.m_priorityAfterPending);QVERIFY(w.m_txTimer.isActive());
                w.finishSubmittedWrite();w.completeReply(true); // 帧尾提交前不能退休pending，迟到ACK也不能截断它。
                QCOMPARE(w.m_pending.bytes,first);QCOMPARE(w.m_writeOffset,qint64(offset));
                QByteArray wire=first.left(offset);wire+=w.m_pending.bytes.mid(int(w.m_writeOffset));
                w.m_writeOffset=w.m_pending.bytes.size();w.finishSubmittedWrite();wire+=w.m_queue.head().bytes;
                QCOMPARE(wire,first+urgent); // 在完整帧边界插队，不能产生prefix+stop。
            }
            QVERIFY(!w.m_waiting);QVERIFY(w.m_pending.bytes.isEmpty());QCOMPARE(w.m_writeOffset,qint64(0));QVERIFY(!w.m_priorityAfterPending);QVERIFY(!w.m_txTimer.isActive());
            QCOMPARE(w.m_queue.size(),1);QCOMPARE(w.m_queue.head().bytes,urgent);QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));
        }
    }
}
void GuiTests::partialWriteTimeoutCancelsUrgentAndMotionQueue(){
    MainWindow w;w.m_pending={QByteArray("partially submitted frame"),QStringLiteral("旧运动")};w.m_waiting=true;w.m_writeOffset=5;
    w.m_queue.enqueue({QByteArray("unsent motion"),QStringLiteral("未发送运动")});
    QVERIFY(w.queueTx(QByteArray("stop"),QStringLiteral("停车"),true));QVERIFY(w.m_priorityAfterPending);QCOMPARE(w.m_queue.size(),1);
    w.m_log->clear();QVERIFY(QMetaObject::invokeMethod(&w.m_txTimer,"timeout",Qt::DirectConnection));
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("通信失败")));QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("停车状态未确认")));
    QVERIFY(w.m_queue.isEmpty());QVERIFY(!w.m_waiting);QVERIFY(!w.m_priorityAfterPending);QVERIFY(w.m_pending.bytes.isEmpty());QCOMPARE(w.m_writeOffset,qint64(0));
    w.pumpTx();QCoreApplication::processEvents();QVERIFY(w.m_queue.isEmpty());QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(!w.m_log->toPlainText().contains("TX"));
}
void GuiTests::demoNoSerialWrites(){MainWindow w;w.startDemo();QVERIFY(w.m_demo);QTRY_VERIFY(!w.m_samples.isEmpty());QVERIFY(!w.m_serial.isOpen());
    QVERIFY(!w.send("$set,ENABLE,1\n",QStringLiteral("仅演示")));QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
    w.disconnectSerial();QVERIFY(!w.m_demoTimer.isActive());QVERIFY(!w.m_haveFeedback);}
void GuiTests::profilesHaveDifferentFeedback(){MainWindow w;w.m_profileBox->setCurrentIndex(1);QCOMPARE(w.m_axis->currentIndex(),2);QVERIFY(!w.m_axis->isEnabled());
    w.startDemo();QTest::qWait(70);w.updateUi();QVERIFY(w.m_latest.legacy);QVERIFY(w.m_latest.hasVelocity[2]);QVERIFY(!w.m_latest.hasVelocity[0]);
    QCOMPARE(w.m_feedback->item(0,1)->text(),QStringLiteral("无反馈"));QVERIFY(std::isfinite(w.m_samples.last().error[2]));
    w.disconnectSerial();w.m_profileBox->setCurrentIndex(0);QVERIFY(w.m_samples.isEmpty());QVERIFY(std::isnan(w.m_localTargets[2]));
    w.startDemo();QTest::qWait(30);QVERIFY(w.m_latest.hasStatus);QVERIFY(!w.m_latest.legacy);QVERIFY(std::isnan(w.m_samples.last().error[2]));}
void GuiTests::staleFeedbackVisible(){MainWindow w;w.startDemo();QTest::qWait(40);w.m_demoTimer.stop();QTest::qWait(560);w.updateUi();QVERIFY(w.m_connection->text().contains(QStringLiteral("超时")));}
void GuiTests::recordsOnlyAvailableFeedback(){MainWindow w;w.m_profileBox->setCurrentIndex(1);QTemporaryDir dir;QVERIFY(dir.isValid());w.m_csv.setFileName(dir.filePath("sample.csv"));QVERIFY(w.m_csv.open(QIODevice::WriteOnly));
    tt::Telemetry t;t.position={{1,2,3}};t.velocity[2]=.5;t.positionTarget=3.0003;
    w.receive(tt::demoFeedback(tt::Profile::H743,t));w.m_csv.flush();QFile file(w.m_csv.fileName());QVERIFY(file.open(QIODevice::ReadOnly));const auto fields=file.readAll().trimmed().split(',');
    QCOMPARE(fields.size(),25);QCOMPARE(fields[5],QByteArray());QCOMPARE(fields[6],QByteArray()); // CH0没有速度/辅助反馈
    QCOMPARE(fields[16],QByteArray("3.000000000"));QCOMPARE(fields[17],QByteArray("0.500000000"));file.close();w.m_csv.close();}
void GuiTests::debugSeparatesTrackingAndFinalError(){MainWindow w;w.m_axis->setCurrentIndex(2);tt::DebugData d;d.rawPosition[2]=8388608;d.target=91;d.referencePosition=90.0002;d.command=.1;d.velocity[2]=.09;d.referenceVelocity=.08;d.zone=1;
    w.ingestDebug(d);QCOMPARE(w.m_axes[2].debugSamples.size(),1);const auto s=w.m_axes[2].debugSamples.last();QVERIFY(qAbs(s.error[0]-.0002)<1e-8);QCOMPARE(s.error[1],1.0);QCOMPARE(s.velocity[0],.1);QCOMPARE(s.velocity[1],.09);QVERIFY(w.m_debugLabel->text().contains("zone=1"));}
void GuiTests::nonProtocolParametersAreOptional(){
    MainWindow w;auto *standard=w.findChild<QWidget *>("standardControlPage");auto *extension=w.findChild<QWidget *>("extensionDebugPage");QVERIFY(standard);QVERIFY(extension);
    QVERIFY(!w.m_extensions->isChecked());
    for(auto *value:{w.m_acc,w.m_dec,w.m_jerk}){QVERIFY(extension->isAncestorOf(value));QVERIFY(!standard->isAncestorOf(value));QVERIFY(!value->isEnabled());}
    QVERIFY(standard->isAncestorOf(w.m_velAcc));QVERIFY(standard->isAncestorOf(w.m_vmax));
    w.m_demo=true;w.m_log->clear();w.sendNumber("PACC",w.m_acc);QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("不是原协议")));QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.m_extensions->setChecked(true);QVERIFY(w.m_acc->isEnabled());w.m_log->clear();w.sendNumber("PACC",w.m_acc);
    const auto raw=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());QCOMPARE(raw.size(),24);QCOMPARE(quint8(raw.at(2)),quint8(0xd1));
}
void GuiTests::standardButtonsSendCombinedProtocolFields(){
    MainWindow w;w.m_axis->setCurrentIndex(2);w.startDemo();w.m_demoTimer.stop();tt::Telemetry t;t.status[2]=0x20;w.receive(tt::demoFeedback(tt::Profile::Document,t));w.m_log->clear();
    w.m_pos->setValue(90);w.m_vmax->setValue(2);w.m_vel->setValue(-.5);w.m_velAcc->setValue(3);
    auto *pos=w.findChild<QPushButton *>("sendPositionCommand");auto *vel=w.findChild<QPushButton *>("sendVelocityCommand");QVERIFY(pos);QVERIFY(vel);
    for(bool extensions:{false,true}){
        w.m_extensions->setChecked(extensions);w.m_log->clear();pos->click();
        auto raw=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(20)),quint8(0x61));
        QCOMPARE(raw.mid(21,4),QByteArray::fromHex("40548900"));QCOMPARE(raw.mid(25,4),QByteArray::fromHex("400d0300"));
        w.m_log->clear();vel->click();raw=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(20)),quint8(0x69));
        QCOMPARE(raw.mid(21,4),QByteArray::fromHex("b03cffff"));QCOMPARE(raw.mid(25,4),QByteArray::fromHex("e0930400"));
    }
}
void GuiTests::legacyControlsFollowProtocol(){
    MainWindow w;auto *panel=w.findChild<QWidget *>("legacyModeControls");auto *pos=w.findChild<QPushButton *>("legacyPositionMode");auto *vel=w.findChild<QPushButton *>("legacyVelocityMode");
    auto *queries=w.findChild<QWidget *>("legacyQueryControls");
    QVERIFY(panel);QVERIFY(pos);QVERIFY(vel);QVERIFY(queries);QVERIFY(panel->isHidden());QVERIFY(queries->isHidden());
    w.m_profileBox->setCurrentIndex(1);QVERIFY(!panel->isHidden());QVERIFY(!queries->isHidden());QVERIFY(pos->isEnabled());QVERIFY(vel->isEnabled());
    w.m_demo=true;w.m_log->clear();pos->click();QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),QByteArray("$set,MODE,POS\n"));
    w.m_log->clear();vel->click();QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),QByteArray("$set,MODE,VEL\n"));
    const QList<QPair<QString,QByteArray>> commands={{QStringLiteral("流开"),"$set,STREAM,1\n"},{QStringLiteral("流关"),"$set,STREAM,0\n"},{QStringLiteral("状态"),"$get,STATUS\n"},{QStringLiteral("规划"),"$get,PMOTION\n"},{QStringLiteral("残差统计"),"$get,POSSTAT\n"}};
    const auto buttons=queries->findChildren<QPushButton *>();QCOMPARE(buttons.size(),commands.size());
    for(int n=0;n<commands.size();++n){
        QCOMPARE(buttons[n]->text(),commands[n].first);QVERIFY(buttons[n]->isEnabled());w.m_log->clear();buttons[n]->click();
        QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),commands[n].second);
    }
    w.m_demo=false;w.m_profileBox->setCurrentIndex(0);QVERIFY(panel->isHidden());QVERIFY(queries->isHidden());
}
void GuiTests::planningReadbackIsActualAndFresh(){
    MainWindow w;w.m_axis->setCurrentIndex(2);w.m_demo=true;for(auto *v:w.m_planningValues)QCOMPARE(v->text(),QStringLiteral("—"));
    tt::DebugData d;d.hasMotionParameters=true;d.vmax=2;d.acc=3;d.dec=4;d.jerk=5;w.ingestDebug(d);
    for(int n=0;n<4;++n)QCOMPARE(w.m_planningValues[n]->text(),QString::number(n+2,'f',3));
    QCOMPARE(w.m_vmax->value(),10.0);QCOMPARE(w.m_acc->value(),10.0); // 不把回读写进待发送输入框。
    QTest::qWait(550);w.updateUi();QVERIFY(w.m_planningState->text().contains(QStringLiteral("超时")));
    d.hasMotionParameters=false;w.ingestDebug(d);for(auto *v:w.m_planningValues)QCOMPARE(v->text(),QStringLiteral("—"));QVERIFY(w.m_planningState->text().contains(QStringLiteral("旧版")));
    d.hasMotionParameters=true;w.ingestDebug(d);w.disconnectSerial();w.updateUi();QVERIFY(w.m_planningState->text().contains(QStringLiteral("断开")));
    w.resetSession();for(auto *v:w.m_planningValues)QCOMPARE(v->text(),QStringLiteral("—"));
}
void GuiTests::planningCsvSupportsOldAndNewFrames(){
    MainWindow w;QTemporaryDir dir;QVERIFY(dir.isValid());w.m_debugCsv.setFileName(dir.filePath("planning.csv"));QVERIFY(w.m_debugCsv.open(QIODevice::WriteOnly));
    tt::DebugData d;d.hasMotionParameters=true;d.vmax=2;d.acc=3;d.dec=4;d.jerk=5;w.ingestDebug(d);d.hasMotionParameters=false;w.ingestDebug(d);d.axis=0;d.target=17;w.ingestDebug(d);w.m_debugCsv.close();
    QFile f(w.m_debugCsv.fileName());QVERIFY(f.open(QIODevice::ReadOnly));const auto lines=f.readAll().trimmed().split('\n');QCOMPARE(lines.size(),3);
    const auto current=lines[0].split(','),old=lines[1].split(',');QCOMPARE(current.size(),29);QCOMPARE(old.size(),29);QCOMPARE(current[28],QByteArray("2"));QCOMPARE(old[28],QByteArray("2"));
    for(int n=0;n<4;++n){QCOMPARE(current[24+n],QByteArray::number(n+2,'f',9));QVERIFY(old[24+n].isEmpty());}f.close();
    const auto ch0=lines[2].split(',');QCOMPARE(ch0.size(),29);QCOMPARE(ch0[28],QByteArray("0"));QCOMPARE(ch0[9],QByteArray("17.000000000"));
}
void GuiTests::axisInputsAndPidStaySeparate(){
    MainWindow w;w.m_log->clear();w.m_pos->setValue(17);w.m_vel->setValue(-8);w.m_vmax->setValue(9);w.m_velAcc->setValue(4);
    w.m_acc->setValue(5);w.m_dec->setValue(6);w.m_jerk->setValue(7);w.m_extensions->setChecked(true);
    w.m_p->setValue(.003);w.m_i->setValue(.04);w.m_d->setValue(.1);w.m_pidLoop->setCurrentIndex(1);w.m_p->setValue(6);w.m_d->setValue(16);
    w.m_axisTabs->setCurrentIndex(1);QCOMPARE(w.m_axis->currentIndex(),2);QCOMPARE(w.m_pos->value(),0.0);QCOMPARE(w.m_vel->value(),10.0);QCOMPARE(w.m_vmax->value(),10.0);
    QCOMPARE(w.m_vel->minimum(),-2000.0);QCOMPARE(w.m_vel->maximum(),2000.0);QCOMPARE(w.m_vmax->maximum(),2000.0);
    QVERIFY(!w.m_extensions->isChecked());QCOMPARE(w.m_pidLoop->currentIndex(),0);QCOMPARE(w.m_p->value(),.001);
    w.m_pos->setValue(123);w.m_vel->setValue(8);w.m_vmax->setValue(7);w.m_velAcc->setValue(11);w.m_acc->setValue(12);w.m_dec->setValue(13);w.m_jerk->setValue(14);
    w.m_p->setValue(.008);w.m_i->setValue(.09);w.m_d->setValue(.2);w.m_pidLoop->setCurrentIndex(1);w.m_p->setValue(8);w.m_d->setValue(18);
    w.m_axisTabs->setCurrentIndex(0);QCOMPARE(w.m_pos->value(),17.0);QCOMPARE(w.m_vel->value(),-8.0);QCOMPARE(w.m_vmax->value(),9.0);QCOMPARE(w.m_velAcc->value(),4.0);
    QCOMPARE(w.m_vel->minimum(),-2000.0);QCOMPARE(w.m_vel->maximum(),2000.0);QCOMPARE(w.m_vmax->maximum(),2000.0);
    QCOMPARE(w.m_acc->value(),5.0);QCOMPARE(w.m_dec->value(),6.0);QCOMPARE(w.m_jerk->value(),7.0);QVERIFY(w.m_extensions->isChecked());
    QCOMPARE(w.m_pidLoop->currentIndex(),1);QCOMPARE(w.m_p->value(),6.0);QCOMPARE(w.m_d->value(),16.0);
    w.m_pidLoop->setCurrentIndex(0);QCOMPARE(w.m_p->value(),.003);QCOMPARE(w.m_i->value(),.04);QCOMPARE(w.m_d->value(),.1);
    w.m_axisTabs->setCurrentIndex(1);QCOMPARE(w.m_pos->value(),123.0);QCOMPARE(w.m_vel->value(),8.0);QCOMPARE(w.m_vmax->value(),7.0);QCOMPARE(w.m_velAcc->value(),11.0);
    QCOMPARE(w.m_acc->value(),12.0);QCOMPARE(w.m_dec->value(),13.0);QCOMPARE(w.m_jerk->value(),14.0);QCOMPARE(w.m_p->value(),8.0);QCOMPARE(w.m_d->value(),18.0);
    w.m_pidLoop->setCurrentIndex(0);QCOMPARE(w.m_p->value(),.008);QCOMPARE(w.m_i->value(),.09);QCOMPARE(w.m_d->value(),.2);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
    w.m_profileBox->setCurrentIndex(1);QCOMPARE(w.m_axis->currentIndex(),2);QVERIFY(!w.m_axisTabs->isEnabled());
    w.m_axis->setCurrentIndex(0);QCOMPARE(w.m_axis->currentIndex(),2);QCOMPARE(w.m_selectedAxis,2);
    w.m_profileBox->setCurrentIndex(0);QCOMPARE(w.m_axis->currentIndex(),0);QCOMPARE(w.m_pos->value(),17.0);
}
void GuiTests::axisFeedbackAndDebugStaySeparate(){
    MainWindow w;w.m_demo=true;tt::DebugData ch2;ch2.rawPosition[2]=16777216;ch2.target=183;ch2.referencePosition=180.002;
    ch2.command=2;ch2.velocity[2]=1.5;ch2.referenceVelocity=1;ch2.output=.2;ch2.hasMotionParameters=true;ch2.vmax=22;
    w.ingestDebug(ch2);QCOMPARE(w.m_axes[0].debugSamples.size(),0);QCOMPARE(w.m_planningValues[0]->text(),QStringLiteral("—"));QVERIFY(std::isnan(w.m_localTargets[0]));
    tt::DebugData ch0=ch2;ch0.axis=0;ch0.rawPosition[0]=8388608;ch0.target=91;ch0.referencePosition=90.001;ch0.command=4;ch0.velocity[0]=3.5;ch0.referenceVelocity=3;ch0.output=.4;ch0.vmax=11;ch0.lastError=10;
    w.ingestDebug(ch0);QCOMPARE(w.m_planningValues[0]->text(),QStringLiteral("11.000"));QVERIFY(w.m_debugLabel->text().contains(QStringLiteral("CH0输出接线未确认")));
    QCOMPARE(w.m_axes[0].debugSamples.size(),1);QCOMPARE(w.m_axes[2].debugSamples.size(),1);QCOMPARE(w.m_localTargets[0],91.0);QCOMPARE(w.m_localTargets[2],183.0);
    const auto a=w.m_axes[0].debugSamples.last(),b=w.m_axes[2].debugSamples.last();QCOMPARE(a.velocity[1],3.5);QCOMPARE(b.velocity[1],1.5);
    QVERIFY(qAbs(a.error[0]-.001)<1e-8);QVERIFY(qAbs(b.error[0]-.002)<1e-8);QCOMPARE(a.error[1],1.0);QCOMPARE(b.error[1],3.0);
    tt::Telemetry t;t.position={{90,0,180}};w.ingest(t);QCOMPARE(w.m_samples.last().error[0],1.0);QCOMPARE(w.m_samples.last().error[2],3.0);
    QTest::qWait(550);w.ingestDebug(ch2);w.updateUi();QVERIFY(w.m_planningState->text().contains(QStringLiteral("超时")));
    w.m_axis->setCurrentIndex(2);QCOMPARE(w.m_planningValues[0]->text(),QStringLiteral("22.000"));QVERIFY(!w.m_planningState->text().contains(QStringLiteral("超时")));
    w.m_axis->setCurrentIndex(0);QCOMPARE(w.m_planningValues[0]->text(),QStringLiteral("11.000"));QVERIFY(w.m_planningState->text().contains(QStringLiteral("超时")));
    ch0.axis=1;w.ingestDebug(ch0);QCOMPARE(w.m_axes[0].debugSamples.size(),1);QCOMPARE(w.m_axes[1].debugSamples.size(),0);
}
void GuiTests::axisCommandsAndFeedbackGatesStaySeparate(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();tt::Telemetry t;t.hasStatus=true;t.status[2]=0x20;w.ingest(t);
    auto lastFrame=[&]{
        const QRegularExpression tx(QStringLiteral("演示，仅预览TX \\[[^\\r\\n]*\\] ([0-9A-F]{2}(?: [0-9A-F]{2})*)$"));
        const auto match=tx.match(w.m_log->toPlainText());
        return match.hasMatch()?QByteArray::fromHex(match.captured(1).toLatin1()):QByteArray();
    };
    w.m_log->clear();w.sendNumber("PSEL",w.m_pos);QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_log->toPlainText().contains("CH0"));
    w.m_axis->setCurrentIndex(2);w.m_log->clear();w.sendNumber("PSEL",w.m_pos);auto raw=lastFrame();QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(2)),quint8(0));QCOMPARE(quint8(raw.at(20)),quint8(0x61));
    t.status[0]=0x20;w.ingest(t);w.m_axis->setCurrentIndex(0);w.m_log->clear();w.findChild<QPushButton *>("enableCommand")->click();
    raw=lastFrame();QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(2)),quint8(0x64));QCOMPARE(quint8(raw.at(20)),quint8(0));
    w.m_axis->setCurrentIndex(2);w.m_log->clear();w.sendNumber("VSEL",w.m_vel);QCOMPARE(lastFrame().size(),32);
    w.m_axis->setCurrentIndex(0);w.m_log->clear();w.sendNumber("PSEL",w.m_pos);QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.ingest(t);w.m_log->clear();w.sendNumber("PSEL",w.m_pos);raw=lastFrame();QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(2)),quint8(0x61));QCOMPARE(quint8(raw.at(20)),quint8(0));
    for(int axis:{0,2}){
        w.m_axis->setCurrentIndex(axis);w.m_extensions->setChecked(true);w.m_log->clear();w.sendNumber("PACC",w.m_acc);raw=lastFrame();QCOMPARE(raw.size(),24);QCOMPARE(quint8(raw.at(6)),quint8(axis+1));
        w.m_log->clear();w.findChild<QPushButton *>("sendPidCommand")->click();raw=lastFrame();QCOMPARE(raw.size(),24);QCOMPARE(quint8(raw.at(2)),quint8(0xd3));QCOMPARE(quint8(raw.at(6)),quint8(axis+1));
        for(const auto &action:QList<QPair<const char *,quint8>>{{"disableCommand",0x65},{"stopCurrentAxisCommand",0x62}}){
            w.m_log->clear();w.findChild<QPushButton *>(action.first)->click();raw=lastFrame();QCOMPARE(raw.size(),32);
            QCOMPARE(quint8(raw.at(2+9*axis)),action.second);QCOMPARE(quint8(raw.at(2+9*(2-axis))),quint8(0));QCOMPARE(quint8(raw.at(11)),quint8(0));
        }
    }
    w.m_log->clear();w.findChild<QPushButton *>("stopCommand")->click();raw=lastFrame();QCOMPARE(raw.size(),32);QCOMPARE(quint8(raw.at(2)),quint8(0x62));QCOMPARE(quint8(raw.at(20)),quint8(0x62));QCOMPARE(quint8(raw.at(11)),quint8(0));
    w.m_axis->setCurrentIndex(1);QCOMPARE(w.m_axis->currentIndex(),2); // 禁用项也不能由程序切换至CH1。
    w.m_rawOpcode[1]->setCurrentIndex(w.m_rawOpcode[1]->findData(0x64));w.m_log->clear();w.findChild<QPushButton *>("sendRawCommand")->click();
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("CH1仅测角")));
    QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));QVERIFY(w.m_queue.isEmpty());
}
void GuiTests::prioritySafetyKeepsOtherAxisWork(){
    for(int axis:{0,2})for(quint8 opcode:{quint8(0x62),quint8(0x65)}){
        MainWindow w;QString error;const int other=2-axis;
        std::array<tt::AxisCommand,3> commands;commands[axis]={0x61,17,3};commands[other]={0x69,-2,4};
        const auto mixed=tt::buildControl(commands,w.contract(),&error);
        commands[axis]={};const auto otherControl=tt::buildControl(commands,w.contract(),&error);
        commands={};commands[axis]={0x61,17,3};const auto ownControl=tt::buildControl(commands,w.contract(),&error);
        const auto ownParameter=tt::buildMotionParameter(axis+1,2,5,&error),otherParameter=tt::buildMotionParameter(other+1,2,6,&error);
        const auto ownFinePid=tt::buildFinePid(axis+1,false,.001,.02,0,&error),otherFinePid=tt::buildFinePid(other+1,false,.003,.04,0,&error);
        const auto ownPid=tt::buildPid(axis+1,true,5,0,15,&error),otherPid=tt::buildPid(other+1,true,6,0,16,&error);
        const auto global=tt::buildDebugSwitch(true,20);
        for(const auto &frame:QList<QByteArray>{otherParameter,ownParameter,mixed,ownControl,otherControl,ownFinePid,otherFinePid,ownPid,otherPid,global})
            QVERIFY(w.queueTx(frame,QStringLiteral("待发送工作"),false));
        commands={};commands[axis].opcode=opcode;const auto urgent=tt::buildControl(commands,w.contract(),&error);
        QVERIFY(w.queueTx(urgent,QStringLiteral("当前轴停车/开环"),true));
        const QList<QByteArray> expected={urgent,otherParameter,otherControl,otherControl,otherFinePid,otherPid,global};
        QCOMPARE(w.m_queue.size(),expected.size());for(int n=0;n<expected.size();++n)QCOMPARE(w.m_queue.at(n).bytes,expected[n]);
        QCOMPARE(quint8(w.m_queue.at(2).bytes.at(31)),tt::sum(w.m_queue.at(2).bytes,0,31));
        w.m_queue.clear();for(int n=0;n<32;++n)QVERIFY(w.queueTx(otherParameter,QStringLiteral("另一轴的满队列"),false));
        QVERIFY(w.queueTx(urgent,QStringLiteral("满队列时仍优先停车/开环"),true));QCOMPARE(w.m_queue.size(),33);QCOMPARE(w.m_queue.head().bytes,urgent);
        for(int n=1;n<w.m_queue.size();++n)QCOMPARE(w.m_queue.at(n).bytes,otherParameter);
        QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));
    }
}
void GuiTests::allAxisStopCancelsBothAxesWork(){
    MainWindow w;QString error;std::array<tt::AxisCommand,3> commands;commands[0]={0x61,17,3};commands[2]={0x69,-2,4};
    QVERIFY(w.queueTx(tt::buildControl(commands,w.contract(),&error),QStringLiteral("双轴控制"),false));
    for(int axis:{0,2}){
        QVERIFY(w.queueTx(tt::buildMotionParameter(axis+1,2,5,&error),QStringLiteral("规划参数"),false));
        QVERIFY(w.queueTx(tt::buildFinePid(axis+1,false,.001,.02,0,&error),QStringLiteral("浮点PID"),false));
        QVERIFY(w.queueTx(tt::buildPid(axis+1,true,5,0,15,&error),QStringLiteral("C6 PID"),false));
    }
    const auto global=tt::buildDebugSwitch(true,20);QVERIFY(w.queueTx(global,QStringLiteral("全局调试开关"),false));
    w.m_pending={tt::buildMotionParameter(3,3,8,&error),QStringLiteral("尚未提交的CH2参数")};w.m_waiting=true;w.m_writeOffset=0;
    commands={};commands[0].opcode=commands[2].opcode=0x62;const auto urgent=tt::buildControl(commands,w.contract(),&error);
    QVERIFY(w.queueTx(urgent,QStringLiteral("全部停车"),true));QCOMPARE(w.m_queue.size(),2);QCOMPARE(w.m_queue.head().bytes,urgent);QCOMPARE(w.m_queue.at(1).bytes,global);
    QVERIFY(!w.m_waiting);QVERIFY(w.m_pending.bytes.isEmpty());QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::prioritySafetyPreservesPendingFrameBoundaries(){
    for(int offset:{0,7}){
        MainWindow w;QString error;std::array<tt::AxisCommand,3> commands;commands[0]={0x61,17,3};commands[2]={0x69,-2,4};
        const auto original=tt::buildControl(commands,w.contract(),&error);commands[0]={};const auto onlyCh2=tt::buildControl(commands,w.contract(),&error);
        commands={};commands[0].opcode=0x62;const auto urgent=tt::buildControl(commands,w.contract(),&error);
        const auto otherParameter=tt::buildMotionParameter(3,2,6,&error),ownParameter=tt::buildMotionParameter(1,2,5,&error);
        QVERIFY(w.queueTx(otherParameter,QStringLiteral("CH2待发送参数"),false));QVERIFY(w.queueTx(ownParameter,QStringLiteral("CH0待取消参数"),false));
        w.m_pending={original,QStringLiteral("原双轴帧")};w.m_waiting=true;w.m_writeOffset=offset;w.m_txTimer.start();
        QVERIFY(w.queueTx(urgent,QStringLiteral("CH0停车"),true));QCOMPARE(w.m_queue.head().bytes,urgent);
        if(offset==0){
            QVERIFY(!w.m_waiting);QVERIFY(w.m_pending.bytes.isEmpty());QVERIFY(!w.m_txTimer.isActive());QCOMPARE(w.m_queue.size(),3);
            QCOMPARE(w.m_queue.at(1).bytes,onlyCh2);QCOMPARE(w.m_queue.at(2).bytes,otherParameter);
        }else{
            QVERIFY(w.m_waiting);QVERIFY(w.m_priorityAfterPending);QCOMPARE(w.m_pending.bytes,original);QCOMPARE(w.m_writeOffset,qint64(offset));
            QCOMPARE(w.m_queue.size(),2);QCOMPARE(w.m_queue.at(1).bytes,otherParameter);
            QByteArray wire=original.left(offset);wire+=w.m_pending.bytes.mid(offset);w.m_writeOffset=original.size();w.finishSubmittedWrite();wire+=w.m_queue.head().bytes;
            QCOMPARE(wire,original+urgent);QVERIFY(!w.m_waiting);QVERIFY(!w.m_priorityAfterPending);QCOMPARE(w.m_queue.at(1).bytes,otherParameter);
        }
        QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));
    }
    MainWindow w;QString error;const auto pending=tt::buildMotionParameter(3,2,6,&error);
    w.m_pending={pending,QStringLiteral("尚未写入的CH2参数")};w.m_waiting=true;w.m_writeOffset=0;
    std::array<tt::AxisCommand,3> commands;commands[0].opcode=0x62;const auto urgent=tt::buildControl(commands,w.contract(),&error);
    QVERIFY(w.queueTx(urgent,QStringLiteral("CH0停车"),true));QCOMPARE(w.m_queue.size(),2);QCOMPARE(w.m_queue.head().bytes,urgent);QCOMPARE(w.m_queue.at(1).bytes,pending);
    QVERIFY(!w.m_waiting);QVERIFY(w.m_pending.bytes.isEmpty());QVERIFY(!w.m_serial.isOpen());QCOMPARE(w.m_txBytes,quint64(0));
}

void GuiTests::pidStorageCapabilityAndAxisIsolation(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();QVERIFY(!w.m_pidStoreSave->isEnabled());
    tt::ActualParameters a;a.axis=0;a.value[0]=.001;a.value[1]=.02;w.ingestParameters(a);a.axis=2;w.ingestParameters(a);
    tt::Telemetry t;t.hasStatus=true;t.status[0]=t.status[2]=9;w.ingest(t);
    w.m_pidStorePending=true;w.m_pidStoreAxis=0;w.m_pidStoreOperation=0;w.m_pidStoreToken=7;
    tt::PidStorageStatus d;d.token=8;d.axis=0;d.savedMask=1;d.pid[0]=.4;w.ingestPidStorage(d);QVERIFY(w.m_pidStorePending);QVERIFY(!w.m_pidStoreSave->isEnabled());
    d.token=7;d.axis=2;w.ingestPidStorage(d);QVERIFY(w.m_pidStorePending);
    d.axis=0;w.ingestPidStorage(d);QVERIFY(!w.m_pidStorePending);w.refreshPidStorage();QVERIFY(w.m_pidStoreSave->isEnabled());QVERIFY(w.m_pidStoreValues->text().contains("0.400000"));
    QCOMPARE(w.m_p->value(),.001);w.m_axis->setCurrentIndex(2);QVERIFY(!w.m_pidStoreSave->isEnabled());QVERIFY(w.m_pidStoreValues->text().isEmpty());
    w.m_axis->setCurrentIndex(0);a.enabled=1;w.ingestParameters(a);w.refreshPidStorage();QVERIFY(!w.m_pidStoreSave->isEnabled());
    w.m_log->clear();w.requestPidStorage(1);QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("两轴")));QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::pidStorageTimeoutAndSafety(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();w.m_pidStorePending=true;w.m_pidStoreOperation=1;w.m_pidStoreAxis=0;w.m_pidStoreToken=9;
    QMetaObject::invokeMethod(&w.m_pidStoreTimer,"timeout",Qt::DirectConnection);QVERIFY(w.m_pidStoreUncertain);QVERIFY(!w.m_pidStorePending);
    w.m_log->clear();w.sendBinaryAction(0x64,0,0,"enable");QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("暂不发送")));
    w.m_log->clear();w.sendBinaryAction(0x62,0,0,"stop");QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("预览TX")));
    tt::PidStorageStatus d;d.token=9;d.axis=0;d.operation=1;d.result=0;d.loadedMask=1;d.savedMask=1;d.generation=2;
    w.ingestPidStorage(d);QVERIFY(!w.m_pidStoreUncertain);QVERIFY(w.m_pidStoreStatus->text().contains(QStringLiteral("从Flash加载")));
    w.m_pidStorePending=true;w.m_pidStoreOperation=1;w.disconnectSerial();QVERIFY(w.m_pidStoreUncertain);QVERIFY(!w.m_pidStorePending);QVERIFY(!w.m_pidStoreTimer.isActive());
}


void GuiTests::displayOneSecondWindowAnd100HzCurves(){
    tt::DisplayAverage mean;
    for(int i=1;i<=100;++i)mean.append(i*10,359.99+i*.0001,i);
    QCOMPARE(mean.count(),100);QVERIFY(std::abs(mean.velocity()-50.5)<1e-9);
    mean.append(1010,.0001,101);QCOMPARE(mean.count(),100);QVERIFY(std::abs(mean.velocity()-51.5)<1e-9);
    QVERIFY(mean.position()>359.99||mean.position()<.01); // no false 180deg at wrap
    DebugDashboard d;tt::DisplayData fast;fast.status[0]=fast.status[2]=0x20;
    for(int i=0;i<100;++i){fast.tick=1000+i*10;fast.position[0]=20+i*.001;fast.velocity[0]=1;fast.position[2]=50;d.ingestDisplay(fast,1);}
    d.refresh(1,true);QCOMPARE(d.m_axes[0].plots.size(),100);
    QVERIFY(std::abs(d.m_axes[0].plots[1].time-d.m_axes[0].plots[0].time-.010)<1e-9);
    QCOMPARE(d.m_axes[0].rows.size(),0); // smoothed display cannot generate raw precision statistics
    QCOMPARE(d.findChild<QLabel *>("dashboardValue0")->text(),QString("20.049500"));
    QCOMPARE(d.findChild<QLabel *>("dashboardValue1")->text(),QString("1.000000"));
    d.setAxis(2);d.refresh(1,true);QCOMPARE(d.findChild<QLabel *>("dashboardValue0")->text(),QString("50.000000"));
}
void GuiTests::displayDoesNotSatisfyMotionFeedbackGate(){
    MainWindow w;tt::DisplayData d;d.position[0]=20;d.status[0]=0x20;
    w.ingestDisplay(d);QVERIFY(!w.m_haveFeedback);QCOMPARE(w.m_feedbackGeneration,quint64(0));
    QVERIFY(w.m_queue.isEmpty());QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::dashboardSingleTurnAnglesMatchNumeric_data(){
    QTest::addColumn<int>("axis");QTest::addColumn<int>("direction");
    for(int axis:{0,2})for(int direction:{-1,1})QTest::newRow(qPrintable(QString("axis%1-direction%2").arg(axis).arg(direction)))<<axis<<direction;
}
void GuiTests::dashboardSingleTurnAnglesMatchNumeric(){
    QFETCH(int,axis);QFETCH(int,direction);DebugDashboard dashboard;dashboard.setAxis(axis);
    auto single=[](double value){value=std::fmod(value,360.);return value<0?value+360.:value;};
    tt::Telemetry t;t.hasStatus=true;t.status[axis]=0x20;tt::DebugData d;d.axis=quint8(axis);d.enabled=1;d.target=200;
    bool wrapped=false;
    for(int i=0;i<=100;++i){const double unwrapped=direction>0?250.+i*3.1006376:250.-i*4.0993624;
        d.tick=quint32(i*50);d.rawPosition[axis]=quint32(std::llround(single(unwrapped)*33554432./360.))&0x1ffffff;
        d.referencePosition=single(unwrapped-.06376);dashboard.ingestTelemetry(t,i*.05);dashboard.ingestDebug(d,i*.05);dashboard.refresh(i*.05,true);
        const auto &p=dashboard.m_axes[axis].plots.last();const double measured=d.rawPosition[axis]*360./33554432.;
        QVERIFY(p.position[0]>=0&&p.position[0]<360);QCOMPARE(p.position[0],measured);
        QVERIFY(std::abs(dashboard.findChild<QLabel *>("dashboardValue0")->text().toDouble()-dashboard.m_axes[axis].numbers.position())<=.00000051);
        QCOMPARE(p.position[1],d.referencePosition);QCOMPARE(p.position[2],200.);
        QCOMPARE(p.error[0],tt::wrap180(d.referencePosition-measured));QCOMPARE(p.error[1],tt::wrap180(200-measured));
        wrapped=wrapped||p.breakPositionBefore[0];
    }
    QVERIFY(wrapped); // Reproduce both +360 and -360 accumulation cases.
    QVERIFY(std::abs(dashboard.m_axes[axis].plots.last().position[0]-200.06376)<.000006);
    d.tick+=50;d.target=360;d.referencePosition=360;dashboard.ingestDebug(d,5.05);
    QCOMPARE(dashboard.m_axes[axis].plots.last().position[1],0.);QCOMPARE(dashboard.m_axes[axis].plots.last().position[2],0.);
}
void GuiTests::positionPlotDoesNotConnectWrapBoundary(){
    QVector<PlotSample> samples(4);for(int i=0;i<4;++i){samples[i].time=i;samples[i].position[0]=i<2?359:1;}
    PlotWidget plot(PlotWidget::Position);plot.resize(800,300);plot.setSamples(&samples);plot.setWindow(3);plot.setAxisVisible(1,false);plot.setAxisVisible(2,false);
    auto crossings=[&]{QImage image(plot.size(),QImage::Format_RGB32);plot.render(&image);int count=0;
        // Midpoint of the 359 -> 1 diagonal, inside the plot away from labels.
        const int x=112+(800-133)/2,y=29+(300-29-26)/2;
        for(int dy=-5;dy<=5;++dy)for(int dx=-5;dx<=5;++dx){const QColor c(image.pixel(x+dx,y+dy));if(c.red()<130&&c.green()>180&&c.blue()>210)++count;}return count;};
    QVERIFY(crossings()>0);samples[2].breakPositionBefore[0]=true;QCOMPARE(crossings(),0);
}

void GuiTests::positionPlotFollowsAfterClickOrExpiredHistory(){
    QVector<PlotSample> samples(2);
    samples[1].time=1;
    samples[1].position[0]=1;
    PlotWidget plot(PlotWidget::Position);
    plot.resize(800,300);
    plot.setSamples(&samples);
    plot.setWindow(1);
    plot.setAxisVisible(1,false);
    plot.setAxisVisible(2,false);
    auto hasCurve=[&]{
        QImage image(plot.size(),QImage::Format_RGB32);
        plot.render(&image);
        int curvePixels=0;
        for(int y=30;y<274;++y)for(int x=113;x<778;++x)
            if(image.pixel(x,y)==qRgb(76,201,240))++curvePixels;
        return curvePixels>30;
    };
    QVERIFY(hasCurve());
    QTest::mouseClick(&plot,Qt::LeftButton,Qt::NoModifier,QPoint(400,150));
    for(auto &sample:samples)sample.time+=.5;
    QVERIFY(hasCurve());

    QTest::mousePress(&plot,Qt::LeftButton,Qt::NoModifier,QPoint(400,150));
    QMouseEvent drag(QEvent::MouseMove,QPointF(500,150),Qt::NoButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(&plot,&drag);
    QTest::mouseRelease(&plot,Qt::LeftButton,Qt::NoModifier,QPoint(500,150));
    for(auto &sample:samples)sample.time+=20;
    QVERIFY(hasCurve());
}

QTEST_MAIN(GuiTests)
#include "gui_tests.moc"
