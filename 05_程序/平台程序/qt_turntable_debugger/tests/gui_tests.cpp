#include "mainwindow.h"
#include "debugdashboard.h"
#include "telemetryrecorder.h"
#include <QTabWidget>
#include <QtTest>
#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QGroupBox>
#include <QLabel>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTabBar>
#include <QRegularExpression>
#include <QtEndian>
#include <cmath>

namespace {
QByteArray ch2DigitalIoReply(quint32 tick, bool locked){
    auto reply=QByteArray::fromHex("a5 a5 e3 01 10 00 3f 00 00 01 00 00 00 00 00 00");
    if(locked){reply[6]=char(0x1f);reply[7]=char(0x20);}
    qToLittleEndian<quint32>(tick,reinterpret_cast<uchar *>(reply.data()+10));
    reply[15]=char(tt::sum(reply,2,15));
    return reply;
}
}

class GuiTests:public QObject {
    Q_OBJECT
private slots:
    void displayOneSecondWindowAnd100HzCurves();
    void displayDoesNotSatisfyMotionFeedbackGate();
    void dashboardSingleTurnAnglesMatchNumeric_data();
    void dashboardSingleTurnAnglesMatchNumeric();
    void positionPlotConnectsWrapBoundary();
    void positionPlotFollowsAfterClickOrExpiredHistory();
    void pidStorageCapabilityAndAxisIsolation();
    void pidStorageTimeoutAndSafety();
    void rollHoldFlashSavesConfirmedAxisOnly();
    void mechanicalZeroUsesMatchingAxisAndBoardCoordinates();
    void angleLimitsShowBothAlarmsAndConfirmMatchingAxis();
    void protectionThresholdsConfirmSelectedAxisAndType();
    void flashSectionsUseCalibrationAxis();
    void directionReadbackRebasesOnlyMeasurementAxis();
    void dashboardSeparatesMotionAndTuning();
    void dashboardPlotsPairedInsAttitude();
    void dashboardInsNumbersRefreshEverySecond();
    void dashboardRejectsSingleCountMotionFlicker();
    void dashboardAttitudeShowsBothShaftReadouts();
    void dashboardEncoderSpeedUsesFreshBoardMean();
    void dashboardShowsDeviceOvershootPerAxis();
    void workspaceKeepsStopControlsAndOrganizesDiagnostics();
    void digitalIoDiagnosticsShowsReadOnlyGroupedSnapshot();
    void dashboardCascadeHoldIsNotMicrostep();
    void dashboardReadbackIsActualAndStaleAware();
    void dashboardVelocityStatisticsExcludeRamps();
    void dashboardStatisticsResetOnChanges();
    void dashboardPositionStatisticsRequireArrival();
    void dashboardPositionStatisticsKeepLongHoldExtrema();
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
    void rollHoldRequiresDirectionAndFreshFeedback();
    void rollHoldChecksCh2LockBeforeStarting();
    void rollHoldFollowsReportedCh0Axis();
    void rollHoldCanSelectEitherAxis();
    void rollHoldCanControlBothAxes();
    void rollHoldProbesGainWithLegacyFallback();
    void rollHoldHintKeepsStatusLayoutStable();
    void rollHoldWaitsForSettledFeedbackWithoutFlickering();
    void rollHoldSendsFullExtendedSettings();
    void rollHoldTuningReadsBoardAndKeepsPerAxisDraft_data();
    void rollHoldTuningReadsBoardAndKeepsPerAxisDraft();
    void rollHoldTuningReloadsAfterBoardRestart_data();
    void rollHoldTuningReloadsAfterBoardRestart();
    void rollHoldDynamicEngageAllowsSeaSwayAndEnforcesLimit();
    void rollHoldStopOnlyCancelsMatchingAxisWork();
    void rollHoldExitUsesSelectedStopAndConfirmsDriveFeedback();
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
    void dashboardDisplaysInsContinuityAndChecksumStats();
    void telemetryRecorderWritesTabSeparatedTxt();
    void telemetryRecorderSplitsFilesAtThreshold();
};
void GuiTests::angleLimitsShowBothAlarmsAndConfirmMatchingAxis(){
    MainWindow w;
    using Alarm=tt::AngleLimitAlarm;
    using Bound=tt::AngleLimitBound;
    QVERIFY(!w.m_applyAngleLimit->isEnabled());
    w.startDemo();
    w.m_demoTimer.stop();
    QCOMPARE(w.m_limitAxis->count(),2);
    QCOMPARE(w.m_limitBound->count(),2);
    QCOMPARE(w.m_limitValidity->count(),2);
    QVERIFY(!w.m_limitAngle->isEnabled());
    w.m_limitValidity->setCurrentIndex(w.m_limitValidity->findData(true));
    w.m_limitAngle->setValue(25.);
    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(2));
    QCOMPARE(w.m_selectedAxis,0);
    QVERIFY(!w.m_limitAngle->isEnabled());
    w.m_limitBound->setCurrentIndex(w.m_limitBound->findData(int(Bound::Lower)));
    w.m_limitValidity->setCurrentIndex(w.m_limitValidity->findData(true));
    QCOMPARE(w.m_limitAngle->maximum(),0.);
    w.m_limitAngle->setValue(-4.);
    QCOMPARE(w.m_txBytes,quint64(0));
    w.m_angleLimitRequestAxis=2;
    w.m_angleLimitRequestId=0x1234;
    w.m_angleLimitWriting=true;
    w.m_requestedLimitBound=Bound::Lower;
    w.m_requestedLimit={-3.,true};
    w.m_angleLimitTimer.start();

    tt::AngleLimitStatus data;
    data.axis=1;
    data.result=tt::AngleLimitResult::Success;
    data.flags=tt::AngleLimitLowerEnabled|tt::AngleLimitUpperEnabled;
    data.lower=-10.;data.upper=20.;data.alarm=Alarm::Upper;data.requestId=0x1234;
    w.ingestAngleLimit(data);
    QCOMPARE(w.m_angleLimitRequestAxis,2);
    QVERIFY(w.m_angleLimitAlarm->text().contains(QStringLiteral("CH0 上限报警")));
    data.axis=3;data.lower=-3.;data.upper=6.;data.alarm=Alarm::Lower;data.requestId=0;
    w.ingestAngleLimit(data);
    QCOMPARE(w.m_angleLimitRequestAxis,2);
    QCOMPARE(w.m_limitAngle->value(),-4.);
    QVERIFY(w.m_angleLimitAlarm->text().contains(QStringLiteral("CH2 下限报警")));
    QVERIFY(w.m_limitReadbacks[0]->text().contains(QStringLiteral("6.00000°")));

    data.requestId=0x1234;
    w.ingestAngleLimit(data);
    QCOMPARE(w.m_angleLimitRequestAxis,-1);
    QVERIFY(!w.m_angleLimitTimer.isActive());
    QVERIFY(w.m_angleLimitFeedback->text().contains(QStringLiteral("下限已为所设状态")));
    QCOMPARE(w.m_limitAngle->value(),-4.);

    w.m_angleLimitRequestAxis=2;
    w.m_angleLimitWriting=false;
    w.ingestAngleLimit(data);
    QCOMPARE(w.m_limitAngle->value(),-3.);
    QCOMPARE(w.m_limitValidity->currentData().toBool(),true);
    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(0));
    w.m_limitBound->setCurrentIndex(w.m_limitBound->findData(int(Bound::Upper)));
    QCOMPARE(w.m_limitAngle->value(),25.);

    data.alarm=Alarm::None;data.requestId=0;
    w.ingestAngleLimit(data);
    QVERIFY(!w.m_angleLimitAlarm->text().contains(QStringLiteral("CH2 下限报警")));
    QVERIFY(w.m_angleLimitAlarm->text().contains(QStringLiteral("CH0 上限报警")));

    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(2));
    w.m_angleLimitRequestAxis=2;
    w.m_angleLimitWriting=true;
    w.m_requestedLimitBound=Bound::Lower;
    w.m_requestedLimit={-3.,false};
    data.requestId=0x1234;
    w.ingestAngleLimit(data);
    QVERIFY(w.m_angleLimitFeedback->text().contains(QStringLiteral("回读与设定不一致")));
    w.m_angleLimitRequestAxis=2;
    data.flags=tt::AngleLimitUpperEnabled;data.lower=0.;
    w.ingestAngleLimit(data);
    QVERIFY(w.m_angleLimitFeedback->text().contains(QStringLiteral("下限已为所设状态")));
    QVERIFY(w.m_limitReadbacks[0]->text().contains(QStringLiteral("6.00000°")));
    QVERIFY(w.m_limitReadbacks[1]->text().contains(QStringLiteral("无效")));
}
void GuiTests::protectionThresholdsConfirmSelectedAxisAndType(){
    MainWindow w;
    using Type=tt::ProtectionType;
    using Result=tt::ProtectionResult;
    QVERIFY(!w.m_applyProtection->isEnabled());
    w.startDemo();w.m_demoTimer.stop();
    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(2));
    w.m_protectionType->setCurrentIndex(1);
    w.m_protectionValidity->setCurrentIndex(w.m_protectionValidity->findData(true));
    w.m_protectionValue->setValue(3.5);
    QCOMPARE(w.m_protectionValue->suffix(),QStringLiteral(" °/s"));
    QCOMPARE(w.m_selectedAxis,0);
    QCOMPARE(w.m_txBytes,quint64(0));

    w.m_protectionRequestAxis=2;w.m_requestedProtection=1;
    w.m_protectionRequestId=0x7a5;w.m_protectionWriting=true;
    w.m_requestedProtectionInput={3.5,true};w.m_protectionTimer.start();
    tt::ProtectionStatus status;
    status.axis=1;status.flags=tt::ProtectionPositionErrorEnabled;status.threshold[0]=.15;
    status.result=Result::Success;status.requestId=0x7a5;status.alarm=Type::PositionError;
    status.tripValue=.32;w.ingestProtection(status);
    QCOMPARE(w.m_protectionRequestAxis,2);
    QVERIFY(w.m_protectionAlarm->text().contains(QStringLiteral("CH0 位置误差")));

    status.axis=3;status.requestId=0;status.flags=tt::ProtectionSpeedEnabled|tt::ProtectionAccelerationEnabled;
    status.threshold={{0.,3.5,9.}};status.alarm=Type::Acceleration;status.tripValue=12.36;
    w.ingestProtection(status);
    QCOMPARE(w.m_protectionRequestAxis,2);
    QVERIFY(w.m_protectionAlarm->text().contains(QStringLiteral("CH2 加速度")));
    QVERIFY(w.m_protectionAlarm->text().contains(QStringLiteral("12.36")));
    QVERIFY(w.m_protectionReadbacks[2]->text().contains(QStringLiteral("9.00 °/s²")));

    status.requestId=0x7a5;w.ingestProtection(status);
    QCOMPARE(w.m_protectionRequestAxis,-1);
    QVERIFY(!w.m_protectionTimer.isActive());
    QVERIFY(w.m_protectionFeedback->text().contains(QStringLiteral("速度阈值已为所设状态")));
    w.m_protectionRequestAxis=2;
    status.threshold[1]=4.;w.ingestProtection(status);
    QVERIFY(w.m_protectionFeedback->text().contains(QStringLiteral("回读与设定不一致")));
    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(0));
    QVERIFY(w.m_protectionReadbacks[0]->text().contains(QStringLiteral("0.15 °")));
    QVERIFY(!w.m_protectionValue->isEnabled());
}
void GuiTests::flashSectionsUseCalibrationAxis(){
    MainWindow w;
    w.startDemo();w.m_demoTimer.stop();
    w.m_controlTabs->setCurrentIndex(w.m_angleLimitTabIndex);
    const std::array<const char *,3> names{{"saveAngleLimitsFlash","saveProtectionFlash","saveDirectionsFlash"}};
    const std::array<int,3> pages{{0,1,2}};
    tt::Telemetry t;t.hasStatus=true;t.status[0]=t.status[2]=9;w.ingest(t);
    for(int axis:{0,2}){
        tt::ActualParameters a;a.axis=quint8(axis);a.revision=0x12345678u+quint32(axis);
        w.ingestParameters(a);
        w.m_pidStores[axis].data.format=2;
        w.m_pidStores[axis].data.savedSections=0x10;
        w.m_pidStores[axis].data.loadedSections=0x08;
        w.m_pidStores[axis].received=w.m_clock.nsecsElapsed()/1e9;
    }
    const auto preview=[&]{
        const auto line=w.m_log->toPlainText().section(QStringLiteral("] "),-1);
        return QByteArray::fromHex(line.toLatin1());
    };
    for(int axis:{2,0}){
        w.m_axis->setCurrentIndex(2-axis);
        w.m_p->setValue(42.); // Distinct from the actual PID on either axis.
        w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(axis));
        w.refreshPidStorage();
        QVERIFY(w.m_calibrationFlashStatus->text().contains(QStringLiteral("已保存 DA 与测角方向")));
        QVERIFY(w.m_calibrationFlashStatus->text().contains(QStringLiteral("本次加载 防护阈值")));
        w.m_log->clear();w.m_calibrationFlashQuery->click();
        const auto query=preview();
        QCOMPARE(query.size(),20);
        QCOMPARE(quint8(query[6]),quint8(axis+1));
        QCOMPARE(quint8(query[7]),quint8(0));
        for(unsigned i=0;i<names.size();++i){
            auto *page=w.m_calibrationViews->widget(pages[i]);
            w.m_calibrationViews->setCurrentWidget(page);
            auto *save=page->findChild<QPushButton *>(names[i]);
            QVERIFY(save&&save->isEnabled());
            w.m_log->clear();save->click();

            const auto frame=preview();
            QCOMPARE(frame.size(),20);
            QCOMPARE(quint8(frame[2]),quint8(0xd6));
            QCOMPARE(quint8(frame[6]),quint8(axis+1));
            QCOMPARE(quint8(frame[7]),quint8(i+3));
            QCOMPARE(qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(frame.constData()+12)),0x12345678u+quint32(axis));
            QCOMPARE(w.m_selectedAxis,2-axis);
            QCOMPARE(w.m_controlTabs->currentIndex(),w.m_angleLimitTabIndex);
            QCOMPARE(w.m_calibrationViews->currentWidget(),page);
        }
    }
    QCOMPARE(w.m_txBytes,quint64(0)); // Offline preview.
}
void GuiTests::directionReadbackRebasesOnlyMeasurementAxis(){
    MainWindow w;
    using Sign=tt::Direction;using Kind=tt::DirectionKind;using Result=tt::DirectionResult;
    w.startDemo();w.m_demoTimer.stop();
    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(2));
    w.m_directionType->setCurrentIndex(1);
    QCOMPARE(w.m_selectedAxis,0);
    QCOMPARE(w.m_directionPolarity->currentIndex(),-1);
    tt::Telemetry input;
    input.hasStatus=true;input.position={{15.,30.,70.}};
    w.ingest(input);
    w.m_pos->setValue(35.);
    w.ingestDirection({3,Result::Success,Kind::Query,Sign::Positive,Sign::Negative,false,0x11});
    QVERIFY(w.m_directionReadbacks[0]->text().contains(QStringLiteral("正向")));
    QVERIFY(w.m_directionReadbacks[1]->text().contains(QStringLiteral("反向")));
    QCOMPARE(w.m_samples.last().position[2],70.);

    w.m_directionRequestAxis=2;w.m_directionRequestId=0x12;
    w.m_requestedDirection=Sign::Positive;w.m_directionKind=Kind::Measurement;w.m_directionTimer.start();
    w.ingestDirection({1,Result::Success,Kind::Query,Sign::Positive,Sign::Positive,false,0x12});
    w.ingestDirection({3,Result::Success,Kind::Measurement,Sign::Positive,Sign::Positive,true,0});
    QCOMPARE(w.m_directionRequestAxis,2);
    QVERIFY(w.m_directionPairStatus->text().contains(QStringLiteral("禁止重新使能")));
    QVERIFY(std::isnan(w.m_samples.last().position[2]));
    QCOMPARE(w.m_samples.last().position[0],15.);
    QCOMPARE(w.m_pos->value(),35.);
    input.position[2]=290.;w.ingest(input);
    QCOMPARE(w.m_axes[2].position,290.);
    w.ingestDirection({3,Result::Success,Kind::Query,Sign::Positive,Sign::Positive,true,0x12});
    QCOMPARE(w.m_directionRequestAxis,-1);
    QVERIFY(!w.m_directionTimer.isActive());
    QVERIFY(w.m_directionFeedback->text().contains(QStringLiteral("所选方向已生效")));
    QVERIFY(w.m_directionFeedback->text().contains(QStringLiteral("RAM")));
    w.ingestDirection({3,Result::Success,Kind::DaOutput,Sign::Negative,Sign::Positive,false,0});
    QVERIFY(w.m_directionPairStatus->text().contains(QStringLiteral("方向配对正常")));
    QCOMPARE(w.m_samples.last().position[2],290.);
    QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::mechanicalZeroUsesMatchingAxisAndBoardCoordinates(){
    MainWindow w;
    w.m_limitAxis->setCurrentIndex(w.m_limitAxis->findData(2));
    QVERIFY(!w.m_setMechanicalZero->isEnabled());
    w.startDemo();
    w.m_demoTimer.stop();
    QVERIFY(!w.m_setMechanicalZero->isEnabled());

    tt::Telemetry telemetry;
    telemetry.hasStatus=true;
    telemetry.position={{110.,40.,80.}};
    telemetry.status[0]=0x20;
    w.ingest(telemetry);
    w.m_pos->setValue(50.);
    w.m_axis->setCurrentIndex(2);
    w.m_pos->setValue(90.);
    w.m_rawOpcode[2]->setCurrentIndex(w.m_rawOpcode[2]->findData(0x61));
    w.m_rawP1[2]->setValue(75.);
    w.m_mechanicalZeroAxis=2;
    w.m_mechanicalZeroRequestId=0x320f;
    w.ingestMechanicalZero({3,tt::MechanicalZeroResult::NotStopped,0x320f});
    QCOMPARE(w.m_mechanicalZeroAxis,-1);
    QCOMPARE(w.m_pos->value(),90.);
    QCOMPARE(w.m_rawP1[2]->value(),75.);
    QCOMPARE(w.m_samples.last().position[2],80.);

    w.m_mechanicalZeroAxis=2;
    w.m_mechanicalZeroRequestId=0x3210;
    w.m_mechanicalZeroTimer.start();
    w.m_axis->setCurrentIndex(0);

    w.ingestMechanicalZero({1,tt::MechanicalZeroResult::Success,0x3210});
    w.ingestMechanicalZero({3,tt::MechanicalZeroResult::Success,0x3211});
    QCOMPARE(w.m_mechanicalZeroAxis,2);
    QCOMPARE(w.m_axes[2].position,90.);

    w.m_axis->setCurrentIndex(2);
    w.m_log->clear();
    w.sendBinaryAction(0x64,0,0,QStringLiteral("使能"));
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("等待机械零位确认")));
    w.m_log->clear();
    w.sendBinaryAction(0x65,0,0,QStringLiteral("开环"));
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("预览TX")));
    w.m_axis->setCurrentIndex(0);

    w.ingestMechanicalZero({3,tt::MechanicalZeroResult::Success,0x3210});
    QCOMPARE(w.m_mechanicalZeroAxis,-1);
    QVERIFY(!w.m_mechanicalZeroTimer.isActive());
    QCOMPARE(w.m_pos->value(),50.);
    QCOMPARE(w.m_samples.last().position[0],110.);
    QVERIFY(std::isnan(w.m_samples.last().position[2]));
    QVERIFY(std::isnan(w.m_displayNumbers[2].position()));
    w.m_axis->setCurrentIndex(2);
    QCOMPARE(w.m_pos->value(),0.);
    QCOMPARE(w.m_rawP1[2]->value(),0.);
    QVERIFY(w.m_mechanicalZeroStatus->text().contains(QStringLiteral("主板已将当前位置设为机械零位")));
    QVERIFY(w.m_mechanicalZeroStatus->text().contains(QStringLiteral("RAM")));

    telemetry.position[2]=0.;
    telemetry.status[2]=0x20;
    w.ingest(telemetry);
    QCOMPARE(w.m_displayNumbers[2].position(),0.);
    w.m_pos->setValue(10.);
    w.m_log->clear();
    w.sendNumber("PSEL",w.m_pos);
    const auto frame=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());
    QCOMPARE(frame.mid(20,5),QByteArray::fromHex("6140420f00"));
}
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
    auto *motionTabs=w.findChild<QTabWidget *>("motionTaskTabs");
    QCOMPARE(motionTabs->count(),3);
    QVERIFY(!motionTabs->widget(0)->isAncestorOf(w.m_p));QVERIFY(!motionTabs->widget(1)->isAncestorOf(w.m_p));
    QVERIFY(standard->isAncestorOf(w.m_p));QVERIFY(tuning->isAncestorOf(w.m_p));QVERIFY(standard->isAncestorOf(w.m_pos));
    w.startDemo();w.m_demoTimer.stop();tt::ActualParameters actual;actual.axis=0;actual.value[0]=.4;actual.value[1]=.44;
    w.ingestParameters(actual);QCOMPARE(w.m_p->value(),.001);w.m_log->clear();
    w.findChild<QPushButton *>("copyActualPid")->click();QCOMPARE(w.m_p->value(),.4);QCOMPARE(w.m_i->value(),.44);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QCOMPARE(w.m_txBytes,quint64(0));
    w.m_p->setValue(.2);w.m_axes[0].lastActual-=2.1;w.findChild<QPushButton *>("copyActualPid")->click();QCOMPARE(w.m_p->value(),.2);
    w.m_pidLoop->setCurrentIndex(1);QVERIFY(!w.m_i->isEnabled());w.m_pidLoop->setCurrentIndex(0);QVERIFY(w.m_i->isEnabled());
    w.findChild<QTabWidget *>("motionTaskTabs")->setCurrentIndex(1);w.m_axisTabs->setCurrentIndex(1);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));QVERIFY(!w.m_serial.isOpen());
}
void GuiTests::dashboardShowsDeviceOvershootPerAxis(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();
    auto *dashboard=w.m_dashboard;
    auto *value=dashboard->findChild<QLabel *>("dashboardOvershootValue");
    auto *info=dashboard->findChild<QLabel *>("dashboardOvershootInfo");
    auto *card=dashboard->findChild<QWidget *>("dashboardOvershootCard");
    QCOMPARE(value->text(),QStringLiteral("—"));
    using State=tt::OvershootState;
    auto report=[&](int wireAxis,State state,quint32 move,quint32 peak){
        auto frame=QByteArray::fromHex("a5a5df011800")+QByteArray(18,0);
        frame[6]=char(wireAxis);frame[7]=char(state);
        auto *bytes=reinterpret_cast<uchar *>(frame.data());
        qToLittleEndian<quint32>(move,bytes+8);
        qToLittleEndian<quint32>(10000000u,bytes+12);
        qToLittleEndian<quint32>(peak,bytes+16);
        frame[23]=char(tt::sum(frame,2,23));w.receive(frame);w.updateUi();
    };
    report(1,State::Complete,7,8000);
    report(3,State::Tracking,12,2500);
    QCOMPARE(value->text(),QStringLiteral("2.880"));
    QCOMPARE(info->text(),QStringLiteral("已锁定"));
    QVERIFY(card->toolTip().contains(QStringLiteral("100.00000°")));
    QVERIFY(!w.m_haveFeedback);
    QCOMPARE(w.m_feedbackGeneration,quint64(0));
    w.m_axisTabs->setCurrentIndex(1);
    QCOMPARE(value->text(),QStringLiteral("0.900"));
    QCOMPARE(info->text(),QStringLiteral("统计中"));
    report(3,State::FeedbackGap,12,3000);
    QCOMPARE(value->text(),QStringLiteral("1.080"));
    QCOMPARE(info->text(),QStringLiteral("反馈中断"));
    dashboard->refresh(dashboard->m_axes[2].lastOvershoot+3.,true);
    QVERIFY(info->text().contains(QStringLiteral("历史")));
    report(3,State::None,13,0);
    QCOMPARE(value->text(),QStringLiteral("—"));
    w.m_axisTabs->setCurrentIndex(0);
    QCOMPARE(value->text(),QStringLiteral("2.880"));
    dashboard->setTask(1);QVERIFY(card->isHidden());
    dashboard->setTask(0);QVERIFY(!card->isHidden());
}
void GuiTests::workspaceKeepsStopControlsAndOrganizesDiagnostics(){
    MainWindow w;
    w.resize(1366,768);
    w.show();
    auto *controls=w.findChild<QTabWidget *>("controlTabs");
    auto *views=w.findChild<QTabWidget *>("dataViews");
    auto *stop=w.findChild<QPushButton *>("stopCommand");
    auto *current=w.findChild<QPushButton *>("stopCurrentAxisCommand");
    auto *calibration=w.findChild<QWidget *>("angleLimitPage");
    auto *tuning=w.findChild<QWidget *>("tuningPage");
    auto *capture=w.findChild<QWidget *>("rateTestPage");
    auto *steady=w.m_rollHoldControlPage;
    auto *steadySettings=w.findChild<QTabWidget *>("rollHoldSettingsTabs");
    QCOMPARE(controls->count(),4);
    QVERIFY(!w.findChild<QTabWidget *>("advancedControlTabs"));
    QVERIFY(controls->widget(0)->isAncestorOf(tuning));
    QVERIFY(!steady->isAncestorOf(tuning));
    QVERIFY(w.findChild<QWidget *>("standardControlPage")->isAncestorOf(w.m_setMechanicalZero));
    QVERIFY(calibration->isAncestorOf(w.m_limitAxis));
    QVERIFY(tuning->isAncestorOf(w.m_rateShape));
    QVERIFY(capture->isAncestorOf(w.m_captureMode));
    QVERIFY(steady->isAncestorOf(w.m_startRollHold));
    QVERIFY(!controls->widget(0)->isAncestorOf(w.m_startRollHold));
    QVERIFY(!steadySettings->isAncestorOf(w.m_startRollHold));
    QVERIFY(steadySettings->widget(0)->isAncestorOf(w.m_applyRollHoldTuning));
    QVERIFY(steadySettings->widget(1)->isAncestorOf(w.m_applyStabVelPid));
    QVERIFY(steadySettings->widget(2)->isAncestorOf(w.m_saveRollHoldFlash));
    QVERIFY(!controls->isAncestorOf(stop));
    for(int page=0;page<controls->count();++page){
        controls->setCurrentIndex(page);
        QVERIFY(stop->isVisibleTo(&w));
        QVERIFY(current->isVisibleTo(&w));
    }
    w.m_axisTabs->setCurrentIndex(1);
    QVERIFY(current->text().contains(QStringLiteral("CH2")));
    QCOMPARE(w.m_limitAxis->currentData().toInt(),0);
    QCOMPARE(w.m_txBytes,quint64(0));
    auto *diagnosticChoice=w.findChild<QComboBox *>("diagnosticViewChoice");
    views->setCurrentIndex(1);
    diagnosticChoice->setCurrentIndex(1);
    QVERIFY(w.m_feedback->isVisibleTo(&w));
    diagnosticChoice->setCurrentIndex(0);
    QVERIFY(w.m_planningGroup->isVisibleTo(&w));

    views->setCurrentIndex(0);
    auto *parameters=w.findChild<QWidget *>("dashboardParameterBody");
    auto *da=w.findChild<QWidget *>("dashboardDaPlot");
    QVERIFY(parameters->isHidden());
    QVERIFY(da->isHidden());
    w.findChild<QAbstractButton *>("dashboardParameterDisclosure")->click();
    QVERIFY(!parameters->isHidden());
    w.findChild<QCheckBox *>("dashboardShowDa")->setChecked(true);
    QVERIFY(!da->isHidden());
    QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::digitalIoDiagnosticsShowsReadOnlyGroupedSnapshot(){
    MainWindow w;
    w.show();
    auto *views=w.findChild<QTabWidget *>("dataViews");
    views->setCurrentWidget(w.findChild<QWidget *>("diagnosticsView"));
    w.findChild<QComboBox *>("diagnosticViewChoice")->setCurrentIndex(2);
    QVERIFY(w.m_digitalIoView->isVisibleTo(&w));
    QVERIFY(!w.m_readDigitalIo->isEnabled());
    QVERIFY(!w.m_autoDigitalIo->isChecked());

    w.startDemo();
    w.m_demoTimer.stop();
    w.refreshDigitalIo(w.m_clock.nsecsElapsed()/1e9);
    QVERIFY(w.m_readDigitalIo->isEnabled());
    w.m_readDigitalIo->click();
    const QString query=QString::fromLatin1(tt::buildDigitalStatusQuery().toHex(' ').toUpper());
    QVERIFY(w.m_log->toPlainText().contains(query));
    QCOMPARE(w.m_txBytes,quint64(0));

    QByteArray reply=QByteArray::fromHex("a5 a5 e3 01 10 00 29 16 0c 01 78 56 34 12 00");
    quint8 checksum=0;
    for(int i=2;i<reply.size();++i)checksum=quint8(checksum+quint8(reply.at(i)));
    reply.append(char(checksum));
    w.receive(reply.left(8));
    w.receive(reply.mid(8));
    QCOMPARE(w.m_digitalIoTable->item(0,0)->text(),QStringLiteral("内框 CH0"));
    QCOMPARE(w.m_digitalIoTable->item(1,0)->text(),QStringLiteral("中框 CH1"));
    QCOMPARE(w.m_digitalIoTable->item(2,0)->text(),QStringLiteral("外框 CH2"));
    QCOMPARE(w.m_digitalIoTable->item(0,1)->text(),QStringLiteral("DIN0 限位 = 1\nDIN1 锁紧 = 0"));
    QCOMPARE(w.m_digitalIoTable->item(0,2)->text(),QStringLiteral("DIN0 限位 = 0\nDIN1 锁紧 = 1"));
    QCOMPARE(w.m_digitalIoTable->item(1,1)->text(),QStringLiteral("DIN2 限位 = 0\nDIN3 锁紧 = 1"));
    QCOMPARE(w.m_digitalIoTable->item(1,2)->text(),QStringLiteral("DIN2 限位 = 1\nDIN3 锁紧 = 0"));
    QCOMPARE(w.m_digitalIoTable->item(2,1)->text(),QStringLiteral("DIN4 限位 = 0\nDIN5 锁紧 = 1"));
    QCOMPARE(w.m_digitalIoTable->item(2,2)->text(),QStringLiteral("DIN4 限位 = 1\nDIN5 锁紧 = 0"));
    QCOMPARE(w.m_digitalIoTable->item(1,3)->text(),QStringLiteral("DOUT2=1  DOUT3=1"));
    QCOMPARE(w.m_digitalIoTable->item(2,3)->text(),QStringLiteral("DOUT4=0  DOUT5=0"));
    QVERIFY(w.m_digitalIoStatus->text().contains(QString::number(quint32(0x12345678u))));

    w.refreshDigitalIo(w.m_lastDigitalIo+1.3);
    QCOMPARE(w.m_digitalIoTable->item(0,1)->text(),QStringLiteral("DIN0 限位 = —\nDIN1 锁紧 = —"));
    QVERIFY(w.m_digitalIoStatus->text().contains(QStringLiteral("超时")));

    w.m_exporting=true;
    w.refreshDigitalIo(w.m_clock.nsecsElapsed()/1e9);
    QVERIFY(!w.m_readDigitalIo->isEnabled());
    w.m_log->clear();
    w.requestDigitalIoStatus(true);
    QVERIFY(!w.m_log->toPlainText().contains(query));
    w.m_exporting=false;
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
void GuiTests::dashboardPlotsPairedInsAttitude(){
    DebugDashboard dashboard;
    QCOMPARE(dashboard.m_task->currentIndex(),int(DebugDashboard::InsAttitudeTask));
    QVERIFY(!dashboard.m_primary->isHidden());
    QVERIFY(!dashboard.m_error->isHidden());
    QVERIFY(dashboard.m_motionCards->isHidden());
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("等待")));

    tt::InsAttitudeStatus data;
    data.valid=true;data.tick=1000;data.sequence=40;data.rollDeg=-.125;data.pitchDeg=.25;
    dashboard.ingestInsAttitude(data,1.00);
    data.tick=1040;data.sequence=80;data.rollDeg=-.1;data.pitchDeg=.20;
    dashboard.ingestInsAttitude(data,1.08);
    dashboard.ingestInsAttitude(data,1.09); // A repeated device tick is not another sample.
    QCOMPARE(dashboard.m_insPlots.size(),2);
    QCOMPARE(dashboard.m_insPlots[1].time,.04);
    QCOMPARE(dashboard.m_insPlots[1].position[0],-.1);
    QCOMPARE(dashboard.m_insPlots[1].position[1],.2);
    QVERIFY(std::isnan(dashboard.m_insPlots[1].position[2]));
    dashboard.refresh(1.10,true);
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("横滚 -0.100000°")));
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("俯仰 0.200000°")));
    const auto traceColors=[](PlotWidget *plot){
        plot->resize(640,180);
        QImage image(plot->size(),QImage::Format_RGB32);
        plot->render(&image);
        std::array<bool,2> found{};
        for(int y=29;y<image.height()-26;++y)for(int x=112;x<image.width()-21;++x){
            const QRgb pixel=image.pixel(x,y);
            found[0]=found[0]||pixel==qRgb(76,201,240);
            found[1]=found[1]||pixel==qRgb(255,190,102);
        }
        return found;
    };
    const auto rollColors=traceColors(dashboard.m_primary);
    const auto pitchColors=traceColors(dashboard.m_error);
    QVERIFY(rollColors[0]&&!rollColors[1]);
    QVERIFY(!pitchColors[0]&&pitchColors[1]);

    data.valid=false;
    dashboard.ingestInsAttitude(data,1.12);
    dashboard.refresh(1.12,true);
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("暂不可用")));
    data.valid=true;data.tick=1120;data.sequence=160;data.rollDeg=.04;data.pitchDeg=-.03;
    dashboard.ingestInsAttitude(data,1.16);
    QCOMPARE(dashboard.m_insPlots.size(),4);
    QVERIFY(std::isnan(dashboard.m_insPlots[2].position[0]));
    QVERIFY(std::isnan(dashboard.m_insPlots[2].position[1]));
    dashboard.setAxis(2);
    dashboard.refresh(1.70,true);
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("已超时")));
    QCOMPARE(dashboard.m_insPlots.size(),4);

    tt::Telemetry telemetry;telemetry.hasStatus=true;telemetry.status[2]=0x20;
    dashboard.ingestTelemetry(telemetry,1.75);
    QCOMPARE(dashboard.m_task->currentIndex(),int(DebugDashboard::PositionTask));
    QVERIFY(!dashboard.m_error->isHidden());
    telemetry.status[2]=0x2a;
    dashboard.ingestTelemetry(telemetry,1.77);
    QCOMPARE(dashboard.m_task->currentIndex(),int(DebugDashboard::InsAttitudeTask));
    dashboard.clearSelected();
    QVERIFY(dashboard.m_insPlots.isEmpty());
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("等待")));

    MainWindow window;
    window.startDemo();window.m_demoTimer.stop();
    window.receive(QByteArray::fromHex("a5a5e401160078563412000020c00000803eff0401b1"));
    window.updateUi();
    QCOMPARE(window.m_dashboard->m_insPlots.size(),1);
    QCOMPARE(window.m_dashboard->m_insPlots.first().position[0],-2.5);
    QCOMPARE(window.m_dashboard->m_insPlots.first().position[1],.25);
    QVERIFY(!window.m_haveFeedback); // Display packets do not authorize motion.
}
void GuiTests::dashboardInsNumbersRefreshEverySecond(){
    DebugDashboard dashboard;
    tt::InsAttitudeStatus ins;
    ins.valid=true;
    ins.tick=1000;
    ins.rollDeg=.01;
    ins.pitchDeg=.02;
    dashboard.ingestInsAttitude(ins,1.0);
    dashboard.refresh(1.0,true);
    const QString first=dashboard.m_insValues->text();
    QVERIFY(first.contains(QStringLiteral("横滚 0.010000°")));
    for(int tick=1;tick<=10;++tick){
        ins.tick+=100;
        ins.rollDeg=.01+tick*.001;
        const double now=1.0+tick*.1;
        dashboard.ingestInsAttitude(ins,now);
        dashboard.refresh(now,true);
        if(tick<10)QCOMPARE(dashboard.m_insValues->text(),first);
    }
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("横滚 0.020000°")));
    QCOMPARE(dashboard.m_insPlots.size(),11);

    ins.valid=false;
    dashboard.ingestInsAttitude(ins,2.01);
    dashboard.refresh(2.01,true);
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("暂不可用")));
    ins.valid=true;ins.tick+=20;ins.rollDeg=.03;
    dashboard.ingestInsAttitude(ins,2.02);
    dashboard.refresh(2.02,true);
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("横滚 0.030000°")));
    dashboard.refresh(2.60,true);
    QVERIFY(dashboard.m_insValues->text().contains(QStringLiteral("已超时")));
}

void GuiTests::dashboardRejectsSingleCountMotionFlicker(){
    DebugDashboard dashboard;
    tt::Telemetry telemetry;
    telemetry.hasStatus=true;
    constexpr double count=360.0/(1u<<18);
    for(int n=0;n<24;++n){
        telemetry.status[0]=quint8(0x2a|(n%2?0x10:0));
        telemetry.status[2]=quint8(0x09|(n%2?0x10:0));
        telemetry.position[0]=n%2?0.0:360.0-count;
        telemetry.position[2]=90.0+(n%2?count:0.0);
        dashboard.ingestTelemetry(telemetry,n*.01);
    }
    QCOMPARE(dashboard.m_axes[0].status,quint8(0x3a));
    QCOMPARE(dashboard.m_axes[2].status,quint8(0x19));
    QCOMPARE(dashboard.displayStatus(0),quint8(0x2a));
    QCOMPARE(dashboard.displayStatus(2),quint8(0x09));
    dashboard.refresh(.23,true);
    QVERIFY(dashboard.m_liveStatus->text().contains(QStringLiteral("停止")));

    // Actual rotation can be recognized even between individual moving bits.
    telemetry.status[0]=0x2a;
    telemetry.status[2]=0x09;
    for(int n=1;n<=12;++n){
        telemetry.position[0]=n*.003;
        dashboard.ingestTelemetry(telemetry,.23+n*.01);
    }
    QCOMPARE(dashboard.displayStatus(0),quint8(0x3a));
    QCOMPARE(dashboard.displayStatus(2),quint8(0x09));
    dashboard.refresh(.35,true);
    QVERIFY(dashboard.m_liveStatus->text().contains(QStringLiteral("运动")));
    for(int n=1;n<=16;++n)dashboard.ingestTelemetry(telemetry,.35+n*.01);
    QCOMPARE(dashboard.displayStatus(0),quint8(0x2a));

    telemetry.status[0]=0xaa;
    dashboard.ingestTelemetry(telemetry,.52);
    QCOMPARE(dashboard.displayStatus(0),quint8(0xaa));
    telemetry.status[0]=0x30;
    dashboard.ingestTelemetry(telemetry,.53);
    QCOMPARE(dashboard.displayStatus(0),quint8(0x30));
}

void GuiTests::dashboardAttitudeShowsBothShaftReadouts(){
    DebugDashboard dashboard;
    dashboard.resize(780,620);
    dashboard.show();
    QCoreApplication::processEvents();
    auto *inertialColumn=dashboard.findChild<QWidget *>("dashboardInsReadout");
    auto *encoderColumn=dashboard.m_platformAxisReadouts;
    QVERIFY(inertialColumn);
    QVERIFY(inertialColumn->isAncestorOf(dashboard.m_insValues));
    QVERIFY(encoderColumn->isAncestorOf(dashboard.m_platformAxisValues[0][0]));
    QVERIFY(inertialColumn->isVisibleTo(&dashboard));
    QVERIFY(encoderColumn->isVisibleTo(&dashboard));
    QCOMPARE(inertialColumn->y(),encoderColumn->y());
    QVERIFY(inertialColumn->geometry().right()<encoderColumn->x());
    auto &values=dashboard.m_platformAxisValues;
    const QString empty=QStringLiteral("—");
    QCOMPARE(values[0][0]->text(),empty);
    QCOMPARE(values[1][1]->text(),empty);

    tt::DisplayData data;
    data.tick=1000;data.position[0]=359.;data.position[2]=210.;
    data.velocity[0]=-1.;data.velocity[2]=2.;
    dashboard.ingestDisplay(data,0.0);
    data.tick=1200;data.position[0]=1.;data.position[2]=214.;
    data.velocity[0]=-3.;data.velocity[2]=4.;
    dashboard.ingestDisplay(data,.2);
    tt::Telemetry base;
    base.hasStatus=true;base.status.fill(0x2a);base.hasVelocity.fill(true);
    base.velocity[0]=-.00137;base.velocity[2]=.00275;
    dashboard.ingestTelemetry(base,.25);
    dashboard.refresh(.3,true);
    QCOMPARE(values[0][0]->text(),QStringLiteral("0.000000"));
    QCOMPARE(values[0][1]->text(),QStringLiteral("-0.001370"));
    QCOMPARE(values[1][0]->text(),QStringLiteral("212.000000"));
    QCOMPARE(values[1][1]->text(),QStringLiteral("0.002750"));
    dashboard.setAxis(2);
    dashboard.refresh(.4,true);
    QCOMPARE(values[0][1]->text(),QStringLiteral("-0.001370"));
    QCOMPARE(values[1][1]->text(),QStringLiteral("0.002750"));

    tt::DebugData debug;
    debug.axis=0;debug.tick=2400;debug.rawPosition[0]=1u<<23;debug.velocity[0]=.75;
    dashboard.ingestDebug(debug,1.4);
    dashboard.refresh(1.45,true);
    QCOMPARE(values[0][0]->text(),QStringLiteral("90.000000"));
    QCOMPARE(values[0][1]->text(),empty);
    QCOMPARE(values[1][0]->text(),empty);
    QCOMPARE(values[1][1]->text(),empty);
    dashboard.refresh(1.45,false);
    QCOMPARE(values[0][0]->text(),empty);

    dashboard.setTask(DebugDashboard::PositionTask);
    QVERIFY(!encoderColumn->isVisibleTo(&dashboard));
    QVERIFY(!inertialColumn->isVisibleTo(&dashboard));
    QVERIFY(!dashboard.m_motionCards->isHidden());
}
void GuiTests::dashboardEncoderSpeedUsesFreshBoardMean(){
    DebugDashboard dashboard;
    dashboard.setAxis(2);
    const auto *ch0=dashboard.m_platformAxisValues[0][1];
    const auto *ch2=dashboard.m_platformAxisValues[1][1];
    const QString empty=QStringLiteral("—");
    tt::DebugData debug;debug.axis=2;debug.velocity[2]=-.6866455;
    debug.tick=100;
    dashboard.ingestDebug(debug,.1);
    dashboard.refresh(.1,true);
    QCOMPARE(ch2->text(),empty);
    tt::Telemetry base;
    base.hasStatus=true;base.status.fill(0x2a);base.hasVelocity.fill(true);
    base.velocity[0]=.00137;base.velocity[2]=0;
    dashboard.ingestTelemetry(base,.11);
    debug.tick=200;dashboard.ingestDebug(debug,.2);
    dashboard.refresh(.2,true);
    QCOMPARE(ch0->text(),QStringLiteral("0.001370"));
    QCOMPARE(ch2->text(),QStringLiteral("0.000000"));
    QCOMPARE(dashboard.m_values[1]->text(),ch2->text());
    QCOMPARE(dashboard.m_axes[2].plots.last().velocity[1],debug.velocity[2]);

    // D7 updates the axis status and plots, without renewing a missing base frame.
    tt::DisplayData fast;fast.tick=700;fast.status.fill(0x2a);fast.velocity[2]=.152223;
    dashboard.ingestDisplay(fast,.7);
    dashboard.refresh(.7,true);
    QCOMPARE(ch2->text(),empty);
    QCOMPARE(dashboard.m_values[1]->text(),empty);
    base.velocity[2]=-.00137;
    dashboard.ingestTelemetry(base,.71);
    dashboard.refresh(.72,true);
    QCOMPARE(ch2->text(),QStringLiteral("-0.001370"));
    dashboard.clearAxis(2); // Acknowledged mechanical zero change.
    dashboard.refresh(.73,true);
    QCOMPARE(ch2->text(),empty);
    QCOMPARE(ch0->text(),QStringLiteral("0.001370"));
    base.hasVelocity[0]=false;
    base.velocity[2]=NAN;
    dashboard.ingestTelemetry(base,.74);dashboard.refresh(.75,true);
    QCOMPARE(ch0->text(),empty);
    QCOMPARE(ch2->text(),empty);
    base.velocity[2]=.01;
    dashboard.ingestTelemetry(base,.76);dashboard.refresh(.77,false);
    QCOMPARE(ch2->text(),empty);
    dashboard.reset();dashboard.refresh(.78,true);
    QCOMPARE(ch2->text(),empty);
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
    DebugDashboard dashboard;
    tt::Telemetry status;status.hasStatus=true;status.status[0]=0x20;
    tt::DebugData d;d.axis=0;d.enabled=1;d.target=d.referencePosition=10;
    const auto sample=[&](quint32 tick,bool arrived,double error,quint16 encoderStatus=0x0b){
        d.tick=tick;d.sampleSequence=quint16(tick);d.inPosition=arrived;
        d.encoderStatus=encoderStatus;
        d.rawPosition[0]=quint32(std::llround((d.target-error)*33554432./360.));
        dashboard.ingestTelemetry(status,tick*.001);
        dashboard.ingestDebug(d,tick*.001);
    };
    auto *stats=dashboard.findChild<QTableWidget *>("dashboardStatistics");
    auto *note=dashboard.findChild<QLabel *>("dashboardStatisticsNote");
    sample(100,false,.005);
    dashboard.refresh(.1,true);
    QCOMPARE(stats->item(0,0)->text(),QStringLiteral("—"));

    for(quint32 tick=1000;tick<=10900;tick+=100)sample(tick,true,.0002);
    sample(11000,true,.005,0x1b); // CRC fault must not finish qualification.
    for(quint32 tick=11100;tick<=21000;tick+=100)sample(tick,true,.0002);
    dashboard.refresh(21,true);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(0));
    QCOMPARE(stats->item(0,0)->text(),QStringLiteral("—"));
    QVERIFY(note->text().contains(QStringLiteral("连续到位 10 秒")));

    sample(21100,true,.00015);
    dashboard.refresh(21.1,true);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(1));
    QVERIFY(note->text().contains(QStringLiteral("累计 1 点")));
    QVERIFY(std::abs(stats->item(0,0)->text().toDouble()-.00015)<.000006);
    sample(21200,false,.0008);
    dashboard.refresh(21.2,true);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(2));
    QVERIFY(note->text().contains(QStringLiteral("累计 2 点")));
    QVERIFY(std::abs(stats->item(0,3)->text().toDouble()-.0008)<.000006);
}
void GuiTests::dashboardPositionStatisticsKeepLongHoldExtrema(){
    DebugDashboard dashboard;
    tt::Telemetry status;status.hasStatus=true;status.status[0]=status.status[2]=0x20;
    tt::DebugData d;d.axis=0;d.enabled=1;d.encoderStatus=0x0b;d.target=10;
    tt::OvershootStatus motion;motion.axis=1;motion.state=tt::OvershootState::Complete;
    motion.target=10;motion.moveId=1;
    dashboard.ingestOvershoot(motion,0);
    const auto sample=[&](quint32 tick,double error){
        d.tick=tick;d.sampleSequence=quint16(tick);
        d.rawPosition[d.axis]=quint32(std::llround((d.target-error)*33554432./360.));
        dashboard.ingestTelemetry(status,tick*.001);
        dashboard.ingestDebug(d,tick*.001);
    };
    for(int i=1;i<=2200;++i){
        d.inPosition=i!=4&&i!=108;
        sample(i*100,i==4?-.005:i==108?-.0008:.00002);
    }
    constexpr quint64 qualifiedCount=2200-105+1;
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,qualifiedCount);
    tt::ActualParameters parameters;parameters.axis=0;parameters.revision=1;
    dashboard.ingestParameters(parameters,220);
    d.inPosition=0;d.encoderStatus=0x1b;sample(220100,.005);
    dashboard.refresh(221,false);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,qualifiedCount);
    d.encoderStatus=0x0b;sample(222000,.00002);
    dashboard.refresh(222,true);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,qualifiedCount+1);
    QVERIFY(quint64(dashboard.m_axes[0].rows.size())<qualifiedCount+1);
    QVERIFY(std::abs(dashboard.m_statistics->item(0,3)->text().toDouble()-.0008)<.000006);
    QVERIFY(dashboard.m_statisticsNote->text().contains(QStringLiteral("累计 %1 点").arg(qualifiedCount+1)));

    // A valid raw count of zero is a normal CH2 position, and CH0 keeps its totals.
    d.axis=2;d.target=0;d.inPosition=1;
    for(quint32 tick=222010;tick<=232010;tick+=100)sample(tick,0);
    QCOMPARE(dashboard.m_axes[2].positionStatistics.count,quint64(1));
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,qualifiedCount+1);

    d.axis=0;d.target=10;
    motion.moveId=2;dashboard.ingestOvershoot(motion,232.02);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(0));
    for(quint32 tick=232100;tick<=237100;tick+=100)sample(tick,.00002);
    motion.moveId=3;dashboard.ingestOvershoot(motion,237.11);
    for(quint32 tick=237200;tick<=247100;tick+=100)sample(tick,.00002);
    dashboard.refresh(247.1,true);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(0));
    QVERIFY(dashboard.m_statisticsNote->text().contains(QStringLiteral("连续到位 10 秒")));
    sample(247200,.00002);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(1));

    d.target=11;d.busy=1;d.inPosition=0;sample(247300,.004);
    QCOMPARE(dashboard.m_axes[0].positionStatistics.count,quint64(0));
    QCOMPARE(dashboard.m_axes[2].positionStatistics.count,quint64(1));
}
void GuiTests::dashboardCountsArrivalDropoutsPerTarget(){
    DebugDashboard dashboard;
    auto *count=dashboard.findChild<QLabel *>("dashboardPositionDropouts");
    QVERIFY(count);
    tt::Telemetry t;t.hasStatus=true;t.status[0]=t.status[2]=0x20;
    tt::DebugData d;d.axis=0;d.enabled=1;d.encoderStatus=0x0b;d.target=40;
    auto sample=[&](quint32 tick,bool arrived){
        d.tick=tick;d.sampleSequence=quint16(tick);d.inPosition=arrived;
        const double measured=d.target+(arrived?.0001:.0008);
        d.rawPosition[0]=quint32(std::llround(measured*33554432./360.));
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
    w.ingestCapture(c);QVERIFY(!w.m_exporting);QVERIFY(QFile::exists(path));QFile f(path);QVERIFY(f.open(QIODevice::ReadOnly));auto bytes=f.readAll();f.close();QVERIFY(bytes.contains("3.125"));QVERIFY(bytes.contains("0.001"));QCOMPARE(bytes.count('\n'),5);
    // A cancelled/invalid transfer must preserve the previous completed CSV.
    prepare();c.first=1;w.ingestCapture(c);QVERIFY(!w.m_exporting);QVERIFY(f.open(QIODevice::ReadOnly));QCOMPARE(f.readAll(),bytes);f.close();
    prepare();w.m_exportRetries=3;QMetaObject::invokeMethod(&w.m_captureTimer,"timeout",Qt::DirectConnection);QVERIFY(!w.m_exporting);QVERIFY(f.open(QIODevice::ReadOnly));QCOMPARE(f.readAll(),bytes);
    f.close();
    prepare();
    c.first=0;c.ins=true;c.samples[1].flags=(255u<<8)|8u|4u|16u|32u|64u;
    c.samples[1].value[0]=.125;c.samples[1].value[1]=-.25;c.samples[1].value[2]=1.5;
    w.ingestCapture(c);
    QVERIFY(!w.m_exporting);
    QVERIFY(f.open(QIODevice::ReadOnly));
    const auto rows=f.readAll().split('\n');
    const auto columns=rows[0].split(',');
    QVERIFY(columns.contains("ins_sequence"));
    QVERIFY(columns.contains("ins_pitch_deg"));
    QVERIFY(columns.contains("gyro_x_dps"));
    QCOMPARE(rows[1].split(',')[columns.indexOf("ins_sequence")],QByteArray());
    QCOMPARE(rows[2].split(',')[columns.indexOf("ins_sequence")],QByteArray("255"));
    QCOMPARE(rows[2].split(',')[columns.indexOf("ins_pitch_deg")],QByteArray("-0.25"));
    QCOMPARE(rows[2].split(',')[columns.indexOf("gyro_x_dps")],QByteArray("1.5"));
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
void GuiTests::rollHoldRequiresDirectionAndFreshFeedback(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    QVERIFY(!w.m_rollHoldPanel->isHidden());
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(!w.m_stopRollHold->isEnabled());
    w.m_axis->setCurrentIndex(2);
    QVERIFY(!w.m_rollHoldPanel->isHidden());
    QVERIFY(!w.m_startRollHold->isEnabled());

    tt::Telemetry telemetry;
    telemetry.status[2]=0x09; // Healthy, stopped and not yet enabled.
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    tt::RollHoldStatus roll;
    roll.flags=3;
    roll.rollDeg=0.125;
    roll.navStatus=0xA1;
    w.ingestRollHold(roll);
    const auto canStart=[&]{return w.rollHoldStartBlockReason(w.m_clock.nsecsElapsed()/1e9).isEmpty();};
    QVERIFY(!canStart());
    QVERIFY(!w.m_rollHoldRate->isHidden());
    QVERIFY(!w.m_rollHoldKp->isHidden());
    QVERIFY(!w.m_rollHoldRate->isEnabled());
    QVERIFY(!w.m_rollHoldKp->isEnabled());
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("0.1250°")));
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("0xA1")));

    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    for(quint8 state:{0x00,0x01,0x05,0xA1}){
        roll.navStatus=state;
        w.ingestRollHold(roll);
        QVERIFY(!canStart());
    }
    for(quint8 state:{0x02,0x03,0x04}){
        roll.navStatus=state;
        w.ingestRollHold(roll);
        QVERIFY(w.m_startRollHold->isEnabled());
    }
    roll.navStatus=0x02;
    w.ingestRollHold(roll);
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("精对准（0x02）")));
    QString why;
    QVERIFY(!w.motionReady(2,&why)); // Ordinary motion still needs an enabled axis.
    roll.flags=2;
    w.ingestRollHold(roll);
    QVERIFY(!canStart());
    roll.flags=3;
    for(quint8 axisStatus:{0x89,0x19}){
        telemetry.status[2]=axisStatus;
        w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
        w.ingestRollHold(roll);
        QVERIFY(!canStart());
    }
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.ingestRollHold(roll);
    w.refreshRollHold(w.m_lastRollHold+.13);
    QVERIFY(w.m_startRollHold->isEnabled());
    w.refreshRollHold(w.m_lastRollHold+.601);
    QVERIFY(!w.m_startRollHold->isEnabled());
    w.ingestRollHold(roll);
    w.m_axes[2].lastMovingFeedback=-1;
    w.m_log->clear();
    w.m_startRollHold->click();
    w.receive(ch2DigitalIoReply(1,false));
    const auto frame=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());
    QCOMPARE(frame,tt::buildRollHold(1,1));

    roll.state=1;
    roll.direction=1;
    w.ingestRollHold(roll);
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(!w.m_rollHoldDirection->isEnabled());
    w.m_log->clear();
    w.sendNumber("VSEL",w.m_vel);
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("请先退出稳定")));
    QVERIFY(!w.m_log->toPlainText().contains("TX"));

    roll.state=2;
    roll.reason=5;
    roll.flags=2;
    w.ingestRollHold(roll);
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("惯导反馈失效")));
    QVERIFY(!canStart());
    QVERIFY(w.m_stopRollHold->isEnabled());
    QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::rollHoldChecksCh2LockBeforeStarting(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    w.m_axis->setCurrentIndex(2);

    tt::Telemetry telemetry;
    telemetry.status[0]=0x2a;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    tt::RollHoldStatus roll;
    roll.axis=0;
    roll.flags=0x1f;
    roll.state=1;
    roll.direction=1;
    roll.navStatus=4;
    auto pitch=roll;
    pitch.axis=2;
    pitch.flags=0x3b;
    pitch.state=0;
    pitch.direction=0;
    pitch.attitude=tt::RollHoldPitch;
    w.ingestRollHold(roll);
    w.ingestRollHold(pitch);
    w.receive(ch2DigitalIoReply(30,false));
    const auto lastFrame=[&]{return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());};
    const auto start=tt::buildRollHold(1,1,2,tt::RollHoldPitch);
    const auto startHex=QString::fromLatin1(start.toHex(' ').toUpper());

    // The lock check is available before CH2 mounting direction is selected.
    QCOMPARE(w.m_rollHoldDirection->currentData().toInt(),0);
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    QCOMPARE(lastFrame(),tt::buildDigitalStatusQuery());
    w.receive(ch2DigitalIoReply(30,false));
    QCOMPARE(lastFrame(),tt::buildDigitalStatusQuery());
    w.receive(ch2DigitalIoReply(31,true));
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("外框锁紧（DIN5=0）")));
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("DIN5=0")));
    QVERIFY(!w.m_log->toPlainText().contains(startHex));

    // Unlocking can update I/O status, but starting requires another click.
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    w.receive(ch2DigitalIoReply(32,false));
    QVERIFY(!w.m_log->toPlainText().contains(startHex));
    QVERIFY(w.rollHoldOwnsAxis(0));
    w.m_startRollHold->click();
    QCOMPARE(lastFrame(),tt::buildDigitalStatusQuery());
    w.receive(ch2DigitalIoReply(33,false));
    QCOMPARE(lastFrame(),start);

    // Exiting while waiting for the lock reply cancels the pending CH2 start.
    w.m_log->clear();
    w.m_startRollHold->click();
    QCOMPARE(lastFrame(),tt::buildDigitalStatusQuery());
    w.m_stopRollHold->click();
    w.receive(ch2DigitalIoReply(34,false));
    QVERIFY(!w.m_log->toPlainText().contains(startHex));
    QVERIFY(w.rollHoldOwnsAxis(0));
}

void GuiTests::rollHoldFollowsReportedCh0Axis(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    w.m_axis->setCurrentIndex(2);
    tt::Telemetry telemetry;
    telemetry.status[0]=0x09;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    tt::RollHoldStatus roll;
    roll.axis=0;
    roll.flags=7;
    roll.navStatus=4;
    roll.rollDeg=0.5;
    w.ingestRollHold(roll);
    QVERIFY(w.m_rollHoldPanel->title().contains(QStringLiteral("执行轴 CH0")));
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("切换到执行轴 CH0")));
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(!w.m_stopRollHold->isEnabled());
    w.m_log->clear();
    w.requestRollHold(2);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));

    w.m_axis->setCurrentIndex(0);
    const int decreasing=w.m_rollHoldDirection->findData(2);
    QVERIFY(decreasing>=0);
    QVERIFY(w.m_rollHoldDirection->itemText(decreasing).startsWith("CH0"));
    w.m_rollHoldDirection->setCurrentIndex(decreasing);
    telemetry.status[2]=0x29;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.updateUi();
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("CH2 须退出闭环")));
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.updateUi();
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    auto preview=[&]{return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());};
    QCOMPARE(preview(),tt::buildRollHold(1,2,0));

    roll.state=1;
    roll.direction=2;
    w.ingestRollHold(roll);
    w.m_log->clear();
    w.sendNumber("VSEL",w.m_vel);
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("CH0 正在启动或执行稳定")));
    QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.m_axis->setCurrentIndex(2);
    w.m_log->clear();
    w.sendBinaryAction(0x64,0,0,QStringLiteral("投入闭环"));
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("CH2 须保持退出闭环")));
    QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.m_axis->setCurrentIndex(0);
    w.m_log->clear();
    w.m_stopRollHold->click();
    QCOMPARE(preview(),tt::buildRollHold(2,0,0));
}
void GuiTests::rollHoldCanSelectEitherAxis(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    tt::Telemetry telemetry;
    telemetry.status[0]=0x09;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    tt::RollHoldStatus roll;
    roll.axis=0;
    roll.flags=0x0f;
    roll.navStatus=4;
    roll.rollDeg=35;
    w.ingestRollHold(roll);
    QVERIFY(!w.m_rollHoldAxisChoice->isHidden());
    QVERIFY(w.m_rollHoldAxisChoice->isEnabled());
    QCOMPARE(w.m_rollHoldAxisChoice->currentData().toInt(),0);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(2));
    QVERIFY(w.m_startRollHold->isEnabled());

    roll.rollDeg=0.5;
    w.ingestRollHold(roll);
    w.m_log->clear();
    w.m_rollHoldAxisChoice->setCurrentIndex(w.m_rollHoldAxisChoice->findData(2));
    QCOMPARE(w.m_rollHoldDirection->currentData().toInt(),0);
    QVERIFY(w.m_rollHoldPanel->title().contains(QStringLiteral("执行轴 CH2")));
    QVERIFY(!w.m_log->toPlainText().contains("TX"));
    QVERIFY(!w.rollHoldStartBlockReason(w.m_clock.nsecsElapsed()/1e9).isEmpty());
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    w.m_startRollHold->click();
    w.receive(ch2DigitalIoReply(1,false));
    const auto lastFrame=[&]{return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());};
    QCOMPARE(lastFrame(),tt::buildRollHold(1,1,2));
    // Demo previews the write; represent an issued request awaiting its E1 reply.
    w.m_rollHoldStartRequested=w.m_clock.nsecsElapsed()/1e9;
    w.m_rollHoldRequestedAxis=2;
    w.refreshRollHold(w.m_rollHoldStartRequested);
    QVERIFY(w.rollHoldOwnsAxis(2));
    QVERIFY(!w.rollHoldOwnsAxis(0));
    QVERIFY(!w.m_rollHoldAxisChoice->isEnabled());

    roll.axis=2;
    roll.flags=0x0b;
    w.ingestRollHold(roll);
    QVERIFY(w.rollHoldOwnsAxis(2));
    roll.state=1;
    roll.direction=1;
    w.ingestRollHold(roll);
    QCOMPARE(w.m_rollHoldAxisChoice->currentData().toInt(),2);
    QVERIFY(!w.m_rollHoldAxisChoice->isEnabled());
    QVERIFY(w.m_stopRollHold->isEnabled());
    w.m_log->clear();
    w.m_stopRollHold->click();
    QCOMPARE(lastFrame(),tt::buildRollHold(2,0,2));

    roll.state=0;
    roll.direction=0;
    w.ingestRollHold(roll);
    telemetry.status[0]=0x29;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.m_log->clear();
    w.sendBinaryAction(0x61,27.,.5,QStringLiteral("普通位置"));
    const auto position=lastFrame();
    QCOMPARE(position.size(),32);
    QCOMPARE(quint8(position.at(2)),quint8(0x61));

    w.m_rollHoldAxisChoice->setCurrentIndex(w.m_rollHoldAxisChoice->findData(0));
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(2));
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    QCOMPARE(lastFrame(),tt::buildRollHold(1,2,0));
}
void GuiTests::rollHoldCanControlBothAxes(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    tt::Telemetry telemetry;
    telemetry.status[0]=0x09;
    telemetry.status[2]=0x29;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));

    tt::RollHoldStatus roll;
    roll.axis=0;
    roll.flags=0x1f|tt::RollHoldRateConfig;
    roll.navStatus=4;
    roll.rollDeg=35;
    roll.gainSupported=true;
    tt::RollHoldStatus pitch=roll;
    pitch.axis=2;
    pitch.flags=0x3b|tt::RollHoldRateConfig;
    pitch.attitude=tt::RollHoldPitch;
    pitch.rollDeg=-1.5;
    w.ingestRollHold(roll);
    w.ingestRollHold(pitch);

    const auto lastFrame=[&]{return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());};
    auto *ch0Attitude=w.m_rollHoldAttitudeChoices[0];
    auto *ch2Attitude=w.m_rollHoldAttitudeChoices[2];
    QVERIFY(w.m_rollHoldAxisChoice->isHidden());
    QVERIFY(!w.m_rollHoldMapping->isHidden());
    QVERIFY(ch0Attitude->isEnabled());
    QVERIFY(ch2Attitude->isEnabled());
    QVERIFY(!w.m_rollHoldRate->isHidden());
    QVERIFY(w.m_rollHoldRate->isEnabled());
    QCOMPARE(w.m_rollHoldRate->value(),1.0);
    w.m_rollHoldRate->setValue(2.6);
    QVERIFY(!w.m_rollHoldKp->isHidden());
    QVERIFY(w.m_rollHoldKp->isEnabled());
    QCOMPARE(w.m_rollHoldKp->value(),1.0);
    QCOMPARE(w.m_rollHoldKp->minimum(),0.1);
    QCOMPARE(w.m_rollHoldKp->maximum(),2.0);
    w.m_rollHoldKp->setValue(.8);
    QCOMPARE(ch0Attitude->currentData().toInt(),int(tt::RollHoldRoll));
    QCOMPARE(ch2Attitude->currentData().toInt(),int(tt::RollHoldPitch));
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(2));
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    QCOMPARE(lastFrame(),tt::buildRollHold(1,2,0,tt::RollHoldRoll,26,8));

    // The other axis remains configurable while the first start is awaiting E1.
    w.m_dualRollHold[0].startRequested=w.m_clock.nsecsElapsed()/1e9;
    w.refreshRollHold(w.m_dualRollHold[0].startRequested);
    QVERIFY(!ch0Attitude->isEnabled());
    QVERIFY(ch2Attitude->isEnabled());
    QVERIFY(!w.m_rollHoldRate->isEnabled());
    QVERIFY(!w.m_rollHoldKp->isEnabled());
    w.m_axis->setCurrentIndex(2);
    QCOMPARE(ch2Attitude->currentData().toInt(),int(tt::RollHoldPitch));
    QVERIFY(w.m_rollHoldRate->isEnabled());
    QCOMPARE(w.m_rollHoldRate->value(),1.0);
    w.m_rollHoldRate->setValue(3.2);
    QVERIFY(w.m_rollHoldKp->isEnabled());
    QCOMPARE(w.m_rollHoldKp->value(),1.0);
    w.m_rollHoldKp->setValue(1.7);
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("惯导俯仰 -1.5000°")));
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    QVERIFY(w.rollHoldOwnsAxis(0));
    QVERIFY(w.m_startRollHold->isEnabled());
    roll.state=1;
    roll.direction=2;
    w.ingestRollHold(roll);
    QVERIFY(w.m_rollHoldPanel->title().contains(QStringLiteral("执行轴 CH2")));
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("CH0 正在稳定横滚")));

    ch2Attitude->setCurrentIndex(ch2Attitude->findData(int(tt::RollHoldRoll)));
    QCOMPARE(w.m_rollHoldDirection->currentData().toInt(),0);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    QVERIFY(!w.rollHoldStartBlockReason(w.m_clock.nsecsElapsed()/1e9).isEmpty());
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("CH0 已占用惯导横滚")));
    pitch.state=0;
    pitch.reason=8;
    w.ingestRollHold(pitch);
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("另一轴已在使用此惯导姿态分量")));
    ch2Attitude->setCurrentIndex(ch2Attitude->findData(int(tt::RollHoldPitch)));
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    w.receive(ch2DigitalIoReply(1,false));
    QCOMPARE(lastFrame(),tt::buildRollHold(1,1,2,tt::RollHoldPitch,32,17));

    pitch.state=1;
    pitch.reason=0;
    pitch.direction=1;
    pitch.rateLimitDps=3.2;
    pitch.kpPerSecond=1.4;
    w.ingestRollHold(pitch);
    QVERIFY(w.rollHoldOwnsAxis(0));
    QVERIFY(w.rollHoldOwnsAxis(2));
    QVERIFY(!ch0Attitude->isEnabled());
    QVERIFY(!ch2Attitude->isEnabled());
    QVERIFY(!w.m_rollHoldDirection->isEnabled());
    QVERIFY(!w.m_rollHoldRate->isEnabled());
    QVERIFY(!w.m_rollHoldKp->isEnabled());
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("稳定限速 ±3.2°/s")));
    QVERIFY(w.m_rollHoldStatus->text().contains(QStringLiteral("外环比例 1.4 s⁻¹")));
    QVERIFY(w.m_stopRollHold->isEnabled());
    w.m_log->clear();
    w.m_stopRollHold->click();
    std::array<tt::AxisCommand,3> stop{};
    stop[2].opcode=0x62;
    QCOMPARE(lastFrame(),tt::buildControl(stop,w.contract(),nullptr));

    pitch.state=0;
    pitch.direction=0;
    w.ingestRollHold(pitch);
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    QVERIFY(w.rollHoldOwnsAxis(0));
    QVERIFY(!w.rollHoldOwnsAxis(2));
    QVERIFY(w.m_rollHoldRate->isEnabled());
    QCOMPARE(w.m_rollHoldRate->value(),3.2);
    QVERIFY(w.m_rollHoldKp->isEnabled());
    QCOMPARE(w.m_rollHoldKp->value(),1.7);
    w.m_axis->setCurrentIndex(0);
    QCOMPARE(w.m_rollHoldRate->value(),2.6);
    QCOMPARE(w.m_rollHoldKp->value(),.8);
    w.m_axis->setCurrentIndex(2);
    w.m_log->clear();
    w.sendBinaryAction(0x61,27.,.5,QStringLiteral("普通位置"));
    const auto position=lastFrame();
    QCOMPARE(position.size(),32);
    QCOMPARE(quint8(position.at(20)),quint8(0x61));

    // Configure both rows from the CH2 tab and verify both swapped start frames.
    roll.state=0;
    roll.direction=0;
    w.ingestRollHold(roll);
    w.m_log->clear();
    ch0Attitude->setCurrentIndex(ch0Attitude->findData(int(tt::RollHoldPitch)));
    QCOMPARE(w.m_dualRollHold[0].direction,0);
    QCOMPARE(w.m_rollHoldDirection->currentData().toInt(),1);
    ch2Attitude->setCurrentIndex(ch2Attitude->findData(int(tt::RollHoldRoll)));
    QCOMPARE(w.m_rollHoldDirection->currentData().toInt(),0);
    QVERIFY(w.m_log->toPlainText().isEmpty());
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(2));
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_startRollHold->click();
    w.receive(ch2DigitalIoReply(2,false));
    QCOMPARE(lastFrame(),tt::buildRollHold(1,2,2,tt::RollHoldRoll,32,17));

    pitch.state=1;
    pitch.attitude=tt::RollHoldRoll;
    pitch.direction=2;
    w.ingestRollHold(pitch);
    w.m_axis->setCurrentIndex(0);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    QCOMPARE(lastFrame(),tt::buildRollHold(1,1,0,tt::RollHoldPitch,26,8));
}
void GuiTests::rollHoldProbesGainWithLegacyFallback(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    w.refreshRollHold(0.0);
    const auto readStatus=[&]{
        w.m_log->clear();
        w.m_queryRollHold->click();
        return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());
    };
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true,true));
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true));
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldWideQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery(true));
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery());
    QCOMPARE(readStatus(),tt::buildRollHold(0));

    tt::RollHoldStatus status;
    status.axis=0;
    status.flags=tt::RollHoldDualAxis|tt::RollHoldAxisCH0;
    status.gainSupported=true;
    w.ingestRollHold(status);
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery());

    w.m_lastRollHoldGainStatus=w.m_clock.nsecsElapsed()/1e9-.7;
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true,true));
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true));
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldWideQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery(true));
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery());
    QCOMPARE(readStatus(),tt::buildRollHold(0));
    status.extendedRange=true;
    status.protocolVersion=3;
    status.flags|=tt::RollHoldRateConfig;
    w.ingestRollHold(status);
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery(true));
    QCOMPARE(readStatus(),tt::buildRollHoldGainQuery(true));
    status.protocolVersion=4;
    w.ingestRollHold(status);
    QCOMPARE(readStatus(),tt::buildRollHoldWideQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldWideQuery());
    w.m_lastRollHoldTuningProbe=w.m_clock.nsecsElapsed()/1e9-5.1;
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery());
    QCOMPARE(readStatus(),tt::buildRollHoldWideQuery());
    status.protocolVersion=5;
    status.tuning={10,10,30,100,100,100};
    w.ingestRollHold(status);
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery());
    w.m_lastRollHoldPreviewProbe=w.m_clock.nsecsElapsed()/1e9-5.1;
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true));
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery());
    status.protocolVersion=6;
    status.tuning.previewMs=12;
    w.ingestRollHold(status);
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true));
    w.m_lastRollHoldEngageProbe=w.m_clock.nsecsElapsed()/1e9-5.1;
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true,true));
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true));
    status.protocolVersion=7;
    status.tuning.engageSpeedTenths=50;
    w.ingestRollHold(status);
    QCOMPARE(readStatus(),tt::buildRollHoldTuningQuery(true,true));
}
void GuiTests::rollHoldHintKeepsStatusLayoutStable(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    w.m_axis->setCurrentIndex(2);
    tt::Telemetry telemetry;
    telemetry.status[0]=0x2a;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));

    tt::RollHoldStatus roll;
    roll.axis=0;roll.state=1;roll.direction=2;roll.navStatus=4;
    roll.protocolVersion=4;roll.gainSupported=roll.extendedRange=true;
    roll.flags=tt::RollHoldReady|tt::RollHoldHasSample|tt::RollHoldDualAxis|
        tt::RollHoldRateConfig|tt::RollHoldAxisCH0;
    auto pitch=roll;
    pitch.axis=2;pitch.state=0;pitch.direction=0;pitch.attitude=tt::RollHoldPitch;
    pitch.flags=(pitch.flags&~tt::RollHoldAxisCH0)|tt::RollHoldMeasurePitch;
    w.ingestRollHold(roll);
    w.ingestRollHold(pitch);
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("请选择已核对的安装方向")));
    const auto status=w.m_rollHoldStatus->text();
    const QSize panelSize=w.m_rollHoldPanel->sizeHint();
    const int hintHeight=w.m_rollHoldHint->height();

    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(2));
    QVERIFY(w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().isEmpty());
    QVERIFY(!w.m_rollHoldHint->isHidden());
    QCOMPARE(w.m_rollHoldStatus->text(),status);
    QCOMPARE(w.m_rollHoldHint->height(),hintHeight);
    QCOMPARE(w.m_rollHoldPanel->sizeHint(),panelSize);
}

void GuiTests::rollHoldWaitsForSettledFeedbackWithoutFlickering(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    w.m_controlTabs->setCurrentWidget(w.m_rollHoldControlPage);
    tt::RollHoldStatus roll;
    roll.axis=0;
    roll.navStatus=4;
    roll.flags=tt::RollHoldReady|tt::RollHoldHasSample|tt::RollHoldAxisCH0|tt::RollHoldDualAxis;
    tt::Telemetry telemetry;
    telemetry.status[0]=0x19;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.ingestRollHold(roll);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    const auto block=w.m_rollHoldHint->text();
    QVERIFY(block.contains(QStringLiteral("等待 CH0 停稳")));
    QVERIFY(!w.m_startRollHold->isEnabled());

    telemetry.status[0]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.refreshRollHold(w.m_axes[0].lastMovingFeedback+.06);
    QCOMPARE(w.m_rollHoldHint->text(),block);
    QVERIFY(!w.m_startRollHold->isEnabled());

    const double settled=w.m_axes[0].lastMovingFeedback+.13;
    w.m_waiting=true;
    w.m_pending.bytes=tt::buildRollHoldTuningQuery(true);
    w.refreshRollHold(settled);
    QVERIFY(w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().isEmpty());

    w.m_pending.bytes=tt::buildRollHold(1,1,0);
    w.refreshRollHold(settled);
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("等待串口发送完成")));

    w.m_waiting=false;
    telemetry.status[0]=0x89;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.refreshRollHold(settled);
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("反馈报警")));
}
void GuiTests::rollHoldSendsFullExtendedSettings(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    tt::Telemetry telemetry;
    telemetry.status[0]=0x09;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    tt::RollHoldStatus status;
    status.axis=0;
    status.flags=tt::RollHoldReady|tt::RollHoldHasSample|tt::RollHoldAxisCH0|tt::RollHoldDualAxis|tt::RollHoldRateConfig;
    status.navStatus=4;
    status.gainSupported=true;
    w.ingestRollHold(status);
    QCOMPARE(w.m_rollHoldRate->maximum(),5.0);
    QCOMPARE(w.m_rollHoldKp->maximum(),2.0);
    status.extendedRange=true;
    status.protocolVersion=3;
    w.ingestRollHold(status);
    QCOMPARE(w.m_rollHoldRate->maximum(),10.0);
    QCOMPARE(w.m_rollHoldKp->maximum(),10.0);
    QCOMPARE(w.m_rollHoldRate->value(),1.0);
    QCOMPARE(w.m_rollHoldKp->value(),1.0);
    status.protocolVersion=4;
    w.ingestRollHold(status);
    QCOMPARE(w.m_rollHoldRate->maximum(),tt::RollHoldMaxRateTenths/10.0);
    QCOMPARE(w.m_rollHoldKp->maximum(),tt::RollHoldMaxKpTenths/10.0);
    w.m_rollHoldRate->setValue(50.0);
    w.m_rollHoldKp->setValue(50.0);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(2));
    QVERIFY(w.m_startRollHold->isEnabled());
    w.m_log->clear();
    w.m_startRollHold->click();
    const auto transmitted=QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());
    QCOMPARE(transmitted,tt::buildRollHold(1,2,0,tt::RollHoldRoll,500,500));
}
void GuiTests::rollHoldTuningReadsBoardAndKeepsPerAxisDraft_data(){
    QTest::addColumn<bool>("withPreview");
    QTest::newRow("v5 without preview")<<false;
    QTest::newRow("v6 with preview")<<true;
}
void GuiTests::rollHoldTuningReadsBoardAndKeepsPerAxisDraft(){
    QFETCH(bool,withPreview);
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    tt::Telemetry telemetry;
    telemetry.status[0]=0x2a;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));

    tt::RollHoldStatus ch0;
    ch0.axis=0;ch0.state=1;ch0.direction=2;ch0.navStatus=4;ch0.tick=50;
    ch0.protocolVersion=withPreview?6:5;ch0.gainSupported=ch0.extendedRange=true;
    ch0.flags=tt::RollHoldReady|tt::RollHoldHasSample|tt::RollHoldAxisCH0|tt::RollHoldDualAxis|tt::RollHoldRateConfig;
    ch0.tuning={10,10,30,100,100,100,withPreview?12:0};
    auto ch2=ch0;
    ch2.axis=2;ch2.state=0;ch2.direction=0;ch2.attitude=tt::RollHoldPitch;
    ch2.flags=(ch2.flags&~tt::RollHoldAxisCH0)|tt::RollHoldMeasurePitch;
    ch2.tuning={20,15,20,50,50,40};
    w.ingestRollHold(ch0);
    w.ingestRollHold(ch2);
    QCOMPARE(w.m_rollHoldInputs[0]->value(),1.0);
    QCOMPARE(w.m_rollHoldInputs[2]->value(),3.0);
    QCOMPARE(w.m_rollHoldInputs[3]->value(),10.0);
    QCOMPARE(w.m_rollHoldInputs[6]->value(),withPreview?12.0:0.0);
    QCOMPARE(w.m_rollHoldInputs[6]->isEnabled(),withPreview);
    QVERIFY(w.m_rollHoldTuningStatus->text().contains(withPreview?QStringLiteral("12 ms"):QStringLiteral("主板版本不支持")));
    QVERIFY(w.m_applyRollHoldTuning->isEnabled());
    QVERIFY(!w.m_rollHoldDirection->isEnabled());

    w.m_log->clear();
    w.m_rollHoldInputs[0]->setValue(2.5);
    w.m_rollHoldInputs[3]->setValue(11.0);
    if(withPreview)w.m_rollHoldInputs[6]->setValue(16);
    QVERIFY(!w.m_log->toPlainText().contains("TX"));
    w.m_axis->setCurrentIndex(2);
    QCOMPARE(w.m_rollHoldInputs[0]->value(),2.0);
    QCOMPARE(w.m_rollHoldInputs[3]->value(),5.0);
    QCOMPARE(w.m_rollHoldInputs[6]->value(),0.0);
    w.m_rollHoldInputs[3]->setValue(6.5);
    if(withPreview)w.m_rollHoldInputs[6]->setValue(7);
    w.m_axis->setCurrentIndex(0);
    QCOMPARE(w.m_rollHoldInputs[0]->value(),2.5);
    QCOMPARE(w.m_rollHoldInputs[3]->value(),11.0);
    QCOMPARE(w.m_rollHoldInputs[6]->value(),withPreview?16.0:0.0);
    ++ch0.tick;
    ch0.tuning.brakeTenths=90;
    w.ingestRollHold(ch0);
    QCOMPARE(w.m_rollHoldInputs[3]->value(),11.0);
    QCOMPARE(w.m_rollHoldInputs[4]->value(),9.0);

    const tt::RollHoldTuning changed{25,10,30,110,90,100,withPreview?16:0};
    w.m_log->clear();
    w.m_applyRollHoldTuning->click();
    QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),
             tt::buildRollHoldTuningUpdate(0,changed,withPreview));
    auto &request=w.m_rollHoldTuning[0];
    request.requested=w.m_clock.nsecsElapsed()/1e9;
    request.submitted=changed;
    request.submittedPreview=withPreview;
    request.previousTick=ch0.tick;
    request.previousRejected=true;
    ch0.flags|=tt::RollHoldTuningRejected;
    ++ch0.tick;
    w.ingestRollHold(ch0);
    QVERIFY(request.requested>=0);
    request.previousTick=ch0.tick;
    ch0.flags&=~tt::RollHoldTuningRejected;
    ch0.tuning=changed;
    w.ingestRollHold(ch2);
    w.ingestRollHold(ch0);
    QVERIFY(request.requested>=0);
    ++ch0.tick;
    if(withPreview){
        auto olderStatus=ch0;
        olderStatus.protocolVersion=5;
        olderStatus.tuning.previewMs=0;
        w.ingestRollHold(olderStatus);
        QVERIFY(request.requested>=0);
    }
    w.ingestRollHold(ch0);
    QVERIFY(request.requested<0);
    QVERIFY(w.m_rollHoldTuningStatus->text().contains(QStringLiteral("已确认应用")));
    w.m_axis->setCurrentIndex(2);
    QCOMPARE(w.m_rollHoldInputs[3]->value(),6.5);
    QCOMPARE(w.m_rollHoldInputs[6]->value(),withPreview?7.0:0.0);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    w.m_log->clear();
    w.m_startRollHold->click();
    w.receive(ch2DigitalIoReply(1,false));
    QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),
             tt::buildRollHoldTuningStart(1,2,tt::RollHoldPitch,ch2.tuning,withPreview));
}
void GuiTests::rollHoldTuningReloadsAfterBoardRestart_data(){
    QTest::addColumn<bool>("parametersFirst");
    QTest::newRow("D4 arrives first")<<true;
    QTest::newRow("E1 arrives first")<<false;
}
void GuiTests::rollHoldTuningReloadsAfterBoardRestart(){
    QFETCH(bool,parametersFirst);
    MainWindow w;w.startDemo();w.m_demoTimer.stop();
    tt::ActualParameters actual;
    actual.tick=2500;actual.revision=19;
    w.ingestParameters(actual);
    tt::RollHoldStatus status;
    status.axis=0;status.tick=2600;status.protocolVersion=6;
    status.flags=tt::RollHoldDualAxis|tt::RollHoldRateConfig|tt::RollHoldAxisCH0;
    status.tuning={10,10,30,100,100,100,12};
    w.ingestRollHold(status);
    w.m_rollHoldInputs[6]->setValue(17);
    QCOMPARE(w.m_rollHoldTuning[0].draft.previewMs,17);
    w.m_rollHoldFlashStores[0].received=w.m_clock.nsecsElapsed()/1e9;

    actual.tick=60;actual.revision=0;
    status.tick=70;status.tuning.previewMs=5;
    if(parametersFirst)w.ingestParameters(actual);
    w.ingestRollHold(status);
    if(!parametersFirst)w.ingestParameters(actual);
    QCOMPARE(w.m_rollHoldInputs[6]->value(),5.0);
    QCOMPARE(w.m_rollHoldTuning[0].draft.previewMs,5);
    QCOMPARE(w.m_rollHoldTuning[0].confirmed.previewMs,5);
    QVERIFY(w.m_rollHoldFlashStores[0].received<0);
}
void GuiTests::rollHoldDynamicEngageAllowsSeaSwayAndEnforcesLimit(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();
    w.m_controlTabs->setCurrentWidget(w.m_rollHoldControlPage);
    tt::Telemetry telemetry;
    telemetry.status[0]=0x19; // Disabled, physically swaying at sea.
    telemetry.velocity[0]=3.5;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));

    tt::RollHoldStatus ch0;
    ch0.axis=0;ch0.state=0;ch0.navStatus=4;ch0.tick=100;
    ch0.protocolVersion=7;ch0.gainSupported=ch0.extendedRange=true;
    ch0.flags=tt::RollHoldReady|tt::RollHoldHasSample|tt::RollHoldAxisCH0|tt::RollHoldDualAxis|tt::RollHoldRateConfig;
    ch0.tuning={10,10,30,100,100,100,12,50};
    w.ingestRollHold(ch0);
    w.m_rollHoldDirection->setCurrentIndex(w.m_rollHoldDirection->findData(1));
    QCOMPARE(w.m_rollHoldInputs[7]->value(),5.0);
    QVERIFY(w.m_rollHoldInputs[7]->isEnabled());
    QVERIFY(w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().isEmpty());

    // Speed above +/-5.0 deg/s is blocked until limit is raised.
    telemetry.velocity[0]=5.5;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.refreshRollHold(w.m_clock.nsecsElapsed()/1e9);
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("±5.0°/s")));

    // Operator can raise engage speed limit even while unpowered & swaying.
    QVERIFY(w.m_applyRollHoldTuning->isEnabled());
    w.m_rollHoldInputs[7]->setValue(8.0);
    w.m_log->clear();
    w.m_applyRollHoldTuning->click();
    tt::RollHoldTuning updated=ch0.tuning;
    updated.engageSpeedTenths=80;
    QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),
             tt::buildRollHoldTuningUpdate(0,updated,true,true));
    ch0.tick=101;
    ch0.tuning=updated;
    w.ingestRollHold(ch0);
    QVERIFY(w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().isEmpty());

    // Setting 0.0 deg/s restores strict standstill wait.
    ch0.tick=102;
    ch0.tuning.engageSpeedTenths=0;
    w.ingestRollHold(ch0);
    QVERIFY(!w.m_startRollHold->isEnabled());
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("等待 CH0 停稳")));
}
void GuiTests::rollHoldStopOnlyCancelsMatchingAxisWork(){
    MainWindow w;
    QString error;
    for(int axis:{0,2}){
        const int other=2-axis;
        std::array<tt::AxisCommand,3> commands;
        commands[axis]={0x61,17,3};
        const auto sameMotion=tt::buildControl(commands,w.contract(),&error);
        commands[axis]={};
        commands[other]={0x61,18,3};
        const auto otherMotion=tt::buildControl(commands,w.contract(),&error);
        const auto otherStart=tt::buildRollHold(1,2,other,tt::RollHoldRoll,0,10);
        const tt::RollHoldTuning tuning{10,10,30,100,100,100};
        const auto otherUpdate=tt::buildRollHoldTuningUpdate(other,tuning,true);
        const auto stop=tt::buildRollHold(2,0,axis);
        QVERIFY(!sameMotion.isEmpty()&&!otherMotion.isEmpty());
        w.m_queue.clear();
        QVERIFY(w.queueTx(sameMotion,QStringLiteral("本轴位置"),false));
        QVERIFY(w.queueTx(otherMotion,QStringLiteral("另一轴位置"),false));
        QVERIFY(w.queueTx(tt::buildRollHold(1,2,axis,tt::RollHoldRoll,0,10),QStringLiteral("本轴启动稳定"),false));
        QVERIFY(w.queueTx(tt::buildRollHold(1,2,axis,tt::RollHoldRoll,105,10),QStringLiteral("本轴 v4 启动稳定"),false));
        QVERIFY(w.queueTx(tt::buildRollHoldTuningStart(2,axis,tt::RollHoldRoll,tuning),QStringLiteral("本轴 v5 启动稳定"),false));
        QVERIFY(w.queueTx(tt::buildRollHoldTuningUpdate(axis,tuning),QStringLiteral("本轴 v5 应用调参"),false));
        QVERIFY(w.queueTx(tt::buildRollHoldTuningStart(2,axis,tt::RollHoldRoll,tuning,true),QStringLiteral("本轴 v6 启动稳定"),false));
        QVERIFY(w.queueTx(tt::buildRollHoldTuningUpdate(axis,tuning,true),QStringLiteral("本轴 v6 应用调参"),false));
        QVERIFY(w.queueTx(otherStart,QStringLiteral("另一轴启动稳定"),false));
        QVERIFY(w.queueTx(otherUpdate,QStringLiteral("另一轴应用调参"),false));
        QVERIFY(w.queueTx(stop,QStringLiteral("退出横滚稳定"),true));
        QCOMPARE(w.m_queue.size(),4);
        QCOMPARE(w.m_queue.at(0).bytes,stop);
        QCOMPARE(w.m_queue.at(1).bytes,otherMotion);
        QCOMPARE(w.m_queue.at(2).bytes,otherStart);
        QCOMPARE(w.m_queue.at(3).bytes,otherUpdate);

        w.m_pending={stop,QStringLiteral("退出横滚稳定")};
        w.m_waiting=true;
        w.m_writeOffset=stop.size();
        w.m_axes[axis].requiredFeedbackGeneration=0;
        w.m_axes[other].requiredFeedbackGeneration=0;
        w.finishSubmittedWrite();
        QCOMPARE(w.m_axes[axis].requiredFeedbackGeneration,w.m_feedbackGeneration+1);
        QCOMPARE(w.m_axes[other].requiredFeedbackGeneration,quint64(0));
    }
}
void GuiTests::rollHoldExitUsesSelectedStopAndConfirmsDriveFeedback(){
    MainWindow w;
    w.startDemo();
    w.m_demoTimer.stop();
    w.m_axis->setCurrentIndex(2);
    tt::Telemetry telemetry;
    telemetry.status[0]=telemetry.status[2]=0x2a;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.refreshRollHold(w.m_clock.nsecsElapsed()/1e9);
    QVERIFY(w.m_stopRollHold->isEnabled());
    w.m_log->clear();
    w.m_stopRollHold->click();
    std::array<tt::AxisCommand,3> commands{};
    commands[2].opcode=0x62;
    const auto stop=tt::buildControl(commands,w.contract(),nullptr);
    QCOMPARE(QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1()),stop);

    tt::RollHoldStatus stable;
    stable.axis=2;stable.attitude=tt::RollHoldPitch;stable.state=1;
    stable.flags=tt::RollHoldDualAxis|tt::RollHoldHasSample|tt::RollHoldReady;
    stable.navStatus=4;
    w.ingestRollHold(stable);
    auto &exit=w.m_axes[2];
    exit.rollExitRequested=w.m_clock.nsecsElapsed()/1e9;
    telemetry.status[2]=0x09;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    QVERIFY(exit.rollExitConfirmed<0);
    w.m_waiting=true;
    w.m_pending={stop,QStringLiteral("CH2 退出稳定")};
    w.m_writeOffset=stop.size();
    w.finishSubmittedWrite();
    QVERIFY(exit.rollExitSent);
    telemetry.status[2]=0x29;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    QVERIFY(exit.rollExitConfirmed<0);
    w.refreshRollHold(exit.rollExitRequested+1.1);
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("退出未确认")));
    QVERIFY(!w.m_startRollHold->isEnabled());

    telemetry.status[2]=0x19;
    w.receive(tt::demoFeedback(tt::Profile::Document,telemetry));
    w.refreshRollHold(w.m_clock.nsecsElapsed()/1e9);
    QVERIFY(exit.rollExitConfirmed>=0);
    QVERIFY(!w.rollHoldOwnsAxis(2));
    QVERIFY(w.rollHoldOwnsAxis(0));
    QVERIFY(w.m_rollHoldHint->text().contains(QStringLiteral("已退出稳定并撤使能")));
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
    MainWindow w;auto *standard=w.findChild<QWidget *>("standardControlPage");auto *extension=w.findChild<QWidget *>("extensionDebugPage");auto *motionTabs=w.findChild<QTabWidget *>("motionTaskTabs");QVERIFY(standard);QVERIFY(extension);QVERIFY(motionTabs);
    QVERIFY(!w.m_extensions->isChecked());
    for(auto *value:{w.m_acc,w.m_dec,w.m_jerk}){QVERIFY(extension->isAncestorOf(value));QVERIFY(!motionTabs->widget(0)->isAncestorOf(value));QVERIFY(!motionTabs->widget(1)->isAncestorOf(value));QVERIFY(!value->isEnabled());}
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
        const auto ownProtection=tt::buildProtectionThreshold(axis+1,false,tt::ProtectionType::Speed,0.);
        const auto otherProtection=tt::buildProtectionThreshold(other+1,true,tt::ProtectionType::Acceleration,8.);
        const auto verifyProtection=tt::buildProtectionQuery(axis+1,1);
        const auto ownDirection=tt::buildDirectionConfig(axis+1,tt::DirectionKind::Measurement,tt::Direction::Negative);
        const auto otherDirection=tt::buildDirectionConfig(other+1,tt::DirectionKind::DaOutput,tt::Direction::Positive);
        const auto verifyDirection=tt::buildDirectionQuery(axis+1,1);
        const auto global=tt::buildDebugSwitch(true,20);
        for(const auto &frame:QList<QByteArray>{otherParameter,ownParameter,mixed,ownControl,otherControl,ownFinePid,otherFinePid,ownPid,otherPid,global,ownProtection,otherProtection,verifyProtection,ownDirection,otherDirection,verifyDirection})
            QVERIFY(w.queueTx(frame,QStringLiteral("待发送工作"),false));
        commands={};commands[axis].opcode=opcode;const auto urgent=tt::buildControl(commands,w.contract(),&error);
        QVERIFY(w.queueTx(urgent,QStringLiteral("当前轴停车/开环"),true));
        const QList<QByteArray> expected={urgent,otherParameter,otherControl,otherControl,otherFinePid,otherPid,global,otherProtection,verifyProtection,otherDirection,verifyDirection};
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
    MainWindow w;w.startDemo();w.m_demoTimer.stop();
    QCOMPARE(w.m_pidStoreSave->text(),QStringLiteral("保存本轴 PID 到 Flash"));
    QVERIFY(!w.m_pidStoreSave->isEnabled());
    tt::ActualParameters a;a.axis=0;a.value[0]=.001;a.value[1]=.02;w.ingestParameters(a);a.axis=2;w.ingestParameters(a);
    tt::Telemetry t;t.hasStatus=true;t.status[0]=t.status[2]=9;w.ingest(t);
    w.m_pidStorePending=true;w.m_pidStoreAxis=0;w.m_pidStoreOperation=0;w.m_pidStoreToken=7;
    tt::PidStorageStatus d;d.token=8;d.axis=0;d.savedMask=1;d.pid[0]=.4;
    w.ingestPidStorage(d);QVERIFY(w.m_pidStorePending);
    d.token=7;d.axis=2;w.ingestPidStorage(d);QVERIFY(w.m_pidStorePending);
    d.axis=0;d.operation=2;w.ingestPidStorage(d);QVERIFY(w.m_pidStorePending);
    d.operation=0;w.ingestPidStorage(d);QVERIFY(!w.m_pidStorePending);
    QVERIFY(w.m_pidStoreQuery->isEnabled());
    QVERIFY(w.m_calibrationFlashQuery->isEnabled());
    QVERIFY(!w.m_pidStoreSave->isEnabled());
    for(auto *save:w.m_calibrationFlashSave)QVERIFY(!save->isEnabled());
    QVERIFY(w.m_pidStoreValues->text().contains("0.400000"));
    QVERIFY(w.m_calibrationFlashStatus->text().contains(QStringLiteral("分项保存需要更新主板固件")));
    w.m_log->clear();w.requestPidStorage(1,0);
    QVERIFY(!w.m_log->toPlainText().contains(QStringLiteral("预览TX")));

    d.format=2;d.savedSections=1;w.m_pidStorePending=true;w.ingestPidStorage(d);
    QVERIFY(w.m_pidStoreSave->isEnabled());
    w.m_p->setValue(.8);w.m_log->clear();w.m_pidStoreSave->click();
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("输入与实际回读不同")));
    QVERIFY(!w.m_log->toPlainText().contains(QStringLiteral("预览TX")));
    w.m_p->setValue(.001);w.m_log->clear();w.m_pidStoreSave->click();
    QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("A5 A5 D6 01 14 00 01 01")));

    w.m_axis->setCurrentIndex(2);QVERIFY(!w.m_pidStoreSave->isEnabled());QVERIFY(w.m_pidStoreValues->text().isEmpty());
    w.m_axis->setCurrentIndex(0);a.enabled=1;w.ingestParameters(a);w.refreshPidStorage();
    QVERIFY(!w.m_pidStoreSave->isEnabled());
    for(auto *save:w.m_calibrationFlashSave)QVERIFY(!save->isEnabled());
    w.m_log->clear();w.requestPidStorage(1,0);QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("两轴")));
    QCOMPARE(w.m_txBytes,quint64(0));
}
void GuiTests::pidStorageTimeoutAndSafety(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();w.m_pidStorePending=true;w.m_pidStoreOperation=4;w.m_pidStoreAxis=0;w.m_pidStoreToken=9;
    QMetaObject::invokeMethod(&w.m_pidStoreTimer,"timeout",Qt::DirectConnection);QVERIFY(w.m_pidStoreUncertain);QVERIFY(!w.m_pidStorePending);
    w.m_log->clear();w.sendBinaryAction(0x64,0,0,"enable");QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("暂不发送")));
    w.m_log->clear();w.sendBinaryAction(0x62,0,0,"stop");QVERIFY(w.m_log->toPlainText().contains(QStringLiteral("预览TX")));
    w.m_log->clear();w.requestPidStorage(0,2);QCOMPARE(w.m_pidStoreToken,quint32(9));
    QVERIFY(!w.m_log->toPlainText().contains(QStringLiteral("预览TX")));

    tt::PidStorageStatus d;d.token=9;d.axis=0;d.operation=4;d.format=2;d.result=0;
    d.loadedSections=1;d.savedSections=9;d.generation=2;
    w.ingestPidStorage(d);QVERIFY(!w.m_pidStoreUncertain);
    QVERIFY(w.m_pidStoreStatus->text().contains(QStringLiteral("从 Flash 加载")));
    QVERIFY(w.m_calibrationFlashStatus->text().contains(QStringLiteral("防护阈值 · 保存完成")));
    d.operation=3;d.result=7;w.m_pidStoreOperation=3;w.m_pidStorePending=true;w.ingestPidStorage(d);
    QVERIFY(w.m_calibrationFlashStatus->text().contains(QStringLiteral("先保存无效的上下限")));
    w.m_pidStorePending=true;w.m_pidStoreOperation=5;w.disconnectSerial();
    QVERIFY(w.m_pidStoreUncertain);QVERIFY(!w.m_pidStorePending);QVERIFY(!w.m_pidStoreTimer.isActive());
}

void GuiTests::rollHoldFlashSavesConfirmedAxisOnly(){
    MainWindow w;w.startDemo();w.m_demoTimer.stop();
    const auto lastFrame=[&]{
        return QByteArray::fromHex(w.m_log->toPlainText().section("] ",-1).toLatin1());
    };
    tt::Telemetry telemetry;
    telemetry.hasStatus=true;
    telemetry.status[0]=telemetry.status[2]=9;
    w.ingest(telemetry);
    tt::ActualParameters actual;
    actual.tick=100;actual.revision=17;
    w.ingestParameters(actual);
    actual.axis=2;actual.revision=23;
    w.ingestParameters(actual);
    tt::RollHoldStatus ch0;
    ch0.axis=0;ch0.tick=110;ch0.protocolVersion=6;
    ch0.flags=tt::RollHoldDualAxis|tt::RollHoldRateConfig|tt::RollHoldAxisCH0;
    ch0.tuning={10,10,30,100,100,100,12};
    w.ingestRollHold(ch0);
    auto ch2=ch0;
    ch2.axis=2;ch2.protocolVersion=5;ch2.tuning.previewMs=0;
    ch2.flags&=~tt::RollHoldAxisCH0;
    w.ingestRollHold(ch2);
    QVERIFY(!w.m_saveRollHoldFlash->isEnabled());

    w.m_log->clear();
    w.m_queryRollHoldFlash->click();
    QCOMPARE(lastFrame(),tt::buildPidStorage(1,0,w.m_pidStoreToken,0,true));
    const auto receiveFlash=[&](int axis,int operation,int format){
        w.m_pidStorePending=true;w.m_pidStoreAxis=axis;w.m_pidStoreOperation=operation;
        w.m_pidStoreQueryKind=MainWindow::FlashQuery::RollHold;
        tt::PidStorageStatus d;
        d.token=w.m_pidStoreToken;d.axis=axis;d.operation=operation;d.format=format;
        d.savedSections=d.loadedSections=format>=3?0x20:0;
        w.ingestPidStorage(d);
    };
    receiveFlash(0,0,3);
    QVERIFY(w.m_saveRollHoldFlash->isEnabled());
    QVERIFY(!w.m_pidStoreSave->isEnabled());
    QVERIFY(w.m_rollHoldFlashStatus->text().contains(QStringLiteral("本次启动从 Flash 加载")));
    w.m_rollHoldInputs[6]->setValue(16);
    QVERIFY(!w.m_saveRollHoldFlash->isEnabled());
    QVERIFY(w.m_saveRollHoldFlash->toolTip().contains(QStringLiteral("尚未应用")));
    w.m_rollHoldInputs[6]->setValue(12);
    w.m_log->clear();
    w.m_saveRollHoldFlash->click();
    QCOMPARE(lastFrame(),tt::buildPidStorage(1,6,w.m_pidStoreToken,17));
    receiveFlash(0,6,3);
    QVERIFY(w.m_rollHoldFlashStatus->text().contains(QStringLiteral("保存完成")));

    w.m_axis->setCurrentIndex(2);
    QVERIFY(!w.m_saveRollHoldFlash->isEnabled());
    w.m_log->clear();
    w.m_queryRollHoldFlash->click();
    QCOMPARE(lastFrame(),tt::buildPidStorage(3,0,w.m_pidStoreToken,0,true));
    w.m_pidStorePending=true;w.m_pidStoreOperation=0;w.m_pidStoreAxis=2;
    w.m_pidStoreQueryKind=MainWindow::FlashQuery::RollHold;
    QMetaObject::invokeMethod(&w.m_pidStoreTimer,"timeout",Qt::DirectConnection);
    QCOMPARE(lastFrame(),tt::buildPidStorage(3,0,w.m_pidStoreToken));
    receiveFlash(2,0,2);
    QVERIFY(!w.m_saveRollHoldFlash->isEnabled());
    QVERIFY(w.m_rollHoldFlashStatus->text().contains(QStringLiteral("当前主板固件不支持")));
    receiveFlash(2,0,3);
    QVERIFY(w.m_saveRollHoldFlash->isEnabled());
    QVERIFY(!w.m_rollHoldInputs[6]->isEnabled());
    ++actual.tick;++actual.revision;
    w.ingestParameters(actual);
    w.refreshPidStorage();
    QVERIFY(!w.m_saveRollHoldFlash->isEnabled());
    ++ch2.tick;
    w.ingestRollHold(ch2);
    QVERIFY(w.m_saveRollHoldFlash->isEnabled());
    w.m_log->clear();
    w.m_saveRollHoldFlash->click();
    QCOMPARE(lastFrame(),tt::buildPidStorage(3,6,w.m_pidStoreToken,24));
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
    QCOMPARE(d.findChild<QLabel *>("dashboardValue1")->text(),QStringLiteral("—"));
    QCOMPARE(d.m_axes[0].plots.last().velocity[1],1.);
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
    double previous=NAN;
    for(int i=0;i<=100;++i){const double unwrapped=direction>0?250.+i*3.1006376:250.-i*4.0993624;
        d.tick=quint32(i*50);d.rawPosition[axis]=quint32(std::llround(single(unwrapped)*33554432./360.))&0x1ffffff;
        d.referencePosition=single(unwrapped-.06376);dashboard.ingestTelemetry(t,i*.05);dashboard.ingestDebug(d,i*.05);dashboard.refresh(i*.05,true);
        const auto &p=dashboard.m_axes[axis].plots.last();const double measured=d.rawPosition[axis]*360./33554432.;
        QVERIFY(p.position[0]>=0&&p.position[0]<360);QCOMPARE(p.position[0],measured);
        QVERIFY(std::abs(dashboard.findChild<QLabel *>("dashboardValue0")->text().toDouble()-dashboard.m_axes[axis].numbers.position())<=.00000051);
        QCOMPARE(p.position[1],d.referencePosition);QCOMPARE(p.position[2],200.);
        QCOMPARE(p.error[0],tt::wrap180(d.referencePosition-measured));QCOMPARE(p.error[1],tt::wrap180(200-measured));
        wrapped=wrapped||std::abs(p.position[0]-previous)>180.;
        previous=p.position[0];
    }
    QVERIFY(wrapped); // Reproduce both +360 and -360 accumulation cases.
    QVERIFY(std::abs(dashboard.m_axes[axis].plots.last().position[0]-200.06376)<.000006);
    d.tick+=50;d.target=360;d.referencePosition=360;dashboard.ingestDebug(d,5.05);
    QCOMPARE(dashboard.m_axes[axis].plots.last().position[1],0.);QCOMPARE(dashboard.m_axes[axis].plots.last().position[2],0.);
}
void GuiTests::positionPlotConnectsWrapBoundary(){
    QVector<PlotSample> samples(5);
    for(int i=0;i<samples.size();++i)samples[i].time=i;
    PlotWidget plot(PlotWidget::Position);plot.resize(800,300);plot.setSamples(&samples);plot.setWindow(4);plot.setAxisVisible(1,false);plot.setAxisVisible(2,false);
    auto crossings=[&]{QImage image(plot.size(),QImage::Format_RGB32);plot.render(&image);int count=0;
        // Midpoint of the 359°/1° segment, away from labels and endpoint buckets.
        const int x=112+(800-133)/2,y=29+(300-29-26)/2;
        for(int dy=-5;dy<=5;++dy)for(int dx=-5;dx<=5;++dx){const QColor c(image.pixel(x+dx,y+dy));if(c.red()<130&&c.green()>180&&c.blue()>210)++count;}return count;};
    for(bool increasing:{true,false}){
        for(int i=0;i<samples.size();++i)samples[i].position[0]=(i<2)==increasing?359.:1.;
        samples[2].position[0]=NAN;
        samples[2].sparse=true; // A mixed-rate row has no actual position for this series.
        QVERIFY(crossings()>0);
        samples[2].sparse=false;
        QCOMPARE(crossings(),0);
    }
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

void GuiTests::dashboardDisplaysInsContinuityAndChecksumStats(){
    DebugDashboard dashboard;
    dashboard.setTask(DebugDashboard::InsAttitudeTask);
    auto *label=dashboard.findChild<QLabel *>("dashboardInsLinkStats");
    QVERIFY(label!=nullptr);

    tt::InsAttitudeStatus ok{100u,0.01,-0.02,1u,4u,true,true,500u,0u,0u,0u};
    dashboard.ingestInsAttitude(ok,1.0);
    dashboard.refresh(1.0,true);
    QVERIFY(label->text().contains(QStringLiteral("连续正常")));
    QVERIFY(label->text().contains(QStringLiteral("有效帧 500")));
    QVERIFY(label->text().contains(QStringLiteral("序号跳变 0")));
    QVERIFY(label->text().contains(QStringLiteral("校验错 0")));

    // Even when INS becomes invalid (e.g. checksum failures), counters stay visible and highlight anomaly.
    tt::InsAttitudeStatus bad{200u,0.0,0.0,1u,4u,false,true,500u,3u,2u,1u};
    dashboard.ingestInsAttitude(bad,1.1);
    dashboard.refresh(1.1,true);
    QVERIFY(label->text().contains(QStringLiteral("异常")));
    QVERIFY(label->text().contains(QStringLiteral("序号跳变 2")));
    QVERIFY(label->text().contains(QStringLiteral("重复 1")));
    QVERIFY(label->text().contains(QStringLiteral("校验错 3")));
}

void GuiTests::telemetryRecorderWritesTabSeparatedTxt(){
    QTemporaryDir dir;QVERIFY(dir.isValid());
    const QString path=dir.filePath("rs422_1_test.txt");
    TelemetryRecorder rec;
    QString err;
    QVERIFY2(rec.startRecording(path,&err),qPrintable(err));
    tt::Telemetry1kFrame f;
    f.counter=30;f.navStatus=4;f.insSequence=99;f.flags=7;f.tick=5000;
    f.gyroDps={{-12.5,34.25,-0.125}};f.rollDeg=1.25;f.pitchDeg=-2.5;
    f.encoderDeg={{12.3456789,345.6789012}};f.daVolts={{0.5,-1.25}};
    rec.processBytes(tt::encodeTelemetry1k(f));
    f.counter=31;f.tick=5001;
    rec.processBytes(tt::encodeTelemetry1k(f));
    rec.stopRecording();
    QCOMPARE(rec.recordedLines(),quint64(2));
    QFile file(path);QVERIFY(file.open(QIODevice::ReadOnly));
    const QString text=QString::fromUtf8(file.readAll()).remove(QChar(0xFEFF));
    const QStringList lines=text.split("\r\n",QString::SkipEmptyParts);
    QCOMPARE(lines.size(),3);
    const QStringList cols=lines[0].split('\t');
    QCOMPARE(cols.size(),17);
    QVERIFY(cols.contains(QStringLiteral("载体X轴角速度(°/s)")));
    QVERIFY(cols.contains(QStringLiteral("横滚角(°)")));
    QVERIFY(cols.contains(QStringLiteral("循环计数")));
    QVERIFY(cols.contains(QStringLiteral("CH0编码器角(°)")));
    QVERIFY(cols.contains(QStringLiteral("CH0_DA指令(V)")));
    const QStringList row1=lines[1].split('\t');
    QCOMPARE(row1.size(),17);
    QCOMPARE(row1[1],QStringLiteral("5000"));
    QCOMPARE(row1[2],QStringLiteral("30"));
    QCOMPARE(row1[8],QStringLiteral("-12.500000"));
    QCOMPARE(row1[11],QStringLiteral("1.250000"));
    QCOMPARE(row1[12],QStringLiteral("-2.500000"));
}

void GuiTests::telemetryRecorderSplitsFilesAtThreshold(){
    QTemporaryDir dir;QVERIFY(dir.isValid());
    const QString base=dir.filePath("rs422_split.txt");
    TelemetryRecorder rec;
    rec.setMaxFileBytes(520); // 每卷大约存 2~3 行，验证自动分卷与完整表头。
    QString err;
    QVERIFY2(rec.startRecording(base,&err),qPrintable(err));
    QByteArray batch;
    for(int i=0;i<8;++i){
        tt::Telemetry1kFrame f;
        f.counter=quint8(i);f.navStatus=4;f.insSequence=quint8(i);f.flags=7;f.tick=quint32(1000+i);
        f.gyroDps={{1.0,2.0,3.0}};f.rollDeg=0.1;f.pitchDeg=-0.2;
        f.encoderDeg={{1.0,2.0}};f.daVolts={{0.1,-0.1}};
        batch+=tt::encodeTelemetry1k(f);
    }
    rec.processBytes(batch);
    rec.stopRecording();
    QCOMPARE(rec.recordedLines(),quint64(8));
    QVERIFY(rec.filePart()>=3);
    int totalDataLines=0;
    for(int part=1;part<=rec.filePart();++part){
        const QString p=part==1?base:dir.filePath(QStringLiteral("rs422_split_%1.txt").arg(part,3,10,QChar('0')));
        QFile file(p);
        QVERIFY2(file.open(QIODevice::ReadOnly),qPrintable(p));
        const QString text=QString::fromUtf8(file.readAll()).remove(QChar(0xFEFF));
        const QStringList lines=text.split("\r\n",QString::SkipEmptyParts);
        QVERIFY(lines.size()>=2);
        QCOMPARE(lines[0].split('\t').size(),17);
        totalDataLines+=lines.size()-1;
    }
    QCOMPARE(totalDataLines,8);
}

QTEST_MAIN(GuiTests)
#include "gui_tests.moc"
