#pragma once
#include "protocol.h"
#include "plotwidget.h"
#include "displayaverage.h"
#include <QMainWindow>
#include <QSerialPort>
#include <QElapsedTimer>
#include <QFile>
#include <QQueue>
#include <QTimer>
#include <QSaveFile>

class QComboBox; class QDoubleSpinBox; class QCheckBox; class QLabel;
class QPlainTextEdit; class QPushButton; class QTableWidget; class QSpinBox;
class QTabBar; class QGroupBox; class DebugDashboard;
class MainWindow : public QMainWindow {
    Q_OBJECT
    friend class GuiTests;
public:
    explicit MainWindow(QWidget *parent=nullptr);
    ~MainWindow() override;
    void startDemo();
    void saveSmokeScreenshot(const QString &path);
protected:
    void closeEvent(QCloseEvent *) override;
private:
    tt::Profile profile() const;
    void buildUi();
    QWidget *buildControlTab();
    QWidget *buildTuningTab();
    QWidget *buildExtensionTab();
    QWidget *buildRateTestTab();
    void refreshRateTest();
    void requestPidStorage(int operation);
    void ingestPidStorage(const tt::PidStorageStatus &data);
    void refreshPidStorage();
    void ingestParameters(const tt::ActualParameters &data);
    void captureAction(int operation);
    bool startCaptureExport(const QString &path);
    void requestCaptureChunk();
    void ingestCapture(const tt::CaptureChunk &data);
    void finishCaptureExport(const QString &error=QString());
    QWidget *buildContractTab();
    QWidget *buildEncoderTab();
    void refreshPorts();
    void changeProfile();
    void connectSerial();
    void disconnectSerial();
    void receive(const QByteArray &bytes);
    void ingest(const tt::Telemetry &t);
    void ingestDisplay(const tt::DisplayData &data);
    void updateUi();
    void log(const QString &message);
    bool send(const QByteArray &bytes, const QString &description, bool priority=false);
    bool queueTx(const QByteArray &bytes, const QString &description, bool priority);
    void finishSubmittedWrite();
    void pumpTx();
    void completeReply(bool ok);
    void sendNumber(const QString &name, QDoubleSpinBox *value);
    void sendSimple(const QByteArray &command, const QString &description);
    tt::ControlContract contract() const;
    std::array<tt::AxisCommand,3> rawCommands() const;
    void updatePreview();
    bool binaryReady(bool requireMapping, QString *why) const;
    bool lockSession(QString *why);
    void setContractControlsEnabled(bool enabled);
    tt::ControlContract activeContract() const;
    bool motionReady(int axis, QString *why) const;
    bool directPositionCandidate(int axis) const;
    void sendBinaryAction(quint8 opcode,double p1,double p2,const QString &description,bool allAxes=false);
    void recordToggle();
    void stopRecording();
    void resetSession();
    void demoTick();
    void handleText(const QString &line);
    void ingestDebug(const tt::DebugData &data);
    void refreshPlanningReadback();
    void switchAxis(int axis);
    void saveAxisInputs();
    void refreshDebugView();

    QSerialPort m_serial;
    tt::Parser m_parser;
    QTimer m_uiTimer,m_demoTimer,m_txTimer;
    QTimer m_captureTimer,m_pidStoreTimer;
    struct PidStoreState { tt::PidStorageStatus data; double received=-1; };
    std::array<PidStoreState,3> m_pidStores;
    bool m_pidStorePending=false,m_pidStoreUncertain=false;
    quint32 m_pidStoreToken=0;
    int m_pidStoreAxis=0,m_pidStoreOperation=0;
    QLabel *m_pidStoreStatus,*m_pidStoreValues;
    QPushButton *m_pidStoreQuery,*m_pidStoreSave;
    QSaveFile m_captureFile;
    bool m_exporting=false;
    int m_exportAxis=0,m_exportRetries=0;
    quint32 m_exportId=0;
    quint16 m_exportNext=0,m_exportTotal=0;
    tt::CaptureChunk m_exportMetadata;
    QElapsedTimer m_clock;
    QVector<PlotSample> m_samples;
    std::array<tt::DisplayAverage,3> m_displayNumbers;
    tt::DisplayClock m_displayClock;
    double m_lastDisplay=-1,m_displayBaseHost=0;
    quint32 m_lastDisplayTick=0;
    quint64 m_displayGaps=0;
    bool m_numbersFromDisplay=false;
    struct PidValues { double p=.001,i=.02,d=0; };
    struct AxisState {
        double position=0,velocity=10,acc=10,velocityAcc=10,dec=10,jerk=10,vmax=10;
        std::array<PidValues,2> pid{{{.001,.02,0},{5,0,15}}};
        int pidLoop=0;
        bool extensions=false;
        QVector<PlotSample> debugSamples;
        tt::DebugData debugLatest;
        double lastDebug=-1;
        quint64 requiredFeedbackGeneration=0;
        tt::ActualParameters actual;
        double lastActual=-1;
        int rateShape=1;
        double rateJerk=10;
    };
    std::array<AxisState,3> m_axes;
    int m_selectedAxis=0;
    tt::Telemetry m_latest;
    double m_lastFeedback=-1;
    bool m_demo=false,m_haveFeedback=false,m_dirty=false;
    bool m_sessionLocked=false;
    tt::Profile m_sessionProfile=tt::Profile::Document;
    tt::ControlContract m_sessionContract;
    int m_sessionPosMap=0,m_sessionVelMap=0;
    quint64 m_feedbackGeneration=0;
    quint32 m_demoCounter=0;
    quint64 m_lastFrameCount=0,m_txBytes=0;
    double m_lastRateTime=0,m_frameRate=0;
    std::array<double,3> m_localTargets;
    QFile m_csv,m_raw,m_debugCsv,m_displayCsv;
    struct Pending { QByteArray bytes; QString description; };
    QQueue<Pending> m_queue;
    Pending m_pending;
    bool m_waiting=false,m_priorityAfterPending=false;
    qint64 m_writeOffset=0;

    QComboBox *m_profileBox,*m_port,*m_baud,*m_axis,*m_length,*m_negative,*m_posMap,*m_velMap;
    QTabBar *m_axisTabs;
    QGroupBox *m_planningGroup;
    QLabel *m_debugLegend,*m_extensionAxis,*m_controlAxisLabel;
    QLabel *m_actualValues,*m_captureStatus,*m_pidActual;
    QLabel *m_pidPendingStatus;
    DebugDashboard *m_dashboard=nullptr;
    QComboBox *m_rateShape,*m_captureMode;
    QDoubleSpinBox *m_rateJerk;
    QCheckBox *m_contractConfirmed,*m_mappingConfirmed,*m_pause,*m_hexLog;
    QCheckBox *m_extensions;
    QLabel *m_debugLabel;
    QLabel *m_planningValues[4],*m_planningState;
    QLabel *m_connection,*m_stats,*m_details,*m_pidInfo;
    QPushButton *m_open,*m_record;
    QDoubleSpinBox *m_pos,*m_vel,*m_acc,*m_velAcc,*m_dec,*m_jerk,*m_vmax,*m_p,*m_i,*m_d;
    QList<QPushButton *> m_legacyOnlyButtons;
    QWidget *m_legacyModePanel,*m_legacyQueryPanel;
    QComboBox *m_pidLoop;
    QTableWidget *m_feedback;
    QPlainTextEdit *m_log,*m_preview;
    QComboBox *m_rawOpcode[3];
    QDoubleSpinBox *m_rawP1[3],*m_rawP2[3];
    QSpinBox *m_encChannel,*m_encBits,*m_encDivider,*m_encPeriod;
    QComboBox *m_encProtocol;
    QCheckBox *m_encAuto,*m_encConfirm;
    PlotWidget *m_plots[4];
    PlotWidget *m_debugPlots[3];
};
