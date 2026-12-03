#pragma once
#include "protocol.h"
#include "plotwidget.h"
#include "displayaverage.h"
#include <QWidget>
#include <array>

class QLabel;
class QComboBox;
class QTableWidget;
class QFrame;

// Presentation and read-only statistics. This widget cannot issue motor commands.
class DebugDashboard : public QWidget {
    Q_OBJECT
    friend class GuiTests;
public:
    explicit DebugDashboard(QWidget *parent=nullptr);
    void reset();
    void setAxis(int axis);
    void setTask(int task);
    void ingestTelemetry(const tt::Telemetry &data,double hostTime);
    void ingestDisplay(const tt::DisplayData &data,double hostTime);
    void ingestDebug(const tt::DebugData &data,double hostTime);
    void ingestParameters(const tt::ActualParameters &data,double hostTime);
    void ingestOvershoot(const tt::OvershootStatus &data,double hostTime);
    void refresh(double hostTime,bool connected,bool simulated=false);
    void setWindow(double seconds);
    void setPaused(bool paused);
    void follow();
    void clearSelected();
    void clearAxis(int axis);
signals:
    void requestParameters();
    void requestTuning();
private:
    struct Row { tt::DebugData data; quint64 ms=0; int mode=-1; };
    struct PositionHold {
        double target=0;
        quint64 dropouts=0;
        qint64 arrivedSinceMs=-1;
        bool qualified=false;
    };
    struct PositionStatistics {
        quint64 count=0;
        double target=0;
        double mean=0,m2=0,minimum=0,maximum=0;
        bool latestValid=false,restartOnPosition=false;
    };
    struct Axis {
        QVector<Row> rows;
        QVector<PlotSample> plots;
        tt::ActualParameters parameters;
        tt::OvershootStatus overshoot;
        PositionHold positionHold;
        PositionStatistics positionStatistics;
        double lastDebug=-1,lastParameters=-1,lastStatus=-1;
        double lastOvershoot=-1;
        quint8 status=0;
        quint32 previousTick=0;
        quint64 elapsedMs=0;
        bool haveTick=false;
        tt::DisplayClock clock;
        tt::DisplayAverage numbers;
        double lastDisplay=-1;
        int task=0;
    };
    void updateTask();
    void appendPlot(Axis &axis,const PlotSample &sample);
    void updateStatistics(const Axis &axis,bool live,bool statusLive);
    void ingestPositionSample(Axis &axis,const Row &row,double hostTime,qint32 tickDelta);
    void updateOvershoot(const Axis &axis,double hostTime,bool connected);
    std::array<Axis,3> m_axes;
    int m_axis=0;
    QComboBox *m_task,*m_errorChoice;
    QLabel *m_axisTitle,*m_liveStatus,*m_parameterStatus,*m_parameterNote,*m_statisticsNote,*m_positionDropouts;
    std::array<QLabel *,4> m_values;
    QFrame *m_overshootCard;
    QLabel *m_overshootValue,*m_overshootInfo;
    QTableWidget *m_parameters,*m_statistics;
    PlotWidget *m_primary,*m_error,*m_dac;
};
