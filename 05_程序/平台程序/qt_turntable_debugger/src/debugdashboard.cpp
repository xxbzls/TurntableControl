#include "debugdashboard.h"
#include <QCheckBox>
#include <QComboBox>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <QGroupBox>
#include <cmath>
#include <algorithm>

namespace {
const QString dash=QStringLiteral("—");
constexpr quint32 positionCountsPerTurn=1u<<25;
constexpr quint16 encoderValidBits=(1u<<0)|(1u<<1)|(1u<<3);
constexpr quint16 encoderFaultBits=(1u<<4)|(1u<<9);
constexpr qint64 positionHoldQualificationMs=10000;
constexpr double insFreshSeconds=.5;
constexpr double insNumbersPeriodSeconds=1.0;
constexpr double insGapSeconds=.15;
constexpr int insPlotCapacity=16000;
constexpr int rollHoldMotionMode=10;
constexpr int parkingMotionMode=9;
constexpr quint8 axisMovingMask=0x10;
constexpr quint8 axisAlarmMask=0x80;
constexpr double displayMotionWindowSeconds=.12;
constexpr double displayMotionStartDeg=.018;
constexpr double displayMotionStopDeg=.010;
const QString meanVelocityHint=QStringLiteral("编码器平均速度取自主板基础反馈，按最近 1 秒的净位移计算。静止附近的往复运动可能相互抵消。");
constexpr double reportTargetRounding=0.0000051; // DF 单圈角度取整至 1e-5°。
QString number(double value,int digits=6){return std::isfinite(value)?QString::number(value,'f',digits):dash;}
void setStyleIfChanged(QWidget *w,const QString &css){if(w&&w->styleSheet()!=css)w->setStyleSheet(css);}
QTableWidget *table(int rows,int columns,QWidget *parent){
    auto *t=new QTableWidget(rows,columns,parent);t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setSelectionMode(QAbstractItemView::NoSelection);t->setFocusPolicy(Qt::NoFocus);
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    t->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);t->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    for(int r=0;r<rows;++r)for(int c=0;c<columns;++c){auto *item=new QTableWidgetItem(dash);item->setTextAlignment(Qt::AlignCenter);t->setItem(r,c,item);}
    return t;
}
}

DebugDashboard::DebugDashboard(QWidget *parent):QWidget(parent){
    setObjectName("debugDashboard");
    auto *layout=new QVBoxLayout(this);layout->setContentsMargins(6,4,6,4);layout->setSpacing(5);
    auto *taskRow=new QHBoxLayout;layout->addLayout(taskRow);
    m_axisTitle=new QLabel; m_axisTitle->setStyleSheet("font-size:16px;font-weight:600;color:#173b61");taskRow->addWidget(m_axisTitle);
    taskRow->addStretch();taskRow->addWidget(new QLabel(QStringLiteral("观察任务")));
    m_task=new QComboBox;m_task->setObjectName("debugTask");m_task->addItems({QStringLiteral("位置调试"),QStringLiteral("速度调试"),QStringLiteral("姿态监控")});taskRow->addWidget(m_task);
    m_errorChoice=new QComboBox;m_errorChoice->setObjectName("positionErrorChoice");m_errorChoice->addItems({QStringLiteral("看规划跟踪误差"),QStringLiteral("看最终位置残差")});taskRow->addWidget(m_errorChoice);
    m_motionCards=new QWidget;layout->addWidget(m_motionCards);
    auto *cards=new QHBoxLayout(m_motionCards);cards->setContentsMargins(0,0,0,0);
    const QStringList names={QStringLiteral("角度（1秒平均）/ °"),QStringLiteral("速度（1秒平均）/ °/s"),QStringLiteral("最终位置残差 / °"),QStringLiteral("DA电压指令 / V"),QStringLiteral("本次最大超调 / 角秒")};
    for(int i=0;i<names.size();++i){auto *card=new QFrame;card->setStyleSheet("QFrame{background:#edf3f9;border-radius:5px;}");auto *box=new QVBoxLayout(card);box->setContentsMargins(8,3,8,3);box->setSpacing(1);
        auto *label=new QLabel(names[i]);label->setStyleSheet("color:#52677c;border:0");box->addWidget(label);
        auto *value=new QLabel(dash);value->setStyleSheet("font-size:20px;font-weight:600;color:#173b61;border:0");
        value->setTextInteractionFlags(Qt::TextSelectableByMouse);box->addWidget(value);cards->addWidget(card,1);
        if(i<int(m_values.size())){
            m_values[i]=value;value->setObjectName(QString("dashboardValue%1").arg(i));
        }else{
            m_overshootCard=card;card->setObjectName("dashboardOvershootCard");
            m_overshootValue=value;value->setObjectName("dashboardOvershootValue");
            m_overshootInfo=new QLabel;m_overshootInfo->setObjectName("dashboardOvershootInfo");
            m_overshootInfo->setStyleSheet("color:#52677c;border:0");box->addWidget(m_overshootInfo);
        }
    }
    m_attitudeReadouts=new QWidget;
    m_values[1]->setToolTip(meanVelocityHint);
    m_attitudeReadouts->setObjectName("dashboardAttitudeReadouts");
    auto *sourceColumns=new QHBoxLayout(m_attitudeReadouts);
    sourceColumns->setContentsMargins(0,0,0,0);
    sourceColumns->setSpacing(8);
    layout->addWidget(m_attitudeReadouts);

    auto *insReadout=new QFrame;
    insReadout->setObjectName("dashboardInsReadout");
    insReadout->setMinimumWidth(166);
    insReadout->setStyleSheet("QFrame#dashboardInsReadout{background:#edf3f9;border-radius:5px;}");
    auto *insColumn=new QVBoxLayout(insReadout);
    insColumn->setContentsMargins(10,6,10,6);
    insColumn->setSpacing(4);
    auto *insHeading=new QLabel(QStringLiteral("惯导姿态"));
    insHeading->setStyleSheet("color:#173b61;font-weight:600");
    insColumn->addWidget(insHeading);
    m_insValues=new QLabel;
    m_insValues->setObjectName("dashboardInsValues");
    m_insValues->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_insValues->setToolTip(QStringLiteral("数字每秒显示一次最新的有效惯导姿态。"));
    m_insValues->setStyleSheet("color:#173b61;font-size:16px;font-weight:600");
    m_insValues->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    m_insValues->setWordWrap(true);
    insColumn->addWidget(m_insValues,1);
    m_insLinkStats=new QLabel(QStringLiteral("RS422-3 惯导接收：等待统计"));
    m_insLinkStats->setObjectName("dashboardInsLinkStats");
    m_insLinkStats->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_insLinkStats->setWordWrap(true);
    m_insLinkStats->setStyleSheet("color:#52677c;font-size:11px");
    m_insLinkStats->setToolTip(QStringLiteral("主板 RS422-3 实时统计：有效帧含重复帧；序号跳变/重复反映连续性，校验错反映累加和错误。"));
    insColumn->addWidget(m_insLinkStats);
    sourceColumns->addWidget(insReadout,1);

    m_platformAxisReadouts=new QFrame;
    m_platformAxisReadouts->setObjectName("dashboardPlatformAxisReadouts");
    m_platformAxisReadouts->setStyleSheet("QFrame#dashboardPlatformAxisReadouts{background:#edf3f9;border-radius:5px;}");
    auto *axisReadouts=new QGridLayout(m_platformAxisReadouts);
    axisReadouts->setContentsMargins(10,6,10,6);
    axisReadouts->setVerticalSpacing(2);
    axisReadouts->setColumnStretch(1,1);
    axisReadouts->setColumnStretch(2,1);
    auto *encoderHeading=new QLabel(QStringLiteral("编码器反馈（1 秒平均）"));
    encoderHeading->setStyleSheet("color:#173b61;font-weight:600");
    axisReadouts->addWidget(encoderHeading,0,0,1,3);
    axisReadouts->addWidget(new QLabel(QStringLiteral("执行轴")),1,0);
    axisReadouts->addWidget(new QLabel(QStringLiteral("角度 / °")),1,1,Qt::AlignRight);
    axisReadouts->addWidget(new QLabel(QStringLiteral("速度 / °/s")),1,2,Qt::AlignRight);
    for(int axis:{0,2}){
        const int row=axis/2;
        auto *axisLabel=new QLabel(m_axisNames[row]);
        axisLabel->setStyleSheet("color:#52677c");
        axisReadouts->addWidget(axisLabel,row+2,0);
        m_platformAxisLabels[row]=axisLabel;
        for(int column=0;column<2;++column){
            auto *value=new QLabel(dash);
            value->setTextInteractionFlags(Qt::TextSelectableByMouse);
            value->setStyleSheet("color:#173b61;font-size:16px;font-weight:600");
            axisReadouts->addWidget(value,row+2,column+1,Qt::AlignRight);
            m_platformAxisValues[row][column]=value;
            if(column==1)value->setToolTip(meanVelocityHint);
        }
    }
    sourceColumns->addWidget(m_platformAxisReadouts,2);
    m_liveStatus=new QLabel;m_liveStatus->setObjectName("dashboardLiveStatus");m_liveStatus->setWordWrap(true);layout->addWidget(m_liveStatus);
    auto *options=new QHBoxLayout;
    auto *parameterDisclosure=new QToolButton;
    parameterDisclosure->setObjectName("dashboardParameterDisclosure");
    parameterDisclosure->setText(QStringLiteral("主板参数"));
    parameterDisclosure->setToolTip(QStringLiteral("展开主板实际参数、读取和调整入口"));
    parameterDisclosure->setCheckable(true);
    parameterDisclosure->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    parameterDisclosure->setArrowType(Qt::RightArrow);
    options->addWidget(parameterDisclosure);
    options->addStretch();
    auto *showDa=new QCheckBox(QStringLiteral("显示 DA 曲线"));
    showDa->setObjectName("dashboardShowDa");
    options->addWidget(showDa);
    layout->addLayout(options);

    auto *parameters=new QGroupBox(QStringLiteral("主板实际参数（回读）"));
    parameters->setObjectName("dashboardParameterBody");
    auto *parameterLayout=new QVBoxLayout(parameters);parameterLayout->setContentsMargins(7,6,7,6);parameterLayout->setSpacing(3);layout->addWidget(parameters);
    parameters->hide();
    connect(parameterDisclosure,&QToolButton::toggled,this,[parameterDisclosure,parameters](bool expanded){
        parameterDisclosure->setArrowType(expanded?Qt::DownArrow:Qt::RightArrow);
        parameters->setVisible(expanded);
    });
    auto *parameterRow=new QHBoxLayout;m_parameterStatus=new QLabel;m_parameterStatus->setObjectName("dashboardParameterStatus");parameterRow->addWidget(m_parameterStatus,1);
    auto *query=new QPushButton(QStringLiteral("读取参数"));query->setObjectName("dashboardQueryParameters");parameterRow->addWidget(query);connect(query,&QPushButton::clicked,this,&DebugDashboard::requestParameters);
    auto *tune=new QPushButton(QStringLiteral("调整参数"));parameterRow->addWidget(tune);connect(tune,&QPushButton::clicked,this,&DebugDashboard::requestTuning);parameterLayout->addLayout(parameterRow);
    m_parameters=table(2,7,this);m_parameters->setObjectName("dashboardActualParameters");m_parameters->setHorizontalHeaderLabels({"P","I","D",QStringLiteral("速度上限 °/s"),QStringLiteral("加速度 °/s²"),QStringLiteral("减速度 °/s²"),QStringLiteral("jerk °/s³")});
    m_parameters->setVerticalHeaderLabels({QStringLiteral("速度环"),QStringLiteral("位置环")});m_parameters->horizontalHeader()->setFixedHeight(26);m_parameters->verticalHeader()->setDefaultSectionSize(26);m_parameters->setFixedHeight(80);parameterLayout->addWidget(m_parameters);
    m_parameterNote=new QLabel;m_parameterNote->setWordWrap(true);m_parameterNote->setStyleSheet("color:#617287;font-size:11px");parameterLayout->addWidget(m_parameterNote);
    m_statisticsPanel=new QGroupBox(QStringLiteral("稳态统计"));auto *statLayout=new QVBoxLayout(m_statisticsPanel);statLayout->setContentsMargins(7,4,7,4);statLayout->setSpacing(2);layout->addWidget(m_statisticsPanel);
    m_statistics=table(1,5,this);m_statistics->setObjectName("dashboardStatistics");m_statistics->verticalHeader()->hide();m_statistics->horizontalHeader()->setFixedHeight(24);m_statistics->verticalHeader()->setDefaultSectionSize(26);m_statistics->setFixedHeight(52);statLayout->addWidget(m_statistics);
    QFont metricFont=m_statistics->font();metricFont.setPointSize(11);metricFont.setBold(true);for(int c=0;c<5;++c)m_statistics->item(0,c)->setFont(metricFont);
    auto *statisticsInfo=new QHBoxLayout;
    m_statisticsNote=new QLabel;m_statisticsNote->setObjectName("dashboardStatisticsNote");m_statisticsNote->setWordWrap(true);statisticsInfo->addWidget(m_statisticsNote,3,Qt::AlignTop);
    m_positionDropouts=new QLabel;
    m_positionDropouts->setObjectName("dashboardPositionDropouts");
    m_positionDropouts->setToolTip(QStringLiteral("依据主板 D0 到位标志。当前轴在同一目标连续到位满 10 秒后开始计数，每次从已到位变为未到位计一次。重新规划、退出位置闭环或重连后重新统计。"));
    m_positionDropouts->setWordWrap(true);
    statisticsInfo->addWidget(m_positionDropouts,2,Qt::AlignTop);
    statLayout->addLayout(statisticsInfo);
    m_primary=new PlotWidget(PlotWidget::Position);m_error=new PlotWidget(PlotWidget::Error);m_dac=new PlotWidget(PlotWidget::Auxiliary);
    m_primary->setObjectName("dashboardPrimaryPlot");
    m_error->setObjectName("dashboardErrorPlot");
    m_dac->setObjectName("dashboardDaPlot");
    for(auto *plot:{m_primary,m_error,m_dac}){plot->setMinimumHeight(130);plot->setRelativeTime(true);plot->setToolTip(QStringLiteral("横轴为当前轴设备相对时间(s)，不使用USB到达间隔；滚轮缩放，左键拖动查看历史。"));}
    layout->addWidget(m_primary,3);
    layout->addWidget(m_error,2);
    layout->addWidget(m_dac,2);
    m_dac->hide();
    connect(showDa,&QCheckBox::toggled,m_dac,&QWidget::setVisible);
    m_dac->setTitle(QStringLiteral("DA电压指令 / V"));m_dac->setSeriesNames({QStringLiteral("本轴DA指令"),"",""});m_dac->setAxisVisible(1,false);m_dac->setAxisVisible(2,false);
    connect(m_task,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](int task){m_axes[m_axis].task=task;updateTask();});
    connect(m_errorChoice,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{updateTask();});
    setAxis(0);refresh(0,false);
}

void DebugDashboard::reset(){for(auto &axis:m_axes)axis=Axis{};clearInsAttitude();setAxis(m_axis);refresh(0,false);}
void DebugDashboard::setAxis(int axis){
    if(axis!=0&&axis!=2)return;m_axis=axis;
    {const QSignalBlocker block(m_task);m_task->setCurrentIndex(m_axes[axis].task);}
    m_dac->setSamples(&m_axes[axis].plots);
    updateTask();
}
void DebugDashboard::setTask(int task){if(task>=PositionTask&&task<=InsAttitudeTask)m_task->setCurrentIndex(task);}
void DebugDashboard::setAxisLabels(const QString &ch0Name,const QString &ch2Name){
    if(m_axisNames[0]==ch0Name&&m_axisNames[1]==ch2Name)return;
    m_axisNames[0]=ch0Name;
    m_axisNames[1]=ch2Name;
    if(m_platformAxisLabels[0])m_platformAxisLabels[0]->setText(ch0Name);
    if(m_platformAxisLabels[1])m_platformAxisLabels[1]->setText(ch2Name);
    if(m_axisTitle)m_axisTitle->setText(m_axisNames[m_axis==0?0:1]);
}
void DebugDashboard::updateTask(){
    const bool attitude=m_task->currentIndex()==InsAttitudeTask;
    const bool velocity=m_task->currentIndex()==VelocityTask;
    m_axisTitle->setText(m_axisNames[m_axis==0?0:1]);
    m_axisTitle->setVisible(!attitude);
    m_motionCards->setVisible(!attitude);
    m_attitudeReadouts->setVisible(attitude);
    m_statisticsPanel->setVisible(!attitude);
    m_errorChoice->setVisible(!velocity&&!attitude);
    m_positionDropouts->setVisible(!velocity&&!attitude);
    m_overshootCard->setVisible(!velocity&&!attitude);
    const auto *samples=attitude?&m_insPlots:&m_axes[m_axis].plots;
    const QString plotHint=attitude?QStringLiteral("横轴为主板惯导采样相对时间（秒）；滚轮缩放，左键拖动查看历史。"):
        QStringLiteral("横轴为当前轴设备相对时间（秒）；滚轮缩放，左键拖动查看历史。");
    for(auto *plot:{m_primary,m_error}){
        plot->setSamples(samples);
        plot->setFollow(true);
        plot->setToolTip(plotHint);
    }
    m_primary->setField(velocity?PlotWidget::Velocity:PlotWidget::Position);
    m_primary->setTitle(attitude?QStringLiteral("惯导横滚 / °"):
        velocity?QStringLiteral("速度给定与实际速度 / °/s"):QStringLiteral("参考位置与实际位置 / °（单圈角度）"));
    m_primary->setSeriesNames(attitude?QStringList{}:
        velocity?QStringList{QStringLiteral("速度给定"),QStringLiteral("速度显示均值"),QStringLiteral("规划速度")}:
        QStringList{QStringLiteral("位置显示均值"),QStringLiteral("参考位置"),QStringLiteral("最终目标")});
    m_primary->setAxisVisible(1,!attitude);
    m_primary->setAxisVisible(2,!attitude&&!velocity);
    const int errorSeries=attitude?1:(velocity?2:m_errorChoice->currentIndex());
    m_error->setField(attitude?PlotWidget::Position:PlotWidget::Error);
    for(int i=0;i<3;++i)m_error->setAxisVisible(i,i==errorSeries);
    m_error->setTitle(attitude?QStringLiteral("惯导俯仰 / °"):
        velocity?QStringLiteral("速度误差：给定－实时 / °/s"):(errorSeries==0?QStringLiteral("规划跟踪误差：参考－实际 / °"):QStringLiteral("最终位置残差：目标－实际 / °")));
    m_error->setSeriesNames(attitude?QStringList{}:
        QStringList{QStringLiteral("规划跟踪误差"),QStringLiteral("最终位置残差"),QStringLiteral("速度误差")});
    m_task->setToolTip(attitude?QStringLiteral("横滚和俯仰来自同一惯导帧，各自使用独立的纵轴。曲线采用主板采样时间，断流区间不补点。"):
        velocity?QStringLiteral("先看速度是否跟上给定，再看恒速误差与波动，最后看DA是否持续顶限或周期摆动。位置/速度显示曲线用D7的10ms均值、100Hz采样；上方数字为1秒平均。误差与稳态统计仍取原始D0，不用显示均值判定控制精度。"):
        QStringLiteral("运动中看参考与实际是否重合、是否超调；停稳后看最终残差与到位状态。位置显示曲线为10ms均值，上方角度为1秒平均；均为单圈角度，跨过0°/360°时连接相邻点。跟踪/最终误差仍用原始D0数据。"));
    m_statistics->setHorizontalHeaderLabels({velocity?QStringLiteral("平均速度误差 °/s"):QStringLiteral("稳态平均残差 °"),velocity?QStringLiteral("标准差 °/s"):QStringLiteral("标准差 °"),velocity?QStringLiteral("RMS误差 °/s"):QStringLiteral("RMS残差 °"),velocity?QStringLiteral("最大绝对误差 °/s"):QStringLiteral("最大绝对残差 °"),velocity?QStringLiteral("峰峰值 °/s"):QStringLiteral("峰峰值 °")});
}
void DebugDashboard::ingestTelemetry(const tt::Telemetry &data,double hostTime){
    for(int a:{0,2}){
        auto &axis=m_axes[a];
        // The 44-byte packet reports net encoder travel over the board's rolling
        // one-second window. Sparse D0 samples can alias individual encoder steps.
        const bool valid=data.hasStatus&&!data.legacy&&data.hasVelocity[a]&&
            !(data.status[a]&axisAlarmMask)&&std::isfinite(data.velocity[a]);
        axis.lastMeanVelocityTime=valid?hostTime:-1;
        if(valid)axis.meanVelocity=data.velocity[a];
        if(!data.hasStatus)continue;
        const int mode=data.status[a]&15;
        const bool newMode=axis.lastStatus<0||mode!=(axis.status&15);
        if(newMode){
            if(mode==rollHoldMotionMode)axis.task=InsAttitudeTask;
            else if(mode==0||mode==1)axis.task=mode;
            if(a==m_axis)setTask(axis.task);
        }
        if(mode!=0||!(data.status[a]&32)||(data.status[a]&128))
            axis.positionHold={};
        else if(axis.lastStatus>=0&&hostTime-axis.lastStatus>.5)
            axis.positionHold.arrivedSinceMs=-1;
        if(mode!=0||!(data.status[a]&32))axis.positionStatistics.restartOnPosition=true;
        // Estimate movement for display from a short span of encoder angles in
        // stabilization/parking. Keep the original status for all control checks.
        const bool useMotionDisplay=(mode==rollHoldMotionMode||mode==parkingMotionMode)&&
            !(data.status[a]&axisAlarmMask)&&std::isfinite(data.position[a]);
        if(newMode||!useMotionDisplay||axis.motionSamples.isEmpty()||
           hostTime<axis.lastStatus||hostTime-axis.lastStatus>.25){
            axis.motionSamples.clear();
            axis.displayMoving=(data.status[a]&axisMovingMask)!=0;
        }
        if(useMotionDisplay){
            auto &samples=axis.motionSamples;
            if(!samples.isEmpty()&&hostTime==samples.last().time)samples.last().position=data.position[a];
            else samples.append({hostTime,data.position[a]});
            while(samples.size()>1&&hostTime-samples[1].time>=displayMotionWindowSeconds)samples.removeFirst();
            double minimum=0.0,maximum=0.0;
            for(const auto &sample:samples){
                const double offset=tt::wrap180(sample.position-data.position[a]);
                minimum=qMin(minimum,offset);
                maximum=qMax(maximum,offset);
            }
            const double span=maximum-minimum;
            if(span>=displayMotionStartDeg)axis.displayMoving=true;
            else if(span<=displayMotionStopDeg&&hostTime-samples.first().time>=displayMotionWindowSeconds)
                axis.displayMoving=false;
        }
        axis.status=data.status[a];axis.lastStatus=hostTime;}
}
quint8 DebugDashboard::displayStatus(int axis) const{
    const auto &readback=m_axes[axis];
    if(readback.motionSamples.isEmpty())return readback.status;
    return quint8((readback.status&~axisMovingMask)|(readback.displayMoving?axisMovingMask:0));
}
void DebugDashboard::clearInsAttitude(){
    m_insPlots.clear();
    m_insClock={};
    m_insLatest={};
    m_lastInsFrame=m_lastInsNumbers=-1;
    m_insGap=false;
}
void DebugDashboard::ingestInsAttitude(const tt::InsAttitudeStatus &data,double hostTime){
    if(data.hasLinkStats){
        m_insLatest.hasLinkStats=true;
        m_insLatest.rxFrames=data.rxFrames;
        m_insLatest.checksumErrors=data.checksumErrors;
        m_insLatest.sequenceGaps=data.sequenceGaps;
        m_insLatest.duplicates=data.duplicates;
    }
    if(!data.valid||!std::isfinite(data.rollDeg)||!std::isfinite(data.pitchDeg)){
        m_lastInsFrame=hostTime;
        m_insLatest.valid=false;
        m_insGap=true;
        return;
    }
    const double time=m_insClock.map(data.tick)*.001;
    if(m_insClock.reset){m_insPlots.clear();m_lastInsNumbers=-1;}
    if(!m_insPlots.isEmpty()){
        const double lastTime=m_insPlots.last().time;
        if(time<=lastTime)return;
        if(m_insGap||time-lastTime>insGapSeconds){
            PlotSample gap;gap.time=(lastTime+time)*.5;gap.position.fill(NAN);
            m_insPlots.append(gap);
        }
    }
    PlotSample sample;sample.time=time;sample.position={{data.rollDeg,data.pitchDeg,NAN}};
    m_insPlots.append(sample);
    if(m_insPlots.size()>insPlotCapacity)m_insPlots.remove(0,1000);
    m_insLatest=data;
    m_lastInsFrame=hostTime;
    m_insGap=false;
}
void DebugDashboard::ingestParameters(const tt::ActualParameters &data,double hostTime){
    if(data.axis!=0&&data.axis!=2)return;auto &axis=m_axes[data.axis];
    if(axis.lastParameters<0||axis.parameters.revision!=data.revision||axis.parameters.value!=data.value)axis.rows.clear();
    axis.parameters=data;axis.lastParameters=hostTime;
}
void DebugDashboard::ingestDebug(const tt::DebugData &data,double hostTime){
    if(data.axis!=0&&data.axis!=2)return;auto &axis=m_axes[data.axis];
    if(axis.haveTick&&data.tick==axis.previousTick)return;
    const qint32 tickDelta=axis.haveTick?qint32(data.tick-axis.previousTick):0;
    const qint64 ms=axis.clock.map(data.tick);
    if(axis.clock.reset){
        axis.rows.clear();axis.plots.clear();axis.numbers.clear();axis.lastDisplay=-1;axis.positionHold={};
        axis.lastMeanVelocityTime=-1;
        if(tickDelta<0)axis.positionStatistics={};
    }
    else if(tickDelta<0)return;
    axis.haveTick=true;axis.previousTick=data.tick;axis.elapsedMs=quint64(qMax(qint64(0),ms));
    Row row;row.data=data;row.ms=axis.elapsedMs;row.mode=axis.lastStatus>=0&&hostTime-axis.lastStatus<=.5&&!(axis.status&128)?(axis.status&15):-1;
    ingestPositionSample(axis,row,hostTime,tickDelta);
    axis.rows.append(row);if(axis.rows.size()>2000)axis.rows.remove(0,500);axis.lastDebug=hostTime;
    const double angle=data.rawPosition[data.axis]*360./33554432.;
    const bool fast=axis.lastDisplay>=0&&hostTime-axis.lastDisplay<=.5;
    if(!fast)axis.numbers.append(ms,angle,data.velocity[data.axis]);
    // D0 remains raw for errors/statistics. D7 replaces only displayed actuals.
    auto singleTurn=[](double value){value=std::fmod(value,360.);return value<0?value+360.:value;};
    PlotSample p;p.time=ms*.001;p.position={{singleTurn(angle),singleTurn(data.referencePosition),singleTurn(data.target)}};
    p.velocity={{data.command,data.velocity[data.axis],data.referenceVelocity}};
    p.error={{tt::wrap180(data.referencePosition-angle),tt::wrap180(data.target-angle),data.command-data.velocity[data.axis]}};p.auxiliary={{data.output,NAN,NAN}};
    if(fast){p.sparse=true;p.position[0]=NAN;p.velocity[1]=NAN;}
    appendPlot(axis,p);
}
void DebugDashboard::ingestPositionSample(Axis &axis,const Row &row,double hostTime,qint32 tickDelta){
    auto &hold=axis.positionHold;
    auto &stats=axis.positionStatistics;
    const auto &data=row.data;
    stats.latestValid=false;
    if(!data.enabled||row.mode>0)stats.restartOnPosition=true;
    if(data.busy||!data.enabled||data.watchdog||row.mode>0||(axis.status&128)||
       std::abs(tt::wrap180(data.target-hold.target))>1.e-6)hold={};
    if(row.mode!=0||!(axis.status&32)||!data.enabled||data.watchdog||!std::isfinite(data.target)){
        hold.arrivedSinceMs=-1;
        return;
    }
    if(stats.restartOnPosition||data.busy||(stats.count&&std::abs(tt::wrap180(data.target-stats.target))>1.e-6))
        stats={};
    const quint32 raw=data.rawPosition[data.axis];
    if(data.busy||(data.encoderStatus&(encoderValidBits|encoderFaultBits))!=encoderValidBits||raw>=positionCountsPerTurn){
        hold.arrivedSinceMs=-1;
        return;
    }
    const bool continuous=axis.lastDebug>=0&&hostTime-axis.lastDebug<=.5&&tickDelta>0&&tickDelta<=500;
    if(!continuous)hold.arrivedSinceMs=-1;
    hold.target=data.target;
    if(data.inPosition){
        const qint64 ms=qint64(row.ms);
        if(hold.arrivedSinceMs<0)hold.arrivedSinceMs=ms;
        if(ms-hold.arrivedSinceMs>=positionHoldQualificationMs)hold.qualified=true;
    }else{
        if(hold.qualified&&hold.arrivedSinceMs>=0)++hold.dropouts;
        hold.arrivedSinceMs=-1;
    }
    // Before qualification, all settling samples are excluded. Once started,
    // the same target's valid feedback still contributes during a dropout.
    if(!stats.count&&!hold.qualified)return;
    const double error=tt::wrap180(data.target-double(raw)*360./positionCountsPerTurn);
    if(!stats.count){
        stats.target=data.target;
        stats.minimum=stats.maximum=error;
    }
    ++stats.count;
    const double delta=error-stats.mean;
    stats.mean+=delta/double(stats.count);
    stats.m2+=delta*(error-stats.mean);
    stats.minimum=qMin(stats.minimum,error);stats.maximum=qMax(stats.maximum,error);
    stats.latestValid=true;
}
void DebugDashboard::appendPlot(Axis &axis,const PlotSample &p){
    auto where=std::upper_bound(axis.plots.begin(),axis.plots.end(),p.time,
        [](double t,const PlotSample &v){return t<v.time;});
    axis.plots.insert(int(where-axis.plots.begin()),p);
    if(axis.plots.size()>65000)axis.plots.remove(0,5000);
}
void DebugDashboard::ingestDisplay(const tt::DisplayData &data,double hostTime){
    for(int a:{0,2}){
        auto &axis=m_axes[a];const qint64 ms=axis.clock.map(data.tick);
        if(axis.clock.reset){
            if(axis.haveTick&&qint32(data.tick-axis.previousTick)<0)axis.positionStatistics={};
            axis.rows.clear();axis.plots.clear();axis.numbers.clear();axis.haveTick=false;axis.positionHold={};
            axis.lastMeanVelocityTime=-1;
        }
        if(axis.lastDisplay<0||hostTime-axis.lastDisplay>.5)axis.numbers.clear();
        axis.lastDisplay=hostTime;axis.numbers.append(ms,data.position[a],data.velocity[a]);
        axis.status=data.status[a];axis.lastStatus=hostTime;
        if((axis.status&15)!=0||!(axis.status&32)||(axis.status&128))axis.positionHold={};
        if((axis.status&15)!=0||!(axis.status&32))axis.positionStatistics.restartOnPosition=true;
        PlotSample p;p.time=ms*.001;p.sparse=true;
        p.position.fill(NAN);p.velocity.fill(NAN);p.error.fill(NAN);p.auxiliary.fill(NAN);
        p.position[0]=data.position[a];p.velocity[1]=data.velocity[a];
        appendPlot(axis,p);
    }
}
void DebugDashboard::ingestOvershoot(const tt::OvershootStatus &data,double hostTime){
    if(data.axis!=1&&data.axis!=3)return;
    auto &axis=m_axes[data.axis-1];
    auto &hold=axis.positionHold;
    auto &stats=axis.positionStatistics;
    using State=tt::OvershootState;
    if(axis.lastOvershoot>=0){
        if(data.state==State::None&&axis.overshoot.state!=State::None){
            hold={};stats={};
        }
        else if(data.state!=State::None&&(data.moveId!=axis.overshoot.moveId||axis.overshoot.state==State::None)){
            const bool repeatedTarget=axis.overshoot.state!=State::None&&
                std::abs(tt::wrap180(data.target-axis.overshoot.target))<=reportTargetRounding;
            // A D0 for a changed target can precede its DF report.
            if(repeatedTarget||std::abs(tt::wrap180(data.target-hold.target))>reportTargetRounding)hold={};
            if(repeatedTarget||std::abs(tt::wrap180(data.target-stats.target))>reportTargetRounding)stats={};
        }
    }
    axis.overshoot=data;axis.lastOvershoot=hostTime;
}
void DebugDashboard::updateOvershoot(const Axis &axis,double hostTime,bool connected){
    using State=tt::OvershootState;
    const auto &data=axis.overshoot;
    QString state,detail;
    if(axis.lastOvershoot<0){
        m_overshootValue->setText(dash);
        state=QStringLiteral("等待主板统计");
    }else if(data.state==State::None){
        m_overshootValue->setText(dash);
        state=QStringLiteral("等待有效定位");
    }else{
        m_overshootValue->setText(number(data.peakArcseconds,3));
        switch(data.state){
        case State::Tracking: state=QStringLiteral("统计中");break;
        case State::Complete: state=QStringLiteral("已锁定");break;
        case State::Interrupted: state=QStringLiteral("已中断");break;
        case State::FeedbackGap: state=QStringLiteral("反馈中断");break;
        case State::None: break;
        }
        if(!connected||hostTime-axis.lastOvershoot>2.5)state+=QStringLiteral(" · 历史");
        detail=QStringLiteral("目标 %1° · 本次定位 #%2\n").arg(number(data.target,5)).arg(data.moveId);
    }
    m_overshootInfo->setText(state);
    m_overshootCard->setToolTip(detail+QStringLiteral("主板每 1 ms 更新越过目标的最大角度。连续到位 1 秒后锁定；中断时显示已采样的峰值。"));
}
void DebugDashboard::refresh(double hostTime,bool connected,bool simulated){
    const auto &axis=m_axes[m_axis];const bool live=connected&&axis.lastDebug>=0&&hostTime-axis.lastDebug<=.5;
    const auto speedText=[hostTime,connected](const Axis &shaft){
        const double age=hostTime-shaft.lastMeanVelocityTime;
        return connected&&shaft.lastMeanVelocityTime>=0&&age>=0&&age<=.5?number(shaft.meanVelocity):dash;
    };
    const bool attitude=m_task->currentIndex()==InsAttitudeTask;
    if(attitude){
        const bool fresh=connected&&m_lastInsFrame>=0&&hostTime-m_lastInsFrame<=insFreshSeconds;
        if(!fresh||!m_insLatest.valid){
            m_lastInsNumbers=-1;
            const QString message=m_lastInsFrame<0?QStringLiteral("等待主板惯导姿态数据"):
                fresh?QStringLiteral("惯导姿态暂不可用"):QStringLiteral("惯导反馈已超时，曲线为历史数据");
            if(m_insValues->text()!=message)m_insValues->setText(message);
        }else if(m_lastInsNumbers<0||hostTime-m_lastInsNumbers>=insNumbersPeriodSeconds){
            m_lastInsNumbers=hostTime;
            m_insValues->setText(QStringLiteral("横滚 %1°\n俯仰 %2°").arg(number(m_insLatest.rollDeg),number(m_insLatest.pitchDeg)));
        }
        if(!fresh){
            const QString msg=m_lastInsFrame<0?QStringLiteral("RS422-3 惯导接收：等待统计"):
                QStringLiteral("RS422-3 惯导接收：反馈超时（历史）");
            if(m_insLinkStats->text()!=msg)m_insLinkStats->setText(msg);
            setStyleIfChanged(m_insLinkStats,"color:#a45b1b;font-size:11px");
        }else if(!m_insLatest.hasLinkStats){
            const QString msg=QStringLiteral("RS422-3 惯导接收统计：旧版主板固件未上报");
            if(m_insLinkStats->text()!=msg)m_insLinkStats->setText(msg);
            setStyleIfChanged(m_insLinkStats,"color:#52677c;font-size:11px");
        }else{
            const bool linkFault=m_insLatest.checksumErrors>0||m_insLatest.sequenceGaps>0||m_insLatest.duplicates>0;
            const QString msg=QStringLiteral("RS422-3 惯导：%1 | 有效帧 %2 | 序号跳变 %3 | 重复 %4 | 校验错 %5")
                .arg(linkFault?QStringLiteral("异常"):QStringLiteral("连续正常"))
                .arg(m_insLatest.rxFrames)
                .arg(m_insLatest.sequenceGaps)
                .arg(m_insLatest.duplicates)
                .arg(m_insLatest.checksumErrors);
            if(m_insLinkStats->text()!=msg)m_insLinkStats->setText(msg);
            setStyleIfChanged(m_insLinkStats,linkFault?"color:#b54728;font-size:11px;font-weight:600":"color:#176b50;font-size:11px");
        }
        for(int shaft:{0,2}){
            const auto &readback=m_axes[shaft];
            const double received=qMax(readback.lastDisplay,readback.lastDebug);
            const bool current=connected&&received>=0&&hostTime-received<=.5;
            const auto &values=m_platformAxisValues[shaft/2];
            values[0]->setText(current?number(readback.numbers.position()):dash);
            values[1]->setText(speedText(readback));
        }
    }
    updateOvershoot(axis,hostTime,connected);
    const bool displayLive=connected&&axis.lastDisplay>=0&&hostTime-axis.lastDisplay<=.5;
    const bool statusLive=connected&&axis.lastStatus>=0&&hostTime-axis.lastStatus<=.5;
    const auto *debug=live&&!axis.rows.isEmpty()?&axis.rows.last().data:nullptr;
    if(axis.plots.isEmpty()){for(auto *value:m_values)value->setText(dash);}
    else{
        m_values[0]->setText(number(axis.numbers.position()));
        const bool positionMode=statusLive&&(axis.status&15)==0;
        m_values[2]->setText(positionMode&&debug?number(tt::wrap180(debug->target-debug->rawPosition[m_axis]*360./33554432.)):dash);
        m_values[3]->setText(debug?number(debug->output):dash);
    }
    m_values[1]->setText(speedText(axis));
    const QString basicStatus=statusLive?tt::statusText(displayStatus(m_axis)):QStringLiteral("基本状态待回传");
    QString status;
    QString diagnostics;
    if(debug){
        const auto &d=*debug;
        status=QStringLiteral("%1 · %2 · %3")
            .arg(basicStatus)
            .arg(d.busy?QStringLiteral("轨迹规划中"):QStringLiteral("规划已结束"))
            .arg(d.zone==3?QStringLiteral("位置直驱候选（仅位置模式生效）"):d.zone==2?QStringLiteral("串级保持（积分冻结）"):d.zone==1?QStringLiteral("末端微步"):d.zone==0?QStringLiteral("串级纠偏"):QStringLiteral("未知控制阶段%1").arg(d.zone));
        diagnostics=QStringLiteral(" · 看门狗 %1 · 编码器错误计数 %2 · 最近拒绝码 %3")
            .arg(d.watchdog).arg(d.encoderErrors).arg(tt::rejectionCodeText(d.lastError));
        if(d.watchdog||d.encoderErrors||d.lastError)status+=diagnostics;
    }else if(displayLive){
        status=basicStatus+QStringLiteral(" · D0深调未启用或已超时；原始误差统计暂停");
    }else{
        if(axis.plots.isEmpty())
            status=QStringLiteral("等待当前轴实时反馈；若普通反馈正常，请在参数页开启实时反馈。");
        else if(live)
            status=QStringLiteral("等待当前参数版本的 D0 数据；统计暂停。");
        else
            status=QStringLiteral("实时反馈超时或连接已断开：数值为历史记录，统计暂停。");
        if(statusLive)status.prepend(basicStatus+QStringLiteral(" · "));
    }
    if(attitude){
        status=m_axisNames[m_axis==0?0:1]+QStringLiteral(" · ")+basicStatus;
        if(debug&&(debug->watchdog||debug->encoderErrors||debug->lastError))status+=diagnostics;
    }
    if(simulated)status.prepend(QStringLiteral("离线模拟 · "));
    QString statusDetail=status;
    if(debug&&!debug->watchdog&&!debug->encoderErrors&&!debug->lastError)statusDetail+=diagnostics;
    if(attitude)statusDetail+=QStringLiteral(" · 横滚、俯仰采用同一帧惯导反馈");
    else if(displayLive)statusDetail+=QStringLiteral(" · 位置/速度曲线100Hz（10ms显示均值），数字1秒平均");
    else if(live)statusDetail+=QStringLiteral(" · 未收到D7：曲线使用D0实际采样率，无补点");
    m_liveStatus->setText(status);
    m_liveStatus->setToolTip(statusDetail);
    const bool alarm=(statusLive&&(axis.status&128))||(debug&&(debug->watchdog||debug->lastError));
    setStyleIfChanged(m_liveStatus,alarm?"color:#b54728":!statusLive||(!live&&!displayLive)?"color:#a45b1b":"color:#176b50");
    const QString valueStyle=(live||displayLive)?"font-size:20px;font-weight:600;color:#173b61;border:0":"font-size:20px;font-weight:600;color:#8794a3;border:0";
    for(auto *value:m_values)setStyleIfChanged(value,valueStyle);
    const bool actual=axis.lastParameters>=0,actualLive=connected&&actual&&hostTime-axis.lastParameters<=2;
    m_parameterStatus->setText(!actual?QStringLiteral("等待主板实际参数，输入框不代表生效值"):
        QStringLiteral("%1 · 参数版本 %2").arg(actualLive?(simulated?QStringLiteral("模拟回读"):QStringLiteral("实际回读有效")):QStringLiteral("历史回读 / 已超时")).arg(axis.parameters.revision));
    setStyleIfChanged(m_parameterStatus,actualLive?"color:#176b50":"color:#a45b1b");
    const int offsets[2][7]={{0,1,2,-1,6,-1,7},{3,4,5,9,10,11,12}};
    const bool direct=!axis.rows.isEmpty()&&axis.rows.last().data.zone==3;
    m_parameters->verticalHeaderItem(1)->setText(direct?QStringLiteral("位置直驱"):QStringLiteral("位置环"));
    for(int r=0;r<2;++r)for(int c=0;c<7;++c){const int k=offsets[r][c];QString text=actual&&k>=0?number(axis.parameters.value[k],c<3?6:3):dash;if(r==1&&c==1&&actual){m_parameters->item(r,c)->setToolTip(direct?QStringLiteral("直驱位置积分，单位V/(°·s)，参与计算"):QStringLiteral("回读I=%1；当前固件不参与位置环计算").arg(text));if(!direct)text=QStringLiteral("预留");}m_parameters->item(r,c)->setText(text);}
    const QString measurement=axis.parameters.value[8]>1.f?
        QStringLiteral("PLL，带宽参数 %1 rad/s").arg(number(axis.parameters.value[8],1)):
        m_axis==0&&axis.parameters.value[8]<=0.f?
        QStringLiteral("%1ms滑动平均，每1ms更新，控制与实时显示同源").arg(axis.parameters.value[8]<0.f?-axis.parameters.value[8]:10.f):
        QStringLiteral("一阶低通 α=%1").arg(number(axis.parameters.value[8],3));
    m_parameterNote->setText(actual?QStringLiteral("速度斜坡：%1；测速：%2；积分限幅=%3 V。位置I预留；—表示此项未回读，非0。")
        .arg(axis.parameters.shape?QStringLiteral("S曲线"):QStringLiteral("直线")).arg(measurement).arg(number(axis.parameters.value[13],3)):
        QStringLiteral("只显示设备回读；位置轨迹算法版本不由速度斜坡字段判断。"));
    if(direct)m_parameterNote->setText(QStringLiteral("CH0直驱：P[V/°]、I[V/(°·s)]、D[V/(°/s)]；测速：%1。输出/位置积分试验限幅±1V；不加载/保存旧位置Flash PID。").arg(measurement));
    if(!attitude)updateStatistics(axis,live,statusLive);
    for(auto *plot:{m_primary,m_error,m_dac})plot->update();
}
void DebugDashboard::updateStatistics(const Axis &axis,bool live,bool statusLive){
    const auto &hold=axis.positionHold;
    const bool positionLive=live&&statusLive&&(axis.status&15)==0&&(axis.status&32)&&!(axis.status&128);
    const QString count=hold.qualified?QString::number(hold.dropouts):dash;
    const QString state=!positionLive?QStringLiteral(" · 统计暂停"):
        hold.qualified?QString():QStringLiteral(" · 等待连续到位 10 秒");
    m_positionDropouts->setText(QStringLiteral("稳态后掉标次数 %1%2")
        .arg(count,state));
    auto empty=[&](const QString &reason){for(int c=0;c<5;++c)m_statistics->item(0,c)->setText(dash);m_statisticsNote->setText(reason);m_statisticsNote->setToolTip(reason);setStyleIfChanged(m_statisticsNote,"color:#617287");};
    if(m_task->currentIndex()==0){
        const auto &stats=axis.positionStatistics;
        if(!stats.count){
            empty(positionLive?QStringLiteral("等待连续到位 10 秒后统计稳态残差。"):
                               QStringLiteral("等待位置闭环和有效 D0 反馈。"));
            return;
        }
        const double variance=qMax(0.,stats.m2/double(stats.count));
        const double values[]={stats.mean,std::sqrt(variance),std::sqrt(variance+stats.mean*stats.mean),
            qMax(std::abs(stats.minimum),std::abs(stats.maximum)),stats.maximum-stats.minimum};
        for(int c=0;c<5;++c)m_statistics->item(0,c)->setText(number(values[c]));
        const bool collecting=positionLive&&stats.latestValid&&!stats.restartOnPosition;
        m_statisticsNote->setText(QStringLiteral("当前目标稳定后累计 %1 点%2")
            .arg(stats.count).arg(collecting?QString():QStringLiteral(" · 暂停收样")));
        m_statisticsNote->setToolTip(QStringLiteral("连续到位满 10 秒时开始累计有效 D0 样本。此后保持阶段掉标期间的有效样本也计入。位置误差取目标与实际角度的最短环绕差。"));
        setStyleIfChanged(m_statisticsNote,collecting?"color:#47617a":"color:#617287");
        return;
    }
    if(!live||axis.rows.isEmpty()){empty(QStringLiteral("等待新鲜D0反馈；历史值不作当前稳定性判断。"));return;}
    if(!statusLive){empty(QStringLiteral("基本状态缺失或已超时，暂不判断当前稳定性。"));return;}
    if(!(axis.status&32)||(axis.status&128)){empty(QStringLiteral("当前轴未闭环或有报警，暂停稳态统计。"));return;}
    const auto &last=axis.rows.last();
    if(last.mode!=1||!last.data.enabled||last.data.watchdog){empty(QStringLiteral("请在速度模式闭环运行后观察恒速窗口。"));return;}
    int first=axis.rows.size()-1;
    while(first>0){
        const auto &previous=axis.rows[first-1];
        if(previous.mode!=1||!previous.data.enabled||previous.data.watchdog||
           std::abs(previous.data.command-last.data.command)>1.e-6)break;
        --first;
    }
    if(last.ms-axis.rows[first].ms<2000){empty(QStringLiteral("给定尚在变化或恒定不足2s，暂不统计稳态误差。"));return;}
    const quint64 begin=qMax(last.ms>10000?last.ms-10000:0,axis.rows[first].ms+2000);
    QVector<double> errors;quint64 earliest=last.ms;
    for(int i=first;i<axis.rows.size();++i){const auto &row=axis.rows[i];if(row.ms<begin)continue;
        errors.append(row.data.command-row.data.velocity[m_axis]);earliest=qMin(earliest,row.ms);}
    if(errors.size()<2){empty(QStringLiteral("有效恒速样本不足，继续保持同一给定。"));return;}
    double mean=0,minimum=errors[0],maximum=errors[0],maximumAbs=0,squares=0;
    for(double e:errors){mean+=e;minimum=qMin(minimum,e);maximum=qMax(maximum,e);maximumAbs=qMax(maximumAbs,std::abs(e));squares+=e*e;}mean/=errors.size();
    double variance=0;for(double e:errors)variance+=(e-mean)*(e-mean);
    const double values[]={mean,std::sqrt(variance/errors.size()),std::sqrt(squares/errors.size()),maximumAbs,maximum-minimum};
    for(int c=0;c<5;++c)m_statistics->item(0,c)->setText(number(values[c]));
    const auto sampleDuration=QString::number((last.ms-earliest)*.001,'f',2);
    const QString range=maximumAbs<=.01?QStringLiteral("处于"):QStringLiteral("超过");
    m_statisticsNote->setText(QStringLiteral("恒速抽样 %1 点 / %2 秒，误差%3 ±0.01°/s。").arg(errors.size()).arg(sampleDuration,range));
    m_statisticsNote->setToolTip(QStringLiteral("统计当前恒定给定的最近 10 秒，排除最初 2 秒。D0 抽样不能代替 1 kHz 验证。"));
    setStyleIfChanged(m_statisticsNote,maximumAbs>.01?"color:#b54728":"color:#47617a");
}
void DebugDashboard::setWindow(double seconds){for(auto *plot:{m_primary,m_error,m_dac})plot->setWindow(seconds);}
void DebugDashboard::setPaused(bool paused){for(auto *plot:{m_primary,m_error,m_dac})plot->setPaused(paused);}
void DebugDashboard::follow(){for(auto *plot:{m_primary,m_error,m_dac})plot->setFollow(true);}
void DebugDashboard::clearSelected(){
    if(m_task->currentIndex()==InsAttitudeTask){
        clearInsAttitude();
        m_insValues->setText(QStringLiteral("等待主板惯导姿态数据"));
        m_insLinkStats->setText(QStringLiteral("RS422-3 惯导接收：等待统计"));
        setStyleIfChanged(m_insLinkStats,"color:#52677c;font-size:11px");
        m_primary->update();
        m_error->update();
    }
    else clearAxis(m_axis);
}
void DebugDashboard::clearAxis(int axis){
    auto &state=m_axes[axis];
    state.rows.clear();
    state.plots.clear();
    state.motionSamples.clear();
    state.haveTick=false;
    state.elapsedMs=0;
    state.clock={};
    state.numbers.clear();
    state.lastMeanVelocityTime=-1;
    state.lastDisplay=-1;
    state.lastDebug=-1;
    state.positionHold={};
    state.positionStatistics={};
    if(axis==m_axis)for(auto *plot:{m_primary,m_error,m_dac})plot->update();
}
