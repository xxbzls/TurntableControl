#include "debugdashboard.h"
#include <QComboBox>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QGroupBox>
#include <cmath>
#include <algorithm>

namespace {
const QString dash=QStringLiteral("—");
QString number(double value,int digits=6){return std::isfinite(value)?QString::number(value,'f',digits):dash;}
QString axisName(int axis){return axis==0?QStringLiteral("方位轴 CH0"):QStringLiteral("横滚轴 CH2");}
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
    auto *layout=new QVBoxLayout(this);layout->setContentsMargins(6,5,6,5);layout->setSpacing(6);
    auto *taskRow=new QHBoxLayout;layout->addLayout(taskRow);
    m_axisTitle=new QLabel; m_axisTitle->setStyleSheet("font-size:16px;font-weight:600;color:#173b61");taskRow->addWidget(m_axisTitle);
    taskRow->addStretch();taskRow->addWidget(new QLabel(QStringLiteral("观察任务")));
    m_task=new QComboBox;m_task->setObjectName("debugTask");m_task->addItems({QStringLiteral("位置调试"),QStringLiteral("速度调试")});taskRow->addWidget(m_task);
    m_errorChoice=new QComboBox;m_errorChoice->setObjectName("positionErrorChoice");m_errorChoice->addItems({QStringLiteral("看规划跟踪误差"),QStringLiteral("看最终位置残差")});taskRow->addWidget(m_errorChoice);
    m_guide=new QLabel;m_guide->setWordWrap(true);m_guide->setStyleSheet("color:#47617a");layout->addWidget(m_guide);
    auto *cards=new QHBoxLayout;layout->addLayout(cards);
    const QStringList names={QStringLiteral("角度（1秒平均）/ °"),QStringLiteral("速度（1秒平均）/ °/s"),QStringLiteral("最终位置残差 / °"),QStringLiteral("DA电压指令 / V")};
    for(int i=0;i<4;++i){auto *card=new QFrame;card->setStyleSheet("QFrame{background:#edf3f9;border-radius:5px;}");auto *box=new QVBoxLayout(card);box->setContentsMargins(10,5,10,5);box->setSpacing(1);
        auto *label=new QLabel(names[i]);label->setStyleSheet("color:#52677c;border:0");box->addWidget(label);
        m_values[i]=new QLabel(dash);m_values[i]->setObjectName(QString("dashboardValue%1").arg(i));m_values[i]->setStyleSheet("font-size:20px;font-weight:600;color:#173b61;border:0");m_values[i]->setTextInteractionFlags(Qt::TextSelectableByMouse);box->addWidget(m_values[i]);cards->addWidget(card,1);}
    m_liveStatus=new QLabel;m_liveStatus->setObjectName("dashboardLiveStatus");m_liveStatus->setWordWrap(true);layout->addWidget(m_liveStatus);
    auto *parameters=new QGroupBox(QStringLiteral("主板实际参数（回读）"));auto *parameterLayout=new QVBoxLayout(parameters);parameterLayout->setContentsMargins(7,6,7,6);parameterLayout->setSpacing(3);layout->addWidget(parameters);
    auto *parameterRow=new QHBoxLayout;m_parameterStatus=new QLabel;m_parameterStatus->setObjectName("dashboardParameterStatus");parameterRow->addWidget(m_parameterStatus,1);
    auto *query=new QPushButton(QStringLiteral("读取参数"));query->setObjectName("dashboardQueryParameters");parameterRow->addWidget(query);connect(query,&QPushButton::clicked,this,&DebugDashboard::requestParameters);
    auto *tune=new QPushButton(QStringLiteral("调整参数"));parameterRow->addWidget(tune);connect(tune,&QPushButton::clicked,this,&DebugDashboard::requestTuning);parameterLayout->addLayout(parameterRow);
    m_parameters=table(2,7,this);m_parameters->setObjectName("dashboardActualParameters");m_parameters->setHorizontalHeaderLabels({"P","I","D",QStringLiteral("速度上限 °/s"),QStringLiteral("加速度 °/s²"),QStringLiteral("减速度 °/s²"),QStringLiteral("jerk °/s³")});
    m_parameters->setVerticalHeaderLabels({QStringLiteral("速度环"),QStringLiteral("位置环")});m_parameters->horizontalHeader()->setFixedHeight(26);m_parameters->verticalHeader()->setDefaultSectionSize(26);m_parameters->setFixedHeight(80);parameterLayout->addWidget(m_parameters);
    m_parameterNote=new QLabel;m_parameterNote->setWordWrap(true);m_parameterNote->setStyleSheet("color:#617287;font-size:11px");parameterLayout->addWidget(m_parameterNote);
    auto *statistics=new QGroupBox(QStringLiteral("稳态统计"));auto *statLayout=new QVBoxLayout(statistics);statLayout->setContentsMargins(7,5,7,5);statLayout->setSpacing(3);layout->addWidget(statistics);
    m_statistics=table(1,5,this);m_statistics->setObjectName("dashboardStatistics");m_statistics->verticalHeader()->hide();m_statistics->horizontalHeader()->setFixedHeight(26);m_statistics->verticalHeader()->setDefaultSectionSize(30);m_statistics->setFixedHeight(58);statLayout->addWidget(m_statistics);
    QFont metricFont=m_statistics->font();metricFont.setPointSize(11);metricFont.setBold(true);for(int c=0;c<5;++c)m_statistics->item(0,c)->setFont(metricFont);
    m_statisticsNote=new QLabel;m_statisticsNote->setObjectName("dashboardStatisticsNote");m_statisticsNote->setWordWrap(true);statLayout->addWidget(m_statisticsNote);
    m_positionDropouts=new QLabel;
    m_positionDropouts->setObjectName("dashboardPositionDropouts");
    m_positionDropouts->setToolTip(QStringLiteral("当前轴在同一目标连续到位满 10 秒后开始计数。之后 D0 每次从已到位变为未到位计一次。重新规划、退出位置闭环或重连后重新统计。"));
    statLayout->addWidget(m_positionDropouts);
    m_primary=new PlotWidget(PlotWidget::Position);m_error=new PlotWidget(PlotWidget::Error);m_dac=new PlotWidget(PlotWidget::Auxiliary);
    for(auto *plot:{m_primary,m_error,m_dac}){plot->setMinimumHeight(130);plot->setRelativeTime(true);plot->setToolTip(QStringLiteral("横轴为当前轴设备相对时间(s)，不使用USB到达间隔；滚轮缩放，左键拖动查看历史。"));layout->addWidget(plot,1);}
    m_dac->setTitle(QStringLiteral("DA电压指令 / V"));m_dac->setSeriesNames({QStringLiteral("本轴DA指令"),"",""});m_dac->setAxisVisible(1,false);m_dac->setAxisVisible(2,false);
    connect(m_task,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](int task){m_axes[m_axis].task=task;updateTask();});
    connect(m_errorChoice,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{updateTask();});
    setAxis(0);refresh(0,false);
}

void DebugDashboard::reset(){for(auto &axis:m_axes)axis=Axis{};setAxis(m_axis);refresh(0,false);}
void DebugDashboard::setAxis(int axis){
    if(axis!=0&&axis!=2)return;m_axis=axis;m_axisTitle->setText(axisName(axis));
    {const QSignalBlocker block(m_task);m_task->setCurrentIndex(m_axes[axis].task);}
    for(auto *plot:{m_primary,m_error,m_dac})plot->setSamples(&m_axes[axis].plots);
    updateTask();
}
void DebugDashboard::setTask(int task){if(task==0||task==1)m_task->setCurrentIndex(task);}
void DebugDashboard::updateTask(){
    const bool velocity=m_task->currentIndex()==1;m_errorChoice->setVisible(!velocity);
    m_positionDropouts->setVisible(!velocity);
    m_primary->setField(velocity?PlotWidget::Velocity:PlotWidget::Position);
    m_primary->setTitle(velocity?QStringLiteral("速度给定与实际速度 / °/s"):QStringLiteral("参考位置与实际位置 / °（单圈角度）"));
    m_primary->setSeriesNames(velocity?QStringList{QStringLiteral("速度给定"),QStringLiteral("速度显示均值"),QStringLiteral("规划速度")}:QStringList{QStringLiteral("位置显示均值"),QStringLiteral("参考位置"),QStringLiteral("最终目标")});
    m_primary->setAxisVisible(2,!velocity);
    const int errorSeries=velocity?2:m_errorChoice->currentIndex();
    for(int i=0;i<3;++i)m_error->setAxisVisible(i,i==errorSeries);
    m_error->setTitle(velocity?QStringLiteral("速度误差：给定－实时 / °/s"):(errorSeries==0?QStringLiteral("规划跟踪误差：参考－实际 / °"):QStringLiteral("最终位置残差：目标－实际 / °")));
    m_error->setSeriesNames({QStringLiteral("规划跟踪误差"),QStringLiteral("最终位置残差"),QStringLiteral("速度误差")});
    m_guide->setText(velocity?QStringLiteral("先看速度是否跟上给定，再看恒速误差与波动，最后看DA是否持续顶限或周期摆动。位置/速度显示曲线用D7的10ms均值、100Hz采样；上方数字为1秒平均。误差与稳态统计仍取原始D0，不用显示均值判定控制精度。"):
        QStringLiteral("运动中看参考与实际是否重合、是否超调；停稳后看最终残差与到位状态。位置显示曲线为10ms均值，上方角度为1秒平均；均为单圈角度，跨零断线。跟踪/最终误差仍用原始D0数据。"));
    m_statistics->setHorizontalHeaderLabels({velocity?QStringLiteral("平均速度误差 °/s"):QStringLiteral("到位后平均残差 °"),velocity?QStringLiteral("标准差 °/s"):QStringLiteral("标准差 °"),velocity?QStringLiteral("RMS误差 °/s"):QStringLiteral("RMS残差 °"),velocity?QStringLiteral("最大绝对误差 °/s"):QStringLiteral("最大绝对残差 °"),velocity?QStringLiteral("峰峰值 °/s"):QStringLiteral("峰峰值 °")});
}
void DebugDashboard::ingestTelemetry(const tt::Telemetry &data,double hostTime){
    if(!data.hasStatus)return;
    for(int a:{0,2}){auto &axis=m_axes[a];const int mode=data.status[a]&15;
        if((mode==0||mode==1)&&(axis.lastStatus<0||mode!=(axis.status&15))){axis.task=mode;if(a==m_axis)setTask(mode);}
        if(mode!=0||!(data.status[a]&32)||(data.status[a]&128))
            axis.positionHold={};
        else if(axis.lastStatus>=0&&hostTime-axis.lastStatus>.5)
            axis.positionHold.arrivedSinceMs=-1;
        axis.status=data.status[a];axis.lastStatus=hostTime;}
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
    if(axis.clock.reset){axis.rows.clear();axis.plots.clear();axis.numbers.clear();axis.lastDisplay=-1;axis.positionHold={};}
    else if(tickDelta<0)return;
    axis.haveTick=true;axis.previousTick=data.tick;axis.elapsedMs=quint64(qMax(qint64(0),ms));
    Row row;row.data=data;row.ms=axis.elapsedMs;row.mode=axis.lastStatus>=0&&hostTime-axis.lastStatus<=.5&&!(axis.status&128)?(axis.status&15):-1;
    auto &hold=axis.positionHold;
    if(data.busy||!data.enabled||data.watchdog||row.mode>0||(axis.status&128)||
       std::abs(tt::wrap180(data.target-hold.target))>1.e-6)hold={};
    if(row.mode==0&&(axis.status&32)&&!data.busy&&data.enabled&&!data.watchdog){
        const bool continuous=axis.lastDebug>=0&&hostTime-axis.lastDebug<=.5&&tickDelta<=500;
        if(!continuous)hold.arrivedSinceMs=-1;
        hold.target=data.target;
        if(data.inPosition){
            if(hold.arrivedSinceMs<0)hold.arrivedSinceMs=ms;
            if(ms-hold.arrivedSinceMs>=10000)hold.qualified=true;
        }else{
            if(hold.qualified&&hold.arrivedSinceMs>=0)++hold.dropouts;
            hold.arrivedSinceMs=-1;
        }
    }else{
        hold.arrivedSinceMs=-1;
    }
    axis.rows.append(row);if(axis.rows.size()>2000)axis.rows.remove(0,500);axis.lastDebug=hostTime;
    const double angle=data.rawPosition[data.axis]*360./33554432.;
    const bool fast=axis.lastDisplay>=0&&hostTime-axis.lastDisplay<=.5;
    if(!fast)axis.numbers.append(ms,angle,data.velocity[data.axis]);
    // D0 remains raw for errors/statistics. D7 replaces only displayed actuals.
    auto singleTurn=[](double value){value=std::fmod(value,360.);return value<0?value+360.:value;};
    PlotSample p;p.time=ms*.001;p.position={{singleTurn(angle),singleTurn(data.referencePosition),singleTurn(data.target)}};
    for(int i=0;i<3;++i)for(int k=axis.plots.size()-1;k>=0;--k)if(std::isfinite(axis.plots[k].position[i])){
        p.breakPositionBefore[i]=std::abs(p.position[i]-axis.plots[k].position[i])>180.;break;
    }
    p.velocity={{data.command,data.velocity[data.axis],data.referenceVelocity}};
    p.error={{tt::wrap180(data.referencePosition-angle),tt::wrap180(data.target-angle),data.command-data.velocity[data.axis]}};p.auxiliary={{data.output,NAN,NAN}};
    if(fast){p.sparse=true;p.position[0]=NAN;p.velocity[1]=NAN;}
    appendPlot(axis,p);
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
        if(axis.clock.reset){axis.rows.clear();axis.plots.clear();axis.numbers.clear();axis.haveTick=false;axis.positionHold={};}
        if(axis.lastDisplay<0||hostTime-axis.lastDisplay>.5)axis.numbers.clear();
        axis.lastDisplay=hostTime;axis.numbers.append(ms,data.position[a],data.velocity[a]);
        axis.status=data.status[a];axis.lastStatus=hostTime;
        PlotSample p;p.time=ms*.001;p.sparse=true;
        p.position.fill(NAN);p.velocity.fill(NAN);p.error.fill(NAN);p.auxiliary.fill(NAN);
        p.position[0]=data.position[a];p.velocity[1]=data.velocity[a];
        for(int k=axis.plots.size()-1;k>=0;--k)if(std::isfinite(axis.plots[k].position[0])){
            p.breakPositionBefore[0]=std::abs(p.position[0]-axis.plots[k].position[0])>180.;break;
        }
        appendPlot(axis,p);
    }
}
void DebugDashboard::refresh(double hostTime,bool connected,bool simulated){
    const auto &axis=m_axes[m_axis];const bool live=connected&&axis.lastDebug>=0&&hostTime-axis.lastDebug<=.5;
    const bool displayLive=connected&&axis.lastDisplay>=0&&hostTime-axis.lastDisplay<=.5;
    const bool statusLive=connected&&axis.lastStatus>=0&&hostTime-axis.lastStatus<=.5;
    if(axis.plots.isEmpty()){for(auto *value:m_values)value->setText(dash);m_liveStatus->setText(QStringLiteral("等待当前轴实时反馈；若普通反馈正常，请在参数页开启实时反馈。"));}
    else{
        m_values[0]->setText(number(axis.numbers.position()));m_values[1]->setText(number(axis.numbers.velocity()));
        const bool positionMode=statusLive&&(axis.status&15)==0;
        const bool debugFresh=live&&!axis.rows.isEmpty();
        const auto *d=debugFresh?&axis.rows.last().data:nullptr;
        m_values[2]->setText(positionMode&&d?number(tt::wrap180(d->target-d->rawPosition[m_axis]*360./33554432.)):dash);
        m_values[3]->setText(d?number(d->output):dash);
        if(!live&&!displayLive)m_liveStatus->setText(QStringLiteral("实时反馈超时或连接已断开：数值为历史记录，统计暂停。"));
        else if(live&&!axis.rows.isEmpty()){const auto &d=axis.rows.last().data;
            m_liveStatus->setText(QStringLiteral("%1 · %2 · %3 · 看门狗 %4 · 编码器错误计数 %5 · 最近拒绝码 %6")
                .arg(axis.lastStatus>=0&&hostTime-axis.lastStatus<=.5?tt::statusText(axis.status):QStringLiteral("基本状态待回传"))
                .arg(d.busy?QStringLiteral("轨迹规划中"):QStringLiteral("规划已结束"))
                .arg(d.zone==3?QStringLiteral("位置直驱候选（仅位置模式生效）"):d.zone==2?QStringLiteral("串级保持（积分冻结）"):d.zone==1?QStringLiteral("末端微步"):d.zone==0?QStringLiteral("串级纠偏"):QStringLiteral("未知控制阶段%1").arg(d.zone)).arg(d.watchdog).arg(d.encoderErrors).arg(tt::rejectionCodeText(d.lastError)));}
    }
    const bool alarm=live&&((statusLive&&(axis.status&128))||(!axis.rows.isEmpty()&&(axis.rows.last().data.watchdog||axis.rows.last().data.lastError)));
    if(displayLive&&!live)m_liveStatus->setText(tt::statusText(axis.status)+QStringLiteral(" · D0深调未启用或已超时；原始误差统计暂停"));
    if(displayLive)m_liveStatus->setText(m_liveStatus->text()+QStringLiteral(" · 位置/速度曲线100Hz（10ms显示均值），数字1秒平均"));
    else if(live)m_liveStatus->setText(m_liveStatus->text()+QStringLiteral(" · 未收到D7：曲线使用D0实际采样率，无补点"));
    if(simulated)m_liveStatus->setText(QStringLiteral("离线模拟 · ")+m_liveStatus->text());
    m_liveStatus->setStyleSheet(!live||!statusLive?"color:#a45b1b":alarm?"color:#b54728":"color:#176b50");
    for(auto *value:m_values)value->setStyleSheet((live||displayLive)?"font-size:20px;font-weight:600;color:#173b61;border:0":"font-size:20px;font-weight:600;color:#8794a3;border:0");
    const bool actual=axis.lastParameters>=0,actualLive=connected&&actual&&hostTime-axis.lastParameters<=2;
    m_parameterStatus->setText(!actual?QStringLiteral("等待主板实际参数，输入框不代表生效值"):
        QStringLiteral("%1 · 参数版本 %2").arg(actualLive?(simulated?QStringLiteral("模拟回读"):QStringLiteral("实际回读有效")):QStringLiteral("历史回读 / 已超时")).arg(axis.parameters.revision));
    m_parameterStatus->setStyleSheet(actualLive?"color:#176b50":"color:#a45b1b");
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
    updateStatistics(axis,live,statusLive);for(auto *plot:{m_primary,m_error,m_dac})plot->update();
}
void DebugDashboard::updateStatistics(const Axis &axis,bool live,bool statusLive){
    const auto &hold=axis.positionHold;
    const bool positionLive=live&&statusLive&&(axis.status&15)==0&&(axis.status&32)&&!(axis.status&128);
    const QString count=hold.qualified?QString::number(hold.dropouts):dash;
    const QString state=!positionLive?QStringLiteral(" · 统计暂停"):
        hold.qualified?QString():QStringLiteral(" · 等待连续到位 10 秒");
    m_positionDropouts->setText(QStringLiteral("稳态后掉标次数（当前目标累计） %1%2")
        .arg(count,state));
    auto empty=[&](const QString &reason){for(int c=0;c<5;++c)m_statistics->item(0,c)->setText(dash);m_statisticsNote->setText(reason);m_statisticsNote->setStyleSheet("color:#617287");};
    if(!live||axis.rows.isEmpty()){empty(QStringLiteral("等待新鲜D0反馈；历史值不作当前稳定性判断。"));return;}
    if(!statusLive){empty(QStringLiteral("基本状态缺失或已超时，暂不判断当前稳定性。"));return;}
    if(!(axis.status&32)||(axis.status&128)){empty(QStringLiteral("当前轴未闭环或有报警，暂停稳态统计。"));return;}
    const auto &last=axis.rows.last();const bool velocity=m_task->currentIndex()==1;
    if(last.mode!=(velocity?1:0)||!last.data.enabled||last.data.watchdog){empty(velocity?QStringLiteral("请在速度模式闭环运行后观察恒速窗口。"):QStringLiteral("请在位置模式闭环定位后观察到位窗口。"));return;}
    if(!velocity&&(last.data.busy||!last.data.inPosition)){empty(QStringLiteral("尚未到位：先看规划跟踪与超调，运动中残差不用于判定定位精度。"));return;}
    int first=axis.rows.size()-1;
    while(first>0){const auto &previous=axis.rows[first-1];if(previous.mode!=last.mode||!previous.data.enabled||previous.data.watchdog)break;
        if(!velocity&&(previous.data.busy||!previous.data.inPosition))break;
        if(velocity?std::abs(previous.data.command-last.data.command)>1.e-6:std::abs(tt::wrap180(previous.data.target-last.data.target))>1.e-6)break;--first;}
    quint64 begin=last.ms>10000?last.ms-10000:0;
    if(velocity){if(last.ms-axis.rows[first].ms<2000){empty(QStringLiteral("给定尚在变化或恒定不足2s，暂不统计稳态误差。"));return;}begin=qMax(begin,axis.rows[first].ms+2000);}
    QVector<double> errors;quint64 earliest=last.ms;
    for(int i=first;i<axis.rows.size();++i){const auto &row=axis.rows[i];if(row.ms<begin)continue;
        if(!velocity&&(row.data.busy||!row.data.inPosition))continue;
        errors.append(velocity?row.data.command-row.data.velocity[m_axis]:tt::wrap180(row.data.target-row.data.rawPosition[m_axis]*360./33554432.));earliest=qMin(earliest,row.ms);}
    if(errors.size()<2){empty(velocity?QStringLiteral("有效恒速样本不足，继续保持同一给定。"):QStringLiteral("尚无连续到位窗口：先看轨迹跟踪与超调，运动中残差不用于判定定位精度。"));return;}
    double mean=0,minimum=errors[0],maximum=errors[0],maximumAbs=0,squares=0;
    for(double e:errors){mean+=e;minimum=qMin(minimum,e);maximum=qMax(maximum,e);maximumAbs=qMax(maximumAbs,std::abs(e));squares+=e*e;}mean/=errors.size();
    double variance=0;for(double e:errors)variance+=(e-mean)*(e-mean);
    const double values[]={mean,std::sqrt(variance/errors.size()),std::sqrt(squares/errors.size()),maximumAbs,maximum-minimum};
    for(int c=0;c<5;++c)m_statistics->item(0,c)->setText(number(values[c]));
    m_statisticsNote->setText(velocity?QStringLiteral("当前恒定给定段，排除前2s、最近10s：%1点 / %2s。%3 ±0.01°/s；D0抽样不能代替1kHz验证。")
        .arg(errors.size()).arg((last.ms-earliest)*.001,0,'f',2).arg(maximumAbs<=.01?QStringLiteral("本窗口抽样误差处于"):QStringLiteral("本窗口抽样误差超过")):
        QStringLiteral("当前目标最近10s，仅到位后样本：%1点。位置误差=最短环绕差；统计不代表绝对标定精度。") .arg(errors.size()));
    m_statisticsNote->setStyleSheet(velocity&&maximumAbs>.01?"color:#b54728":"color:#47617a");
}
void DebugDashboard::setWindow(double seconds){for(auto *plot:{m_primary,m_error,m_dac})plot->setWindow(seconds);}
void DebugDashboard::setPaused(bool paused){for(auto *plot:{m_primary,m_error,m_dac})plot->setPaused(paused);}
void DebugDashboard::follow(){for(auto *plot:{m_primary,m_error,m_dac})plot->setFollow(true);}
void DebugDashboard::clearSelected(){m_axes[m_axis].rows.clear();m_axes[m_axis].plots.clear();m_axes[m_axis].haveTick=false;m_axes[m_axis].elapsedMs=0;m_axes[m_axis].clock={};m_axes[m_axis].numbers.clear();m_axes[m_axis].lastDisplay=-1;m_axes[m_axis].positionHold={};for(auto *plot:{m_primary,m_error,m_dac})plot->update();}
