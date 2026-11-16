#include "mainwindow.h"
#include "debugdashboard.h"
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFontMetrics>
#include <QGroupBox>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QTableWidget>
#include <QTabBar>
#include <QTabWidget>
#include <QSignalBlocker>
#include <QStandardItemModel>
#include <QTextStream>
#include <QVBoxLayout>
#include <cmath>
#include <limits>

namespace {
const double NaN=std::numeric_limits<double>::quiet_NaN();
QDoubleSpinBox *number(double low,double high,double value,int decimals=6) {
    auto *s=new QDoubleSpinBox; s->setRange(low,high);s->setDecimals(decimals);s->setValue(value);
    s->setSingleStep(.001);s->setKeyboardTracking(false);s->setMinimumWidth(105);return s;
}
QString display(double v,int decimals=6) {return std::isfinite(v)?QString::number(v,'f',decimals):QStringLiteral("—");}
QPushButton *button(const QString &text,QLayout *layout=nullptr) {
    auto *b=new QPushButton(text);b->setMinimumHeight(28);if(layout)layout->addWidget(b);return b;
}
QString chooseSavePath(QWidget *parent,const QString &caption,const QString &name,const QString &filter) {
    // Keep Qt events running while the operator chooses a save location.
    return QFileDialog::getSaveFileName(parent,caption,name,filter,nullptr,QFileDialog::DontUseNativeDialog);
}
const QStringList axisNames={QStringLiteral("方位 / CH0"),QStringLiteral("中框 / CH1"),QStringLiteral("横滚 / CH2")};
}
MainWindow::MainWindow(QWidget *parent):QMainWindow(parent) {
    setWindowTitle(QStringLiteral("转台调试台 · 小端协议版"));resize(1560,1080);
    m_clock.start();m_localTargets.fill(NaN);m_samples.reserve(65000);buildUi();refreshPorts();changeProfile();
    m_uiTimer.setInterval(33);connect(&m_uiTimer,&QTimer::timeout,this,&MainWindow::updateUi);m_uiTimer.start();
    m_demoTimer.setInterval(10);connect(&m_demoTimer,&QTimer::timeout,this,&MainWindow::demoTick);
    m_txTimer.setSingleShot(true);m_txTimer.setInterval(1200);
    connect(&m_txTimer,&QTimer::timeout,this,[this]{
        if(m_writeOffset<m_pending.bytes.size())log(QStringLiteral("写入超时，通信失败：%1；帧可能只提交了一部分，停车状态未确认，取消后续队列，不自动重发。").arg(m_pending.description));
        else log(QStringLiteral("应答超时：%1；状态未确认，取消后续队列，不自动重发。").arg(m_pending.description));
        m_queue.clear();m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;
    });
    m_pidStoreTimer.setSingleShot(true);m_pidStoreTimer.setInterval(10000);
    connect(&m_pidStoreTimer,&QTimer::timeout,this,[this]{
        if(!m_pidStorePending)return;m_pidStorePending=false;
        if(m_pidStoreOperation==1)m_pidStoreUncertain=true;
        log(QStringLiteral("PID Flash应答超时；不自动重发保存。请读取保存状态确认，旧固件可能不支持D6。"));refreshPidStorage();});
    m_captureTimer.setSingleShot(true);m_captureTimer.setInterval(1500);
    connect(&m_captureTimer,&QTimer::timeout,this,[this]{
        if(!m_exporting)return;
        if(++m_exportRetries>3){finishCaptureExport(QStringLiteral("采样分块回传超时，已取消未完成文件；可在两轴退出闭环后重试导出。"));return;}
        requestCaptureChunk();
    });
    connect(&m_serial,&QSerialPort::readyRead,this,[this]{receive(m_serial.readAll());});
    connect(&m_serial,&QSerialPort::bytesWritten,this,[this](qint64){pumpTx();});
    connect(&m_serial,QOverload<QSerialPort::SerialPortError>::of(&QSerialPort::errorOccurred),this,[this](QSerialPort::SerialPortError error){
        if(error==QSerialPort::NoError)return;
        log(QStringLiteral("串口错误：%1").arg(m_serial.errorString()));
        if(error==QSerialPort::ResourceError || error==QSerialPort::DeviceNotFoundError)disconnectSerial();
    });
}
MainWindow::~MainWindow(){m_demoTimer.stop();m_serial.close();stopRecording();}
tt::Profile MainWindow::profile()const{return m_sessionLocked?m_sessionProfile:(m_profileBox->currentIndex()==0?tt::Profile::Document:tt::Profile::H743);}
void MainWindow::buildUi() {
    auto *root=new QWidget;auto *outer=new QVBoxLayout(root);outer->setContentsMargins(12,10,12,10);setCentralWidget(root);
    root->setStyleSheet("QGroupBox{border:1px solid #d5dfeb;border-radius:5px;margin-top:11px;padding-top:8px;} QGroupBox::title{subcontrol-origin:margin;left:8px;color:#244b6c;} QTabBar::tab{padding:7px 9px;} QDoubleSpinBox,QComboBox{min-height:24px;} QPushButton{padding:4px 7px;}");
    auto *top=new QHBoxLayout;outer->addLayout(top);
    auto *title=new QLabel(QStringLiteral("转台调试台"));title->setStyleSheet("font-size:22px;font-weight:600;color:#173b61");top->addWidget(title);
    top->addSpacing(15);m_profileBox=new QComboBox;m_profileBox->addItems({QStringLiteral("文档协议 · A5 A5 / 115200"),QStringLiteral("当前 H743 · ASCII + JustFloat / 921600")});
    m_profileBox->setObjectName("protocolProfile");top->addWidget(m_profileBox);m_port=new QComboBox;m_port->setMinimumWidth(145);top->addWidget(m_port);
    auto *refresh=button(QStringLiteral("刷新"),top);m_baud=new QComboBox;m_baud->addItems({"115200","230400","460800","921600","1000000"});top->addWidget(m_baud);
    m_open=button(QStringLiteral("连接串口"),top);top->addStretch();
    m_record=button(QStringLiteral("开始 CSV 记录"),top);
    m_connection=new QLabel(QStringLiteral("串口未连接"));m_connection->setObjectName("connectionState");outer->addWidget(m_connection);
    m_axisTabs=new QTabBar;m_axisTabs->setObjectName("axisSections");m_axisTabs->addTab(QStringLiteral("方位 CH0 · 独立控制与调试"));m_axisTabs->addTab(QStringLiteral("横滚 CH2 · 独立控制与调试"));m_axisTabs->setExpanding(true);outer->addWidget(m_axisTabs);
    auto *split=new QSplitter(Qt::Horizontal);outer->addWidget(split,1);
    auto *leftTabs=new QTabWidget;leftTabs->setObjectName("controlTabs");leftTabs->setMinimumWidth(370);leftTabs->setMaximumWidth(440);
    auto addScroll=[&](QWidget *content,const QString &name){auto *s=new QScrollArea;s->setWidgetResizable(true);s->setWidget(content);leftTabs->addTab(s,name);};
    addScroll(buildControlTab(),QStringLiteral("运动控制"));addScroll(buildTuningTab(),QStringLiteral("参数整定"));addScroll(buildRateTestTab(),QStringLiteral("采样导出"));
    auto *advanced=new QTabWidget;advanced->setObjectName("advancedControlTabs");
    for(auto entry:{qMakePair(buildContractTab(),QStringLiteral("协议核对")),qMakePair(buildEncoderTab(),QStringLiteral("编码器"))}){auto *scroll=new QScrollArea;scroll->setWidgetResizable(true);scroll->setWidget(entry.first);advanced->addTab(scroll,entry.second);}
    leftTabs->addTab(advanced,QStringLiteral("高级工具"));split->addWidget(leftTabs);
    auto *right=new QWidget;auto *rightLayout=new QVBoxLayout(right);rightLayout->setContentsMargins(4,0,0,0);split->addWidget(right);split->setStretchFactor(1,1);
    m_feedback=new QTableWidget(3,6);m_feedback->setObjectName("feedbackTable");m_feedback->setHorizontalHeaderLabels({QStringLiteral("角度（1秒平均）°"),QStringLiteral("速度（1秒平均）°/s"),QStringLiteral("原始目标残差 °"),QStringLiteral("辅助输出"),QStringLiteral("状态字"),QStringLiteral("状态解释")});
    m_feedback->setVerticalHeaderLabels(axisNames);m_feedback->setEditTriggers(QAbstractItemView::NoEditTriggers);m_feedback->setMinimumHeight(134);m_feedback->setMaximumHeight(154);
    // Size numeric columns once; changing digits/signs must not resize the table.
    auto *feedbackHeader=m_feedback->horizontalHeader();
    feedbackHeader->setSectionResizeMode(QHeaderView::Fixed);
    const QFontMetrics feedbackFont(m_feedback->font());
    const QString columnSamples[]={"-360.000000","-2000.000000","-180.000000","-5.000000",QStringLiteral("无状态字")};
    for(int column=0;column<5;++column){
        const int valueWidth=feedbackFont.size(Qt::TextSingleLine,columnSamples[column]).width();
        const int titleWidth=QFontMetrics(feedbackHeader->font()).size(Qt::TextSingleLine,m_feedback->horizontalHeaderItem(column)->text()).width();
        feedbackHeader->resizeSection(column,qMax(valueWidth,titleWidth)+24);
    }
    feedbackHeader->setSectionResizeMode(5,QHeaderView::Stretch);
    for(int r=0;r<3;++r)for(int c=0;c<6;++c)m_feedback->setItem(r,c,new QTableWidgetItem(QStringLiteral("—")));
    auto *allFeedback=new QWidget;auto *feedbackLayout=new QVBoxLayout(allFeedback);feedbackLayout->setContentsMargins(0,0,0,0);feedbackLayout->addWidget(m_feedback);
    auto *axisTools=new QHBoxLayout;feedbackLayout->addLayout(axisTools);
    auto *tools=new QHBoxLayout;rightLayout->addLayout(tools);
    const QString colors[3]={"#0094bf","#ba7500","#21844d"};
    for(int a=0;a<3;++a){auto *check=new QCheckBox(axisNames[a]);check->setChecked(true);check->setStyleSheet("color:"+colors[a]);axisTools->addWidget(check);
        connect(check,&QCheckBox::toggled,this,[this,a](bool on){for(auto *plot:m_plots)plot->setAxisVisible(a,on);});}
    tools->addStretch();tools->addWidget(new QLabel(QStringLiteral("时间窗 s")));auto *window=new QSpinBox;window->setRange(1,600);window->setValue(10);tools->addWidget(window);
    m_pause=new QCheckBox(QStringLiteral("暂停绘图"));tools->addWidget(m_pause);auto *follow=button(QStringLiteral("跟随最新"),tools);auto *clear=button(QStringLiteral("清曲线"),tools);
    auto *views=new QTabWidget;views->setObjectName("dataViews");rightLayout->addWidget(views,1);
    m_dashboard=new DebugDashboard;auto *dashboardScroll=new QScrollArea;dashboardScroll->setWidgetResizable(true);dashboardScroll->setWidget(m_dashboard);views->addTab(dashboardScroll,QStringLiteral("当前轴调试"));
    connect(m_dashboard,&DebugDashboard::requestParameters,this,[this]{if(profile()==tt::Profile::Document)send(tt::buildParameterQuery(m_selectedAxis+1),axisNames[m_selectedAxis]+QStringLiteral(" 实际参数查询"));else log(QStringLiteral("当前参数回读需要配套二进制固件。"));});
    connect(m_dashboard,&DebugDashboard::requestTuning,this,[leftTabs]{leftTabs->setCurrentIndex(1);});
    auto *traces=new QWidget;auto *traceLayout=new QVBoxLayout(traces);traceLayout->setContentsMargins(0,0,0,0);traceLayout->setSpacing(3);
    for(int i=0;i<4;++i){m_plots[i]=new PlotWidget(PlotWidget::Field(i));m_plots[i]->setSamples(&m_samples);if(i<3)traceLayout->addWidget(m_plots[i],1);}
    auto *feedbackTraces=new QTabWidget;feedbackTraces->addTab(traces,QStringLiteral("位置 · 速度 · 目标残差"));feedbackTraces->addTab(m_plots[3],QStringLiteral("辅助输出"));feedbackLayout->addWidget(feedbackTraces,1);views->addTab(allFeedback,QStringLiteral("三轴反馈（1秒均速）"));
    auto *debugView=new QWidget;auto *debugLayout=new QVBoxLayout(debugView);
    debugLayout->setSizeConstraint(QLayout::SetMinimumSize);
    m_debugLegend=new QLabel;m_debugLegend->setWordWrap(true);debugLayout->addWidget(m_debugLegend);
    m_planningGroup=new QGroupBox;m_planningGroup->setObjectName("planningReadback");auto *planningGrid=new QGridLayout(m_planningGroup);planningGrid->setContentsMargins(7,5,7,5);planningGrid->setVerticalSpacing(3);
    const QStringList planningNames={QStringLiteral("速度上限 °/s"),QStringLiteral("位置加速度 °/s²"),QStringLiteral("位置减速度 °/s²"),QStringLiteral("加加速度 °/s³")};
    for(int n=0;n<4;++n){auto *name=new QLabel(planningNames[n]);name->setAlignment(Qt::AlignCenter);planningGrid->addWidget(name,0,n);
        m_planningValues[n]=new QLabel(QStringLiteral("—"));m_planningValues[n]->setObjectName(QStringLiteral("planningValue%1").arg(n));m_planningValues[n]->setAlignment(Qt::AlignCenter);m_planningValues[n]->setTextInteractionFlags(Qt::TextSelectableByMouse);m_planningValues[n]->setStyleSheet("font-size:16px;font-weight:600;color:#173b61");planningGrid->addWidget(m_planningValues[n],1,n);planningGrid->setColumnStretch(n,1);}
    m_planningState=new QLabel(QStringLiteral("尚未收到主板规划参数"));m_planningState->setWordWrap(true);planningGrid->addWidget(m_planningState,2,0,1,4);debugLayout->addWidget(m_planningGroup);
    const PlotWidget::Field debugFields[3]={PlotWidget::Velocity,PlotWidget::Error,PlotWidget::Auxiliary};
    for(int n=0;n<3;++n){m_debugPlots[n]=new PlotWidget(debugFields[n]);m_debugPlots[n]->setSamples(&m_axes[m_selectedAxis].debugSamples);if(n<2)debugLayout->addWidget(m_debugPlots[n],1);}
    m_debugPlots[1]->setAxisVisible(1,false);m_debugPlots[1]->setAxisVisible(2,false);
    m_debugLabel=new QLabel(QStringLiteral("尚未启用D0实时调试扩展"));m_debugLabel->setWordWrap(true);debugLayout->addWidget(m_debugLabel);
    debugLayout->addWidget(m_debugPlots[2],1);
    auto *debugScroll=new QScrollArea;debugScroll->setWidgetResizable(true);debugScroll->setWidget(debugView);views->addTab(debugScroll,QStringLiteral("详细跟踪状态"));
    auto *support=new QTabWidget;views->addTab(support,QStringLiteral("日志与说明"));auto *logPage=new QWidget;auto *logLayout=new QVBoxLayout(logPage);
    m_log=new QPlainTextEdit;m_log->setReadOnly(true);m_log->setMaximumBlockCount(2000);logLayout->addWidget(m_log,1);support->addTab(logPage,QStringLiteral("通信日志"));
    auto *issues=new QPlainTextEdit;issues->setReadOnly(true);
    issues->setPlainText(QStringLiteral(
        "协议问题与边界\n\n"
        "1. 依据ThreeAxisTurntable确定32字节、前31字节和校验；文档35字节标题需修正。\n"
        "2. 32字节控制和44字节反馈的数值字段采用小端。控制参数使用32位补码。请配套使用小端固件。\n"
        "3. 参考实现：位置P1=角度/P2=速度；速率P1=速度/P2=加速度。\n"
        "4. 未选中轴发0x00，不改变；CH0方位和CH2横滚独立控制，CH1仅测角。\n"
        "5. 反馈字段‘DA/速率’的物理含义、单位和切换规则不清；仅显示原值/100000。\n"
        "6. 文档速度为1秒平均角速度，不是1ms速度；10ms回传无设备时间戳和帧序号。\n"
        "7. 配套固件C6采用24字节，P/I/D为小端UINT32，除以100得到增益。C1运行期重配置及C2~C5/C7~C10未实现。\n"
        "8. 75字节参数回读的子标识到字段映射不完整，只校验并显示原始十六进制。\n"
        "9. 本次已修改H743支持二进制，默认115200；旧ASCII选项用于改造前固件921600。\n"
        "10. 文档无通用ACK、事务号、查询指令和心跳定义。写入串口不代表设备已执行。\n\n"
        "数据说明\n"
        "首页横轴使用D0设备相对时间；普通三轴曲线和CSV接收时间来自主机单调时钟，USB分包会影响主机时间间隔。\n"
        "目标残差=目标位置-实际位置的最短环绕差，不是规划轨迹跟踪误差。\n"
        "旧H743目标来自ch8；二进制目标来自本机发送值，收到D0后使用设备回传目标。\n"
        "配套H743的辅助CH0/CH2为各自DAC电压指令，CH1为0，不是实测电压。\n"
        "D0实时调试、D1运动参数、D2调试开关、D3浮点PID均为本项目新增扩展，不在原文档中。\n"
        "CSV记录原始接收反馈；暂停绘图不停止接收和记录。断开串口不能保证转台停车。\n"
        "离线演示不会打开串口或控制硬件。停车按钮是通信指令，不等同硬件急停。\n"));
    support->addTab(issues,QStringLiteral("协议边界"));
    auto *notes=new QHBoxLayout;logLayout->addLayout(notes);
    m_hexLog=new QCheckBox(QStringLiteral("收包 HEX（最多20Hz日志）"));notes->addWidget(m_hexLog);auto *saveLog=button(QStringLiteral("导出日志"),notes);auto *clearLog=button(QStringLiteral("清日志"),notes);notes->addStretch();
    m_details=new QLabel;m_details->setWordWrap(true);feedbackLayout->addWidget(m_details);
    m_stats=new QLabel;m_stats->setTextInteractionFlags(Qt::TextSelectableByMouse);statusBar()->addPermanentWidget(m_stats,1);
    connect(refresh,&QPushButton::clicked,this,&MainWindow::refreshPorts);connect(m_open,&QPushButton::clicked,this,&MainWindow::connectSerial);
    connect(m_record,&QPushButton::clicked,this,&MainWindow::recordToggle);
    connect(m_profileBox,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{changeProfile();});
    connect(window,QOverload<int>::of(&QSpinBox::valueChanged),this,[this](int s){for(auto *p:m_plots)p->setWindow(s);for(auto *p:m_debugPlots)p->setWindow(s);m_dashboard->setWindow(s);});
    connect(m_pause,&QCheckBox::toggled,this,[this](bool on){for(auto *p:m_plots)p->setPaused(on);for(auto *p:m_debugPlots)p->setPaused(on);m_dashboard->setPaused(on);});
    connect(follow,&QPushButton::clicked,this,[this]{m_pause->setChecked(false);for(auto *p:m_plots)p->setFollow(true);for(auto *p:m_debugPlots)p->setFollow(true);m_dashboard->follow();});
    connect(clear,&QPushButton::clicked,this,[this]{m_samples.clear();m_axes[m_selectedAxis].debugSamples.clear();m_dashboard->clearSelected();m_dirty=true;});connect(clearLog,&QPushButton::clicked,m_log,&QPlainTextEdit::clear);
    connect(m_axisTabs,&QTabBar::currentChanged,this,[this](int index){m_axis->setCurrentIndex(index==0?0:2);});
    connect(m_axis,QOverload<int>::of(&QComboBox::currentIndexChanged),this,&MainWindow::switchAxis);
    connect(saveLog,&QPushButton::clicked,this,[this]{const QString path=chooseSavePath(this,QStringLiteral("导出通信日志"),"turntable_log.txt","Text (*.txt)");if(path.isEmpty())return;
        QFile f(path);if(!f.open(QIODevice::WriteOnly|QIODevice::Truncate))log(f.errorString());else f.write(m_log->toPlainText().toUtf8());});
}
QWidget *MainWindow::buildControlTab() {
    auto *w=new QWidget;auto *layout=new QVBoxLayout(w);
    m_controlAxisLabel=new QLabel(QStringLiteral("当前控制轴：方位轴（CH0）"));
    m_controlAxisLabel->setObjectName("currentControlAxis");
    m_controlAxisLabel->setWordWrap(true);
    layout->addWidget(m_controlAxisLabel);
    w->setObjectName("standardControlPage");
    m_axis=new QComboBox(w);m_axis->setObjectName("controlAxis");m_axis->addItems(axisNames);m_axis->setCurrentIndex(0);m_axis->hide();
    if(auto *model=qobject_cast<QStandardItemModel *>(m_axis->model()))model->item(1)->setEnabled(false);
    auto *motionTabs=new QTabWidget;motionTabs->setObjectName("motionTaskTabs");motionTabs->setFixedHeight(205);layout->addWidget(motionTabs);
    auto *positionGroup=new QGroupBox(QStringLiteral("位置运动"));auto *positionForm=new QFormLayout(positionGroup);motionTabs->addTab(positionGroup,QStringLiteral("位置控制"));
    m_pos=number(0,360,0);m_pos->setObjectName("targetPosition");positionForm->addRow(QStringLiteral("目标角度 °"),m_pos);
    m_vmax=number(.001,2000,10);positionForm->addRow(QStringLiteral("最大运行速度 °/s"),m_vmax);
    auto *sendPosition=button(QStringLiteral("发送位置指令"));sendPosition->setObjectName("sendPositionCommand");positionForm->addRow(sendPosition);
    connect(sendPosition,&QPushButton::clicked,this,[this]{m_dashboard->setTask(0);sendNumber("PSEL",m_pos);});
    auto *velocityGroup=new QGroupBox(QStringLiteral("速度运动"));auto *velocityForm=new QFormLayout(velocityGroup);motionTabs->addTab(velocityGroup,QStringLiteral("速度控制"));
    connect(motionTabs,&QTabWidget::currentChanged,this,[this](int task){if(m_dashboard)m_dashboard->setTask(task);});
    m_vel=number(-2000,2000,10);velocityForm->addRow(QStringLiteral("目标速度 °/s"),m_vel);
    m_velAcc=number(.001,21474.83647,10);velocityForm->addRow(QStringLiteral("加速度 °/s²"),m_velAcc);
    auto *sendVelocity=button(QStringLiteral("发送速率指令"));sendVelocity->setObjectName("sendVelocityCommand");velocityForm->addRow(sendVelocity);
    connect(sendVelocity,&QPushButton::clicked,this,[this]{m_dashboard->setTask(1);sendNumber("VSEL",m_vel);});
    m_legacyModePanel=new QWidget;m_legacyModePanel->setObjectName("legacyModeControls");layout->addWidget(m_legacyModePanel);
    auto *modes=new QHBoxLayout(m_legacyModePanel);modes->setContentsMargins(0,0,0,0);
    auto *posMode=button(QStringLiteral("位置模式"),modes);auto *velMode=button(QStringLiteral("速度模式"),modes);
    posMode->setObjectName("legacyPositionMode");velMode->setObjectName("legacyVelocityMode");
    m_legacyOnlyButtons<<posMode<<velMode;
    connect(posMode,&QPushButton::clicked,this,[this]{sendSimple("$set,MODE,POS\n",QStringLiteral("位置模式"));});
    connect(velMode,&QPushButton::clicked,this,[this]{sendSimple("$set,MODE,VEL\n",QStringLiteral("速度模式"));});
    auto *enableRow=new QHBoxLayout;layout->addLayout(enableRow);
    auto *enable=button(QStringLiteral("投入闭环 / 使能"),enableRow);auto *disable=button(QStringLiteral("退出闭环"),enableRow);
    enable->setObjectName("enableCommand");disable->setObjectName("disableCommand");
    connect(enable,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::H743)sendSimple("$set,ENABLE,1\n",QStringLiteral("使能"));else sendBinaryAction(0x64,0,0,QStringLiteral("投入闭环"));});
    connect(disable,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::H743)sendSimple("$set,ENABLE,0\n",QStringLiteral("退出闭环"));else sendBinaryAction(0x65,0,0,QStringLiteral("退出闭环"));});
    auto *stopCurrent=button(QStringLiteral("当前轴停车"),layout);stopCurrent->setObjectName("stopCurrentAxisCommand");
    connect(stopCurrent,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::H743)send("$set,ESTOP\n",QStringLiteral("CH2停车"),true);else sendBinaryAction(0x62,0,0,QStringLiteral("当前轴停车"));});
    auto *stop=button(QStringLiteral("全部停车（CH0 + CH2）"),layout);stop->setObjectName("stopCommand");stop->setStyleSheet("background:#b83838;color:white;font-weight:bold;padding:8px");
    connect(stop,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::H743)send("$set,ESTOP\n",QStringLiteral("CH2停车"),true);else sendBinaryAction(0x62,0,0,QStringLiteral("全部停车（CH0 + CH2）"),true);});
    m_legacyQueryPanel=new QWidget;m_legacyQueryPanel->setObjectName("legacyQueryControls");layout->addWidget(m_legacyQueryPanel);
    auto *queries=new QHBoxLayout(m_legacyQueryPanel);queries->setContentsMargins(0,0,0,0);
    const QList<QPair<QString,QByteArray>> commands={{QStringLiteral("流开"),"$set,STREAM,1\n"},{QStringLiteral("流关"),"$set,STREAM,0\n"},{QStringLiteral("状态"),"$get,STATUS\n"},{QStringLiteral("规划"),"$get,PMOTION\n"},{QStringLiteral("残差统计"),"$get,POSSTAT\n"}};
    for(const auto &c:commands){auto *b=button(c.first,queries);m_legacyOnlyButtons<<b;connect(b,&QPushButton::clicked,this,[this,c]{sendSimple(c.second,c.first);});}
    layout->removeWidget(motionTabs);layout->addWidget(motionTabs);
    layout->addStretch();return w;
}
QWidget *MainWindow::buildTuningTab(){
    auto *w=new QWidget;w->setObjectName("tuningPage");auto *layout=new QVBoxLayout(w);
    auto *help=new QLabel(QStringLiteral("先读取实际参数 → 复制到输入框 → 每次小步修改一个参数 → 发送 → 核对回读与曲线。发送只改RAM；下方可明确保存到Flash。"));help->setWordWrap(true);layout->addWidget(help);
    auto *pid=new QGroupBox(QStringLiteral("PID待发送值"));auto *pidForm=new QFormLayout(pid);layout->addWidget(pid);
    m_pidLoop=new QComboBox;m_pidLoop->addItems({QStringLiteral("速度环"),QStringLiteral("位置环")});pidForm->addRow(QStringLiteral("控制环"),m_pidLoop);
    m_p=number(0,10000,.001);m_i=number(0,10000,.02);m_d=number(0,10000,0);pidForm->addRow("P",m_p);pidForm->addRow("I",m_i);pidForm->addRow("D",m_d);
    m_pidInfo=new QLabel(QStringLiteral("输入框是待发送值。发送后请核对实际回读；小数精细PID需勾选精细参数调整。位置I当前不参与计算。"));m_pidInfo->setWordWrap(true);pidForm->addRow(m_pidInfo);m_pidActual=new QLabel;m_pidActual->setWordWrap(true);m_pidActual->setObjectName("actualPidReadback");pidForm->addRow(m_pidActual);
    auto *sendPid=button(QStringLiteral("发送 PID"));sendPid->setObjectName("sendPidCommand");pidForm->addRow(sendPid);
    connect(sendPid,&QPushButton::clicked,this,[this]{QString error;QByteArray b;const bool pos=m_pidLoop->currentIndex()==1;
        if(pos&&directPositionCandidate(m_selectedAxis)) {
            const auto &a=m_axes[m_selectedAxis];
            if(!m_extensions->isChecked()||a.lastActual<0||m_clock.nsecsElapsed()/1e9-a.lastActual>2||a.actual.enabled){log(QStringLiteral("直驱参数需要精细调整已勾选、CH0已退出闭环及新鲜D4回读；仅改RAM。"));return;}
            b=tt::buildDirectPositionPid(m_p->value(),m_i->value(),m_d->value(),&error);
        }
        else if(profile()==tt::Profile::H743)b=tt::legacyPid(pos,m_p->value(),m_i->value(),m_d->value(),&error);
        else if(m_extensions->isChecked())b=tt::buildFinePid(m_axis->currentIndex()+1,pos,m_p->value(),m_i->value(),m_d->value(),&error);
        else b=tt::buildPid(m_axis->currentIndex()+1,pos,m_p->value(),m_i->value(),m_d->value(),&error);
        if(b.isEmpty())log(error);else send(b,axisNames[m_selectedAxis]+QStringLiteral(" PID参数"));});
    connect(m_pidLoop,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](int i){auto &state=m_axes[m_selectedAxis];state.pid[state.pidLoop]={m_p->value(),m_i->value(),m_d->value()};state.pidLoop=i;
        const auto &pid=state.pid[i];m_p->setValue(pid.p);m_i->setValue(pid.i);m_d->setValue(pid.d);m_i->setEnabled(i==0);refreshRateTest();});
    auto *read=button(QStringLiteral("读取当前轴实际参数"),layout);read->setObjectName("queryTuningParameters");
    connect(read,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::Document)send(tt::buildParameterQuery(m_selectedAxis+1),axisNames[m_selectedAxis]+QStringLiteral(" 实际参数查询"));});
    auto *copy=button(QStringLiteral("将实际PID复制到输入框（不发送）"),layout);copy->setObjectName("copyActualPid");
    connect(copy,&QPushButton::clicked,this,[this]{const auto &a=m_axes[m_selectedAxis];
        if(!(m_demo||m_serial.isOpen())||a.lastActual<0||m_clock.nsecsElapsed()/1e9-a.lastActual>2){log(QStringLiteral("请先获取当前轴新鲜实际参数，再复制PID。"));return;}
        const int base=m_pidLoop->currentIndex()==0?0:3;m_p->setValue(a.actual.value[base]);m_i->setValue(a.actual.value[base+1]);m_d->setValue(a.actual.value[base+2]);refreshRateTest();});
    m_pidPendingStatus=new QLabel;m_pidPendingStatus->setObjectName("pendingPidStatus");m_pidPendingStatus->setWordWrap(true);layout->addWidget(m_pidPendingStatus);
    for(auto *value:{m_p,m_i,m_d})connect(value,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this]{if(m_dashboard)refreshRateTest();});
    auto *store=new QGroupBox(QStringLiteral("上电PID（主板Flash）"));auto *storeLayout=new QVBoxLayout(store);storeLayout->setContentsMargins(7,6,7,6);
    m_pidStoreStatus=new QLabel(QStringLiteral("尚未读取保存状态；在线发送PID只修改RAM。"));m_pidStoreStatus->setObjectName("pidStoreStatus");m_pidStoreStatus->setWordWrap(true);storeLayout->addWidget(m_pidStoreStatus);
    m_pidStoreValues=new QLabel;m_pidStoreValues->setObjectName("pidStoreValues");m_pidStoreValues->setWordWrap(true);storeLayout->addWidget(m_pidStoreValues);
    auto *storeButtons=new QHBoxLayout;storeLayout->addLayout(storeButtons);m_pidStoreQuery=button(QStringLiteral("读取Flash状态"),storeButtons);m_pidStoreQuery->setObjectName("queryPidStorage");
    m_pidStoreSave=button(QStringLiteral("保存当前轴两环PID"),storeButtons);m_pidStoreSave->setObjectName("savePidStorage");m_pidStoreSave->setEnabled(false);
    connect(m_pidStoreQuery,&QPushButton::clicked,this,[this]{requestPidStorage(0);});connect(m_pidStoreSave,&QPushButton::clicked,this,[this]{requestPidStorage(1);});
    auto *storeNote=new QLabel(QStringLiteral("先发送PID并核对回读，再保存主板实际值。仅保存当前轴的两套PID；要求两轴退出闭环并停稳，不会自动撤使能。"));storeNote->setWordWrap(true);storeLayout->addWidget(storeNote);layout->addWidget(store);
    layout->addWidget(buildExtensionTab());layout->insertWidget(1,m_extensions);layout->addStretch();return w;
}
QWidget *MainWindow::buildExtensionTab() {
    auto *w=new QWidget;w->setObjectName("extensionDebugPage");auto *layout=new QVBoxLayout(w);
    m_extensionAxis=new QLabel;layout->addWidget(m_extensionAxis);
    auto *intro=new QLabel(QStringLiteral("以下是精细调试设置。勾选只允许手动发送，不会自动修改参数。位置规划参数与速度PID分别设置，发送后核对主板回读。"));intro->setWordWrap(true);layout->addWidget(intro);
    m_extensions=new QCheckBox(QStringLiteral("允许精细参数调整（默认关闭）"));m_extensions->setObjectName("enableProtocolExtensions");m_extensions->setChecked(false);layout->addWidget(m_extensions);
    auto *settings=new QWidget;auto *settingsLayout=new QVBoxLayout(settings);settingsLayout->setContentsMargins(0,0,0,0);layout->addWidget(settings);settings->setEnabled(false);
    connect(m_extensions,&QCheckBox::toggled,settings,&QWidget::setEnabled);
    auto *planningToggle=button(QStringLiteral("位置轨迹参数（按需展开）"),settingsLayout);planningToggle->setCheckable(true);
    auto *planningFields=new QWidget;auto *form=new QFormLayout(planningFields);form->setContentsMargins(0,0,0,0);settingsLayout->addWidget(planningFields);planningFields->hide();connect(planningToggle,&QPushButton::toggled,planningFields,&QWidget::setVisible);
    auto add=[&](const QString &label,QDoubleSpinBox *value,const QString &name){auto *row=new QHBoxLayout;row->addWidget(value);auto *b=button(QStringLiteral("发送扩展参数"),row);form->addRow(label,row);
        connect(b,&QPushButton::clicked,this,[this,name,value]{sendNumber(name,value);});};
    m_acc=number(.001,100000,10);add(QStringLiteral("位置规划加速度 °/s²"),m_acc,"PACC");
    m_dec=number(.001,100000,10);add(QStringLiteral("位置规划减速度 °/s²"),m_dec,"PDEC");
    m_jerk=number(.001,10000000,10);add(QStringLiteral("位置规划加加速度 °/s³"),m_jerk,"PJERK");
    auto *note=new QLabel(QStringLiteral("按需修改后手动发送，并核对首页实际回读；这些值不会随运动指令自动发送。"));note->setWordWrap(true);settingsLayout->addWidget(note);
    auto *debugRow=new QHBoxLayout;settingsLayout->addLayout(debugRow);auto *debugOn=button(QStringLiteral("开启显示反馈（两轴）"),debugRow);auto *debugOff=button(QStringLiteral("关闭显示反馈（两轴）"),debugRow);
    connect(debugOn,&QPushButton::clicked,this,[this]{if(profile()!=tt::Profile::Document||!m_extensions->isChecked()){log(QStringLiteral("实时调试扩展只用于配套修改后的二进制固件。"));return;}send(tt::buildDebugSwitch(true,10),QStringLiteral("D2开启两轴D7显示100Hz及D0深调10Hz"));});
    connect(debugOff,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::Document&&m_extensions->isChecked())send(tt::buildDebugSwitch(false,10),QStringLiteral("D2关闭两轴D7显示及D0深调"));});
    layout->addStretch();return w;
}
QWidget *MainWindow::buildContractTab() {
    auto *w=new QWidget;auto *layout=new QVBoxLayout(w);auto *intro=new QLabel(QStringLiteral("配套H743仅允许32字节、补码、位置(角度/速度)、速率(速度/加速度)。其他候选仅供对比预览，不能连接发送。切换候选会清除核实标记；连接期间锁定已确认合同，停车和退出闭环沿用该合同。"));intro->setWordWrap(true);layout->addWidget(intro);
    auto *form=new QFormLayout;layout->addLayout(form);
    m_length=new QComboBox;m_length->addItems({QStringLiteral("帧长未确认"),QStringLiteral("32字节：2保留+末尾校验"),QStringLiteral("35字节候选：5保留+末尾校验")});form->addRow(QStringLiteral("控制帧布局"),m_length);
    m_negative=new QComboBox;m_negative->addItems({QStringLiteral("负数编码未确认"),QStringLiteral("标准32位补码"),QStringLiteral("32位反码（文中示例）")});form->addRow(QStringLiteral("负数编码"),m_negative);
    m_contractConfirmed=new QCheckBox(QStringLiteral("帧布局、负数及符号规则已由固件方确认"));layout->addWidget(m_contractConfirmed);
    m_posMap=new QComboBox;m_posMap->addItems({QStringLiteral("位置参数语义未确认"),QStringLiteral("候选：P1=角度，P2=最大速度"),QStringLiteral("候选：P1=最大速度，P2=角度")});form->addRow(QStringLiteral("0x61位置"),m_posMap);
    m_velMap=new QComboBox;m_velMap->addItems({QStringLiteral("速率/加速度语义未确认"),QStringLiteral("候选：P1=加速度，P2=速度"),QStringLiteral("候选：P1=速度，P2=加速度")});form->addRow(QStringLiteral("0x69速率"),m_velMap);
    m_mappingConfirmed=new QCheckBox(QStringLiteral("上述参数含义及单位已由固件方确认"));layout->addWidget(m_mappingConfirmed);
    auto *raw=new QGroupBox(QStringLiteral("三轴原始控制字段 · 参数均按×100000编码"));auto *grid=new QGridLayout(raw);layout->addWidget(raw);
    const QStringList names={QStringLiteral("不改变 0x00"),QStringLiteral("停车 0x62"),QStringLiteral("绝对位置 0x61"),QStringLiteral("速率 0x69"),QStringLiteral("闭环 0x64"),QStringLiteral("开环 0x65"),QStringLiteral("相对位置 0x63"),QStringLiteral("摇摆 0x67"),QStringLiteral("相位 0x68"),QStringLiteral("惯组测角 0x70")};
    const int codes[]={0x00,0x62,0x61,0x69,0x64,0x65,0x63,0x67,0x68,0x70};
    grid->addWidget(new QLabel(QStringLiteral("轴 / 指令")),0,0);grid->addWidget(new QLabel("P1"),0,1);grid->addWidget(new QLabel("P2"),0,2);
    for(int a=0;a<3;++a){m_rawOpcode[a]=new QComboBox;for(int i=0;i<names.size();++i)m_rawOpcode[a]->addItem(names[i],codes[i]);
        m_rawP1[a]=number(-21474,21474,0);m_rawP2[a]=number(-21474,21474,0);
        grid->addWidget(new QLabel(axisNames[a]),a*2+1,0);grid->addWidget(m_rawOpcode[a],a*2+2,0);grid->addWidget(m_rawP1[a],a*2+2,1);grid->addWidget(m_rawP2[a],a*2+2,2);
        connect(m_rawOpcode[a],QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{updatePreview();});
        for(auto *v:{m_rawP1[a],m_rawP2[a]})connect(v,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this]{updatePreview();});
    }
    m_preview=new QPlainTextEdit;m_preview->setReadOnly(true);m_preview->setMaximumHeight(130);layout->addWidget(m_preview);
    m_rawOpcode[1]->setEnabled(false);m_rawP1[1]->setEnabled(false);m_rawP2[1]->setEnabled(false);
    auto *sendRaw=button(QStringLiteral("发送 CH0 / CH2 原始控制帧"),layout);
    sendRaw->setObjectName("sendRawCommand");
    connect(sendRaw,&QPushButton::clicked,this,[this]{QString error;if(!binaryReady(false,&error)){log(error);return;}const auto cmds=rawCommands();
        const auto b=tt::buildControl(cmds,activeContract(),&error);if(b.isEmpty()){log(error);return;}
        if(send(b,QStringLiteral("CH0 / CH2 原始控制帧")))for(int axis:{0,2})if(cmds[axis].opcode!=0)m_localTargets[axis]=NaN; // 仅清除本次操作轴的未知目标。
        });
    for(auto *combo:{m_length,m_negative,m_posMap,m_velMap})connect(combo,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{m_contractConfirmed->setChecked(false);m_mappingConfirmed->setChecked(false);updatePreview();});
    m_length->setCurrentIndex(1);m_negative->setCurrentIndex(1);m_posMap->setCurrentIndex(1);m_velMap->setCurrentIndex(2);m_contractConfirmed->setChecked(true);m_mappingConfirmed->setChecked(true);
    layout->addStretch();return w;
}
QWidget *MainWindow::buildEncoderTab() {
    auto *w=new QWidget;auto *layout=new QVBoxLayout(w);auto *info=new QLabel(QStringLiteral("C1编码器配置是文档中定义完整的20字节帧。当前H743 ASCII固件没有该命令。它会改变测量链路，应核对实际通道和编码器后操作。"));info->setWordWrap(true);layout->addWidget(info);
    auto *form=new QFormLayout;layout->addLayout(form);m_encChannel=new QSpinBox;m_encChannel->setRange(0,2);m_encChannel->setValue(2);form->addRow(QStringLiteral("通道 0~2"),m_encChannel);
    m_encProtocol=new QComboBox;m_encProtocol->addItem("BiSS-C",1);m_encProtocol->addItem("EnDat 2.2",3);m_encProtocol->setCurrentIndex(1);form->addRow(QStringLiteral("协议"),m_encProtocol);
    m_encBits=new QSpinBox;m_encBits->setRange(1,32);m_encBits->setValue(25);form->addRow(QStringLiteral("位置位数"),m_encBits);
    m_encDivider=new QSpinBox;m_encDivider->setRange(0,65535);m_encDivider->setValue(24);form->addRow(QStringLiteral("时钟分频"),m_encDivider);
    m_encPeriod=new QSpinBox;m_encPeriod->setRange(1,2147483647);m_encPeriod->setValue(50000);form->addRow(QStringLiteral("周期 / 20ns"),m_encPeriod);
    m_encAuto=new QCheckBox(QStringLiteral("自动采集"));m_encAuto->setChecked(true);layout->addWidget(m_encAuto);
    m_encConfirm=new QCheckBox(QStringLiteral("已确认设备支持C1及实际硬件参数"));layout->addWidget(m_encConfirm);
    auto *preview=button(QStringLiteral("预览 C1"),layout);auto *sendConfig=button(QStringLiteral("发送 C1"),layout);auto *text=new QPlainTextEdit;text->setReadOnly(true);text->setMaximumHeight(130);layout->addWidget(text);
    auto build=[this](QString *error){return tt::buildEncoderConfig(m_encChannel->value(),m_encProtocol->currentData().toInt(),m_encBits->value(),m_encDivider->value(),quint32(m_encPeriod->value()),m_encAuto->isChecked(),error);};
    connect(preview,&QPushButton::clicked,this,[build,text]{QString error;const auto b=build(&error);text->setPlainText(b.isEmpty()?error:QString::fromLatin1(b.toHex(' ').toUpper()));});
    connect(sendConfig,&QPushButton::clicked,this,[this,build,text]{QString error;const auto b=build(&error);text->setPlainText(b.isEmpty()?error:QString::fromLatin1(b.toHex(' ').toUpper()));
        if(profile()!=tt::Profile::Document || !m_encConfirm->isChecked()){log(QStringLiteral("C1未发送：需选择文档协议并确认设备支持及参数。"));return;}
        if(b.isEmpty())log(error);else send(b,QStringLiteral("C1编码器配置（无执行确认）"));});
    layout->addStretch();return w;
}
void MainWindow::refreshPorts(){const QString selected=m_port->currentData().toString();m_port->clear();for(const auto &p:QSerialPortInfo::availablePorts())m_port->addItem(p.portName()+" · "+p.description(),p.portName());
    const int i=m_port->findData(selected);if(i>=0)m_port->setCurrentIndex(i);}
void MainWindow::changeProfile(){
    if(m_serial.isOpen() || m_demo)return;
    const bool legacy=profile()==tt::Profile::H743;m_baud->setCurrentText(legacy?"921600":"115200");m_axis->setCurrentIndex(legacy?2:0);m_axis->setEnabled(!legacy);m_axisTabs->setEnabled(!legacy);
    auto *stop=findChild<QPushButton *>("stopCommand");stop->setText(legacy?QStringLiteral("停车（旧ASCII：CH2）"):QStringLiteral("全部停车（CH0 + CH2）"));
    m_velAcc->setEnabled(!legacy);m_velAcc->setToolTip(legacy?QStringLiteral("旧ASCII固件VSEL不携带加速度，使用原固件固定斜坡。"):
        QStringLiteral("原协议速率指令参数2，随目标速度一起发送，不是独立装订。"));
    for(auto *b:m_legacyOnlyButtons){b->setEnabled(legacy);b->setToolTip(QStringLiteral("旧ASCII固件专用。二进制运动指令自行确定模式，反馈自动发送；实时调试用D2。"));}
    m_legacyModePanel->setVisible(legacy);
    m_legacyQueryPanel->setVisible(legacy);
    resetSession();updatePreview();
}
void MainWindow::resetSession(){finishCaptureExport(QStringLiteral("会话重置，取消采样导出。"));m_parser.reset(profile());m_samples.clear();m_haveFeedback=false;m_lastFeedback=-1;m_feedbackGeneration=0;m_localTargets.fill(NaN);m_clock.restart();m_lastFrameCount=0;m_lastRateTime=0;m_frameRate=0;m_txBytes=0;m_dirty=true;
    m_details->clear();m_pidStoreTimer.stop();if(m_pidStorePending&&m_pidStoreOperation==1)m_pidStoreUncertain=true;m_pidStorePending=false;for(auto &store:m_pidStores)store.received=-1;
    for(auto &axis:m_axes){axis.debugSamples.clear();axis.lastDebug=-1;axis.debugLatest={};axis.requiredFeedbackGeneration=0;axis.lastActual=-1;axis.actual={};}
    m_lastDisplay=-1;m_displayClock={};m_displayGaps=0;m_numbersFromDisplay=false;for(auto &mean:m_displayNumbers)mean.clear();
    m_dashboard->reset();refreshDebugView();
    for(int r=0;r<3;++r)for(int c=0;c<6;++c){m_feedback->item(r,c)->setText(QStringLiteral("—"));m_feedback->item(r,c)->setToolTip(QString());}}
void MainWindow::saveAxisInputs(){
    auto &s=m_axes[m_selectedAxis];s.position=m_pos->value();s.velocity=m_vel->value();s.vmax=m_vmax->value();s.velocityAcc=m_velAcc->value();
    s.acc=m_acc->value();s.dec=m_dec->value();s.jerk=m_jerk->value();s.extensions=m_extensions->isChecked();
    s.rateShape=m_rateShape->currentIndex();s.rateJerk=m_rateJerk->value();s.pidLoop=m_pidLoop->currentIndex();s.pid[s.pidLoop]={m_p->value(),m_i->value(),m_d->value()};
}
void MainWindow::switchAxis(int axis){
    if((axis!=0&&axis!=2)||(profile()==tt::Profile::H743&&axis!=2)){
        const QSignalBlocker block(m_axis),tabsBlock(m_axisTabs);m_axis->setCurrentIndex(m_selectedAxis);m_axisTabs->setCurrentIndex(m_selectedAxis==0?0:1);return;
    }
    saveAxisInputs();m_selectedAxis=axis;m_dashboard->setAxis(axis);auto &s=m_axes[axis];
    {const QSignalBlocker block(m_axisTabs);m_axisTabs->setCurrentIndex(axis==0?0:1);}
    m_pos->setValue(s.position);m_vel->setValue(s.velocity);m_vmax->setValue(s.vmax);m_velAcc->setValue(s.velocityAcc);
    m_acc->setValue(s.acc);m_dec->setValue(s.dec);m_jerk->setValue(s.jerk);m_extensions->setChecked(s.extensions);
    {const QSignalBlocker block(m_pidLoop);m_pidLoop->setCurrentIndex(s.pidLoop);}
    const auto &pid=s.pid[s.pidLoop];m_p->setValue(pid.p);m_i->setValue(pid.i);m_d->setValue(pid.d);
    m_rateShape->setCurrentIndex(s.rateShape);m_rateJerk->setValue(s.rateJerk);m_details->clear();refreshDebugView();m_dirty=true;updateUi();
}
void MainWindow::connectSerial(){
    if(m_serial.isOpen() || m_demo){disconnectSerial();return;}
    QString error;if(profile()==tt::Profile::Document&&!binaryReady(true,&error)){log(error);return;}
    if(m_port->currentData().toString().isEmpty()){log(QStringLiteral("没有可用串口，请接入串口适配器后刷新。"));return;}
    m_serial.setPortName(m_port->currentData().toString());m_serial.setBaudRate(m_baud->currentText().toInt());m_serial.setDataBits(QSerialPort::Data8);
    m_serial.setParity(QSerialPort::NoParity);m_serial.setStopBits(QSerialPort::OneStop);m_serial.setFlowControl(QSerialPort::NoFlowControl);
    if(!m_serial.open(QIODevice::ReadWrite)){log(QStringLiteral("打开失败：%1").arg(m_serial.errorString()));return;}
    if(!lockSession(&error)){m_serial.close();log(error);return;}
    resetSession();m_baud->setEnabled(false);m_port->setEnabled(false);m_open->setText(QStringLiteral("断开连接"));
    log(QStringLiteral("已连接 %1 @ %2，未自动发送使能或运动指令。").arg(m_serial.portName()).arg(m_serial.baudRate()));
}
void MainWindow::disconnectSerial(){m_pidStoreTimer.stop();if(m_pidStorePending&&m_pidStoreOperation==1)m_pidStoreUncertain=true;m_pidStorePending=false;finishCaptureExport(QStringLiteral("连接关闭，取消采样导出。"));m_txTimer.stop();m_queue.clear();m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;m_demoTimer.stop();m_demo=false;m_serial.close();stopRecording();
    m_sessionLocked=false;setContractControlsEnabled(true);m_baud->setEnabled(true);m_port->setEnabled(true);m_open->setText(QStringLiteral("连接串口"));
    m_haveFeedback=false;m_dirty=true;log(QStringLiteral("已关闭本机串口连接。转台运动与使能状态以主板为准。"));}
void MainWindow::startDemo(){
    if(m_serial.isOpen())return;if(m_demo){disconnectSerial();return;}QString error;if(!lockSession(&error)){log(error);return;}resetSession();m_demo=true;m_demoCounter=0;
    m_port->setEnabled(false);m_baud->setEnabled(false);m_open->setText(QStringLiteral("结束演示"));m_demoTimer.start();
    log(QStringLiteral("离线演示开始：模拟帧经过真实解析器；不会打开串口，所有发送操作只记录预览。"));
}
void MainWindow::demoTick(){
    const double t=m_clock.nsecsElapsed()/1e9;tt::Telemetry v;v.positionTarget=90;v.speedCommand=2*std::cos(t);
    for(int a=0;a<3;++a){v.position[a]=std::fmod(90+a*15+3*t+.03/1.7*std::sin(t*1.7+a),360.);v.velocity[a]=3+.03/1.7*(std::sin(t*1.7+a)-std::sin((t-1)*1.7+a));v.auxiliary[a]=.3+.02*std::sin(t*1.7+a);v.status[a]=0x71;}
    const int count=profile()==tt::Profile::H743?10:1;
    for(int i=0;i<count;++i){v.counter=m_demoCounter++;const auto b=tt::demoFeedback(profile(),v);receive(b.left(13));receive(b.mid(13));}
    if(profile()==tt::Profile::Document && m_demoCounter%5==0){
        for(int axis:{0,2}){tt::DebugData d;d.axis=quint8(axis);d.tick=quint32(t*1000);d.sequence=m_demoCounter/5;d.target=v.positionTarget+axis*15;d.velocity=v.velocity;
        d.hasMotionParameters=true;d.vmax=d.acc=d.dec=d.jerk=10;
        for(int a=0;a<3;++a)d.rawPosition[a]=quint32(v.position[a]*(a==1?16777216.0:33554432.0)/360.0);
        d.command=3;for(int a=0;a<3;++a)d.velocity[a]=3+.03*std::cos(t*1.7+a);d.referencePosition=v.position[axis]+.0002*std::sin(t*4);d.referenceVelocity=3;d.output=v.auxiliary[axis];d.enabled=1;d.busy=0;d.encoderStatus=11;d.sampleSequence=quint16(t*1000);
        tt::ActualParameters actual;actual.axis=quint8(axis);actual.tick=d.tick;actual.revision=1;actual.enabled=1;actual.shape=axis==0?1:0;actual.value={{.4,.44,0,5,0,15,10,10,.5,10,10,10,10,5}};ingestParameters(actual);
        ingestDebug(d); // 离线模拟调试量；真实D0编解码另有跨端测试。
        }
    }
}
void MainWindow::receive(const QByteArray &bytes){
    if(m_raw.isOpen() && m_raw.write(bytes)!=bytes.size()){log(QStringLiteral("原始接收记录写入失败，停止记录。"));stopRecording();}
    const auto packets=m_parser.feed(bytes);
    static qint64 lastHexMs=0;const qint64 now=m_clock.elapsed();
    for(const auto &p:packets){
        if(p.kind==tt::Packet::Feedback)ingest(p.telemetry);
        else if(p.kind==tt::Packet::Debug)ingestDebug(p.debug);
        else if(p.kind==tt::Packet::Display)ingestDisplay(p.display);
        else if(p.kind==tt::Packet::Actual)ingestParameters(p.actual);
        else if(p.kind==tt::Packet::Storage)ingestPidStorage(p.storage);
        else if(p.kind==tt::Packet::Capture)ingestCapture(p.capture);
        else if(p.kind==tt::Packet::Parameters)log(QStringLiteral("RX 参数回读 0x%1（字段映射待确认） %2").arg(p.parameterId,2,16,QChar('0')).arg(QString::fromLatin1(p.raw.toHex(' '))));
        else handleText(p.text);
        if(m_hexLog->isChecked() && (now-lastHexMs>=50 || now<lastHexMs)){log("RX HEX "+QString::fromLatin1(p.raw.toHex(' ').toUpper()));lastHexMs=now;}
    }
}
void MainWindow::ingest(const tt::Telemetry &t){
    const double now=m_clock.nsecsElapsed()/1e9;m_dashboard->ingestTelemetry(t,now);m_latest=t;m_lastFeedback=now;m_haveFeedback=true;++m_feedbackGeneration;m_dirty=true;
    if(t.legacy)m_localTargets[2]=t.positionTarget;
    PlotSample p;p.time=now;p.position=t.position;p.velocity.fill(NaN);p.auxiliary.fill(NaN);p.error.fill(NaN);
    for(int a=0;a<3;++a){if(t.hasVelocity[a])p.velocity[a]=t.velocity[a];if(!t.legacy || a==2)p.auxiliary[a]=t.auxiliary[a];
        if(std::isfinite(m_localTargets[a]))p.error[a]=tt::wrap180(m_localTargets[a]-t.position[a]);}
    if(m_lastDisplay>=0&&now-m_lastDisplay<=.5)m_displayNumbers[1].append(qRound64(now*1000),t.position[1],t.hasVelocity[1]?t.velocity[1]:0);
    if(m_lastDisplay<0||now-m_lastDisplay>.5){
        if(m_numbersFromDisplay){for(auto &mean:m_displayNumbers)mean.clear();m_numbersFromDisplay=false;}
        for(int a=0;a<3;++a)m_displayNumbers[a].append(qRound64(now*1000),t.position[a],t.hasVelocity[a]?t.velocity[a]:0);
        m_samples.append(p);if(m_samples.size()>65000)m_samples.remove(0,5000);
    }
    if(m_csv.isOpen()){
        QString line=QString::number(now,'f',9)+","+(t.legacy?"h743":"document")+","+QString::number(t.source)+","+(t.legacy?QString::number(t.counter):QString());
        for(int a=0;a<3;++a)line+=","+display(t.position[a],9)+","+(t.hasVelocity[a]?display(t.velocity[a],9):QString())+","+
            ((!t.legacy||a==2)?display(t.auxiliary[a],9):QString())+","+(t.hasStatus?QString::number(t.status[a]):QString())+","+
            (std::isfinite(m_localTargets[a])?display(m_localTargets[a],9):QString())+","+(std::isfinite(p.error[a])?display(p.error[a],9):QString());
        line+=","+(t.legacy?QString::number(t.din):QString())+","+(t.legacy?QString::number(t.encoderErrors):QString())+","+(t.legacy?display(t.speedCommand,9):QString())+"\n";
        const QByteArray encoded=line.toUtf8();if(m_csv.write(encoded)!=encoded.size()){log(QStringLiteral("CSV写入失败，停止记录。"));stopRecording();}
    }
}
void MainWindow::ingestDisplay(const tt::DisplayData &d){
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool restart=m_lastDisplay<0||now-m_lastDisplay>.5;
    if(restart){m_displayClock={};m_displayBaseHost=now;for(auto &mean:m_displayNumbers)mean.clear();m_samples.clear();}
    const qint64 ms=m_displayClock.map(d.tick);
    if(m_displayClock.reset){m_displayBaseHost=now;m_samples.clear();for(auto &mean:m_displayNumbers)mean.clear();}
    if(!restart){const quint32 delta=d.tick-m_lastDisplayTick;if(delta>10&&delta<0x80000000u)m_displayGaps+=(delta/10)-1;}
    m_lastDisplayTick=d.tick;m_lastDisplay=now;m_numbersFromDisplay=true;
    m_dashboard->ingestDisplay(d,now);
    PlotSample p;p.time=m_displayBaseHost+ms*.001;p.position.fill(NaN);p.velocity.fill(NaN);p.error.fill(NaN);p.auxiliary.fill(NaN);
    for(int a:{0,2}){
        m_displayNumbers[a].append(ms,d.position[a],d.velocity[a]);
        p.position[a]=d.position[a];p.velocity[a]=d.velocity[a];
        if(std::isfinite(m_localTargets[a]))p.error[a]=tt::wrap180(m_localTargets[a]-d.position[a]);
        if(!m_samples.isEmpty())p.breakPositionBefore[a]=std::abs(p.position[a]-m_samples.last().position[a])>180.;
    }
    m_samples.append(p);if(m_samples.size()>65000)m_samples.remove(0,5000);m_dirty=true;
    if(m_displayCsv.isOpen()){
        QString line=QString::number(now,'f',9)+","+QString::number(d.tick)+","+QString::number(d.sequence);
        for(int a:{0,2})line+=","+display(d.position[a],9)+","+display(d.velocity[a],9)+","+display(m_displayNumbers[a].position(),9)+","+display(m_displayNumbers[a].velocity(),9);
        const auto bytes=(line+"\n").toUtf8();if(m_displayCsv.write(bytes)!=bytes.size()){log(QStringLiteral("显示数据CSV写入失败"));stopRecording();}
    }
}
void MainWindow::ingestDebug(const tt::DebugData &d){
    if(d.axis!=0&&d.axis!=2)return;
    auto &state=m_axes[d.axis];
    if((state.debugLatest.zone==3)!=(d.zone==3)){state.lastActual=-1;state.actual={};}
    state.debugLatest=d;state.lastDebug=m_clock.nsecsElapsed()/1e9;m_dashboard->ingestDebug(d,state.lastDebug);m_localTargets[d.axis]=d.target;
    PlotSample p;p.time=state.lastDebug;p.position.fill(NaN);p.velocity={{d.command,d.velocity[d.axis],d.referenceVelocity}};p.auxiliary={{d.output,NaN,NaN}};
    const double angle=double(d.rawPosition[d.axis])*360.0/33554432.0;p.error={{tt::wrap180(d.referencePosition-angle),tt::wrap180(d.target-angle),NaN}};
    state.debugSamples.append(p);if(state.debugSamples.size()>65000)state.debugSamples.remove(0,5000);m_dirty=true;
    if(d.axis==m_selectedAxis)refreshDebugView();
    if(m_debugCsv.isOpen()){
        QString line=QString::number(state.lastDebug,'f',9)+","+QString::number(d.tick)+","+QString::number(d.sequence);
        for(auto raw:d.rawPosition)line+=","+QString::number(raw);for(auto v:d.velocity)line+=","+display(v,9);
        for(double v:{d.target,d.command,d.referencePosition,d.referenceVelocity,d.output})line+=","+display(v,9);
        for(int v:{int(d.zone),int(d.busy),int(d.inPosition),int(d.watchdog),int(d.enabled),int(d.encoderStatus),int(d.encoderErrors),int(d.sampleSequence),int(d.lastError),int(d.rejectedLowByte)})line+=","+QString::number(v);
        for(double v:{d.vmax,d.acc,d.dec,d.jerk})line+=","+(d.hasMotionParameters?display(v,9):QString());
        const auto bytes=(line+","+QString::number(d.axis)+"\n").toUtf8();if(m_debugCsv.write(bytes)!=bytes.size()){log(QStringLiteral("调试CSV写入失败，停止记录。"));stopRecording();}
    }
}
void MainWindow::refreshDebugView(){
    const auto &s=m_axes[m_selectedAxis];const auto &d=s.debugLatest;const QString axis=axisNames[m_selectedAxis];
    m_controlAxisLabel->setText(QStringLiteral("当前控制轴：%1轴（CH%2）")
        .arg(m_selectedAxis==0?QStringLiteral("方位"):QStringLiteral("横滚")).arg(m_selectedAxis));
    m_controlAxisLabel->setStyleSheet(m_selectedAxis==0?
        "font-size:16px;font-weight:bold;color:#145a83;background:#e8f4fb;border:1px solid #72aaca;border-radius:4px;padding:9px;":
        "font-size:16px;font-weight:bold;color:#1b6544;background:#eaf6ef;border:1px solid #73aa8b;border-radius:4px;padding:9px;");
    m_extensionAxis->setText(QStringLiteral("当前分区：%1 · 参数单独保存与发送").arg(axis));
    m_planningGroup->setTitle(axis+QStringLiteral("规划参数（主板回读）"));
    m_debugLegend->setText(QStringLiteral("%1：蓝=速度指令 / 橙=本轴实时速度 / 绿=规划速度。下图为规划跟踪误差；最终位置残差见基本曲线页。").arg(axis));
    const QStringList titles={QStringLiteral("实时速度 / °/s"),QStringLiteral("规划跟踪误差 / °"),QStringLiteral("DAC电压指令 / V")};
    for(int n=0;n<3;++n){m_debugPlots[n]->setSamples(&s.debugSamples);m_debugPlots[n]->setTitle(axis+" "+titles[n]);}
    if(s.lastDebug<0)m_debugLabel->setText(axis+QStringLiteral(" · 等待本轴D0调试反馈"));
    else{
        const QStringList errors={QStringLiteral("无"),QStringLiteral("轴未实现"),QStringLiteral("参数非法"),QStringLiteral("指令未实现"),QStringLiteral("未使能/编码器无有效反馈"),QStringLiteral("队列满"),QStringLiteral("运行期编码器配置不支持"),QStringLiteral("位置运动中拒绝换指令"),QStringLiteral("FPGA未就绪或已触发联锁"),QStringLiteral("切换模式前需停车"),QStringLiteral("CH0输出接线未确认"),QStringLiteral("采样忙/需退出闭环"),QStringLiteral("采样中参数锁定"),QStringLiteral("采样ID/轴不匹配"),QStringLiteral("PID Flash写入失败"),QStringLiteral("PID Flash分区/芯片不支持"),QStringLiteral("直驱试验拒绝旧位置PID/Flash保存"),QStringLiteral("直驱试验保护触发，CH0已停机")};
        m_debugLabel->setText(QStringLiteral("%1 | 设备tick=%2ms | 调试序号=%3 | zone=%4（0串级纠偏/1微步/2积分保持/3位置直驱候选）| busy=%5 | 到位=%6 | 使能=%7 | 看门狗=%8\n采样序号=%9 | 编码器状态=0x%10 | 错误帧=%11 | 最近拒绝原因=%12 | 拒绝计数低字节=%13")
            .arg(axis).arg(d.tick).arg(d.sequence).arg(d.zone).arg(d.busy).arg(d.inPosition).arg(d.enabled).arg(d.watchdog).arg(d.sampleSequence)
            .arg(d.encoderStatus,4,16,QChar('0')).arg(d.encoderErrors).arg(d.lastError<errors.size()?errors[d.lastError]:tt::rejectionCodeText(d.lastError)).arg(d.rejectedLowByte));
    }
    refreshPlanningReadback();
}
void MainWindow::refreshPlanningReadback(){
    const auto &state=m_axes[m_selectedAxis];const auto &d=state.debugLatest;
    const bool available=state.lastDebug>=0&&d.hasMotionParameters;
    const double values[4]={d.vmax,d.acc,d.dec,d.jerk};
    for(int n=0;n<4;++n)m_planningValues[n]->setText(available?display(values[n],3):QStringLiteral("—"));
    QString text;bool current=false;
    if(state.lastDebug<0)text=QStringLiteral("尚未收到本轴主板规划参数");
    else if(!available)text=QStringLiteral("旧版调试帧未包含规划参数，请更新主板固件");
    else if(!m_demo&&!m_serial.isOpen())text=QStringLiteral("连接已断开 · 显示上次主板回读值");
    else if(m_clock.nsecsElapsed()/1e9-state.lastDebug>.5)text=QStringLiteral("参数回读超时 · 显示上次回读值");
    else{current=true;text=m_demo?QStringLiteral("离线演示 · 模拟回读值"):QStringLiteral("主板实际回读 · 设备时间 %1 ms").arg(d.tick);}
    m_planningState->setText(text);m_planningState->setStyleSheet(current?"color:#1d7b56":"color:#b64629");
}
void MainWindow::updateUi(){
    const double now=m_clock.nsecsElapsed()/1e9;const auto &s=m_parser.stats();
    if(now-m_lastRateTime>=1){m_frameRate=(s.frames-m_lastFrameCount)/(now-m_lastRateTime);m_lastFrameCount=s.frames;m_lastRateTime=now;
        if(m_csv.isOpen() && (!m_csv.flush() || !m_raw.flush() || !m_debugCsv.flush() || (m_displayCsv.isOpen()&&!m_displayCsv.flush()))){log(QStringLiteral("记录刷新失败，停止记录。"));stopRecording();}}
    const bool stale=!m_haveFeedback || m_lastFeedback<0 || now-m_lastFeedback>.5;
    const QString state=m_demo?QStringLiteral("离线演示 · 模拟数据"):(m_serial.isOpen()?QStringLiteral("串口已连接"):QStringLiteral("串口未连接"));
    m_connection->setText(state+" | "+(stale?QStringLiteral("反馈超时/无有效反馈"):QStringLiteral("正在接收有效反馈"))+
        (m_lastFeedback>=0?QStringLiteral(" | 距最后反馈 %1 ms").arg((now-m_lastFeedback)*1000,0,'f',0):QString()));
    m_connection->setStyleSheet(stale?"color:#b64629;font-weight:600":"color:#1d7b56;font-weight:600");
    m_stats->setText(QStringLiteral("RX %1 B | TX %2 B | 有效反馈 %3 | %4 Hz | 校验错 %5 | 丢弃 %6 B | 参数帧 %7 | 计数缺口 %8%9")
        .arg(s.bytes).arg(m_txBytes).arg(s.frames).arg(m_frameRate,0,'f',1).arg(s.badChecksums).arg(s.discarded).arg(s.parameterFrames)
        .arg(s.counterGaps).arg(profile()==tt::Profile::H743?QStringLiteral("（含固件应答占用时隙）"):QStringLiteral("（文档协议无序号，不统计丢帧）")));
    if(m_haveFeedback && !m_samples.isEmpty()){
        const auto &p=m_samples.last();
        for(int a=0;a<3;++a){
            const bool fast=(a==0||a==2)&&m_lastDisplay>=0&&now-m_lastDisplay<=.5;
            m_feedback->item(a,0)->setText(display(m_displayNumbers[a].position()));
            m_feedback->item(a,1)->setText(m_latest.hasVelocity[a]?display(fast||m_latest.legacy?m_displayNumbers[a].velocity():m_latest.velocity[a]):QStringLiteral("无反馈"));
            m_feedback->item(a,2)->setText(display(tt::wrap180(m_localTargets[a]-m_latest.position[a])));m_feedback->item(a,3)->setText(display(m_latest.auxiliary[a]));
            m_feedback->item(a,4)->setText(m_latest.hasStatus?QStringLiteral("0x%1").arg(m_latest.status[a],2,16,QChar('0')):QStringLiteral("无状态字"));
            const QString explanation=m_latest.hasStatus?tt::statusText(m_latest.status[a]):QStringLiteral("当前固件通过文本查询状态");
            m_feedback->item(a,5)->setText(explanation);m_feedback->item(a,5)->setToolTip(explanation);}
        const int a=m_axis->currentIndex();double total=0,total2=0,minimum=1e100,maximum=-1e100;int n=0;
        for(int i=m_samples.size()-1;i>=0 && p.time-m_samples[i].time<=10;--i){const double v=m_samples[i].error[a];if(std::isfinite(v)){total+=v;total2+=v*v;minimum=qMin(minimum,v);maximum=qMax(maximum,v);++n;}}
        m_details->setText(QStringLiteral("%1 | %2 | 最近10s目标残差：n=%3，均值=%4°，RMS=%5°，峰峰值=%6°\n时间轴：D7使用设备采样时间映射；旧反馈使用主机接收时间。缓存上限65000帧；显示均值不用于定位精度验收。CSV保留原始反馈及单独的.display.csv。")
            .arg(axisNames[a]+" | "+(m_latest.legacy?QStringLiteral("速度：CH2位置差分滤波值；辅助输出：DAC电压指令"):
                QStringLiteral("数字：1秒显示平均；位置/速度曲线：D7的10ms显示平均，100Hz；误差验收看原始D0/D5")))
            .arg(m_latest.source==1?QStringLiteral("测角源：惯组（协议标记）"):QStringLiteral("测角源：编码器"))
            .arg(n).arg(n?display(total/n):QStringLiteral("—")).arg(n?display(std::sqrt(total2/n)):QStringLiteral("—")).arg(n?display(maximum-minimum):QStringLiteral("—")));
    }
    if(m_lastDisplay>=0)m_stats->setText(m_stats->text()+QStringLiteral(" | D7显示 %1帧 / 时间戳缺口 %2%3")
        .arg(s.displayFrames).arg(m_displayGaps).arg(now-m_lastDisplay>.5?QStringLiteral("（已超时，曲线回退实际反馈频率）"):QStringLiteral("（10ms/点）")));
    const auto &axisState=m_axes[m_selectedAxis];
    if(axisState.lastDebug>=0 && now-axisState.lastDebug>.5)m_debugLabel->setText(axisNames[m_selectedAxis]+QStringLiteral(" · D0调试反馈已超时，最后数据仅供历史查看。"));
    refreshPlanningReadback();refreshRateTest();refreshPidStorage();m_dashboard->refresh(now,m_demo||m_serial.isOpen(),m_demo);
    if(m_dirty && !m_pause->isChecked()){for(auto *p:m_plots)p->update();for(auto *p:m_debugPlots)p->update();m_dirty=false;}
}
void MainWindow::log(const QString &s){m_log->appendPlainText(QDateTime::currentDateTime().toString("HH:mm:ss.zzz")+"  "+s);}
bool MainWindow::send(const QByteArray &b,const QString &description,bool priority){
    if(b.isEmpty())return false;
    const bool storageQuery=b.size()==20&&quint8(b[2])==0xd6&&b[7]==0;
    if((m_pidStoreUncertain||(m_pidStorePending&&m_pidStoreOperation==1))&&!priority&&!storageQuery){log(QStringLiteral("PID Flash保存进行中或结果未确认；先读取Flash状态，暂不发送运动或参数设置。"));return false;}
    std::array<bool,3> needsFeedback{{false,false,false}};
    if(profile()==tt::Profile::Document){
        QString error;if(!binaryReady(false,&error)){log(error);return false;}
        if(b.startsWith(QByteArray::fromHex("a5a5"))&&(b.size()==32||b.size()==35)){
            if(b.size()!=32){log(QStringLiteral("未发送：配套H743仅支持32字节控制帧，其他候选仅供预览。"));return false;}
            bool motion=false,safety=false,enable=false;
            for(int axis=0;axis<3;++axis){const quint8 op=quint8(b.at(2+9*axis));
                if(axis==1&&op!=0){log(QStringLiteral("未发送：CH1仅测角，不支持控制。"));return false;}
                motion=motion||op==0x61||op==0x63||op==0x67||op==0x68||op==0x69||op==0x70;
                safety=safety||op==0x62||op==0x65;enable=enable||op==0x64;
                needsFeedback[axis]=op==0x62||op==0x64||op==0x65;}
            if(m_exporting&&(motion||enable)){log(QStringLiteral("采样导出中，请完成或取消导出后再使能/运动。"));return false;}
            if(motion&&(safety||enable)){log(QStringLiteral("未发送：运动不能与停车、开环或使能混在同一帧中。"));return false;}
            for(int axis:{0,2}){const quint8 op=quint8(b.at(2+9*axis));
                if((op==0x61||op==0x63||op==0x67||op==0x68||op==0x69||op==0x70)&&!motionReady(axis,&error)){log(error);return false;}}
            if(motion&&(m_waiting||!m_queue.isEmpty()||m_serial.bytesToWrite()>0)){
                log(QStringLiteral("未发送：发送尚未完成；运动指令不排队，请确认反馈后重新操作。"));return false;}
            if(safety)priority=true;
        }else if(b.size()==24&&b.startsWith(QByteArray::fromHex("a5a5"))){
            const quint8 type=quint8(b.at(2)),axis=quint8(b.at(6));
            if((type==0xc6||type==0xd1||type==0xd3)&&axis!=1&&axis!=3){log(QStringLiteral("未发送：参数轴仅支持方位CH0或横滚CH2。"));return false;}
        }
    }
    auto requireNewFeedback=[&]{for(int axis:{0,2})if(needsFeedback[axis])m_axes[axis].requiredFeedbackGeneration=m_feedbackGeneration+1;};
    if(m_demo){requireNewFeedback();
        log(QStringLiteral("演示，仅预览TX [%1] %2").arg(description,QString::fromLatin1(b.toHex(' ').toUpper())));return false;}
    if(!m_serial.isOpen()){log(QStringLiteral("未发送：串口未连接。"));return false;}
    if(!queueTx(b,description,priority))return false;
    requireNewFeedback();
    pumpTx();return true;
}
bool MainWindow::queueTx(const QByteArray &b,const QString &description,bool priority){
    if(priority){
        std::array<bool,3> cancelAxis{{false,false,false}};
        if(profile()==tt::Profile::Document&&b.size()==32&&b.startsWith(QByteArray::fromHex("a5a5"))){
            for(int axis:{0,2}){const quint8 op=quint8(b.at(2+9*axis));cancelAxis[axis]=op==0x62||op==0x65;}
        }
        const bool scoped=cancelAxis[0]||cancelAxis[2];
        auto remaining=[&](const Pending &pending){
            Pending kept=pending;
            if(!scoped)return Pending{}; // 旧ASCII的停车/开环只控制CH2，沿用原先的整队取消。
            if(kept.bytes.startsWith(QByteArray::fromHex("a5a5"))){
                if(kept.bytes.size()==32){
                    bool changed=false,hasCommand=false;
                    for(int axis=0;axis<3;++axis){const int offset=2+9*axis;
                        if(cancelAxis[axis]&&quint8(kept.bytes.at(offset))!=0){kept.bytes.replace(offset,9,QByteArray(9,0));changed=true;}
                        hasCommand=hasCommand||quint8(kept.bytes.at(offset))!=0;
                    }
                    if(changed&&!hasCommand)return Pending{};
                    if(changed)kept.bytes[31]=char(tt::sum(kept.bytes,0,31));
                }else if(kept.bytes.size()==24){
                    const quint8 type=quint8(kept.bytes.at(2)),wireAxis=quint8(kept.bytes.at(6));
                    if((type==0xc6||type==0xd1||type==0xd3)&&wireAxis>=1&&wireAxis<=3&&cancelAxis[wireAxis-1])return Pending{};
                }
            }
            return kept; // D2等全局设置保留，单轴安全动作不取消另一轴的工作。
        };
        QQueue<Pending> retained;
        for(const auto &pending:m_queue){const auto kept=remaining(pending);if(!kept.bytes.isEmpty())retained.enqueue(kept);}
        m_queue=retained;
        if(m_waiting&&m_writeOffset>0&&m_writeOffset<m_pending.bytes.size()){
            m_priorityAfterPending=true; // 先补齐已提交前缀的帧，再发送优先指令。
        }else{
            if(m_waiting&&m_writeOffset==0){const auto kept=remaining(m_pending);if(!kept.bytes.isEmpty())m_queue.prepend(kept);}
            m_txTimer.stop();m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;
        }
    }
    if(!priority&&m_queue.size()>=32){log(QStringLiteral("未发送：指令队列已满。"));return false;}
    // 安全指令优先于保留下来的其它轴工作，且不能被另一轴的满队列阻塞。
    if(priority)m_queue.prepend({b,description});else m_queue.enqueue({b,description});return true;
}
void MainWindow::finishSubmittedWrite(){
    if(!m_waiting||m_writeOffset<m_pending.bytes.size())return;
    if(profile()==tt::Profile::Document&&m_pending.bytes.size()==32&&m_pending.bytes.startsWith(QByteArray::fromHex("a5a5"))){
        // 排队期间收到的旧闭环状态不能满足该动作之后的反馈要求。
        for(int axis:{0,2}){const quint8 op=quint8(m_pending.bytes.at(2+9*axis));
            if(op==0x62||op==0x64||op==0x65)m_axes[axis].requiredFeedbackGeneration=m_feedbackGeneration+1;}
    }
    if(profile()==tt::Profile::Document||m_priorityAfterPending){
        m_txTimer.stop();m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;
        QTimer::singleShot(0,this,[this]{pumpTx();});
    }
}
void MainWindow::pumpTx(){
    if(!m_serial.isOpen())return;
    if(!m_waiting){if(m_queue.isEmpty())return;m_pending=m_queue.dequeue();m_waiting=true;m_writeOffset=0;}
    if(m_writeOffset<m_pending.bytes.size()){
        const qint64 n=m_serial.write(m_pending.bytes.constData()+m_writeOffset,m_pending.bytes.size()-m_writeOffset);
        if(n<0){log(QStringLiteral("写串口失败：%1；通信失败，停车状态未确认，取消后续队列，不自动重发。").arg(m_serial.errorString()));
            m_queue.clear();m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;m_txTimer.stop();return;}
        m_writeOffset+=n;m_txBytes+=quint64(n);
        if(m_writeOffset<m_pending.bytes.size()){m_txTimer.start();return;}
        log(QStringLiteral("TX已提交 [%1] %2%3").arg(m_pending.description,QString::fromLatin1(m_pending.bytes.toHex(' ').toUpper()),
            profile()==tt::Profile::Document?QStringLiteral("；协议无通用ACK，执行未确认"):
                (m_priorityAfterPending?QStringLiteral("；优先指令待发，跳过本帧ACK等待"):QStringLiteral("；等待固件应答"))));
        m_txTimer.start();
    }
    finishSubmittedWrite();
}
void MainWindow::completeReply(bool ok){if(!m_waiting||m_writeOffset<m_pending.bytes.size())return;m_txTimer.stop();log((ok?QStringLiteral("收到固件应答："):QStringLiteral("固件拒绝："))+m_pending.description);
    m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;if(!ok)m_queue.clear();QTimer::singleShot(0,this,[this]{pumpTx();});}
void MainWindow::handleText(const QString &line){
    if(!line.startsWith("[ENC]"))log("RX "+line);
    if(line=="OK")completeReply(true);else if(line.startsWith("ERR,"))completeReply(false);
    else if(line.startsWith("STA,") || line.startsWith("PMOT,") || line.startsWith("POSN,")){
        const QByteArray expected=line.startsWith("STA,")?"$get,STATUS\n":(line.startsWith("PMOT,")?"$get,PMOTION\n":"$get,POSSTAT\n");
        if(m_waiting && m_pending.bytes==expected)completeReply(true);
    }
}
tt::ControlContract MainWindow::contract()const{tt::ControlContract c;c.length=m_length->currentIndex()==1?32:(m_length->currentIndex()==2?35:0);
    c.negative=m_negative->currentIndex()==1?tt::NegativeEncoding::TwosComplement:(m_negative->currentIndex()==2?tt::NegativeEncoding::OnesComplement:tt::NegativeEncoding::Unknown);return c;}
tt::ControlContract MainWindow::activeContract()const{return m_sessionLocked?m_sessionContract:contract();}
void MainWindow::setContractControlsEnabled(bool enabled){
    for(auto *combo:{m_profileBox,m_length,m_negative,m_posMap,m_velMap})combo->setEnabled(enabled);
    m_contractConfirmed->setEnabled(enabled);m_mappingConfirmed->setEnabled(enabled);
}
bool MainWindow::lockSession(QString *why){
    if(profile()==tt::Profile::Document&&!binaryReady(true,why))return false;
    m_sessionProfile=profile();m_sessionContract=contract();m_sessionPosMap=m_posMap->currentIndex();m_sessionVelMap=m_velMap->currentIndex();
    m_sessionLocked=true;setContractControlsEnabled(false);return true;
}
std::array<tt::AxisCommand,3> MainWindow::rawCommands()const{std::array<tt::AxisCommand,3> a;for(int i=0;i<3;++i){a[i].opcode=quint8(m_rawOpcode[i]->currentData().toInt());a[i].p1=m_rawP1[i]->value();a[i].p2=m_rawP2[i]->value();}return a;}
void MainWindow::updatePreview(){QString error;const auto b=tt::buildControl(rawCommands(),contract(),&error);m_preview->setPlainText(b.isEmpty()?error:QStringLiteral("候选预览（不代表协议已确认） %1字节\n%2").arg(b.size()).arg(QString::fromLatin1(b.toHex(' ').toUpper())));}
bool MainWindow::binaryReady(bool mapping,QString *why)const{
    if(profile()!=tt::Profile::Document){*why=QStringLiteral("未发送：当前不是文档协议模式。");return false;}
    Q_UNUSED(mapping);
    if(!m_sessionLocked&&(!m_contractConfirmed->isChecked()||!m_mappingConfirmed->isChecked())){
        *why=QStringLiteral("未发送：控制帧布局、负数或参数映射尚未确认。请在协议核对页处理。");return false;}
    const auto c=activeContract();const int pos=m_sessionLocked?m_sessionPosMap:m_posMap->currentIndex();const int vel=m_sessionLocked?m_sessionVelMap:m_velMap->currentIndex();
    if(c.length!=32||c.negative!=tt::NegativeEncoding::TwosComplement||pos!=1||vel!=2){
        *why=QStringLiteral("未发送：配套H743使用32字节小端补码、位置P1=角度/P2=速度、速率P1=速度/P2=加速度。其他候选仅供预览，不能连接发送。");return false;}
    return true;
}
bool MainWindow::motionReady(int axis,QString *why)const{
    const double age=m_clock.nsecsElapsed()/1e9-m_lastFeedback;
    if(!m_haveFeedback||!m_latest.hasStatus||m_lastFeedback<0||age>.5){
        *why=QStringLiteral("未发送运动：CH%1闭环反馈缺失或已超时，请等待新鲜状态反馈后重新操作；指令未缓存。").arg(axis);return false;}
    if(m_feedbackGeneration<m_axes[axis].requiredFeedbackGeneration||!(m_latest.status[axis]&0x20)){
        *why=QStringLiteral("未发送运动：尚未收到CH%1已闭环的新反馈；使能提交不代表已执行，请确认反馈后重新操作，指令未缓存。").arg(axis);return false;}
    if(m_latest.status[axis]&0x80){
        *why=QStringLiteral("未发送运动：CH%1反馈报警，请先检查本轴状态。").arg(axis);return false;}
    return true;
}
bool MainWindow::directPositionCandidate(int axis)const{
    if(axis!=0||profile()!=tt::Profile::Document)return false;
    const auto &s=m_axes[axis];
    return (m_demo||m_serial.isOpen())&&s.lastDebug>=0&&
        m_clock.nsecsElapsed()/1e9-s.lastDebug<=.5&&s.debugLatest.zone==3;
}
void MainWindow::sendBinaryAction(quint8 opcode,double p1,double p2,const QString &description,bool allAxes){
    QString error;if(!binaryReady(opcode==0x61 || opcode==0x69,&error)){log(error);return;}
    std::array<tt::AxisCommand,3> a;const int axis=m_axis->currentIndex();a[axis].opcode=opcode;a[axis].p1=p1;a[axis].p2=p2;
    if(opcode==0x62&&allAxes){a[0].opcode=0x62;a[2].opcode=0x62;}
    const auto b=tt::buildControl(a,activeContract(),&error);if(b.isEmpty()){log(error);return;}
    if(send(b,(allAxes?QString():axisNames[axis]+" · ")+description+QStringLiteral("；未选中轴0x00不改变"),opcode==0x62||opcode==0x65)){
        if(opcode==0x61)m_localTargets[axis]=m_pos->value();else if(opcode==0x62){m_localTargets[axis]=NaN;if(allAxes){m_localTargets[0]=NaN;m_localTargets[2]=NaN;}}}
}
void MainWindow::sendNumber(const QString &name,QDoubleSpinBox *v){
    QString error;
    const bool standard=name=="PSEL"||name=="VSEL";
    if(!standard&&!m_extensions->isChecked()){log(QStringLiteral("未发送：该参数不是原协议独立装订项；可选调试入口在“扩展调试”页，默认关闭。"));return;}
    if(profile()==tt::Profile::H743){const auto b=tt::legacyNumberCommand(name,v->value(),&error);if(b.isEmpty()){log(error);return;}
        if(name=="PSEL"){const auto speed=tt::legacyNumberCommand("PVMAX",m_vmax->value(),&error);if(speed.isEmpty()){log(error);return;}send(speed,"PVMAX");}send(b,name);return;}
    if(!standard){
        const int parameter=name=="PVMAX"?1:(name=="PACC"?2:(name=="PDEC"?3:(name=="PJERK"?4:(name=="VACC"?5:0))));
        const auto b=tt::buildMotionParameter(m_axis->currentIndex()+1,parameter,v->value(),&error);if(b.isEmpty())log(error);else send(b,axisNames[m_selectedAxis]+" D1 "+name);return;
    }
    if(name=="PSEL"){
        const int map=m_sessionLocked?m_sessionPosMap:m_posMap->currentIndex();
        if(map==0){log(QStringLiteral("位置参数映射未确认，未发送。"));return;}
        const bool angleFirst=map==1;sendBinaryAction(0x61,angleFirst?m_pos->value():m_vmax->value(),angleFirst?m_vmax->value():m_pos->value(),QStringLiteral("绝对位置"));
    }else if(name=="VSEL"){
        const int map=m_sessionLocked?m_sessionVelMap:m_velMap->currentIndex();
        if(map==0){log(QStringLiteral("速度/加速度参数映射未确认，未发送。"));return;}
        const bool accFirst=map==1;sendBinaryAction(0x69,accFirst?m_velAcc->value():m_vel->value(),accFirst?m_vel->value():m_velAcc->value(),QStringLiteral("速率及加速度（已确认映射）"));
    }else log(QStringLiteral("文档没有独立%1命令定义，未发送。PVMAX待随位置命令，PDEC/PJERK需扩展协议。").arg(name));
}
void MainWindow::sendSimple(const QByteArray &b,const QString &description){if(profile()!=tt::Profile::H743){log(QStringLiteral("文档协议未定义独立查询/流开关/模式指令，未发送ASCII。位置或速率需用相应运动命令。"));return;}send(b,description);}
void MainWindow::recordToggle(){
    if(m_csv.isOpen()){stopRecording();return;}
    if(!m_serial.isOpen() && !m_demo){log(QStringLiteral("先连接串口或开启离线演示。"));return;}
    const QString path=chooseSavePath(this,QStringLiteral("保存全部反馈；同时生成同名.rx.bin原始接收文件"),"turntable_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss")+".csv","CSV (*.csv)");
    if(path.isEmpty())return;
    if(!m_serial.isOpen()&&!m_demo){log(QStringLiteral("串口已断开，未开始记录。"));return;}
    m_csv.setFileName(path);m_raw.setFileName(path+".rx.bin");m_debugCsv.setFileName(path+".debug.csv");m_displayCsv.setFileName(path+".display.csv");
    if(QFile::exists(m_raw.fileName())||QFile::exists(m_debugCsv.fileName())||QFile::exists(m_displayCsv.fileName())){log(QStringLiteral("已有同名配套记录文件，未覆盖；请选择新文件名。"));return;}
    if(!m_csv.open(QIODevice::WriteOnly|QIODevice::Truncate)){log(m_csv.errorString());return;}
    if(!m_raw.open(QIODevice::WriteOnly)){log(QStringLiteral("无法创建原始接收文件：%1").arg(m_raw.errorString()));m_csv.close();return;}
    if(!m_debugCsv.open(QIODevice::WriteOnly)){log(m_debugCsv.errorString());stopRecording();return;}
    if(!m_displayCsv.open(QIODevice::WriteOnly)){log(m_displayCsv.errorString());stopRecording();return;}
    const QByteArray displayHeader="host_rx_seconds,device_tick_ms,sequence,ch0_position_display_10ms,ch0_velocity_display_10ms,ch0_position_numeric_1s,ch0_velocity_numeric_1s,ch2_position_display_10ms,ch2_velocity_display_10ms,ch2_position_numeric_1s,ch2_velocity_numeric_1s\n";
    if(m_displayCsv.write(displayHeader)!=displayHeader.size()){log(QStringLiteral("显示CSV表头写入失败"));stopRecording();return;}
    const QByteArray debugHeader="host_rx_seconds,device_tick_ms,debug_sequence,raw_ch0,raw_ch1,raw_ch2,vel_ch0,vel_ch1,vel_ch2,target_deg,command_dps,reference_deg,reference_dps,output_v,zone,busy,in_position,watchdog,enabled,encoder_status,encoder_errors,sample_sequence,last_error,rejected_low_byte,position_vmax_dps,position_acc_dps2,position_dec_dps2,position_jerk_dps3,axis\n";
    if(m_debugCsv.write(debugHeader)!=debugHeader.size()){log(QStringLiteral("调试CSV表头写入失败"));stopRecording();return;}
    QByteArray header="host_rx_seconds,profile,source,frame_counter";
    for(int a=0;a<3;++a){const QByteArray prefix=",ch"+QByteArray::number(a);header+=prefix+"_position_deg"+prefix+"_velocity_dps"+prefix+"_aux"+prefix+"_status"+prefix+"_target_deg"+prefix+"_target_residual_deg";}
    header+=",din,ch2_encoder_error_count,speed_command_dps\n";
    if(m_csv.write(header)!=header.size()){log(QStringLiteral("CSV表头写入失败。"));stopRecording();return;}
    m_record->setText(QStringLiteral("停止 CSV 记录"));log(QStringLiteral("记录开始：%1；%2数据，时间为主机接收时间。").arg(path,m_demo?QStringLiteral("离线模拟"):QStringLiteral("串口实收")));
}
void MainWindow::stopRecording(){if(m_csv.isOpen()){m_csv.flush();m_csv.close();}if(m_raw.isOpen()){m_raw.flush();m_raw.close();}if(m_debugCsv.isOpen()){m_debugCsv.flush();m_debugCsv.close();}if(m_displayCsv.isOpen()){m_displayCsv.flush();m_displayCsv.close();}if(m_record)m_record->setText(QStringLiteral("开始 CSV 记录"));}
void MainWindow::closeEvent(QCloseEvent *event){finishCaptureExport(QStringLiteral("窗口关闭，取消采样导出。"));stopRecording();m_txTimer.stop();m_demoTimer.stop();m_serial.close();event->accept();}
void MainWindow::saveSmokeScreenshot(const QString &path){
    startDemo();QTimer::singleShot(5000,this,[this,path]{
        auto *views=findChild<QTabWidget *>("dataViews");auto *controls=findChild<QTabWidget *>("controlTabs");
        auto *motion=findChild<QTabWidget *>("motionTaskTabs");motion->setCurrentIndex(1);views->setCurrentIndex(0);controls->setCurrentIndex(0);
        updateUi();QApplication::processEvents();bool ok=grab().save(path);
        controls->setCurrentIndex(1);QApplication::processEvents();ok=grab().save(path+".tuning.png")&&ok;
        controls->setCurrentIndex(2);QApplication::processEvents();ok=grab().save(path+".rate.png")&&ok;
        views->setCurrentIndex(2);QApplication::processEvents();ok=grab().save(path+".debug.png")&&ok;
        if(profile()==tt::Profile::Document){
            m_demoTimer.stop();views->setCurrentIndex(0);controls->setCurrentIndex(0);motion->setCurrentIndex(0);
            tt::Telemetry t;t.hasStatus=true;t.status[0]=0x60;t.status[2]=0x29;
            for(int i=0;i<50;++i){tt::DebugData d;d.axis=0;d.tick=20000+i*50;d.target=104;d.referencePosition=104;d.enabled=1;d.inPosition=1;d.zone=2;d.encoderStatus=11;
                d.rawPosition[0]=quint32((104+.00003*std::sin(i*.3))*33554432./360.);d.output=.005;d.hasMotionParameters=true;d.vmax=d.acc=d.dec=d.jerk=10;
                t.position[0]=d.rawPosition[0]*360./33554432.;t.position[2]=50;t.hasVelocity.fill(true);ingest(t);ingestDebug(d);}
            m_dashboard->setTask(0);updateUi();QApplication::processEvents();ok=grab().save(path+".position.png")&&ok;
            // Offline regression scene: cross a full turn, then settle near 200deg.
            // An unwrapped curve used to show 560deg while the card showed 200deg.
            t.status[0]=0x20;
            for(int i=0;i<=350;++i){tt::DebugData d;d.axis=0;d.tick=30000+i*50;d.target=d.referencePosition=200;d.enabled=1;d.zone=2;d.encoderStatus=11;
                const double rawAngle=i<=100?250.+i*3.1006376:560.06376+.00003*std::sin(i*.3);
                d.rawPosition[0]=quint32(std::fmod(rawAngle,360.)*33554432./360.);d.hasMotionParameters=true;d.vmax=d.acc=d.dec=d.jerk=10;
                t.position[0]=d.rawPosition[0]*360./33554432.;ingest(t);ingestDebug(d);}
            updateUi();QApplication::processEvents();ok=grab().save(path+".angle.png")&&ok;
        }
        QApplication::exit(ok?0:2);
    });
}

QWidget *MainWindow::buildRateTestTab(){
    auto *w=new QWidget;w->setObjectName("rateTestPage");auto *l=new QVBoxLayout(w);
    auto *intro=new QLabel(QStringLiteral("主板1kHz高速采样保存最近2.048秒。先准备采样，出现问题时冻结，再导出；准备采样不会启动运动。每次采一个轴。"));intro->setWordWrap(true);l->addWidget(intro);
    m_actualValues=new QLabel;m_actualValues->setObjectName("actualControlParameters");m_actualValues->setWordWrap(true);m_actualValues->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto *details=new QGroupBox(QStringLiteral("完整参数明细（勾选展开）"));details->setCheckable(true);details->setChecked(false);auto *detailsLayout=new QVBoxLayout(details);detailsLayout->addWidget(m_actualValues);m_actualValues->hide();connect(details,&QGroupBox::toggled,m_actualValues,&QWidget::setVisible);l->addWidget(details);
    auto *query=button(QStringLiteral("读取当前轴实际参数"),l);
    connect(query,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::Document)send(tt::buildParameterQuery(m_selectedAxis+1),axisNames[m_selectedAxis]+QStringLiteral(" 实际参数查询"));});
    auto *group=new QGroupBox(QStringLiteral("速度指令斜坡（退出闭环后设置）"));auto *f=new QFormLayout(group);l->addWidget(group);
    m_rateShape=new QComboBox;m_rateShape->addItems({QStringLiteral("直线斜坡（原方式）"),QStringLiteral("S曲线（限制加加速度）")});m_rateShape->setCurrentIndex(1);
    m_rateJerk=number(.001,10000000,10);f->addRow(QStringLiteral("速度斜坡"),m_rateShape);f->addRow(QStringLiteral("速度加加速度 °/s³"),m_rateJerk);
    auto *apply=button(QStringLiteral("应用速度斜坡设置"));f->addRow(apply);
    connect(apply,&QPushButton::clicked,this,[this]{
        const auto &a=m_axes[m_selectedAxis];QString error;
        if(profile()!=tt::Profile::Document||a.lastActual<0||m_clock.nsecsElapsed()/1e9-a.lastActual>2||a.actual.enabled||a.actual.captureState==1||a.actual.captureState==2||m_exporting){log(QStringLiteral("未发送：请先获取新鲜D4参数，并退出闭环、结束采样/导出。"));return;}
        if(send(tt::buildMotionParameter(m_selectedAxis+1,6,m_rateJerk->value(),&error),axisNames[m_selectedAxis]+QStringLiteral(" 速度jerk")))
            send(tt::buildMotionParameter(m_selectedAxis+1,7,m_rateShape->currentIndex(),&error),axisNames[m_selectedAxis]+QStringLiteral(" 速度斜坡方式"));
    });
    auto *note=new QLabel(QStringLiteral("斜坡选项为待发送值，主板当前方式以 D4 实际回读为准。对比两种斜坡时保持 PID、目标速度和加速度一致。"));note->setWordWrap(true);l->addWidget(note);
    m_captureMode=new QComboBox;
    m_captureMode->addItem(QStringLiteral("手动冻结：保留最近2.048s"),tt::CaptureManual);
    m_captureMode->addItem(QStringLiteral("自动：斜坡结束后再采1.024s"),tt::CaptureRateSettled);
    m_captureMode->addItem(QStringLiteral("自动：CH0 保持异常（连续到位10秒后，残差超过0.6角秒或掉标）"),tt::CaptureCh0Hold);
    m_captureMode->setCurrentIndex(1);l->addWidget(m_captureMode);
    m_captureStatus=new QLabel;m_captureStatus->setObjectName("captureStatus");m_captureStatus->setWordWrap(true);l->addWidget(m_captureStatus);
    auto *arm=button(QStringLiteral("准备采样当前轴（不启动运动）"),l);connect(arm,&QPushButton::clicked,this,[this]{captureAction(0);});
    auto *freeze=button(QStringLiteral("冻结当前轴采样"),l);connect(freeze,&QPushButton::clicked,this,[this]{captureAction(1);});
    auto *exportButton=button(QStringLiteral("导出冻结数据 CSV（两轴退出闭环）"),l);
    connect(exportButton,&QPushButton::clicked,this,[this]{const QString path=chooseSavePath(this,QStringLiteral("保存1kHz主板采样"),QString("CH%1_capture_%2.csv").arg(m_selectedAxis).arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss")),"CSV (*.csv)");if(!path.isEmpty())startCaptureExport(path);});
    auto *cancel=button(QStringLiteral("取消导出 / 清除本轴采样"),l);connect(cancel,&QPushButton::clicked,this,[this]{if(m_exporting)finishCaptureExport(QStringLiteral("已取消导出，主板冻结数据仍保留。"));else captureAction(3);});
    l->addStretch();return w;
}
void MainWindow::ingestParameters(const tt::ActualParameters &d){
    if(d.axis!=0&&d.axis!=2)return;
    if(m_axes[d.axis].lastActual>=0&&quint32(d.tick-m_axes[d.axis].actual.tick)>0x80000000u)for(auto &store:m_pidStores)store.received=-1;
    m_axes[d.axis].actual=d;m_axes[d.axis].lastActual=m_clock.nsecsElapsed()/1e9;m_dashboard->ingestParameters(d,m_axes[d.axis].lastActual);refreshRateTest();
}
void MainWindow::refreshRateTest(){
    const auto &s=m_axes[m_selectedAxis];const auto &d=s.actual;
    const bool direct=directPositionCandidate(m_selectedAxis);
    const bool fresh=(m_demo||m_serial.isOpen())&&s.lastActual>=0&&m_clock.nsecsElapsed()/1e9-s.lastActual<=2;
    const QString measurement=d.value[8]>1.f?
        QStringLiteral("PLL，带宽参数 %1 rad/s").arg(d.value[8]):
        m_selectedAxis==0&&d.value[8]<=0.f?
        QStringLiteral("%1ms滑动平均，每1ms更新，控制与实时显示同源").arg(d.value[8]<0.f?-d.value[8]:10.f):
        QStringLiteral("一阶低通 α=%1").arg(display(d.value[8]));
    if(s.lastActual<0)m_actualValues->setText(axisNames[m_selectedAxis]+QStringLiteral(" · 尚未收到D4实际参数，请使用配套固件。"));
    else m_actualValues->setText(QStringLiteral("%1 · %2 · 参数版本 %3 · 主板 %4 ms\n速度PID：P=%5  I=%6  D=%7\n位置PID：P=%8  I=%9（预留） D=%10\n速度加速度=%11 °/s²；jerk=%12 °/s³；%13\n测速：%14；速度积分限幅=%15 V\n位置规划：vmax=%16，acc=%17，dec=%18，jerk=%19\n最近拒绝码=%20")
        .arg(axisNames[m_selectedAxis],fresh?QStringLiteral("主板实际回读"):QStringLiteral("回读超时/已断开，仅历史值")).arg(d.revision).arg(d.tick)
        .arg(display(d.value[0])).arg(display(d.value[1])).arg(display(d.value[2])).arg(display(d.value[3])).arg(display(d.value[4])).arg(display(d.value[5]))
        .arg(display(d.value[6])).arg(display(d.value[7])).arg(d.shape?QStringLiteral("S曲线"):QStringLiteral("直线斜坡"))
        .arg(measurement).arg(display(d.value[13])).arg(display(d.value[9])).arg(display(d.value[10])).arg(display(d.value[11])).arg(display(d.value[12])).arg(tt::rejectionCodeText(d.lastError)));
    if(s.lastActual<0)m_pidActual->setText(QStringLiteral("实际PID：等待D4回读（输入框为待发送值）"));
    else {int base=m_pidLoop->currentIndex()==0?0:3;m_pidActual->setText(QStringLiteral("%1 实际PID%2：P=%3，I=%4，D=%5").arg(axisNames[m_selectedAxis],fresh?QString():QStringLiteral("（历史）")).arg(display(d.value[base])).arg(display(d.value[base+1])).arg(display(d.value[base+2])));}
    m_actualValues->setStyleSheet(fresh?"color:#176b50":"color:#a54d28");
    m_i->setEnabled(m_pidLoop->currentIndex()==0||direct);
    m_pidLoop->setItemText(1,direct?QStringLiteral("位置直驱PID（V）"):QStringLiteral("位置环"));
    m_pidInfo->setText(direct?QStringLiteral("CH0直驱试验：P为V/°，I为V/(°·s)，D为V/(°/s)，I参与计算。先读实际参数并复制；退出CH0闭环后用D3选择器3发送。旧位置PID及Flash保存被固件拒绝。DA试验限幅±1V，位置指令速度上限50°/s，上电默认1°/s；上限不代表实测性能。"):
        QStringLiteral("输入框是待发送值。发送后请核对实际回读；小数精细PID需勾选精细参数调整。位置I当前不参与计算。"));
    if(direct)m_actualValues->setText(m_actualValues->text().replace(QStringLiteral("（预留）"),QStringLiteral("（直驱有效）")));
    if(!fresh)m_pidPendingStatus->setText(QStringLiteral("等待当前轴新鲜回读；输入框仅为待发送值。"));
    else{const int base=m_pidLoop->currentIndex()==0?0:3;const bool same=std::abs(m_p->value()-d.value[base])<1.e-6&&std::abs(m_i->value()-d.value[base+1])<1.e-6&&std::abs(m_d->value()-d.value[base+2])<1.e-6;
        m_pidPendingStatus->setText(same?QStringLiteral("输入值与当前主板回读一致（RAM参数）。"):QStringLiteral("输入值与主板回读不同；请发送后再核对，不能据输入框判断生效。"));m_pidPendingStatus->setStyleSheet(same?"color:#176b50":"color:#a45b1b");}
    if(m_exporting)m_captureStatus->setText(QStringLiteral("正在导出 CH%1 · 采样ID %2 · %3/%4 点").arg(m_exportAxis).arg(m_exportId).arg(m_exportNext).arg(m_exportTotal));
    else if(s.lastActual<0)m_captureStatus->setText(QStringLiteral("采样状态：等待D4回读"));
    else {const QStringList states={QStringLiteral("空闲"),QStringLiteral("环形采样/等待触发"),QStringLiteral("触发后采样"),QStringLiteral("已冻结")};
        m_captureStatus->setText(QStringLiteral("共享采样缓冲：%1 · CH%2 · ID %3 · %4/2048 点%5").arg(states.value(d.captureState)).arg(d.captureAxis==255?QStringLiteral("—"):QString::number(d.captureAxis)).arg(d.captureId).arg(d.captureCount).arg(fresh?QString():QStringLiteral("（历史状态）")));}
}
void MainWindow::requestPidStorage(int operation){
    if(profile()!=tt::Profile::Document||m_pidStorePending){log(QStringLiteral("PID Flash需要配套二进制固件，且一次只处理一条保存/查询请求。"));return;}
    const double now=m_clock.nsecsElapsed()/1e9;const auto &axis=m_axes[m_selectedAxis];
    if(operation==1){
        if(directPositionCandidate(m_selectedAxis)){log(QStringLiteral("直驱试验PID仅改RAM，禁止写入旧串级PID Flash分区。"));return;}
        if(m_pidStoreUncertain){log(QStringLiteral("请先查询Flash状态，确认上次保存结果。"));return;}
        if(m_pidStores[m_selectedAxis].received<0){log(QStringLiteral("请先读取Flash状态，确认主板支持PID保存。"));return;}
        if(m_exporting||axis.lastActual<0||now-axis.lastActual>2||!m_haveFeedback||now-m_lastFeedback>.5){log(QStringLiteral("保存需要新鲜PID/状态回读，且不能正在采样导出。"));return;}
        for(int a:{0,2})if(m_axes[a].lastActual<0||now-m_axes[a].lastActual>2||m_axes[a].actual.enabled||(m_latest.status[a]&32)){
            log(QStringLiteral("保存PID要求两轴均退出闭环；不会自动撤销任何轴使能。"));return;}
        const int base=m_pidLoop->currentIndex()==0?0:3;
        if(std::abs(m_p->value()-axis.actual.value[base])>1.e-6||std::abs(m_i->value()-axis.actual.value[base+1])>1.e-6||std::abs(m_d->value()-axis.actual.value[base+2])>1.e-6){log(QStringLiteral("输入与实际回读不同。请先发送并确认，或复制实际值后再保存。"));return;}
    }
    const quint32 token=++m_pidStoreToken;const auto bytes=tt::buildPidStorage(m_selectedAxis+1,operation,token,operation?axis.actual.revision:0);
    if(send(bytes,axisNames[m_selectedAxis]+(operation?QStringLiteral(" 保存主板实际两环PID到Flash"):QStringLiteral(" 查询PID Flash状态")))){
        m_pidStorePending=true;m_pidStoreAxis=m_selectedAxis;m_pidStoreOperation=operation;m_pidStoreTimer.start();refreshPidStorage();}
}
void MainWindow::ingestPidStorage(const tt::PidStorageStatus &d){
    if(d.token!=m_pidStoreToken||d.axis!=m_pidStoreAxis||d.operation!=m_pidStoreOperation||(!m_pidStorePending&&!m_pidStoreUncertain)){
        log(QStringLiteral("忽略不匹配的PID Flash应答，未据此确认保存。"));return;}
    m_pidStoreTimer.stop();m_pidStorePending=false;m_pidStores[d.axis].data=d;m_pidStores[d.axis].received=m_clock.nsecsElapsed()/1e9;
    if(d.result<=1&&!d.busy)m_pidStoreUncertain=false;
    const QStringList results={QStringLiteral("完成"),QStringLiteral("参数相同，未重复擦写"),QStringLiteral("拒绝：两轴需退出闭环、停稳且结束采样"),QStringLiteral("拒绝：参数非法"),QStringLiteral("失败：Flash写入/校验错误，保留旧有效记录"),QStringLiteral("拒绝：参数版本已变化，请重新回读"),QStringLiteral("失败：Flash分区或芯片配置不支持")};
    log(axisNames[d.axis]+QStringLiteral(" PID Flash：%1；保存版本 %2，token %3").arg(results.value(d.result)).arg(d.generation).arg(d.token));refreshPidStorage();
}
void MainWindow::refreshPidStorage(){
    const auto &state=m_pidStores[m_selectedAxis];const auto &d=state.data;
    m_pidStoreQuery->setEnabled(!m_pidStorePending&&profile()==tt::Profile::Document);
    bool canSave=state.received>=0&&!m_pidStorePending&&!m_pidStoreUncertain&&!m_exporting&&(m_demo||m_serial.isOpen())&&profile()==tt::Profile::Document;
    const double now=m_clock.nsecsElapsed()/1e9;
    for(int a:{0,2})canSave=canSave&&m_axes[a].lastActual>=0&&now-m_axes[a].lastActual<=2&&!m_axes[a].actual.enabled;
    canSave=canSave&&m_haveFeedback&&now-m_lastFeedback<=.5&&!(m_latest.status[0]&32)&&!(m_latest.status[2]&32)&&d.health!=4;
    m_pidStoreSave->setEnabled(canSave&&!directPositionCandidate(m_selectedAxis));
    if(m_pidStorePending){m_pidStoreStatus->setText(QStringLiteral("正在%1 CH%2 PID Flash%3").arg(m_pidStoreOperation?QStringLiteral("保存"):QStringLiteral("查询")).arg(m_pidStoreAxis).arg(m_pidStoreOperation?QStringLiteral("；暂不允许运动或调参"):QString()));}
    else if(m_pidStoreUncertain)m_pidStoreStatus->setText(QStringLiteral("保存结果未确认；请读取Flash状态，不要重复点击保存。"));
    else if(state.received<0)m_pidStoreStatus->setText(QStringLiteral("尚未读取Flash状态；旧固件可能不支持D6。在线PID仍可用，但不自动保存。"));
    else{
        const QStringList health={QStringLiteral("记录有效"),QStringLiteral("无保存记录"),QStringLiteral("记录无效，启动用默认值"),QStringLiteral("读取异常，已检查备用记录"),QStringLiteral("不支持当前Flash配置")};
        m_pidStoreStatus->setText(QStringLiteral("CH%1 本次启动：%2；Flash：%3；保存版本%4 / 启动版本%5%6")
            .arg(m_selectedAxis).arg(d.loadedMask&(1u<<m_selectedAxis)?QStringLiteral("从Flash加载PID"):QStringLiteral("源码默认PID"))
            .arg(health.value(d.health)).arg(d.generation).arg(d.bootGeneration).arg((m_demo||m_serial.isOpen())?QString():QStringLiteral("（历史状态）")));
    }
    if(state.received>=0&&d.result>=2&&!m_pidStorePending&&!m_pidStoreUncertain){
        const QStringList reasons={QStringLiteral("两轴需退出闭环、停稳并结束采样"),QStringLiteral("参数非法"),QStringLiteral("Flash写入/校验失败，保留旧记录"),QStringLiteral("RAM参数版本变化，请重新回读"),QStringLiteral("Flash分区或芯片配置不支持")};
        m_pidStoreStatus->setText(reasons.value(d.result-2)+QStringLiteral("；")+m_pidStoreStatus->text());
    }
    m_pidStoreStatus->setStyleSheet(m_pidStoreUncertain?"color:#b54728":"color:#47617a");
    if(state.received>=0&&(d.savedMask&(1u<<m_selectedAxis)))m_pidStoreValues->setText(QStringLiteral("Flash速度PID：%1 / %2 / %3\nFlash位置PID：%4 / %5（I预留）/ %6")
        .arg(display(d.pid[0])).arg(display(d.pid[1])).arg(display(d.pid[2])).arg(display(d.pid[3])).arg(display(d.pid[4])).arg(display(d.pid[5])));
    else m_pidStoreValues->clear();
    if(directPositionCandidate(m_selectedAxis))m_pidStoreStatus->setText(
        QStringLiteral("CH0直驱候选：位置PID为独立RAM参数，未从旧Flash位置PID加载；本候选禁止保存CH0。下方Flash记录属于原串级版本。"));
}
void MainWindow::captureAction(int op){
    const auto &s=m_axes[m_selectedAxis];const auto &d=s.actual;
    if(m_exporting){log(QStringLiteral("导出中，先取消导出再操作采样。"));return;}
    if(profile()!=tt::Profile::Document||s.lastActual<0||m_clock.nsecsElapsed()/1e9-s.lastActual>2){log(QStringLiteral("需要新鲜的D4回读才能操作采样。"));return;}
    if(op!=0&&(d.captureAxis!=m_selectedAxis||!d.captureState)){log(QStringLiteral("当前轴没有可操作的采样；请查看采样轴。"));return;}
    const int mode=op==0?m_captureMode->currentData().toInt():tt::CaptureManual;
    if(mode==tt::CaptureCh0Hold&&m_selectedAxis!=0){log(QStringLiteral("请切到方位 CH0，再准备保持异常采样。"));return;}
    send(tt::buildCaptureCommand(m_selectedAxis+1,op,d.captureId,0,mode),axisNames[m_selectedAxis]+QStringLiteral(" D5采样操作 %1").arg(op));
}
bool MainWindow::startCaptureExport(const QString &path){
    if(m_exporting)return false;const auto &s=m_axes[m_selectedAxis];const auto &d=s.actual;
    QString why;
    if(!m_serial.isOpen()&&!m_demo)why=QStringLiteral("串口未连接");
    else if(s.lastActual<0||m_clock.nsecsElapsed()/1e9-s.lastActual>2||d.captureState!=3||d.captureAxis!=m_selectedAxis||d.captureCount==0)why=QStringLiteral("需要当前轴新鲜的已冻结采样状态");
    else if(!m_haveFeedback||m_clock.nsecsElapsed()/1e9-m_lastFeedback>.5||(m_latest.status[0]&32)||(m_latest.status[2]&32))why=QStringLiteral("请先让两轴退出闭环，并等待新反馈");
    if(!why.isEmpty()){log(QStringLiteral("不能导出：")+why);return false;}
    m_captureFile.setFileName(path);m_captureFile.setDirectWriteFallback(false);
    if(!m_captureFile.open(QIODevice::WriteOnly)){log(QStringLiteral("不能创建采样文件：")+m_captureFile.errorString());return false;}
    const QByteArray header="index,axis,capture_id,revision,tick_ms,relative_s,trigger_index,shape,raw_position,angle_deg,sample_seq,flags,command_dps,raw_velocity_dps,filtered_velocity_dps,p_V,i_candidate_V,d_V,unclamped_V,output_V,command_acc_dps2,target_dps,velocity_kp,velocity_ki,velocity_kd,position_kp,position_ki,position_kd,velocity_acc,velocity_jerk,lpf_alpha,position_vmax,position_acc,position_dec,position_jerk,velocity_i_limit_V,direct_position,reference_position_deg\n";
    if(m_captureFile.write(header)!=header.size()){m_captureFile.cancelWriting();m_captureFile.commit();log(QStringLiteral("采样文件写入失败。"));return false;}
    m_exporting=true;m_exportAxis=m_selectedAxis;m_exportId=d.captureId;m_exportTotal=d.captureCount;m_exportNext=0;m_exportRetries=0;m_exportMetadata={};requestCaptureChunk();return true;
}
void MainWindow::requestCaptureChunk(){
    if(!m_exporting)return;
    if(!send(tt::buildCaptureCommand(m_exportAxis+1,2,m_exportId,m_exportNext),QStringLiteral("D5导出 CH%1 ID%2 index%3").arg(m_exportAxis).arg(m_exportId).arg(m_exportNext))){finishCaptureExport(QStringLiteral("采样读取请求未发送，取消导出。"));return;}
    m_captureTimer.start();
}
void MainWindow::ingestCapture(const tt::CaptureChunk &d){
    if(!m_exporting||d.axis!=m_exportAxis||d.id!=m_exportId||d.first<m_exportNext)return;
    if(d.first!=m_exportNext||d.total!=m_exportTotal){finishCaptureExport(QStringLiteral("采样索引或总长度不一致，取消导出。"));return;}
    if(d.first==0)m_exportMetadata=d;
    else if(d.revision!=m_exportMetadata.revision||d.oldestTick!=m_exportMetadata.oldestTick||d.trigger!=m_exportMetadata.trigger||d.shape!=m_exportMetadata.shape){finishCaptureExport(QStringLiteral("采样会话元数据发生变化，取消导出。"));return;}
    m_captureTimer.stop();
    for(int j=0;j<d.samples.size();++j){const auto &r=d.samples[j];QByteArray line=QByteArray::number(d.first+j)+","+QByteArray::number(d.axis)+","+QByteArray::number(d.id)+","+QByteArray::number(d.revision)+","+QByteArray::number(r.tick)+","+QByteArray::number((d.first+j)*.001,'f',3)+","+QByteArray::number(d.trigger==65535?-1:int(d.trigger))+","+QByteArray::number(d.shape)+","+QByteArray::number(r.rawPosition)+","+QByteArray::number(r.rawPosition*(360./33554432.),'f',9)+","+QByteArray::number(r.sequence)+","+QByteArray::number(r.flags);
        const bool direct=(r.flags&128u)!=0;
        for(int k=0;k<10;++k)line+=","+(direct&&k==9?QByteArray():QByteArray::number(r.value[k],'g',10));
        for(double v:m_exportMetadata.parameters)line+=","+QByteArray::number(v,'g',10);
        line+=direct?",1,"+QByteArray::number(r.value[9],'g',10):QByteArray(",0,");line+='\n';
        if(m_captureFile.write(line)!=line.size()){finishCaptureExport(QStringLiteral("采样CSV写入失败，取消导出。"));return;}}
    m_exportNext=quint16(d.first+d.samples.size());m_exportRetries=0;
    if(m_exportNext==m_exportTotal)finishCaptureExport();else requestCaptureChunk();
}
void MainWindow::finishCaptureExport(const QString &error){
    m_captureTimer.stop();if(!m_exporting)return;m_exporting=false;
    if(!error.isEmpty()){m_captureFile.cancelWriting();m_captureFile.commit();log(error);}
    else if(!m_captureFile.commit())log(QStringLiteral("采样文件提交失败：")+m_captureFile.errorString());
    else log(QStringLiteral("采样CSV已保存：%1，共%2点，1ms/点；含实际参数快照。").arg(m_captureFile.fileName()).arg(m_exportTotal));
}
