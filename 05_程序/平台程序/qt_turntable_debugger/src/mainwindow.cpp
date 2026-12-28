#include "mainwindow.h"
#include "debugdashboard.h"
#include "telemetryrecorder.h"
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
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QScreen>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QTableWidget>
#include <QTabBar>
#include <QTabWidget>
#include <QToolButton>
#include <QSignalBlocker>
#include <QStandardItemModel>
#include <QStackedWidget>
#include <QTextStream>
#include <QVBoxLayout>
#include <cmath>
#include <limits>

namespace {
const double NaN=std::numeric_limits<double>::quiet_NaN();
void setStyleIfChanged(QWidget *w,const QString &css){if(w&&w->styleSheet()!=css)w->setStyleSheet(css);}
QDoubleSpinBox *number(double low,double high,double value,int decimals=6) {
    auto *s=new QDoubleSpinBox; s->setRange(low,high);s->setDecimals(decimals);s->setValue(value);
    s->setSingleStep(.001);s->setKeyboardTracking(false);s->setMinimumWidth(105);return s;
}
QString display(double v,int decimals=6) {return std::isfinite(v)?QString::number(v,'f',decimals):QStringLiteral("—");}
QPushButton *button(const QString &text,QLayout *layout=nullptr) {
    auto *b=new QPushButton(text);b->setMinimumHeight(28);if(layout)layout->addWidget(b);return b;
}
void addDisclosure(QVBoxLayout *layout,const QString &title,QWidget *body) {
    auto *toggle=new QToolButton;
    toggle->setText(title);toggle->setCheckable(true);
    toggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);toggle->setArrowType(Qt::RightArrow);
    layout->addWidget(toggle,0,Qt::AlignLeft);layout->addWidget(body);body->hide();
    QObject::connect(toggle,&QToolButton::toggled,body,&QWidget::setVisible);
    QObject::connect(toggle,&QToolButton::toggled,toggle,[toggle](bool open){toggle->setArrowType(open?Qt::DownArrow:Qt::RightArrow);});
}
QString chooseSavePath(QWidget *parent,const QString &caption,const QString &name,const QString &filter) {
    // Keep Qt events running while the operator chooses a save location.
    return QFileDialog::getSaveFileName(parent,caption,name,filter,nullptr,QFileDialog::DontUseNativeDialog);
}
const QStringList axisNames={QStringLiteral("横滚 / CH0"),QStringLiteral("中框 / CH1"),QStringLiteral("俯仰 / CH2")};
const QStringList protectionNames={QStringLiteral("位置误差"),QStringLiteral("速度"),QStringLiteral("加速度")};
const QStringList protectionUnits={QStringLiteral("°"),QStringLiteral("°/s"),QStringLiteral("°/s²")};
enum FlashOperation { QueryFlash=0, SavePid=1, SaveZero=2, SaveLimits=3, SaveProtection=4, SaveDirections=5, SaveRollHold=6 };
enum RollHoldAction { QueryRollHold=0, StartRollHold=1, StopRollHold=2, UpdateRollHold=3 };
constexpr int RollHoldMotionMode=10;
constexpr double RollHoldStatusMaxAge=.6;
constexpr double RollHoldStoppedConfirmSeconds=.12;
constexpr double RollHoldExitConfirmTimeout=1.0;
constexpr double RollHoldLockCheckTimeout=.8;
constexpr quint8 Ch2LockLevelMask=1u<<5;
constexpr double RollHoldTuningTimeout=1.5;
constexpr double RollHoldTuningProbeInterval=5.0;
constexpr double DigitalIoPollInterval=.2;
constexpr double DigitalIoFeedbackTimeout=1.2;
const QStringList rollHoldAttitudes={QStringLiteral("横滚"),QStringLiteral("俯仰")};
struct RollHoldInput {
    int tt::RollHoldTuning::*member;
    QString label,unit;
    const char *name;
    int scale=10;
};
constexpr std::size_t RollHoldPreviewField=6;
constexpr std::size_t RollHoldEngageSpeedField=7;
const std::array<RollHoldInput,RollHoldEngageSpeedField+1> rollHoldInputs{{
    {&tt::RollHoldTuning::rateTenths,QStringLiteral("回零限速"),QStringLiteral(" °/s"),"rollHoldRate"},
    {&tt::RollHoldTuning::kpTenths,QStringLiteral("姿态外环比例"),QStringLiteral(" s⁻¹"),"rollHoldKp"},
    {&tt::RollHoldTuning::boostTenths,QStringLiteral("近零快收增益"),QStringLiteral(" s⁻¹"),"rollHoldBoost"},
    {&tt::RollHoldTuning::accelTenths,QStringLiteral("启动加速度"),QStringLiteral(" °/s²"),"rollHoldAccel"},
    {&tt::RollHoldTuning::brakeTenths,QStringLiteral("刹车包络系数"),QStringLiteral(" °/s²"),"rollHoldBrake"},
    {&tt::RollHoldTuning::slewTenths,QStringLiteral("制动下降斜率"),QStringLiteral(" °/s²"),"rollHoldSlew"},
    {&tt::RollHoldTuning::previewMs,QStringLiteral("陀螺提前减速"),QStringLiteral(" ms"),"rollHoldPreview",1},
    {&tt::RollHoldTuning::engageSpeedTenths,QStringLiteral("允许切入转速"),QStringLiteral(" °/s"),"rollHoldEngageSpeed",10}
}};
tt::RollHoldTuning rollHoldTuningForVersion(tt::RollHoldTuning tuning,int version) {
    if(version<6)tuning.previewMs=0;
    if(version<7)tuning.engageSpeedTenths=0;
    return tuning;
}
int rollHoldActionAxis(const QByteArray &frame,RollHoldAction action) {
    const int size=frame.size();
    if((size!=12&&size!=15&&size!=23&&size!=24&&size!=26)||quint8(frame.at(0))!=0xa5||quint8(frame.at(1))!=0xa5||
       quint8(frame.at(2))!=0xe0||quint8(frame.at(6))!=action||quint8(frame.at(4))!=size||
       frame.at(5)!=0||tt::sum(frame,2,size-1)!=quint8(frame.at(size-1)))return -1;
    const quint8 version=quint8(frame.at(3));
    if((size==12&&(version<1||version>3))||(size==15&&version!=4)||
       (size==23&&version!=5)||(size==24&&version!=6)||(size==26&&version!=7))return -1;
    const quint8 encoded=quint8(frame.at(8));
    return encoded==1?0:(encoded==0?2:-1);
}
const QStringList rollHoldReasons={QString(),QStringLiteral("惯导未就绪"),QStringLiteral("执行轴未就绪"),
    QStringLiteral("限位或联锁未满足"),QStringLiteral("姿态角或回正行程超出范围"),QStringLiteral("惯导反馈失效"),
    QStringLiteral("执行轴反馈失效"),QStringLiteral("主板不支持所请求的稳定控制"),
    QStringLiteral("另一轴已在使用此惯导姿态分量"),
    QStringLiteral("编码器角超出 ±25° 工作区，拒绝投入（请先修机械零位，并把框架置于 ±25° 内）"),
    QStringLiteral("⚠ 超 ±25° 限位 · 编码器归零保持中（回到零位且惯导在 ±25° 内持续 60 s 后自动恢复稳定）"),
    QStringLiteral("机构已锁紧（CH0 DIN1=0 / CH2 DIN5=0），禁止稳台")};
const QStringList rollNavigationStates={QStringLiteral("准备"),QStringLiteral("粗对准"),QStringLiteral("精对准"),
    QStringLiteral("自主"),QStringLiteral("组合")};
const QStringList flashSections={QString(),QStringLiteral("PID"),QStringLiteral("机械零位"),
    QStringLiteral("上下限"),QStringLiteral("防护阈值"),QStringLiteral("DA 与测角方向"),QStringLiteral("稳台参数")};
const QStringList flashResults={QStringLiteral("保存完成"),QStringLiteral("参数相同，未重复擦写"),
    QStringLiteral("请让两轴退出闭环、停稳并结束采样"),
    QStringLiteral("请核对参数、方向配对和限位反馈"),
    QStringLiteral("Flash 写入或校验失败，保留旧记录"),
    QStringLiteral("RAM 参数版本已变化，请重新回读"),
    QStringLiteral("Flash 分区或芯片配置不支持"),
    QStringLiteral("限位坐标未配对。请使 RAM 机械零位和测角方向与已保存值一致，或先保存无效的上下限")};
QString protectionAlarmText(const tt::ProtectionStatus &state) {
    const int type=int(state.alarm)-1;
    if(type<0)return {};
    if(type>=protectionNames.size())return QStringLiteral("防护反馈异常停车");
    return QStringLiteral("%1超阈值停车 · %2 %3").arg(protectionNames[type],display(state.tripValue,2),protectionUnits[type]);
}
QString directionName(tt::Direction direction) {
    if(direction==tt::Direction::Positive)return QStringLiteral("正向 (01)");
    if(direction==tt::Direction::Negative)return QStringLiteral("反向 (02)");
    return QStringLiteral("等待回读");
}
}
MainWindow::MainWindow(QWidget *parent):QMainWindow(parent) {
    setWindowTitle(QStringLiteral("稳定平台调试台"));
    QSize preferred(1450,900);
    if(const auto *screen=QGuiApplication::primaryScreen())
        preferred=preferred.boundedTo(screen->availableGeometry().size()-QSize(20,45));
    resize(preferred);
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
        if(m_pidStoreOperation==QueryFlash&&m_pidStoreQueryKind==FlashQuery::RollHold){
            requestPidStorage(QueryFlash,m_pidStoreAxis,FlashQuery::RollHoldFallback);
            refreshPidStorage();
            return;
        }
        if(m_pidStoreOperation!=QueryFlash)m_pidStoreUncertain=true;
        log(QStringLiteral("Flash 应答超时。请读取 Flash 状态核对结果，旧版固件可能不支持 D6。"));refreshPidStorage();});
    m_captureTimer.setSingleShot(true);m_captureTimer.setInterval(1500);
    connect(&m_captureTimer,&QTimer::timeout,this,[this]{
        if(!m_exporting)return;
        if(++m_exportRetries>3){finishCaptureExport(QStringLiteral("采样分块回传超时，已取消未完成文件；可在两轴退出闭环后重试导出。"));return;}
        requestCaptureChunk();
    });
    m_mechanicalZeroTimer.setSingleShot(true);
    m_mechanicalZeroTimer.setInterval(3000);
    connect(&m_mechanicalZeroTimer,&QTimer::timeout,this,[this]{
        const int axis=m_mechanicalZeroAxis;
        if(axis<0)return;
        m_mechanicalZeroAxis=-1;
        const double angle=m_haveFeedback?m_latest.position[axis]:0.;
        rebaseAxisDisplay(axis,std::isfinite(angle)?angle:0.);
        m_axes[axis].mechanicalZeroStatus=QStringLiteral("装订未确认，请核对主板角度回读和固件版本。");
        log(axisNames[axis]+QStringLiteral(" · ")+m_axes[axis].mechanicalZeroStatus);
        refreshMechanicalZero();
    });
    m_angleLimitTimer.setSingleShot(true);
    m_angleLimitTimer.setInterval(3000);
    connect(&m_angleLimitTimer,&QTimer::timeout,this,[this]{
        if(m_angleLimitRequestAxis<0)return;
        auto &state=m_axes[m_angleLimitRequestAxis];
        state.angleLimitMessage=QStringLiteral("限位操作未确认，请读取主板状态。");
        log(axisNames[m_angleLimitRequestAxis]+QStringLiteral(" · ")+state.angleLimitMessage);
        m_angleLimitRequestAxis=-1;
        refreshAngleLimits();
    });
    m_protectionTimer.setSingleShot(true);m_protectionTimer.setInterval(3000);
    connect(&m_protectionTimer,&QTimer::timeout,this,[this]{
        if(m_protectionRequestAxis<0)return;
        auto &state=m_axes[m_protectionRequestAxis];
        state.protectionMessage=QStringLiteral("操作未确认，请读取主板防护阈值。");
        log(axisNames[m_protectionRequestAxis]+QStringLiteral(" · ")+state.protectionMessage);
        m_protectionRequestAxis=-1;
        refreshProtection();
    });
    m_directionTimer.setSingleShot(true);m_directionTimer.setInterval(3000);
    connect(&m_directionTimer,&QTimer::timeout,this,[this]{
        if(m_directionRequestAxis<0)return;
        auto &state=m_axes[m_directionRequestAxis];
        state.directionMessage=QStringLiteral("操作未确认，请重新读取主板方向。");
        log(axisNames[m_directionRequestAxis]+QStringLiteral(" · ")+state.directionMessage);
        m_directionRequestAxis=-1;
        refreshDirections();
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
    auto *title=new QLabel(QStringLiteral("稳定平台调试台"));title->setStyleSheet("font-size:22px;font-weight:600;color:#173b61");top->addWidget(title);
    top->addSpacing(15);m_profileBox=new QComboBox;m_profileBox->addItems({QStringLiteral("文档协议 · A5 A5 / 230400"),QStringLiteral("当前 H743 · ASCII + JustFloat / 921600")});
    m_profileBox->setObjectName("protocolProfile");top->addWidget(m_profileBox);m_port=new QComboBox;m_port->setMinimumWidth(145);top->addWidget(m_port);
    auto *refresh=button(QStringLiteral("刷新"),top);m_baud=new QComboBox;m_baud->addItems({"115200","230400","460800","921600","1000000"});top->addWidget(m_baud);
    m_open=button(QStringLiteral("连接串口"),top);top->addStretch();
    m_record=button(QStringLiteral("开始 CSV 记录"),top);
    auto *liveState=new QHBoxLayout;liveState->setSpacing(12);outer->addLayout(liveState);
    m_connection=new QLabel(QStringLiteral("串口未连接"));m_connection->setObjectName("connectionState");
    m_connection->setSizePolicy(QSizePolicy::Minimum,QSizePolicy::Preferred);liveState->addWidget(m_connection);
    m_angleLimitAlarm=new QLabel;m_angleLimitAlarm->setObjectName("angleLimitAlarm");
    m_angleLimitAlarm->setStyleSheet("color:#b0302a;font-weight:700");liveState->addWidget(m_angleLimitAlarm);liveState->addStretch();
    m_protectionAlarm=new QLabel;m_protectionAlarm->setObjectName("protectionAlarm");
    m_protectionAlarm->setWordWrap(true);m_protectionAlarm->setStyleSheet("color:#b0302a;font-weight:700");
    outer->addWidget(m_protectionAlarm);m_protectionAlarm->hide();
    m_rollHoldCageBanner=new QLabel;m_rollHoldCageBanner->setObjectName("rollHoldCageBanner");
    m_rollHoldCageBanner->setWordWrap(true);
    m_rollHoldCageBanner->setStyleSheet("background:#fff3cd;color:#9a3412;border:1px solid #f59e0b;border-radius:4px;padding:6px 10px;font-weight:700;");
    outer->addWidget(m_rollHoldCageBanner);m_rollHoldCageBanner->hide();
    auto *operationBar=new QWidget;operationBar->setObjectName("operationBar");
    auto *operations=new QHBoxLayout(operationBar);operations->setContentsMargins(0,2,0,2);outer->addWidget(operationBar);
    m_axisTabs=new QTabBar;m_axisTabs->setObjectName("axisSections");
    m_axisTabs->addTab(QStringLiteral("横滚 CH0"));m_axisTabs->addTab(QStringLiteral("俯仰 CH2"));m_axisTabs->setExpanding(false);operations->addWidget(m_axisTabs);
    m_controlAxisLabel=new QLabel;m_controlAxisLabel->setObjectName("currentControlAxis");m_controlAxisLabel->setStyleSheet("color:#244b6c;font-weight:600");operations->addWidget(m_controlAxisLabel);
    operations->addStretch();
    m_stopCurrent=button(QStringLiteral("CH0 停车"),operations);m_stopCurrent->setObjectName("stopCurrentAxisCommand");
    connect(m_stopCurrent,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::H743)send("$set,ESTOP\n",QStringLiteral("CH2停车"),true);else sendBinaryAction(0x62,0,0,QStringLiteral("当前轴停车"));});
    auto *stop=button(QStringLiteral("全部停车"),operations);stop->setObjectName("stopCommand");
    stop->setToolTip(QStringLiteral("向 CH0 和 CH2 同时发送停车指令。"));
    stop->setStyleSheet("QPushButton{background:#aa3436;color:white;font-weight:bold;padding:6px 14px;border:1px solid #aa3436;border-radius:4px;} QPushButton:hover{background:#8e292b;} QPushButton:pressed{background:#6b1d20;}");
    connect(stop,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::H743)send("$set,ESTOP\n",QStringLiteral("CH2停车"),true);else sendBinaryAction(0x62,0,0,QStringLiteral("全部停车（CH0 + CH2）"),true);});
    auto *split=new QSplitter(Qt::Horizontal);outer->addWidget(split,1);
    m_controlTabs=new QTabWidget;m_controlTabs->setObjectName("controlTabs");m_controlTabs->setMinimumWidth(360);m_controlTabs->setMaximumWidth(440);
    m_controlTabs->tabBar()->setStyleSheet("QTabBar::tab{padding:7px 5px;}");
    auto addScroll=[this](QWidget *content,const QString &name){
        auto *scroll=new QScrollArea;scroll->setWidgetResizable(true);scroll->setWidget(content);
        m_controlTabs->addTab(scroll,name);return scroll;
    };
    m_controlPage=buildControlTab();
    m_controlTabs->addTab(m_controlPage,QStringLiteral("运动控制"));
    m_rollHoldControlPage=new QWidget;
    auto *rollHoldPageLayout=new QVBoxLayout(m_rollHoldControlPage);
    rollHoldPageLayout->addWidget(buildRollHoldPanel());
    m_controlTabs->addTab(m_rollHoldControlPage,QStringLiteral("稳台"));
    m_angleLimitTabIndex=m_controlTabs->count();
    addScroll(buildAngleLimitTab(),QStringLiteral("限位与防护"));
    addScroll(buildRateTestTab(),QStringLiteral("采样记录"));
    // Regular commands still use the confirmed protocol defaults from these controls.
    auto *contractControls=buildContractTab();
    contractControls->setParent(root);
    contractControls->hide();
    split->addWidget(m_controlTabs);
    auto *right=new QWidget;auto *rightLayout=new QVBoxLayout(right);rightLayout->setContentsMargins(4,0,0,0);split->addWidget(right);split->setStretchFactor(1,1);
    split->setChildrenCollapsible(false);split->setSizes({385,1045});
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
    auto *chartTools=new QWidget;auto *tools=new QHBoxLayout(chartTools);tools->setContentsMargins(0,0,0,2);
    const QString colors[3]={"#0094bf","#ba7500","#21844d"};
    for(int a=0;a<3;++a){auto *check=new QCheckBox(axisNames[a]);check->setChecked(true);check->setStyleSheet("color:"+colors[a]);axisTools->addWidget(check);
        connect(check,&QCheckBox::toggled,this,[this,a](bool on){for(auto *plot:m_plots)plot->setAxisVisible(a,on);});}
    tools->addWidget(new QLabel(QStringLiteral("时间窗 s")));auto *window=new QSpinBox;window->setRange(1,600);window->setValue(10);tools->addWidget(window);
    m_pause=new QCheckBox(QStringLiteral("暂停绘图"));tools->addWidget(m_pause);auto *follow=button(QStringLiteral("跟随最新"),tools);auto *clear=button(QStringLiteral("清曲线"),tools);
    auto *views=new QTabWidget;views->setObjectName("dataViews");views->setCornerWidget(chartTools);rightLayout->addWidget(views,1);
    m_dashboard=new DebugDashboard;auto *dashboardScroll=new QScrollArea;dashboardScroll->setWidgetResizable(true);dashboardScroll->setWidget(m_dashboard);views->addTab(dashboardScroll,QStringLiteral("实时监控"));
    connect(m_dashboard,&DebugDashboard::requestParameters,this,[this]{if(profile()==tt::Profile::Document)send(tt::buildParameterQuery(m_selectedAxis+1),axisNames[m_selectedAxis]+QStringLiteral(" 实际参数查询"));else log(QStringLiteral("当前参数回读需要配套二进制固件。"));});
    connect(m_dashboard,&DebugDashboard::requestTuning,this,[this]{m_controlTabs->setCurrentWidget(m_controlPage);m_motionTabs->setCurrentWidget(m_tuningScroll);});
    auto *traces=new QWidget;auto *traceLayout=new QVBoxLayout(traces);traceLayout->setContentsMargins(0,0,0,0);traceLayout->setSpacing(3);
    for(int i=0;i<4;++i){m_plots[i]=new PlotWidget(PlotWidget::Field(i));m_plots[i]->setSamples(&m_samples);if(i<3)traceLayout->addWidget(m_plots[i],1);}
    auto *feedbackTraces=new QTabWidget;feedbackTraces->addTab(traces,QStringLiteral("位置 · 速度 · 目标残差"));feedbackTraces->addTab(m_plots[3],QStringLiteral("辅助输出"));feedbackLayout->addWidget(feedbackTraces,1);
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
    auto *debugScroll=new QScrollArea;debugScroll->setWidgetResizable(true);debugScroll->setWidget(debugView);
    auto *diagnostics=new QWidget;diagnostics->setObjectName("diagnosticsView");
    auto *diagnosticLayout=new QVBoxLayout(diagnostics);
    auto *diagnosticTools=new QHBoxLayout;diagnosticLayout->addLayout(diagnosticTools);
    auto *diagnosticMode=new QComboBox;diagnosticMode->setObjectName("diagnosticViewChoice");
    diagnosticMode->addItems({QStringLiteral("当前轴跟踪"),QStringLiteral("三轴总览"),QStringLiteral("FPGA I/O 状态")});
    diagnosticTools->addWidget(diagnosticMode);diagnosticTools->addStretch();
    auto *feedbackScroll=new QScrollArea;feedbackScroll->setWidgetResizable(true);feedbackScroll->setWidget(allFeedback);
    auto *diagnosticViews=new QStackedWidget;diagnosticViews->addWidget(debugScroll);diagnosticViews->addWidget(feedbackScroll);
    diagnosticViews->addWidget(buildDigitalIoView());
    diagnosticLayout->addWidget(diagnosticViews,1);views->addTab(diagnostics,QStringLiteral("跟踪诊断"));
    connect(diagnosticMode,QOverload<int>::of(&QComboBox::currentIndexChanged),diagnosticViews,&QStackedWidget::setCurrentIndex);
    auto *support=new QTabWidget;views->addTab(support,QStringLiteral("通信日志"));auto *logPage=new QWidget;auto *logLayout=new QVBoxLayout(logPage);
    auto *telemetryPage=new QWidget;
    auto *telemetryLayout=new QVBoxLayout(telemetryPage);
    telemetryLayout->setContentsMargins(0,0,0,0);
    telemetryLayout->setSpacing(4);
    auto *telemetryCtrl=new QHBoxLayout;
    telemetryCtrl->setContentsMargins(6,4,6,0);
    m_telemetry1kSwitch=new QCheckBox(QStringLiteral("开启主板 RS422-1 1kHz 高速记录（调试切 921600；量产默认关闭，115200 仅发 1Hz 状态帧）"));
    m_telemetry1kSwitch->setObjectName("telemetry1kSwitch");
    m_telemetry1kSwitch->setEnabled(false);
    m_telemetry1kSwitch->setToolTip(QStringLiteral("通过 RS422-2 通知主板开启/关闭 RS422-1 的 1kHz EB 90 31 数据记录帧。量产重启默认关闭，不存 Flash；RS422-1 的 1Hz AA AA DD 状态帧和 RS422-3 惯导通信始终正常发送。"));
    telemetryCtrl->addWidget(m_telemetry1kSwitch);
    telemetryCtrl->addStretch(1);
    telemetryLayout->addLayout(telemetryCtrl);
    telemetryLayout->addWidget(new TelemetryRecorder(this),1);
    connect(m_telemetry1kSwitch,&QCheckBox::toggled,this,[this](bool checked){
        QString err;
        const auto frame=tt::buildTelemetry1kSwitch(checked,&err);
        if(frame.isEmpty()){log(err);return;}
        send(frame,checked?QStringLiteral("开启主板 RS422-1 1kHz 高速记录输出（仅本次上电生效）")
                          :QStringLiteral("关闭主板 RS422-1 1kHz 高速记录输出"));
    });
    views->addTab(telemetryPage,QStringLiteral("高速记录 (RS422-1)"));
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
        "7. C6按0.01发送PID。C7/D8装订机械零位；C3、D9/DA用于角度限位；C4、DB/DC用于防护阈值；C8/C9、DD/DE用于方向装订和回读。C1运行期重配置及C2/C5/C10未实现。\n"
        "8. 75字节参数回读的子标识到字段映射不完整，只校验并显示原始十六进制。\n"
        "9. 本次已修改H743支持二进制，RS422-2调试口默认230400（可手动切460800/115200兼容旧固件）；旧ASCII选项用于改造前固件921600。\n"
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
QWidget *MainWindow::buildDigitalIoView(){
    m_digitalIoView=new QWidget;
    m_digitalIoView->setObjectName("digitalIoView");
    auto *layout=new QVBoxLayout(m_digitalIoView);
    auto *tools=new QHBoxLayout;
    m_readDigitalIo=button(QStringLiteral("读取 I/O"),tools);
    m_readDigitalIo->setObjectName("readDigitalIo");
    m_autoDigitalIo=new QCheckBox(QStringLiteral("连续读取"));
    m_autoDigitalIo->setObjectName("autoDigitalIo");
    tools->addWidget(m_autoDigitalIo);
    tools->addStretch();
    layout->addLayout(tools);
    connect(m_readDigitalIo,&QPushButton::clicked,this,[this]{requestDigitalIoStatus(true);});

    m_digitalIoStatus=new QLabel;
    m_digitalIoStatus->setObjectName("digitalIoStatus");
    m_digitalIoStatus->setWordWrap(true);
    layout->addWidget(m_digitalIoStatus);
    m_digitalIoTable=new QTableWidget(3,4);
    m_digitalIoTable->setObjectName("digitalIoTable");
    m_digitalIoTable->setHorizontalHeaderLabels({QStringLiteral("轴"),
        QStringLiteral("DIN 滤波后电平"),QStringLiteral("DIN 有效位"),QStringLiteral("DOUT 实际电平")});
    m_digitalIoTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    m_digitalIoTable->horizontalHeader()->setSectionResizeMode(0,QHeaderView::ResizeToContents);
    m_digitalIoTable->verticalHeader()->setDefaultSectionSize(m_digitalIoTable->fontMetrics().lineSpacing()*2+10);
    m_digitalIoTable->verticalHeader()->hide();
    m_digitalIoTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    const QStringList groups={QStringLiteral("内框 CH0"),QStringLiteral("中框 CH1"),QStringLiteral("外框 CH2")};
    for(int axis=0;axis<3;++axis){
        m_digitalIoTable->setItem(axis,0,new QTableWidgetItem(groups.at(axis)));
        for(int column=1;column<4;++column){
            auto *item=new QTableWidgetItem;
            item->setTextAlignment(Qt::AlignCenter);
            m_digitalIoTable->setItem(axis,column,item);
        }
    }
    layout->addWidget(m_digitalIoTable);
    auto *hint=new QLabel(QStringLiteral("DIN 有效位由 FPGA 按配置极性转换。有效位为 1 表示限位触发或已锁紧。"));
    hint->setWordWrap(true);
    layout->addWidget(hint);
    layout->addStretch();
    return m_digitalIoView;
}

bool MainWindow::digitalIoQueryReady() const{
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool waitingForReply=m_lastDigitalIoPoll>m_lastDigitalIo&&
        now-m_lastDigitalIoPoll<DigitalIoFeedbackTimeout;
    return profile()==tt::Profile::Document&&(m_serial.isOpen()||m_demo)&&!m_exporting&&
        !waitingForReply&&m_ch2RollHoldLockCheck<0&&!m_pidStorePending&&!m_pidStoreUncertain&&
        !m_waiting&&m_queue.isEmpty()&&m_serial.bytesToWrite()==0;
}

void MainWindow::requestDigitalIoStatus(bool manual){
    if(!digitalIoQueryReady())return;
    const double now=m_clock.nsecsElapsed()/1e9;
    if(!manual&&(!m_serial.isOpen()||(m_lastDigitalIoPoll>=0&&now-m_lastDigitalIoPoll<DigitalIoPollInterval)))
        return;
    if(send(tt::buildDigitalStatusQuery(),manual?QStringLiteral("FPGA I/O 状态查询"):QString()))
        m_lastDigitalIoPoll=now;
    if(manual)refreshDigitalIo(now);
}

void MainWindow::ingestDigitalIoStatus(const tt::DigitalIoStatus &status){
    const double now=m_clock.nsecsElapsed()/1e9;
    const quint32 ticks=status.tick-m_digitalIo.tick;
    const bool newer=m_lastDigitalIo<0||(ticks>0&&ticks<0x80000000u);
    if(m_ch2RollHoldLockCheck>=0&&!newer)return;
    m_digitalIo=status;
    m_lastDigitalIo=now;
    refreshDigitalIo(now);
    if(m_ch2RollHoldLockCheck<0)return;
    const bool expired=now-m_ch2RollHoldLockCheck>RollHoldLockCheckTimeout;
    m_ch2RollHoldLockCheck=-1;
    if(rollHoldAxis()!=2)return;
    if(expired||!status.valid)
        m_ch2RollHoldLockHint=QStringLiteral("CH2 锁紧信号回读无效或超时，请重新点击投入。");
    else if(!(status.dinFiltered&Ch2LockLevelMask))
        m_ch2RollHoldLockHint=QStringLiteral("CH2 外框锁紧（DIN5=0），解锁后请重新投入。");
    else
        sendRollHoldStart(2,now);
    if(!m_ch2RollHoldLockHint.isEmpty())log(m_ch2RollHoldLockHint);
    refreshRollHold(now);
}

void MainWindow::refreshDigitalIo(double now){
    const bool document=profile()==tt::Profile::Document;
    const bool connected=m_serial.isOpen()||m_demo;
    const bool received=m_lastDigitalIo>=0;
    const bool fresh=received&&now-m_lastDigitalIo<=DigitalIoFeedbackTimeout;
    const bool usable=document&&connected&&fresh&&m_digitalIo.valid;
    m_readDigitalIo->setEnabled(digitalIoQueryReady());
    m_autoDigitalIo->setEnabled(document&&m_serial.isOpen()&&!m_exporting);
    if(!document)m_digitalIoStatus->setText(QStringLiteral("FPGA I/O 回读需要文档协议。"));
    else if(!connected)m_digitalIoStatus->setText(QStringLiteral("连接主板后读取 FPGA I/O 状态。"));
    else if(m_exporting)m_digitalIoStatus->setText(QStringLiteral("采样导出中，FPGA I/O 查询已暂停。"));
    else if(!received)m_digitalIoStatus->setText(m_lastDigitalIoPoll>=0?
        QStringLiteral("等待主板 FPGA I/O 回读。旧固件可能不支持此查询。"):
        QStringLiteral("尚未读取 FPGA I/O 状态。"));
    else if(!fresh)m_digitalIoStatus->setText(QStringLiteral("FPGA I/O 回读已超时。"));
    else if(!m_digitalIo.valid)m_digitalIoStatus->setText(QStringLiteral("主板 FPGA I/O 快照无效。"));
    else m_digitalIoStatus->setText(QStringLiteral("主板回读时间 %1 ms").arg(m_digitalIo.tick));

    const quint8 masks[]={m_digitalIo.dinFiltered,m_digitalIo.dinActive,m_digitalIo.doutApplied};
    for(int axis=0;axis<3;++axis){
        const int first=axis*2;
        for(int column=0;column<3;++column){
            const quint8 mask=masks[column];
            const QString a=usable?QString::number((mask>>first)&1u):QStringLiteral("—");
            const QString b=usable?QString::number((mask>>(first+1))&1u):QStringLiteral("—");
            const QString format=column==2?QStringLiteral("DOUT%1=%2  DOUT%3=%4"):
                QStringLiteral("DIN%1 限位 = %2\nDIN%3 锁紧 = %4");
            const QString value=format.arg(first).arg(a).arg(first+1).arg(b);
            auto *item=m_digitalIoTable->item(axis,column+1);
            if(item->text()!=value)item->setText(value);
        }
    }
}

QWidget *MainWindow::buildControlTab() {
    auto *w=new QWidget;auto *layout=new QVBoxLayout(w);
    w->setObjectName("standardControlPage");
    m_axis=new QComboBox(w);m_axis->setObjectName("controlAxis");m_axis->addItems(axisNames);m_axis->setCurrentIndex(0);m_axis->hide();
    if(auto *model=qobject_cast<QStandardItemModel *>(m_axis->model()))model->item(1)->setEnabled(false);
    m_motionTabs=new QTabWidget;m_motionTabs->setObjectName("motionTaskTabs");
    auto *positionPage=new QWidget;auto *positionPageLayout=new QVBoxLayout(positionPage);positionPageLayout->setContentsMargins(0,0,0,0);
    auto *positionGroup=new QWidget;auto *positionForm=new QFormLayout(positionGroup);positionPageLayout->addWidget(positionGroup);
    auto *zero=new QGroupBox(QStringLiteral("编码器机械零位"));auto *zeroLayout=new QVBoxLayout(zero);positionPageLayout->addWidget(zero);
    m_setMechanicalZero=button(QStringLiteral("将当前位置设为机械零位"),zeroLayout);
    m_setMechanicalZero->setObjectName("setMechanicalZeroCommand");
    connect(m_setMechanicalZero,&QPushButton::clicked,this,&MainWindow::requestMechanicalZero);
    m_mechanicalZeroStatus=new QLabel;
    m_mechanicalZeroStatus->setObjectName("mechanicalZeroStatus");m_mechanicalZeroStatus->setWordWrap(true);zeroLayout->addWidget(m_mechanicalZeroStatus);
    addCalibrationFlashSave(zeroLayout,SaveZero,QStringLiteral("保存零位到 Flash"),"saveMechanicalZeroFlash");
    positionPageLayout->addStretch();
    m_motionTabs->addTab(positionPage,QStringLiteral("位置"));
    m_pos=number(0,360,0);m_pos->setObjectName("targetPosition");positionForm->addRow(QStringLiteral("目标角度 °"),m_pos);
    m_vmax=number(.001,2000,10);positionForm->addRow(QStringLiteral("最大运行速度 °/s"),m_vmax);
    auto *sendPosition=button(QStringLiteral("发送位置指令"));sendPosition->setObjectName("sendPositionCommand");positionForm->addRow(sendPosition);
    connect(sendPosition,&QPushButton::clicked,this,[this]{m_dashboard->setTask(0);sendNumber("PSEL",m_pos);});
    auto *velocityPage=new QWidget;auto *velocityPageLayout=new QVBoxLayout(velocityPage);velocityPageLayout->setContentsMargins(0,0,0,0);
    auto *velocityGroup=new QWidget;auto *velocityForm=new QFormLayout(velocityGroup);velocityPageLayout->addWidget(velocityGroup);velocityPageLayout->addStretch();
    m_motionTabs->addTab(velocityPage,QStringLiteral("速度"));
    m_tuningScroll=new QScrollArea;m_tuningScroll->setWidgetResizable(true);m_tuningScroll->setWidget(buildTuningTab());
    m_motionTabs->addTab(m_tuningScroll,QStringLiteral("参数整定"));
    connect(m_motionTabs,&QTabWidget::currentChanged,this,[this](int task){if(m_dashboard&&(task==0||task==1))m_dashboard->setTask(task);});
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
    m_legacyQueryPanel=new QWidget;m_legacyQueryPanel->setObjectName("legacyQueryControls");layout->addWidget(m_legacyQueryPanel);
    auto *queries=new QHBoxLayout(m_legacyQueryPanel);queries->setContentsMargins(0,0,0,0);
    const QList<QPair<QString,QByteArray>> commands={{QStringLiteral("流开"),"$set,STREAM,1\n"},{QStringLiteral("流关"),"$set,STREAM,0\n"},{QStringLiteral("状态"),"$get,STATUS\n"},{QStringLiteral("规划"),"$get,PMOTION\n"},{QStringLiteral("残差统计"),"$get,POSSTAT\n"}};
    for(const auto &c:commands){auto *b=button(c.first,queries);m_legacyOnlyButtons<<b;connect(b,&QPushButton::clicked,this,[this,c]{sendSimple(c.second,c.first);});}
    layout->addWidget(m_motionTabs,1);
    return w;
}
QWidget *MainWindow::buildRollHoldPanel(){
    m_rollHoldPanel=new QGroupBox(QStringLiteral("横滚稳定（惯导）"));
    m_rollHoldPanel->setObjectName("rollHoldPanel");
    m_rollHoldPanel->hide();
    auto *layout=new QVBoxLayout(m_rollHoldPanel);
    m_rollHoldAxisChoice=new QComboBox;
    m_rollHoldAxisChoice->setObjectName("rollHoldAxisChoice");
    m_rollHoldAxisChoice->addItem(QStringLiteral("执行轴 CH0"),0);
    m_rollHoldAxisChoice->addItem(QStringLiteral("执行轴 CH2"),2);
    m_rollHoldAxisChoice->setToolTip(QStringLiteral("选择稳定闭环的执行轴。普通位置和速度指令使用上方轴页签。"));
    m_rollHoldAxisChoice->hide();
    layout->addWidget(m_rollHoldAxisChoice);

    m_rollHoldDirection=new QComboBox;
    m_rollHoldDirection->setObjectName("rollHoldDirection");
    m_rollHoldDirection->addItem(QStringLiteral("请选择现场已核对的方向"),0);
    m_rollHoldDirection->addItem(QStringLiteral("正向使横滚角增大"),1);
    m_rollHoldDirection->addItem(QStringLiteral("正向使横滚角减小"),2);
    auto *directionForm=new QFormLayout;
    auto *directionRow=new QHBoxLayout;directionRow->setContentsMargins(0,0,0,0);
    directionRow->addWidget(m_rollHoldDirection,1);
    m_autoDetectRollDirection=button(QStringLiteral("自动识别"),directionRow);
    m_autoDetectRollDirection->setObjectName("autoDetectRollHoldDirection");
    m_autoDetectRollDirection->setToolTip(QStringLiteral("未闭环状态下输出 ≤0.8V 轻推 0.35°，自动识别本轴编码器极性与惯导安装方向并填入上方下拉框。"));
    connect(m_autoDetectRollDirection,&QPushButton::clicked,this,[this]{requestDirectionProbeForAxis(rollHoldAxis());});
    directionForm->addRow(QStringLiteral("安装方向"),directionRow);
    layout->addLayout(directionForm);

    auto *actions=new QHBoxLayout;
    layout->addLayout(actions);
    m_startRollHold=button(QStringLiteral("投入稳定闭环"),actions);
    m_startRollHold->setObjectName("startRollHold");
    m_stopRollHold=button(QStringLiteral("退出稳定"),actions);
    m_stopRollHold->setObjectName("stopRollHold");
    m_stopRollHold->setToolTip(QStringLiteral("退出稳定后，重新投入普通闭环即可发送位置或速率指令。"));
    m_queryRollHold=button(QStringLiteral("读取状态"),actions);
    m_queryRollHold->setObjectName("queryRollHold");

    m_rollHoldHint=new QLabel;
    m_rollHoldHint->setObjectName("rollHoldHint");
    m_rollHoldHint->setWordWrap(true);
    m_rollHoldHint->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    m_rollHoldHint->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    m_rollHoldHint->setFixedHeight(m_rollHoldHint->fontMetrics().lineSpacing()*2);
    layout->addWidget(m_rollHoldHint);
    m_rollHoldStatus=new QLabel;
    m_rollHoldStatus->setObjectName("rollHoldStatus");
    m_rollHoldStatus->setWordWrap(true);
    m_rollHoldStatus->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    m_rollHoldStatus->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    m_rollHoldStatus->setFixedHeight(m_rollHoldStatus->fontMetrics().lineSpacing()*7);
    layout->addWidget(m_rollHoldStatus);

    auto *settings=new QTabWidget;
    settings->setObjectName("rollHoldSettingsTabs");
    layout->addWidget(settings,1);
    const auto addSettingsPage=[settings](const QString &name){
        auto *page=new QWidget;
        auto *box=new QVBoxLayout(page);
        box->setContentsMargins(6,6,6,6);
        box->setSpacing(4);
        settings->addTab(page,name);
        return box;
    };
    auto *tuningLayout=addSettingsPage(QStringLiteral("姿态外环"));
    auto *innerLayout=addSettingsPage(QStringLiteral("内环与自动"));
    auto *flashLayout=addSettingsPage(QStringLiteral("Flash 保存"));

    m_rollHoldMapping=new QGroupBox(QStringLiteral("惯导轴映射"));
    m_rollHoldMapping->setToolTip(QStringLiteral("按轴选择要稳定到 0° 的惯导姿态分量，下次投入该轴稳定闭环时生效。"));
    m_rollHoldMapping->hide();
    auto *mappingLayout=new QFormLayout(m_rollHoldMapping);
    for(int axis:{0,2}){
        auto *choice=new QComboBox;
        choice->setObjectName(QStringLiteral("rollHoldAttitudeCh%1").arg(axis));
        choice->addItem(QStringLiteral("惯导横滚"),int(tt::RollHoldRoll));
        choice->addItem(QStringLiteral("惯导俯仰"),int(tt::RollHoldPitch));
        m_rollHoldAttitudeChoices[axis]=choice;
        mappingLayout->addRow(QStringLiteral("CH%1 对应").arg(axis),choice);
        connect(choice,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this,axis,choice](int index){
            if(index<0||!m_rollHoldDual||rollHoldOwnsAxis(axis))return;
            auto &settings=m_dualRollHold[axis];
            settings.attitude=choice->itemData(index).toInt();
            settings.direction=0;
            syncDynamicAxisLabels();
            if(axis==m_selectedAxis)updateRollHoldAxis(axis);
            refreshRollHold(m_clock.nsecsElapsed()/1e9);
        });
    }
    tuningLayout->addWidget(m_rollHoldMapping);
    auto *parameters=new QFormLayout;
    parameters->setVerticalSpacing(3);
    for(std::size_t field=0;field<rollHoldInputs.size();++field){
        const auto &info=rollHoldInputs[field];
        const bool preview=field==RollHoldPreviewField;
        const bool engage=field==RollHoldEngageSpeedField;
        const double max=preview?tt::RollHoldPreviewMaxMs:
            (engage?tt::RollHoldMaxEngageSpeedTenths/10.0:tt::RollHoldTuningMaxTenths/10.0);
        auto *input=number(0.0,max,0.0,preview?0:1);
        input->setObjectName(info.name);
        input->setSingleStep(1.0/info.scale);
        input->setSuffix(info.unit);
        parameters->addRow(info.label,input);
        m_rollHoldInputs[field]=input;
        connect(input,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this,field](double value){
            const int axis=rollHoldAxis();
            if(axis<0)return;
            const bool supported=m_rollHoldInputsVersion>=5&&
                (field!=RollHoldPreviewField||m_rollHoldInputsVersion>=6)&&
                (field!=RollHoldEngageSpeedField||m_rollHoldInputsVersion>=7);
            if(supported){
                const auto &spec=rollHoldInputs[field];
                auto &tuning=m_rollHoldTuning[axis];
                tuning.draft.*spec.member=int(std::lround(value*spec.scale));
                tuning.result.clear();
                refreshRollHold(m_clock.nsecsElapsed()/1e9);
            }else if(field==0)m_rollHoldRateDps[axis]=value;
            else if(field==1)m_rollHoldKpPerSecond[axis]=value;
        });
    }
    m_rollHoldRate=m_rollHoldInputs[0];
    m_rollHoldKp=m_rollHoldInputs[1];
    tuningLayout->addLayout(parameters);
    m_applyRollHoldTuning=button(QStringLiteral("应用本轴稳台参数"),tuningLayout);
    m_applyRollHoldTuning->setObjectName("applyRollHoldTuning");
    m_applyRollHoldTuning->setToolTip(QStringLiteral("仅写入当前执行轴的稳台参数，以主板回读确认。"));
    m_rollHoldTuningStatus=new QLabel;
    m_rollHoldTuningStatus->setObjectName("rollHoldTuningStatus");
    m_rollHoldTuningStatus->setWordWrap(true);
    m_rollHoldTuningStatus->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    m_rollHoldTuningStatus->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    m_rollHoldTuningStatus->setFixedHeight(m_rollHoldTuningStatus->fontMetrics().lineSpacing()*4);
    tuningLayout->addWidget(m_rollHoldTuningStatus);
    tuningLayout->addStretch(1);
    auto *stabPidBox=new QGroupBox(QStringLiteral("稳台速度环 PID（陀螺内环）"));
    auto *stabPidForm=new QFormLayout(stabPidBox);
    stabPidForm->setVerticalSpacing(4);
    const char *stabPidNames[3]={"stabVelP","stabVelI","stabVelD"};
    const QString stabPidLabels[3]={QStringLiteral("稳台速度 P"),QStringLiteral("稳台速度 I"),QStringLiteral("稳台速度 D")};
    for(int k=0;k<3;++k){
        auto *sp=number(0.0,10000.0,k==0?0.25:(k==1?15.0:0.0),4);
        sp->setObjectName(stabPidNames[k]);
        sp->setSingleStep(k==0?0.05:(k==1?1.0:0.001));
        stabPidForm->addRow(stabPidLabels[k],sp);
        m_stabVelPid[k]=sp;
        connect(sp,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this,k](double v){
            const int ax=rollHoldAxis();
            if(ax==0||ax==2){m_dualRollHold[ax].stabPidDraft[k]=v;m_dualRollHold[ax].stabPidDraftInit=true;}
        });
    }
    m_applyStabVelPid=button(QStringLiteral("应用稳台速度 PID"));
    m_applyStabVelPid->setObjectName("applyStabVelPid");
    m_applyStabVelPid->setToolTip(QStringLiteral("在线生效，独立于运动控制速度环 PID。"));
    stabPidForm->addRow(m_applyStabVelPid);
    auto *cageRow=new QHBoxLayout;cageRow->setContentsMargins(0,0,0,0);
    m_rollHoldCageRecover=number(1.0,600.0,60.0,0);
    m_rollHoldCageRecover->setObjectName("rollHoldCageRecover");
    m_rollHoldCageRecover->setSingleStep(5.0);
    m_rollHoldCageRecover->setSuffix(QStringLiteral(" s"));
    m_rollHoldCageRecover->setToolTip(QStringLiteral("稳台超角度限位回零保持后，框架回到零位且惯导姿态持续在角度限位内达到此秒数后自动恢复稳台（1~600 s）。限位角统一在「限位与防护 → 角度限位」中配置。"));
    cageRow->addWidget(m_rollHoldCageRecover,1);
    m_applyRollHoldCageLimit=button(QStringLiteral("应用恢复时间"),cageRow);
    m_applyRollHoldCageLimit->setObjectName("applyRollHoldCageLimit");
    stabPidForm->addRow(QStringLiteral("自动恢复时间"),cageRow);
    m_rollHoldAutoStart=new QCheckBox(QStringLiteral("上电自动进入稳台（两轴统一）"));
    m_rollHoldAutoStart->setObjectName("rollHoldAutoStart");
    m_rollHoldAutoStart->setToolTip(QStringLiteral("开启后：主板通电且惯导就绪、机械锁紧解除时自动进入稳台；运行中惯导失效或锁紧触发后，恢复正常即自动重投；人工点退出稳定或停车则交还人工控制。请点「Flash 保存」固化。"));
    stabPidForm->addRow(m_rollHoldAutoStart);
    connect(m_rollHoldAutoStart,&QCheckBox::toggled,this,[this](bool checked){
        const int ax=rollHoldAxis();
        const int targetAxis=(ax==0||ax==2)?ax:0;
        QString err;
        const auto frame=tt::buildStabilizationCageLimit(targetAxis+1,0.0,0.0,&err,checked?2:1);
        if(frame.isEmpty()){log(err);return;}
        send(frame,checked?QStringLiteral("开启上电自动稳台（两轴统一，请存 Flash 固化）")
                          :QStringLiteral("关闭上电自动稳台（两轴统一，请存 Flash 固化）"));
    });
    connect(m_rollHoldCageRecover,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this](double v){
        const int ax=rollHoldAxis();
        if(ax==0||ax==2){m_dualRollHold[ax].cageRecoverDraft=v;m_dualRollHold[ax].stabPidDraftInit=true;}
    });
    connect(m_applyRollHoldCageLimit,&QPushButton::clicked,this,[this]{
        const int ax=rollHoldAxis();
        if(ax!=0&&ax!=2)return;
        m_rollHoldCageRecover->interpretText();
        QString err;
        const auto frame=tt::buildStabilizationCageLimit(ax+1,0.0,m_rollHoldCageRecover->value(),&err);
        if(frame.isEmpty()){log(err);return;}
        send(frame,QStringLiteral("CH%1 稳台超限自动恢复时间 %2 s")
            .arg(ax).arg(m_rollHoldCageRecover->value(),0,'f',0));
    });
    m_rollHoldInnerPidStatus=new QLabel;
    m_rollHoldInnerPidStatus->setObjectName("rollHoldInnerPidStatus");
    m_rollHoldInnerPidStatus->setWordWrap(true);
    m_rollHoldInnerPidStatus->setStyleSheet("color:#35506b;font-size:11px;padding-top:2px;");
    stabPidForm->addRow(m_rollHoldInnerPidStatus);
    connect(m_applyStabVelPid,&QPushButton::clicked,this,[this]{
        const int ax=rollHoldAxis();
        if(ax!=0&&ax!=2)return;
        for(auto *sp:m_stabVelPid)sp->interpretText();
        QString err;
        const auto frame=tt::buildStabilizationVelocityPid(ax+1,m_stabVelPid[0]->value(),
            m_stabVelPid[1]->value(),m_stabVelPid[2]->value(),&err);
        if(frame.isEmpty()){log(err);return;}
        send(frame,QStringLiteral("CH%1 稳台速度环 PID").arg(ax));
    });
    innerLayout->addWidget(stabPidBox);
    auto *filterBox=new QGroupBox(QStringLiteral("惯导陀螺滤波器（C5 · 1kHz 输入端）"));
    auto *filterLayout=new QVBoxLayout(filterBox);
    filterLayout->setContentsMargins(6,6,6,6);
    filterLayout->setSpacing(4);
    auto *lpfRow=new QHBoxLayout;lpfRow->setContentsMargins(0,0,0,0);lpfRow->setSpacing(4);
    m_gyroLpfEnable=new QCheckBox(QStringLiteral("低通(01)"));
    m_gyroLpfEnable->setObjectName("gyroLpfEnable");
    m_gyroLpfHz=new QSpinBox;
    m_gyroLpfHz->setObjectName("gyroLpfHz");
    m_gyroLpfHz->setRange(1,450);m_gyroLpfHz->setValue(80);m_gyroLpfHz->setSuffix(QStringLiteral(" Hz"));
    m_gyroLpfHz->setToolTip(QStringLiteral("二阶巴特沃斯低通滤波器（1~450 Hz），滤除惯导陀螺高频噪声。"));
    m_applyGyroLpf=button(QStringLiteral("应用"));
    m_applyGyroLpf->setObjectName("applyGyroLpf");
    lpfRow->addWidget(m_gyroLpfEnable);lpfRow->addWidget(m_gyroLpfHz,1);lpfRow->addWidget(m_applyGyroLpf);
    filterLayout->addLayout(lpfRow);
    auto *notchRow=new QHBoxLayout;notchRow->setContentsMargins(0,0,0,0);notchRow->setSpacing(4);
    m_gyroNotchEnable=new QCheckBox(QStringLiteral("陷波(02)"));
    m_gyroNotchEnable->setObjectName("gyroNotchEnable");
    m_gyroNotchHz=new QSpinBox;
    m_gyroNotchHz->setObjectName("gyroNotchHz");
    m_gyroNotchHz->setRange(1,450);m_gyroNotchHz->setValue(50);m_gyroNotchHz->setSuffix(QStringLiteral(" Hz"));
    m_gyroNotchHz->setToolTip(QStringLiteral("二阶陷波器（Q=5，1~450 Hz），定向抑制单频机械结构谐振峰。"));
    m_applyGyroNotch=button(QStringLiteral("应用"));
    m_applyGyroNotch->setObjectName("applyGyroNotch");
    notchRow->addWidget(m_gyroNotchEnable);notchRow->addWidget(m_gyroNotchHz,1);notchRow->addWidget(m_applyGyroNotch);
    filterLayout->addLayout(notchRow);
    auto *filterStatusRow=new QHBoxLayout;filterStatusRow->setContentsMargins(0,0,0,0);filterStatusRow->setSpacing(4);
    m_gyroFilterStatus=new QLabel(QStringLiteral("等待回读滤波器状态…"));
    m_gyroFilterStatus->setObjectName("gyroFilterStatus");
    m_gyroFilterStatus->setWordWrap(true);
    m_gyroFilterStatus->setStyleSheet("color:#35506b;font-size:11px;");
    m_queryGyroFilter=button(QStringLiteral("读取"));
    m_queryGyroFilter->setObjectName("queryGyroFilter");
    filterStatusRow->addWidget(m_gyroFilterStatus,1);filterStatusRow->addWidget(m_queryGyroFilter);
    filterLayout->addLayout(filterStatusRow);
    connect(m_gyroLpfEnable,&QCheckBox::toggled,this,[this](bool on){
        const int ax=rollHoldAxis();
        if(ax==0||ax==2){m_dualRollHold[ax].lpfDraftEnabled=on;m_dualRollHold[ax].gyroFilterDraftInit=true;}
    });
    connect(m_gyroLpfHz,QOverload<int>::of(&QSpinBox::valueChanged),this,[this](int hz){
        const int ax=rollHoldAxis();
        if(ax==0||ax==2){m_dualRollHold[ax].lpfDraftHz=hz;m_dualRollHold[ax].gyroFilterDraftInit=true;}
    });
    connect(m_gyroNotchEnable,&QCheckBox::toggled,this,[this](bool on){
        const int ax=rollHoldAxis();
        if(ax==0||ax==2){m_dualRollHold[ax].notchDraftEnabled=on;m_dualRollHold[ax].gyroFilterDraftInit=true;}
    });
    connect(m_gyroNotchHz,QOverload<int>::of(&QSpinBox::valueChanged),this,[this](int hz){
        const int ax=rollHoldAxis();
        if(ax==0||ax==2){m_dualRollHold[ax].notchDraftHz=hz;m_dualRollHold[ax].gyroFilterDraftInit=true;}
    });
    connect(m_applyGyroLpf,&QPushButton::clicked,this,[this]{
        const int ax=rollHoldAxis();
        if(ax!=0&&ax!=2)return;
        m_gyroLpfHz->interpretText();
        const bool en=m_gyroLpfEnable->isChecked();
        const quint32 hz=quint32(m_gyroLpfHz->value());
        const auto frame=tt::buildFilterConfig(ax+1,en,tt::FilterLowPass,hz);
        if(!frame.isEmpty())
            send(frame,QStringLiteral("CH%1 C5 惯导陀螺低通滤波 %2 (%3 Hz)")
                .arg(ax).arg(en?QStringLiteral("启用"):QStringLiteral("关闭")).arg(hz));
    });
    connect(m_applyGyroNotch,&QPushButton::clicked,this,[this]{
        const int ax=rollHoldAxis();
        if(ax!=0&&ax!=2)return;
        m_gyroNotchHz->interpretText();
        const bool en=m_gyroNotchEnable->isChecked();
        const quint32 hz=quint32(m_gyroNotchHz->value());
        const auto frame=tt::buildFilterConfig(ax+1,en,tt::FilterNotch,hz);
        if(!frame.isEmpty())
            send(frame,QStringLiteral("CH%1 C5 惯导陀螺陷波器 %2 (%3 Hz)")
                .arg(ax).arg(en?QStringLiteral("启用"):QStringLiteral("关闭")).arg(hz));
    });
    connect(m_queryGyroFilter,&QPushButton::clicked,this,[this]{
        const int ax=rollHoldAxis();
        if(ax!=0&&ax!=2)return;
        const auto frame=tt::buildFilterQuery(ax+1,0);
        if(!frame.isEmpty())send(frame,QStringLiteral("读取 CH%1 惯导陀螺滤波器").arg(ax));
    });
    innerLayout->addWidget(filterBox);
    innerLayout->addStretch(1);
    tuningLayout->addStretch();
    auto *flashRow=new QHBoxLayout;
    flashLayout->addLayout(flashRow);
    m_queryRollHoldFlash=button(QStringLiteral("读取稳台 Flash"),flashRow);
    m_queryRollHoldFlash->setObjectName("queryRollHoldFlash");
    m_saveRollHoldFlash=button(QStringLiteral("保存稳台参数到 Flash"),flashRow);
    m_saveRollHoldFlash->setObjectName("saveRollHoldFlash");
    m_rollHoldFlashStatus=new QLabel;
    m_rollHoldFlashStatus->setObjectName("rollHoldFlashStatus");
    m_rollHoldFlashStatus->setWordWrap(true);
    m_rollHoldFlashStatus->setAlignment(Qt::AlignLeft|Qt::AlignTop);
    m_rollHoldFlashStatus->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    m_rollHoldFlashStatus->setFixedHeight(m_rollHoldFlashStatus->fontMetrics().lineSpacing()*3);
    flashLayout->addWidget(m_rollHoldFlashStatus);
    flashLayout->addStretch();
    connect(m_queryRollHoldFlash,&QPushButton::clicked,this,[this]{
        requestPidStorage(QueryFlash,m_selectedAxis,FlashQuery::RollHold);
    });
    connect(m_saveRollHoldFlash,&QPushButton::clicked,this,[this]{
        if(rollHoldAxis()==m_selectedAxis)for(auto *input:m_rollHoldInputs)input->interpretText();
        requestPidStorage(SaveRollHold,m_selectedAxis);
    });
    connect(m_rollHoldAxisChoice,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{
        if(rollHoldAxis()!=2)m_ch2RollHoldLockCheck=-1;
        refreshRollHold(m_clock.nsecsElapsed()/1e9);
    });
    connect(m_rollHoldDirection,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this]{
        if(m_rollHoldDual)m_dualRollHold[m_selectedAxis].direction=m_rollHoldDirection->currentData().toInt();
        refreshRollHold(m_clock.nsecsElapsed()/1e9);
    });
    connect(m_applyRollHoldTuning,&QPushButton::clicked,this,[this]{requestRollHold(UpdateRollHold);});
    connect(m_queryRollHold,&QPushButton::clicked,this,[this]{requestRollHold(QueryRollHold);});
    connect(m_startRollHold,&QPushButton::clicked,this,[this]{requestRollHold(StartRollHold);});
    connect(m_stopRollHold,&QPushButton::clicked,this,[this]{requestRollHold(StopRollHold);});
    return m_rollHoldPanel;
}
QWidget *MainWindow::buildAngleLimitTab(){
    auto *page=new QWidget;
    page->setObjectName("angleLimitPage");
    auto *pageLayout=new QVBoxLayout(page);
    m_limitAxis=new QComboBox;m_limitAxis->setObjectName("angleLimitAxis");
    m_limitAxis->addItem(QStringLiteral("01 · 横滚 CH0"),0);
    m_limitAxis->addItem(QStringLiteral("03 · 俯仰 CH2"),2);
    auto *axisForm=new QFormLayout;axisForm->addRow(QStringLiteral("装订轴编号"),m_limitAxis);pageLayout->addLayout(axisForm);
    m_calibrationFlashStatus=new QLabel;m_calibrationFlashStatus->setObjectName("calibrationFlashStatus");
    m_calibrationFlashStatus->setWordWrap(true);pageLayout->addWidget(m_calibrationFlashStatus);
    m_calibrationFlashQuery=button(QStringLiteral("读取本轴 Flash 状态"));
    m_calibrationFlashQuery->setObjectName("queryCalibrationFlash");
    pageLayout->addWidget(m_calibrationFlashQuery,0,Qt::AlignLeft);
    connect(m_calibrationFlashQuery,&QPushButton::clicked,this,[this]{requestPidStorage(QueryFlash,m_limitAxis->currentData().toInt());});
    m_calibrationViews=new QTabWidget;m_calibrationViews->setObjectName("calibrationViews");pageLayout->addWidget(m_calibrationViews,1);
    auto *limits=new QWidget;auto *layout=new QVBoxLayout(limits);
    m_calibrationViews->addTab(limits,QStringLiteral("角度限位"));

    auto *editor=new QGroupBox(QStringLiteral("单条限位装订"));layout->addWidget(editor);
    auto *form=new QFormLayout(editor);
    m_limitValidity=new QComboBox;m_limitValidity->setObjectName("angleLimitValidity");
    m_limitValidity->addItem(QStringLiteral("有效 (1)"),true);
    m_limitValidity->addItem(QStringLiteral("无效 (0)"),false);
    m_limitBound=new QComboBox;m_limitBound->setObjectName("angleLimitBound");
    m_limitBound->addItem(QStringLiteral("上限 (01)"),int(tt::AngleLimitBound::Upper));
    m_limitBound->addItem(QStringLiteral("下限 (02)"),int(tt::AngleLimitBound::Lower));
    m_limitAngle=number(-179.99999,179.99999,0,5);m_limitAngle->setObjectName("angleLimitDegrees");
    form->addRow(QStringLiteral("限位有效位"),m_limitValidity);
    form->addRow(QStringLiteral("限位类型"),m_limitBound);
    form->addRow(QStringLiteral("相对机械零位 °"),m_limitAngle);
    auto *actions=new QHBoxLayout;
    m_applyAngleLimit=button(QStringLiteral("装订所选限位"),actions);m_applyAngleLimit->setObjectName("applyAngleLimit");
    m_queryAngleLimit=button(QStringLiteral("读取限位"),actions);m_queryAngleLimit->setObjectName("queryAngleLimit");
    form->addRow(actions);
    connect(m_applyAngleLimit,&QPushButton::clicked,this,[this]{requestAngleLimit(true);});
    connect(m_queryAngleLimit,&QPushButton::clicked,this,[this]{requestAngleLimit(false);});

    auto *readback=new QGroupBox(QStringLiteral("所选轴主板回读"));layout->addWidget(readback);
    auto *actual=new QFormLayout(readback);
    m_limitReadbacks={{new QLabel,new QLabel}};
    m_limitReadbacks[0]->setObjectName("upperLimitReadback");
    m_limitReadbacks[1]->setObjectName("lowerLimitReadback");
    actual->addRow(QStringLiteral("上限"),m_limitReadbacks[0]);
    actual->addRow(QStringLiteral("下限"),m_limitReadbacks[1]);
    m_angleLimitFeedback=new QLabel;m_angleLimitFeedback->setObjectName("angleLimitFeedback");
    m_angleLimitFeedback->setWordWrap(true);layout->addWidget(m_angleLimitFeedback);
    addCalibrationFlashSave(layout,SaveLimits,QStringLiteral("保存上下限到 Flash"),"saveAngleLimitsFlash");
    auto *flashNote=new QLabel(QStringLiteral("转台模式：编码器超限停机；稳台模式：惯导姿态或编码器超限自动回零保持（支持非对称如 +30°/-15°，未装订时默认 ±25°）。修改后请保存上下限到 Flash。"));
    flashNote->setObjectName("zeroAndLimitFlashSaveNote");flashNote->setWordWrap(true);layout->addWidget(flashNote);
    const auto indexChanged=QOverload<int>::of(&QComboBox::currentIndexChanged);
    for(auto *selector:{m_limitAxis,m_limitBound})connect(selector,indexChanged,this,[this]{loadAngleLimitInput();refreshAngleLimits();refreshMechanicalZero();});
    const auto saveInput=[this]{
        auto &input=m_axes[m_limitAxis->currentData().toInt()].limitInputs[m_limitBound->currentIndex()];
        input={m_limitAngle->value(),m_limitValidity->currentData().toBool()};
        m_limitAngle->setEnabled(input.enabled);
    };
    connect(m_limitValidity,indexChanged,this,saveInput);
    connect(m_limitAngle,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,saveInput);
    loadAngleLimitInput();
    layout->addStretch();
    m_calibrationViews->addTab(buildProtectionPanel(),QStringLiteral("防护阈值"));
    m_calibrationViews->addTab(buildDirectionPanel(),QStringLiteral("方向装订"));
    connect(m_limitAxis,indexChanged,this,[this]{refreshPidStorage();});
    return page;
}
QWidget *MainWindow::buildProtectionPanel(){
    auto *page=new QWidget;page->setObjectName("protectionPage");auto *layout=new QVBoxLayout(page);
    auto *editor=new QGroupBox(QStringLiteral("装订所选阈值"));auto *form=new QFormLayout(editor);layout->addWidget(editor);
    m_protectionType=new QComboBox;m_protectionType->setObjectName("protectionType");
    m_protectionType->addItems({QStringLiteral("位置误差急停（仅位置模式）"),QStringLiteral("超速急停（转台/稳台公用）"),QStringLiteral("超加速度急停（转台/稳台公用）")});
    m_protectionType->setItemData(0,QStringLiteral("位置闭环中，比较该拍轨迹参考与实际编码器角度的最短角差。"),Qt::ToolTipRole);
    m_protectionType->setItemData(1,QStringLiteral("比较实际转速的绝对值。"),Qt::ToolTipRole);
    m_protectionType->setItemData(2,QStringLiteral("比较由编码器测量估算的实际加速度绝对值。"),Qt::ToolTipRole);
    m_protectionValidity=new QComboBox;m_protectionValidity->setObjectName("protectionValidity");
    m_protectionValidity->addItem(QStringLiteral("无效 (0)"),false);m_protectionValidity->addItem(QStringLiteral("有效 (1)"),true);
    m_protectionValue=number(0,1000,0,2);m_protectionValue->setSingleStep(.01);m_protectionValue->setObjectName("protectionThreshold");
    form->addRow(QStringLiteral("防护类型"),m_protectionType);
    form->addRow(QStringLiteral("有效位"),m_protectionValidity);
    form->addRow(QStringLiteral("阈值"),m_protectionValue);
    auto *actions=new QHBoxLayout;form->addRow(actions);
    m_applyProtection=button(QStringLiteral("装订阈值"),actions);m_applyProtection->setObjectName("applyProtection");
    m_queryProtection=button(QStringLiteral("读取阈值"),actions);m_queryProtection->setObjectName("queryProtection");
    connect(m_applyProtection,&QPushButton::clicked,this,[this]{requestProtection(true);});
    connect(m_queryProtection,&QPushButton::clicked,this,[this]{requestProtection(false);});

    auto *readback=new QGroupBox(QStringLiteral("所选轴主板回读"));auto *actual=new QFormLayout(readback);layout->addWidget(readback);
    for(int type=0;type<3;++type){
        m_protectionReadbacks[type]=new QLabel;
        m_protectionReadbacks[type]->setObjectName(QStringLiteral("protectionReadback%1").arg(type));
        actual->addRow(protectionNames[type],m_protectionReadbacks[type]);
    }
    m_protectionFeedback=new QLabel;m_protectionFeedback->setObjectName("protectionFeedback");m_protectionFeedback->setWordWrap(true);
    layout->addWidget(m_protectionFeedback);
    auto *flashNote=new QLabel(QStringLiteral("装订先写入 RAM。核对主板回读后，可一次保存本轴三项阈值及其有效状态。"));
    flashNote->setObjectName("protectionFlashSaveNote");flashNote->setWordWrap(true);layout->addWidget(flashNote);
    addCalibrationFlashSave(layout,SaveProtection,QStringLiteral("保存防护阈值到 Flash"),"saveProtectionFlash");
    const auto indexChanged=QOverload<int>::of(&QComboBox::currentIndexChanged);
    for(auto *selector:{m_limitAxis,m_protectionType})connect(selector,indexChanged,this,[this]{loadProtectionInput();refreshProtection();});
    const auto saveInput=[this]{
        auto &input=m_axes[m_limitAxis->currentData().toInt()].protectionInputs[m_protectionType->currentIndex()];
        input={m_protectionValue->value(),m_protectionValidity->currentData().toBool()};
        m_protectionValue->setEnabled(input.enabled);
    };
    connect(m_protectionValidity,indexChanged,this,saveInput);
    connect(m_protectionValue,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,saveInput);
    loadProtectionInput();layout->addStretch();return page;
}
QWidget *MainWindow::buildDirectionPanel(){
    auto *page=new QWidget;page->setObjectName("directionPage");auto *layout=new QVBoxLayout(page);
    auto *editor=new QGroupBox(QStringLiteral("装订所选方向"));auto *form=new QFormLayout(editor);layout->addWidget(editor);
    m_directionType=new QComboBox;m_directionType->setObjectName("directionType");
    m_directionType->addItem(QStringLiteral("DA 输出 (C8)"));m_directionType->addItem(QStringLiteral("测角输出 (C9)"));
    m_directionPolarity=new QComboBox;m_directionPolarity->setObjectName("directionPolarity");
    for(const auto sign:{tt::Direction::Positive,tt::Direction::Negative})m_directionPolarity->addItem(directionName(sign),int(sign));
    form->addRow(QStringLiteral("装订类型"),m_directionType);
    form->addRow(QStringLiteral("待装订方向"),m_directionPolarity);
    auto *actions=new QHBoxLayout;form->addRow(actions);
    m_applyDirection=button(QStringLiteral("装订方向"),actions);m_applyDirection->setObjectName("applyDirection");
    m_queryDirection=button(QStringLiteral("读取方向"),actions);m_queryDirection->setObjectName("queryDirection");
    connect(m_applyDirection,&QPushButton::clicked,this,[this]{requestDirection(true);});
    connect(m_queryDirection,&QPushButton::clicked,this,[this]{requestDirection(false);});
    m_probeDirection=button(QStringLiteral("安全低电压方向自检"));
    m_probeDirection->setObjectName("probeDirection");
    m_probeDirection->setToolTip(QStringLiteral("未闭环状态下输出 ≤0.8V 渐增试探脉冲，位移达 0.35° 或满 350ms 立即归零断使能，事前核对 DA 与编码器负反馈极性。"));
    form->addRow(m_probeDirection);
    connect(m_probeDirection,&QPushButton::clicked,this,[this]{requestDirectionProbe();});
    m_directionProbeStatus=new QLabel;m_directionProbeStatus->setObjectName("directionProbeStatus");m_directionProbeStatus->setWordWrap(true);
    form->addRow(m_directionProbeStatus);

    auto *readback=new QGroupBox(QStringLiteral("所选轴主板回读"));auto *actual=new QFormLayout(readback);layout->addWidget(readback);
    m_directionReadbacks={{new QLabel,new QLabel}};
    m_directionReadbacks[0]->setObjectName("daDirectionReadback");m_directionReadbacks[1]->setObjectName("measurementDirectionReadback");
    actual->addRow(QStringLiteral("DA 输出"),m_directionReadbacks[0]);
    actual->addRow(QStringLiteral("测角输出"),m_directionReadbacks[1]);
    m_directionPairStatus=new QLabel;m_directionPairStatus->setObjectName("directionPairStatus");m_directionPairStatus->setWordWrap(true);
    actual->addRow(m_directionPairStatus);
    m_directionFeedback=new QLabel;m_directionFeedback->setObjectName("directionFeedback");m_directionFeedback->setWordWrap(true);
    layout->addWidget(m_directionFeedback);
    auto *flashNote=new QLabel(QStringLiteral("装订先写入 RAM。核对两项方向回读和配对状态后，可一起保存本轴两项方向。"));
    flashNote->setObjectName("directionFlashSaveNote");flashNote->setWordWrap(true);layout->addWidget(flashNote);
    addCalibrationFlashSave(layout,SaveDirections,QStringLiteral("保存两项方向到 Flash"),"saveDirectionsFlash");
    const auto indexChanged=QOverload<int>::of(&QComboBox::currentIndexChanged);
    for(auto *selector:{m_limitAxis,m_directionType})connect(selector,indexChanged,this,[this]{loadDirectionInput();refreshDirections();});
    connect(m_directionPolarity,indexChanged,this,[this]{
        m_axes[m_limitAxis->currentData().toInt()].directionInputs[m_directionType->currentIndex()]=
            tt::Direction(m_directionPolarity->currentData().toInt());
        refreshDirections();
    });
    loadDirectionInput();layout->addStretch();return page;
}
QWidget *MainWindow::buildTuningTab(){
    auto *w=new QWidget;w->setObjectName("tuningPage");auto *layout=new QVBoxLayout(w);
    auto *pid=new QGroupBox(QStringLiteral("PID 整定"));auto *pidForm=new QFormLayout(pid);layout->addWidget(pid);
    m_pidLoop=new QComboBox;m_pidLoop->addItems({QStringLiteral("速度环"),QStringLiteral("位置环")});pidForm->addRow(QStringLiteral("控制环"),m_pidLoop);
    m_pidActual=new QLabel;m_pidActual->setWordWrap(true);m_pidActual->setObjectName("actualPidReadback");pidForm->addRow(m_pidActual);
    auto *readbackActions=new QHBoxLayout;pidForm->addRow(readbackActions);
    auto *read=button(QStringLiteral("读取实际值"),readbackActions);read->setObjectName("queryTuningParameters");
    auto *copy=button(QStringLiteral("复制到输入框"),readbackActions);copy->setObjectName("copyActualPid");
    copy->setToolTip(QStringLiteral("复制所选控制环的实际值。"));
    m_p=number(0,10000,.001);m_i=number(0,10000,.02);m_d=number(0,10000,0);pidForm->addRow("P",m_p);pidForm->addRow("I",m_i);pidForm->addRow("D",m_d);
    auto *extensions=buildExtensionTab();pidForm->addRow(m_extensions);
    auto *sendPid=button(QStringLiteral("发送 PID 到 RAM"));sendPid->setObjectName("sendPidCommand");pidForm->addRow(sendPid);
    m_pidPendingStatus=new QLabel;m_pidPendingStatus->setObjectName("pendingPidStatus");m_pidPendingStatus->setWordWrap(true);pidForm->addRow(m_pidPendingStatus);
    m_pidInfo=new QLabel;m_pidInfo->setWordWrap(true);pidForm->addRow(m_pidInfo);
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
    connect(read,&QPushButton::clicked,this,[this]{if(profile()==tt::Profile::Document)send(tt::buildParameterQuery(m_selectedAxis+1),axisNames[m_selectedAxis]+QStringLiteral(" 实际参数查询"));});
    connect(copy,&QPushButton::clicked,this,[this]{const auto &a=m_axes[m_selectedAxis];
        if(!(m_demo||m_serial.isOpen())||a.lastActual<0||m_clock.nsecsElapsed()/1e9-a.lastActual>2){log(QStringLiteral("请先获取当前轴新鲜实际参数，再复制PID。"));return;}
        const int base=m_pidLoop->currentIndex()==0?0:3;m_p->setValue(a.actual.value[base]);m_i->setValue(a.actual.value[base+1]);m_d->setValue(a.actual.value[base+2]);refreshRateTest();});
    for(auto *value:{m_p,m_i,m_d})connect(value,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this]{if(m_dashboard)refreshRateTest();});
    auto *store=new QWidget;auto *storeLayout=new QVBoxLayout(store);storeLayout->setContentsMargins(7,6,7,6);
    m_pidStoreStatus=new QLabel(QStringLiteral("尚未读取 Flash 状态。在线装订写入 RAM。"));m_pidStoreStatus->setObjectName("pidStoreStatus");m_pidStoreStatus->setWordWrap(true);storeLayout->addWidget(m_pidStoreStatus);
    m_pidStoreValues=new QLabel;m_pidStoreValues->setObjectName("pidStoreValues");m_pidStoreValues->setWordWrap(true);storeLayout->addWidget(m_pidStoreValues);
    auto *storeButtons=new QHBoxLayout;storeLayout->addLayout(storeButtons);m_pidStoreQuery=button(QStringLiteral("读取Flash状态"),storeButtons);m_pidStoreQuery->setObjectName("queryPidStorage");
    m_pidStoreSave=button(QStringLiteral("保存本轴 PID 到 Flash"),storeButtons);m_pidStoreSave->setObjectName("savePidStorage");m_pidStoreSave->setEnabled(false);
    connect(m_pidStoreQuery,&QPushButton::clicked,this,[this]{requestPidStorage(QueryFlash,m_selectedAxis);});
    connect(m_pidStoreSave,&QPushButton::clicked,this,[this]{requestPidStorage(SavePid,m_selectedAxis);});
    auto *storeNote=new QLabel(QStringLiteral("保存本轴速度环和位置环的实际 PID。保存前请核对主板回读，并让两轴退出闭环、停稳。"));
    storeNote->setObjectName("flashSaveScope");storeNote->setWordWrap(true);storeLayout->addWidget(storeNote);
    addDisclosure(layout,QStringLiteral("PID 与 Flash 保存"),store);
    addDisclosure(layout,QStringLiteral("速度斜坡与实际参数"),buildRateTuningPanel());
    addDisclosure(layout,QStringLiteral("轨迹参数与反馈开关"),extensions);
    layout->addStretch();return w;
}
QWidget *MainWindow::buildExtensionTab() {
    auto *w=new QWidget;w->setObjectName("extensionDebugPage");auto *layout=new QVBoxLayout(w);
    m_extensionAxis=new QLabel;layout->addWidget(m_extensionAxis);
    m_extensions=new QCheckBox(QStringLiteral("允许精细参数调整"));m_extensions->setObjectName("enableProtocolExtensions");m_extensions->setChecked(false);
    m_extensions->setToolTip(QStringLiteral("二进制协议的常规 PID 支持两位小数。精细调整允许发送更细的数值。"));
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
void MainWindow::refreshPorts(){const QString selected=m_port->currentData().toString();m_port->clear();for(const auto &p:QSerialPortInfo::availablePorts())m_port->addItem(p.portName()+" · "+p.description(),p.portName());
    const int i=m_port->findData(selected);if(i>=0)m_port->setCurrentIndex(i);}
void MainWindow::changeProfile(){
    if(m_serial.isOpen() || m_demo)return;
    const bool legacy=profile()==tt::Profile::H743;m_baud->setCurrentText(legacy?"921600":"230400");m_axis->setCurrentIndex(legacy?2:0);m_axis->setEnabled(!legacy);m_axisTabs->setEnabled(!legacy);
    auto *stop=findChild<QPushButton *>("stopCommand");stop->setText(legacy?QStringLiteral("CH2 停车"):QStringLiteral("全部停车"));
    stop->setToolTip(legacy?QStringLiteral("向旧协议的 CH2 发送停车指令。"):QStringLiteral("向 CH0 和 CH2 同时发送停车指令。"));
    m_stopCurrent->setVisible(!legacy);
    m_velAcc->setEnabled(!legacy);m_velAcc->setToolTip(legacy?QStringLiteral("旧ASCII固件VSEL不携带加速度，使用原固件固定斜坡。"):
        QStringLiteral("原协议速率指令参数2，随目标速度一起发送，不是独立装订。"));
    for(auto *b:m_legacyOnlyButtons){b->setEnabled(legacy);b->setToolTip(QStringLiteral("旧ASCII固件专用。二进制运动指令自行确定模式，反馈自动发送；实时调试用D2。"));}
    m_legacyModePanel->setVisible(legacy);
    m_legacyQueryPanel->setVisible(legacy);
    m_setMechanicalZero->setVisible(!legacy);
    m_mechanicalZeroStatus->setVisible(!legacy);
    const int rollHoldIndex=m_controlTabs->indexOf(m_rollHoldControlPage);
    if(legacy&&(m_controlTabs->currentIndex()==m_angleLimitTabIndex||
                m_controlTabs->currentIndex()==rollHoldIndex))m_controlTabs->setCurrentIndex(0);
    m_controlTabs->setTabEnabled(rollHoldIndex,!legacy);
    m_controlTabs->setTabEnabled(m_angleLimitTabIndex,!legacy);
    resetSession();updatePreview();
}
void MainWindow::resetSession(){finishCaptureExport(QStringLiteral("会话重置，取消采样导出。"));m_parser.reset(profile());m_samples.clear();m_haveFeedback=false;m_lastFeedback=-1;m_feedbackGeneration=0;m_localTargets.fill(NaN);m_clock.restart();m_lastFrameCount=0;m_lastRateTime=0;m_frameRate=0;m_txBytes=0;m_dirty=true;
    m_details->clear();m_pidStoreTimer.stop();if(m_pidStorePending&&m_pidStoreOperation!=QueryFlash)m_pidStoreUncertain=true;m_pidStorePending=false;for(auto &store:m_pidStores)store.received=-1;
    for(auto &store:m_rollHoldFlashStores)store.received=-1;
    m_mechanicalZeroTimer.stop();m_mechanicalZeroAxis=-1;
    m_angleLimitTimer.stop();m_angleLimitRequestAxis=-1;
    m_protectionTimer.stop();m_protectionRequestAxis=-1;
    m_directionTimer.stop();m_directionRequestAxis=-1;
    m_directionProbeText.fill(QString());m_directionProbeState.fill(0);
    for(auto &axis:m_axes){
        axis.debugSamples.clear();axis.lastDebug=-1;axis.debugLatest={};axis.requiredFeedbackGeneration=0;
        axis.lastMovingFeedback=-1;
        axis.rollExitRequested=axis.rollExitConfirmed=-1;
        axis.rollExitSent=false;
        axis.lastActual=-1;axis.actual={};axis.mechanicalZeroStatus.clear();
        axis.lastAngleLimit=-1;axis.angleLimit={};axis.angleLimitMessage.clear();
        axis.lastProtection=-1;axis.protection={};axis.protectionMessage.clear();
        axis.haveDirections=false;axis.parkPositionInputOnFeedback=false;axis.directions={};axis.directionMessage.clear();
    }
    m_lastDisplay=-1;m_displayClock={};m_displayGaps=0;m_numbersFromDisplay=false;for(auto &mean:m_displayNumbers)mean.clear();
    m_digitalIo={};m_lastDigitalIo=m_lastDigitalIoPoll=-1;m_autoDigitalIo->setChecked(false);
    refreshDigitalIo(0);
    m_rollHold={};m_lastRollHold=-1;m_lastRollHoldPoll=-1;m_rollHoldStartRequested=-1;
    m_autoLimitQueryMask=0;
    m_ch2RollHoldLockCheck=-1;m_ch2RollHoldLockHint.clear();
    m_lastRollHoldGainStatus=m_lastRollHoldExtendedStatus=m_lastRollHoldWideStatus=m_lastRollHoldTuningStatus=-1;
    m_lastRollHoldPreviewStatus=m_lastRollHoldEngageStatus=-1;
    m_nextRollHoldProbe=7;
    m_lastRollHoldTuningProbe=m_lastRollHoldPreviewProbe=m_lastRollHoldEngageProbe=-1;
    m_rollHoldRequestedAxis=-1;
    m_rollHoldDual=false;
    m_dualRollHold={};
    m_dualRollHold[2].attitude=tt::RollHoldPitch;
    m_rollHoldRateDps.fill(1.0);
    m_rollHoldKpPerSecond.fill(tt::RollHoldDefaultKpTenths/10.0);
    m_rollHoldTuning={};
    m_rollHoldInputsVersion=0;
    m_rollHoldInputsAxis=-2;
    {const QSignalBlocker block(m_rollHoldAxisChoice);m_rollHoldAxisChoice->setCurrentIndex(0);}
    updateRollHoldAxis(-1);
    refreshRollHold(0);
    m_dashboard->reset();refreshDebugView();refreshMechanicalZero();refreshAngleLimits();refreshProtection();loadDirectionInput();refreshDirections();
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
    if(axis!=m_selectedAxis)m_ch2RollHoldLockCheck=-1;
    saveAxisInputs();m_selectedAxis=axis;m_dashboard->setAxis(axis);auto &s=m_axes[axis];
    {const QSignalBlocker block(m_axisTabs);m_axisTabs->setCurrentIndex(axis==0?0:1);}
    m_stopCurrent->setText(QStringLiteral("CH%1 停车").arg(axis));
    m_pos->setValue(s.position);m_vel->setValue(s.velocity);m_vmax->setValue(s.vmax);m_velAcc->setValue(s.velocityAcc);
    m_acc->setValue(s.acc);m_dec->setValue(s.dec);m_jerk->setValue(s.jerk);m_extensions->setChecked(s.extensions);
    {const QSignalBlocker block(m_pidLoop);m_pidLoop->setCurrentIndex(s.pidLoop);}
    const auto &pid=s.pid[s.pidLoop];m_p->setValue(pid.p);m_i->setValue(pid.i);m_d->setValue(pid.d);
    m_rateShape->setCurrentIndex(s.rateShape);m_rateJerk->setValue(s.rateJerk);m_details->clear();refreshDebugView();refreshMechanicalZero();m_dirty=true;updateUi();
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
void MainWindow::disconnectSerial(){m_pidStoreTimer.stop();if(m_pidStorePending&&m_pidStoreOperation!=QueryFlash)m_pidStoreUncertain=true;m_pidStorePending=false;finishCaptureExport(QStringLiteral("连接关闭，取消采样导出。"));m_txTimer.stop();m_queue.clear();m_waiting=false;m_priorityAfterPending=false;m_pending={};m_writeOffset=0;m_demoTimer.stop();m_demo=false;m_serial.close();stopRecording();
    m_ch2RollHoldLockCheck=-1;m_ch2RollHoldLockHint.clear();
    m_sessionLocked=false;setContractControlsEnabled(true);m_baud->setEnabled(true);m_port->setEnabled(true);m_open->setText(QStringLiteral("连接串口"));
    m_mechanicalZeroTimer.stop();
    if(m_mechanicalZeroAxis>=0){
        m_axes[m_mechanicalZeroAxis].mechanicalZeroStatus=QStringLiteral("连接中断，装订未确认，请重新连接核对回读。");
        log(axisNames[m_mechanicalZeroAxis]+QStringLiteral(" · ")+m_axes[m_mechanicalZeroAxis].mechanicalZeroStatus);
        rebaseAxisDisplay(m_mechanicalZeroAxis,0.);
        m_mechanicalZeroAxis=-1;
    }
    m_angleLimitTimer.stop();
    if(m_angleLimitRequestAxis>=0){
        log(axisNames[m_angleLimitRequestAxis]+QStringLiteral(" · 连接中断，限位操作未确认。"));
        m_angleLimitRequestAxis=-1;
    }
    m_protectionTimer.stop();
    if(m_protectionRequestAxis>=0){
        log(axisNames[m_protectionRequestAxis]+QStringLiteral(" · 连接中断，防护阈值操作未确认。"));
        m_axes[m_protectionRequestAxis].protectionMessage=QStringLiteral("连接中断，防护阈值操作未确认。");
        m_protectionRequestAxis=-1;
    }
    m_directionTimer.stop();
    if(m_directionRequestAxis>=0){
        m_axes[m_directionRequestAxis].directionMessage=QStringLiteral("连接中断，方向装订结果待核对。");
        m_directionRequestAxis=-1;
    }
    m_autoDigitalIo->setChecked(false);refreshDigitalIo(m_clock.nsecsElapsed()/1e9);
    refreshMechanicalZero();refreshAngleLimits();refreshProtection();refreshDirections();m_haveFeedback=false;m_dirty=true;log(QStringLiteral("已关闭本机串口连接。转台运动与使能状态以主板为准。"));}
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
    const bool outerBatch=!m_batchReceiving;
    if(outerBatch)m_batchReceiving=true;
    for(const auto &p:packets){
        if(p.kind==tt::Packet::Feedback)ingest(p.telemetry);
        else if(p.kind==tt::Packet::Debug)ingestDebug(p.debug);
        else if(p.kind==tt::Packet::Display)ingestDisplay(p.display);
        else if(p.kind==tt::Packet::Actual)ingestParameters(p.actual);
        else if(p.kind==tt::Packet::Storage)ingestPidStorage(p.storage);
        else if(p.kind==tt::Packet::MechanicalZero)ingestMechanicalZero(p.mechanicalZero);
        else if(p.kind==tt::Packet::AngleLimit)ingestAngleLimit(p.angleLimit);
        else if(p.kind==tt::Packet::Protection)ingestProtection(p.protection);
        else if(p.kind==tt::Packet::AxisDirection)ingestDirection(p.direction);
        else if(p.kind==tt::Packet::DirProbe)ingestDirectionProbe(p.dirProbe);
        else if(p.kind==tt::Packet::Overshoot)m_dashboard->ingestOvershoot(p.overshoot,now*.001);
        else if(p.kind==tt::Packet::RollHold)ingestRollHold(p.rollHold);
        else if(p.kind==tt::Packet::InsAttitude)m_dashboard->ingestInsAttitude(p.insAttitude,now*.001);
        else if(p.kind==tt::Packet::PlatformTelemetry)ingestPlatformTelemetry(p.platformTelemetry);
        else if(p.kind==tt::Packet::DigitalStatus)ingestDigitalIoStatus(p.digitalStatus);
        else if(p.kind==tt::Packet::StabPid){
            if(p.stabPid.axis==0||p.stabPid.axis==2){
                auto &d=m_dualRollHold[p.stabPid.axis];
                d.stabPid=p.stabPid;d.stabPidReceived=now*.001;
                if(!d.stabPidDraftInit){
                    d.stabPidDraft={{p.stabPid.kp,p.stabPid.ki,p.stabPid.kd}};
                    d.cageLimitDraft=p.stabPid.cageLimitDeg;
                    d.cageRecoverDraft=p.stabPid.cageRecoverSeconds;
                    d.stabPidDraftInit=true;
                    if(rollHoldAxis()==p.stabPid.axis)m_stabPidInputsAxis=-1;
                }
                if(m_batchReceiving)m_rollHoldDirty=true;
                else refreshRollHold(m_clock.nsecsElapsed()/1e9);
            }
        }
        else if(p.kind==tt::Packet::GyroFilter){
            if(p.gyroFilter.axis==0||p.gyroFilter.axis==2){
                auto &d=m_dualRollHold[p.gyroFilter.axis];
                d.gyroFilter=p.gyroFilter;d.gyroFilterReceived=now*.001;
                if(!d.gyroFilterDraftInit){
                    d.lpfDraftEnabled=p.gyroFilter.lpfEnabled;
                    if(p.gyroFilter.lpfFreqHz>=1&&p.gyroFilter.lpfFreqHz<=450)d.lpfDraftHz=int(p.gyroFilter.lpfFreqHz);
                    d.notchDraftEnabled=p.gyroFilter.notchEnabled;
                    if(p.gyroFilter.notchFreqHz>=1&&p.gyroFilter.notchFreqHz<=450)d.notchDraftHz=int(p.gyroFilter.notchFreqHz);
                    d.gyroFilterDraftInit=true;
                    if(rollHoldAxis()==p.gyroFilter.axis)m_gyroFilterInputsAxis=-1;
                }
                if(m_batchReceiving)m_rollHoldDirty=true;
                else refreshRollHold(m_clock.nsecsElapsed()/1e9);
            }
        }
        else if(p.kind==tt::Packet::Capture)ingestCapture(p.capture);
        else if(p.kind==tt::Packet::Parameters)log(QStringLiteral("RX 参数回读 0x%1（字段映射待确认） %2").arg(p.parameterId,2,16,QChar('0')).arg(QString::fromLatin1(p.raw.toHex(' '))));
        else handleText(p.text);
        if(m_hexLog->isChecked() && (now-lastHexMs>=50 || now<lastHexMs)){log("RX HEX "+QString::fromLatin1(p.raw.toHex(' ').toUpper()));lastHexMs=now;}
    }
    if(outerBatch){
        m_batchReceiving=false;
        if(m_debugViewDirty){m_debugViewDirty=false;refreshDebugView();}
        if(m_rollHoldDirty){m_rollHoldDirty=false;refreshRollHold(m_clock.nsecsElapsed()/1e9);}
    }
}
void MainWindow::ingest(const tt::Telemetry &t){
    const double now=m_clock.nsecsElapsed()/1e9;m_dashboard->ingestTelemetry(t,now);m_latest=t;m_lastFeedback=now;m_haveFeedback=true;++m_feedbackGeneration;m_dirty=true;
    for(int axis:{0,2}){
        auto &state=m_axes[axis];
        if(t.hasStatus&&(t.status[axis]&0x10))state.lastMovingFeedback=now;
        if(t.hasStatus){
            const bool stabilizing=(t.status[axis]&0x0f)==RollHoldMotionMode;
            if(stabilizing)state.rollExitConfirmed=-1;
            if(state.rollExitRequested>=0&&state.rollExitSent&&
               m_feedbackGeneration>=state.requiredFeedbackGeneration&&!stabilizing&&!(t.status[axis]&0x20)){
                state.rollExitRequested=-1;
                state.rollExitSent=false;
                state.rollExitConfirmed=now;
                log(QStringLiteral("CH%1 主板已确认退出稳定并撤使能。").arg(axis));
            }
        }
        if(!state.parkPositionInputOnFeedback||!std::isfinite(t.position[axis]))continue;
        state.parkPositionInputOnFeedback=false;state.position=t.position[axis];
        if(axis==m_selectedAxis)m_pos->setValue(state.position);
        if(m_rawOpcode[axis]->currentData().toInt()==0x61)m_rawP1[axis]->setValue(state.position);
    }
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
void MainWindow::ingestRollHold(const tt::RollHoldStatus &status){
    if(status.axis!=0&&status.axis!=2)return;
    const auto &previousStatus=m_rollHoldDual?m_dualRollHold[status.axis].status:m_rollHold;
    const double previousReceived=m_rollHoldDual?m_dualRollHold[status.axis].received:m_lastRollHold;
    if(previousReceived>=0&&quint32(status.tick-previousStatus.tick)>0x80000000u)
        invalidateBoardTuning();
    const double now=m_clock.nsecsElapsed()/1e9;
    if(status.gainSupported){m_lastRollHoldGainStatus=now;m_nextRollHoldProbe=7;}
    if(status.extendedRange)m_lastRollHoldExtendedStatus=now;
    if(status.protocolVersion>=4)m_lastRollHoldWideStatus=now;
    if(status.protocolVersion>=5&&(status.flags&tt::RollHoldRateConfig)){
        const bool withPreview=status.protocolVersion>=6;
        const bool withEngage=status.protocolVersion>=7;
        m_lastRollHoldTuningStatus=now;
        if(withPreview)m_lastRollHoldPreviewStatus=now;
        if(withEngage)m_lastRollHoldEngageStatus=now;
        auto &tuning=m_rollHoldTuning[status.axis];
        const auto &axis=m_axes[status.axis];
        if(axis.lastActual>=0&&quint32(status.tick-axis.actual.tick)<0x80000000u){
            tuning.confirmedRevision=axis.actual.revision;
            tuning.revisionKnown=true;
        }
        auto confirmed=status.tuning;
        if(!withPreview)confirmed.previewMs=tuning.confirmed.previewMs;
        if(!withEngage)confirmed.engageSpeedTenths=tuning.confirmed.engageSpeedTenths;
        const bool rejected=status.flags&tt::RollHoldTuningRejected;
        const quint32 age=status.tick-tuning.previousTick;
        const int submittedVersion=tuning.submittedEngage?7:(tuning.submittedPreview?6:5);
        if(tuning.requested>=0&&(!tuning.submittedPreview||withPreview)&&(!tuning.submittedEngage||withEngage)&&
           age>0&&age<0x80000000u){
            if(rejected&&!tuning.previousRejected){
                tuning.requested=-1;
                tuning.result=QStringLiteral("主板拒绝本轴参数。请核对速度和制动范围。");
                log(QStringLiteral("CH%1 %2").arg(status.axis).arg(tuning.result));
            }else if(!rejected&&rollHoldTuningForVersion(status.tuning,submittedVersion)==tuning.submitted){
                tuning.requested=-1;
                tuning.result=QStringLiteral("主板已确认应用到本轴 RAM。");
                log(QStringLiteral("CH%1 %2").arg(status.axis).arg(tuning.result));
            }else if(!rejected)tuning.previousRejected=false;
        }
        if(!tuning.initialized){
            tuning.draft=confirmed;
            tuning.initialized=true;
        }else if(tuning.requested<0&&tuning.confirmed!=confirmed){
            const bool shown=m_rollHoldInputsVersion>=5&&m_rollHoldInputsAxis==status.axis;
            for(std::size_t field=0;field<rollHoldInputs.size();++field){
                const auto &spec=rollHoldInputs[field];
                const auto member=spec.member;
                auto *input=m_rollHoldInputs[field];
                auto *editor=shown?input->findChild<QLineEdit *>():nullptr;
                if(tuning.draft.*member!=tuning.confirmed.*member||
                   (editor&&editor->hasFocus()&&editor->isModified()))continue;
                tuning.draft.*member=confirmed.*member;
                if(shown){
                    const QSignalBlocker blocker(input);
                    input->setValue(double(confirmed.*member)/spec.scale);
                }
            }
        }
        tuning.confirmed=confirmed;
    }
    if(status.flags&tt::RollHoldDualAxis){
        auto &axis=m_dualRollHold[status.axis];
        const auto &previous=axis.status;
        const bool updateControls=status.axis==m_selectedAxis&&
            (!m_rollHoldDual||previous.state!=status.state||previous.direction!=status.direction||previous.attitude!=status.attitude);
        if(!m_rollHoldDual)m_rollHoldPanelAxis=-1;
        m_rollHoldDual=true;
        const bool wasCaged=previous.state==1&&previous.reason==10;
        const bool nowCaged=status.state==1&&status.reason==10;
        if(!wasCaged&&nowCaged){
            const int deg=(axis.stabPidReceived>=0&&axis.stabPid.cageLimitDeg>=5)?axis.stabPid.cageLimitDeg:25;
            const int recS=(axis.stabPidReceived>=0&&axis.stabPid.cageRecoverSeconds>=1)?axis.stabPid.cageRecoverSeconds:60;
            log(QStringLiteral("⚠ CH%1 已触发 ±%2° 稳台软限位保护，正在编码器归零保持中（回零且惯导在 ±%2° 内持续 %3 s 后自动恢复稳定）。")
                .arg(status.axis).arg(deg).arg(recS));
        }else if(wasCaged&&status.state==1&&status.reason==0){
            log(QStringLiteral("CH%1 软限位保护已满足恢复条件，已自动切回惯导稳台。").arg(status.axis));
        }
        axis.status=status;
        axis.received=now;
        if(axis.direction==0&&(status.direction==1||status.direction==2))
            axis.direction=status.direction;
        if(status.state!=0||status.reason!=0)axis.startRequested=-1;
        if(updateControls){
            updateRollHoldAxis(status.axis);
            if(status.state==1&&m_axes[status.axis].rollExitConfirmed<0)m_dashboard->setTask(DebugDashboard::InsAttitudeTask);
        }
        if(m_batchReceiving)m_rollHoldDirty=true;
        else refreshRollHold(now);
        return;
    }
    if(m_rollHoldDual)return;
    if(status.state!=0||status.reason!=0||((m_rollHold.flags^status.flags)&tt::RollHoldSelectableAxis)||
       (!(status.flags&tt::RollHoldSelectableAxis)&&m_rollHold.axis!=status.axis)){
        m_rollHoldStartRequested=-1;
        m_rollHoldRequestedAxis=-1;
    }
    if((status.flags&tt::RollHoldSelectableAxis)&&status.state==1){
        const QSignalBlocker block(m_rollHoldAxisChoice);
        m_rollHoldAxisChoice->setCurrentIndex(m_rollHoldAxisChoice->findData(status.axis));
    }
    if(status.state==1&&m_rollHold.state!=1&&status.axis==m_selectedAxis)
        m_dashboard->setTask(DebugDashboard::InsAttitudeTask);
    m_rollHold=status;
    m_lastRollHold=now;
    if(m_batchReceiving)m_rollHoldDirty=true;
    else refreshRollHold(now);
}
void MainWindow::invalidateBoardTuning(){
    for(auto &axis:m_axes)axis.lastActual=-1;
    for(auto &store:m_pidStores)store.received=-1;
    for(auto &store:m_rollHoldFlashStores)store.received=-1;
    for(auto &axis:m_dualRollHold)axis.received=axis.startRequested=-1;
    m_rollHoldDual=false;
    m_lastRollHold=m_rollHoldStartRequested=m_ch2RollHoldLockCheck=-1;
    m_rollHoldRequestedAxis=-1;
    m_rollHoldTuning={};
    m_rollHoldInputsAxis=-2;
    m_lastRollHoldGainStatus=m_lastRollHoldExtendedStatus=m_lastRollHoldWideStatus=m_lastRollHoldTuningStatus=-1;
    m_lastRollHoldPreviewStatus=m_lastRollHoldEngageStatus=-1;
    m_lastRollHoldEngageProbe=m_lastRollHoldPreviewProbe=m_lastRollHoldTuningProbe=-1;
    m_nextRollHoldProbe=7;
}
void MainWindow::syncDynamicAxisLabels(){
    const auto tagFor=[this](int axis){
        const auto &m=m_dualRollHold[axis];
        const int att=m.status.state==1?m.status.attitude:m.attitude;
        return att==tt::RollHoldPitch?QStringLiteral("俯仰"):QStringLiteral("横滚");
    };
    const QString ch0Tag=tagFor(0),ch2Tag=tagFor(2);
    if(m_axisTabs&&m_axisTabs->count()>=2){
        const QString t0=ch0Tag+QStringLiteral(" CH0"),t2=ch2Tag+QStringLiteral(" CH2");
        if(m_axisTabs->tabText(0)!=t0)m_axisTabs->setTabText(0,t0);
        if(m_axisTabs->tabText(1)!=t2)m_axisTabs->setTabText(1,t2);
    }
    if(m_limitAxis&&m_limitAxis->count()>=2){
        const QString l0=QStringLiteral("01 · ")+ch0Tag+QStringLiteral(" CH0");
        const QString l2=QStringLiteral("03 · ")+ch2Tag+QStringLiteral(" CH2");
        if(m_limitAxis->itemText(0)!=l0)m_limitAxis->setItemText(0,l0);
        if(m_limitAxis->itemText(1)!=l2)m_limitAxis->setItemText(1,l2);
    }
    if(m_dashboard)
        m_dashboard->setAxisLabels(ch0Tag+QStringLiteral("轴 CH0"),ch2Tag+QStringLiteral("轴 CH2"));
}
void MainWindow::updateRollHoldAxis(int axis){
    m_rollHoldPanelAxis=axis;
    const QSignalBlocker directionBlock(m_rollHoldDirection);
    int direction=0,attitude=tt::RollHoldRoll;
    if(m_rollHoldDual){
        const auto &data=m_dualRollHold[axis];
        const bool active=data.status.state==1&&m_axes[axis].rollExitConfirmed<0;
        direction=active?data.status.direction:data.direction;
        attitude=active?data.status.attitude:data.attitude;
    }
    m_rollHoldDirection->setCurrentIndex(m_rollHoldDirection->findData(direction));
    const QString prefix=axis<0?QString():QStringLiteral("CH%1 ").arg(axis);
    const QString component=rollHoldAttitudes.value(attitude);
    m_rollHoldDirection->setItemText(1,prefix+QStringLiteral("正向使%1角增大").arg(component));
    m_rollHoldDirection->setItemText(2,prefix+QStringLiteral("正向使%1角减小").arg(component));
    m_rollHoldPanel->setTitle((m_rollHoldDual?QStringLiteral("稳定平台（惯导）"):QStringLiteral("横滚稳定（惯导）"))+
        (axis<0?QString():QStringLiteral(" · 执行轴 CH%1").arg(axis)));
    m_startRollHold->setToolTip(m_rollHoldDual?
        QStringLiteral("用上方轴页签切换执行轴。手动摆位前先撤使能；确认该轴可转动且停稳后，投入闭环使所选姿态角回到 0°。"):
        (axis==0?QStringLiteral("手动摆位前先撤使能。CH0 停稳且 CH2 撤使能后，直接投入稳定闭环，目标为惯导横滚 0°。"):
        QStringLiteral("确认执行轴可自由转动并停稳后投入稳定闭环，目标为惯导横滚 0°。")));
}
int MainWindow::rollHoldAxis() const{
    if(m_rollHoldDual)return m_selectedAxis;
    if(m_lastRollHold<0)return -1;
    if(!(m_rollHold.flags&tt::RollHoldSelectableAxis)||m_rollHold.state==1)return m_rollHold.axis;
    if(m_rollHoldRequestedAxis>=0)return m_rollHoldRequestedAxis;
    if(m_haveFeedback&&m_latest.hasStatus){
        for(int axis:{0,2})if((m_latest.status[axis]&0x0f)==RollHoldMotionMode)return axis;
    }
    return m_rollHoldAxisChoice->currentData().toInt();
}
bool MainWindow::rollHoldOwnsAxis(int axis) const{
    if(axis!=0&&axis!=2)return false;
    if(m_axes[axis].rollExitRequested>=0)return true;
    if(axis==2&&m_ch2RollHoldLockCheck>=0)return true;
    if(m_haveFeedback&&m_latest.hasStatus&&(m_latest.status[axis]&0x0f)==RollHoldMotionMode)return true;
    if(m_axes[axis].rollExitConfirmed>=0)return false;
    if(m_rollHoldDual){
        const auto &data=m_dualRollHold[axis];
        return data.startRequested>=0||(data.received>=0&&data.status.state==1);
    }
    return axis==m_rollHoldRequestedAxis||(m_lastRollHold>=0&&axis==m_rollHold.axis&&m_rollHold.state==1);
}
QString MainWindow::rollHoldStartBlockReason(double now) const{
    if(profile()!=tt::Profile::Document)return QStringLiteral("请使用文档协议连接主板。");
    if(!m_serial.isOpen()&&!m_demo)return QStringLiteral("请连接串口。");
    const int axis=rollHoldAxis();
    if(axis>=0&&m_axes[axis].rollExitRequested>=0)
        return QStringLiteral("等待主板确认本轴退出稳定。");
    if(axis>=0&&m_rollHoldTuning[axis].requested>=0)
        return QStringLiteral("等待主板确认本轴稳台参数。");
    const auto &status=m_rollHoldDual?m_dualRollHold[axis].status:m_rollHold;
    const double received=m_rollHoldDual?m_dualRollHold[axis].received:m_lastRollHold;
    const double requested=m_rollHoldDual?m_dualRollHold[axis].startRequested:m_rollHoldStartRequested;
    if(requested>=0)return QStringLiteral("等待主板确认启动结果。");
    if(received<0||now-received>.6)return QStringLiteral("等待主板稳定状态。");
    if(!m_rollHoldDual&&!(status.flags&tt::RollHoldSelectableAxis)&&m_selectedAxis!=axis)
        return QStringLiteral("请切换到执行轴 CH%1。").arg(axis);
    if(status.state==1&&m_axes[axis].rollExitConfirmed<0)return QStringLiteral("正在稳定%1。").arg(rollHoldAttitudes.value(status.attitude));
    if(!(status.flags&tt::RollHoldHasSample))return QStringLiteral("等待有效惯导反馈。");
    if(status.navStatus<0x02||status.navStatus>0x04)
        return QStringLiteral("惯导需处于精对准、自主或组合状态。");
    if(!(status.flags&tt::RollHoldReady))return QStringLiteral("等待有效惯导反馈。");
    QString why;
    if(!binaryReady(true,&why)||!motionReady(axis,&why,false))return why;
    if((m_latest.status[axis]&0x0f)==RollHoldMotionMode)return QStringLiteral("等待 CH%1 退出稳定的反馈。").arg(axis);
    const double engageLimitDps=(status.protocolVersion>=7&&(status.flags&tt::RollHoldRateConfig))?
        status.tuning.engageSpeedTenths/10.0:0.0;
    if(engageLimitDps<=0.0){
        const double lastMoving=m_axes[axis].lastMovingFeedback;
        if((m_latest.status[axis]&0x10)||(lastMoving>=0&&now-lastMoving<RollHoldStoppedConfirmSeconds))
            return QStringLiteral("等待 CH%1 停稳，可用上方「CH%1 停车」。").arg(axis);
    }else if(m_latest.hasVelocity[axis]&&std::isfinite(m_latest.velocity[axis])&&
             std::abs(m_latest.velocity[axis])>engageLimitDps){
        return QStringLiteral("CH%1 当前转速超出切入上限（±%2°/s），请减速或调大切入阈值。")
            .arg(axis).arg(display(engageLimitDps,1));
    }
    if(!m_rollHoldDual&&axis==0&&((m_latest.status[2]&0x30)||m_feedbackGeneration<m_axes[2].requiredFeedbackGeneration))
        return QStringLiteral("CH2 须退出闭环并停稳。");
    if(m_rollHoldDual){
        const int otherAxis=axis==0?2:0;
        const auto &other=m_dualRollHold[otherAxis];
        const int attitude=m_dualRollHold[axis].attitude;
        if((other.status.state==1&&m_axes[otherAxis].rollExitConfirmed<0&&other.status.attitude==attitude)||
           (other.startRequested>=0&&other.attitude==attitude))
            return QStringLiteral("CH%1 已占用惯导%2，请先退出该轴的稳定闭环。")
                .arg(otherAxis).arg(rollHoldAttitudes.value(attitude));
    }
    if(m_rollHoldDirection->currentData().toInt()==0)
        return QStringLiteral("请选择已核对的安装方向。");
    if(status.protocolVersion>=7&&std::isfinite(m_latest.position[axis])){
        double encoder=std::fmod(m_latest.position[axis],360.0);
        if(encoder<0)encoder+=360.0;
        if(encoder>=180.0)encoder-=360.0;
        const double cageLimit=(m_dualRollHold[axis].stabPidReceived>=0&&m_dualRollHold[axis].stabPid.cageLimitDeg>=5)?
            double(m_dualRollHold[axis].stabPid.cageLimitDeg):25.0;
        if(std::abs(encoder)>=cageLimit)
            return QStringLiteral("CH%1 编码器角 %2° 超出 ±%3° 软限位工作区：请先把框架摆到水平中位并修机械零位。")
                .arg(axis).arg(display(encoder,2)).arg(cageLimit,0,'f',0);
    }
    if(m_exporting||m_pidStorePending||m_pidStoreUncertain||m_mechanicalZeroAxis==axis||
       (m_angleLimitRequestAxis==axis&&m_angleLimitWriting)||
       (m_protectionRequestAxis==axis&&m_protectionWriting)||
       (m_directionRequestAxis==axis&&m_directionKind!=tt::DirectionKind::Query))
        return QStringLiteral("请先完成采样导出或装订回读。");
    const bool pollingRollHold=rollHoldActionAxis(m_pending.bytes,QueryRollHold)>=0;
    if(!m_queue.isEmpty()||((m_waiting||m_serial.bytesToWrite()>0)&&!pollingRollHold))
        return QStringLiteral("等待串口发送完成。");
    return {};
}
QString MainWindow::rollHoldTuningBlockReason(int axis,double now) const{
    if(axis!=0&&axis!=2)return QStringLiteral("请先选择执行轴。");
    const auto &status=m_rollHoldDual?m_dualRollHold[axis].status:m_rollHold;
    const double received=m_rollHoldDual?m_dualRollHold[axis].received:m_lastRollHold;
    if(received<0||now-received>RollHoldStatusMaxAge)
        return QStringLiteral("等待本轴主板回读。");
    if(status.protocolVersion<5||!(status.flags&tt::RollHoldRateConfig))
        return QStringLiteral("主板版本不支持稳台参数在线应用。");
    const auto &tuning=m_rollHoldTuning[axis];
    if(tuning.requested>=0)return QStringLiteral("等待主板确认应用。");
    QString why;
    if(!motionReady(axis,&why,false))return why;
    const bool blockedByMotion=status.protocolVersion>=7?
        (status.state!=1&&(m_latest.status[axis]&0x20)&&(m_latest.status[axis]&0x10)):
        (status.state!=1&&(m_latest.status[axis]&0x10));
    if(blockedByMotion||
       (m_rollHoldDual?m_dualRollHold[axis].startRequested:m_rollHoldStartRequested)>=0)
        return QStringLiteral("等待本轴稳台启动确认或停稳后再应用。");
    if(m_exporting||m_pidStorePending||m_pidStoreUncertain||m_mechanicalZeroAxis==axis||
       (m_angleLimitRequestAxis==axis&&m_angleLimitWriting)||
       (m_protectionRequestAxis==axis&&m_protectionWriting)||
       (m_directionRequestAxis==axis&&m_directionKind!=tt::DirectionKind::Query))
        return QStringLiteral("请先完成采样导出或装订回读。");
    return {};
}
void MainWindow::refreshRollHold(double now){
    const bool show=profile()==tt::Profile::Document;
    m_rollHoldPanel->setVisible(show);
    if(m_ch2RollHoldLockCheck>=0&&now-m_ch2RollHoldLockCheck>RollHoldLockCheckTimeout){
        m_ch2RollHoldLockCheck=-1;
        m_ch2RollHoldLockHint=QStringLiteral("CH2 锁紧信号回读超时，请重新点击投入。");
        log(m_ch2RollHoldLockHint);
    }
    if(m_rollHoldStartRequested>=0&&now-m_rollHoldStartRequested>1.0){
        m_rollHoldStartRequested=-1;
        m_rollHoldRequestedAxis=-1;
        log(QStringLiteral("横滚稳定启动结果未确认，请核对主板状态。"));
    }
    for(int axis:{0,2}){
        auto &data=m_dualRollHold[axis];
        if(data.startRequested>=0&&now-data.startRequested>1.0){
            data.startRequested=-1;
            log(QStringLiteral("CH%1 稳定启动结果未确认，请核对主板状态。").arg(axis));
        }
        auto &tuning=m_rollHoldTuning[axis];
        if(tuning.requested>=0&&now-tuning.requested>RollHoldTuningTimeout){
            tuning.requested=-1;
            tuning.result=QStringLiteral("主板未确认应用，请核对回读。");
            log(QStringLiteral("CH%1 %2").arg(axis).arg(tuning.result));
        }
    }
    if(!show)return;
    const bool connected=m_serial.isOpen()||m_demo;
    const int axis=rollHoldAxis();
    const auto &status=m_rollHoldDual?m_dualRollHold[axis].status:m_rollHold;
    const double received=m_rollHoldDual?m_dualRollHold[axis].received:m_lastRollHold;
    const bool fresh=received>=0&&now-received<=RollHoldStatusMaxAge;
    const bool active=fresh&&status.state==1&&m_axes[axis].rollExitConfirmed<0;
    const bool selectable=!m_rollHoldDual&&m_lastRollHold>=0&&(status.flags&tt::RollHoldSelectableAxis);
    const bool adjustableRate=status.flags&tt::RollHoldRateConfig;
    const bool canReadTuning=axis>=0&&status.protocolVersion>=5&&adjustableRate&&m_rollHoldTuning[axis].initialized;
    const int tuningVersion=canReadTuning?status.protocolVersion:0;
    const bool withPreview=tuningVersion>=6;
    const bool withEngage=tuningVersion>=7;
    if(axis!=m_rollHoldPanelAxis)updateRollHoldAxis(axis);
    const bool selected=axis>=0&&(selectable||m_selectedAxis==axis);
    const QString block=rollHoldStartBlockReason(now);
    m_rollHoldAxisChoice->setVisible(selectable);
    m_rollHoldAxisChoice->setEnabled(connected&&fresh&&!rollHoldOwnsAxis(0)&&!rollHoldOwnsAxis(2));
    m_rollHoldMapping->setVisible(m_rollHoldDual);
    if(m_rollHoldDual){
        for(int mappingAxis:{0,2}){
            auto *choice=m_rollHoldAttitudeChoices[mappingAxis];
            const auto &mapping=m_dualRollHold[mappingAxis];
            const int attitude=mapping.status.state==1?mapping.status.attitude:mapping.attitude;
            const QSignalBlocker blockChoice(choice);
            choice->setCurrentIndex(choice->findData(attitude));
            choice->setEnabled(connected&&mapping.received>=0&&now-mapping.received<=.6&&!rollHoldOwnsAxis(mappingAxis));
        }
        syncDynamicAxisLabels();
    }
    m_queryRollHold->setEnabled(connected);
    m_startRollHold->setEnabled(axis==2?connected&&fresh&&selected&&!rollHoldOwnsAxis(2):block.isEmpty());
    m_stopRollHold->setEnabled(connected&&(selected||axis<0));
    const bool canConfigure=connected&&fresh&&selected&&!rollHoldOwnsAxis(axis);
    m_rollHoldDirection->setEnabled(canConfigure);
    m_autoDetectRollDirection->setEnabled(canConfigure&&axis>=0&&m_directionProbeState[axis]!=1);
    const bool wideRange=status.protocolVersion>=4;
    const double rateMax=(wideRange?tt::RollHoldMaxRateTenths:
        status.extendedRange?tt::RollHoldV3MaxRateTenths:tt::RollHoldLegacyMaxRateTenths)/10.0;
    const double kpMax=(wideRange?tt::RollHoldMaxKpTenths:
        status.extendedRange?tt::RollHoldV3MaxKpTenths:tt::RollHoldLegacyMaxKpTenths)/10.0;
    if(axis!=m_rollHoldInputsAxis||tuningVersion!=m_rollHoldInputsVersion||
       m_rollHoldRate->maximum()!=rateMax||m_rollHoldKp->maximum()!=kpMax){
        m_rollHoldInputsAxis=axis;
        m_rollHoldInputsVersion=tuningVersion;
        for(std::size_t field=0;field<m_rollHoldInputs.size();++field){
            const auto &spec=rollHoldInputs[field];
            const bool preview=field==RollHoldPreviewField;
            const bool engage=field==RollHoldEngageSpeedField;
            const bool supported=canReadTuning&&(!preview||withPreview)&&(!engage||withEngage);
            auto *input=m_rollHoldInputs[field];
            const QSignalBlocker blocker(input);
            input->setSpecialValueText(preview&&withPreview?QStringLiteral("0 ms（关闭）"):
                (engage&&withEngage?QStringLiteral("0.0 °/s（严格静止）"):
                 (field>=2&&!supported?QStringLiteral("—"):QString())));
            if(preview)input->setToolTip(withPreview?
                QStringLiteral("预测近零减速的提前量，0 ms 关闭。以本轴主板回读为准。"):
                QStringLiteral("需要支持陀螺提前减速调参的主板固件。"));
            if(engage)input->setToolTip(withEngage?
                QStringLiteral("投入稳定时允许本轴相对基座的最大晃动转速（±值）；0.0 °/s 为严格静止模式。以本轴主板回读为准。"):
                QStringLiteral("需要支持海上动态切入转速配置的主板固件。"));
            if(field==0)input->setRange(0.1,rateMax);
            if(field==1)input->setRange(0.1,kpMax);
            const double legacyValue=axis<0?1.0:field==0?m_rollHoldRateDps[axis]:m_rollHoldKpPerSecond[axis];
            input->setValue(supported?double(m_rollHoldTuning[axis].draft.*spec.member)/spec.scale:
                (field<2?legacyValue:0.0));
        }
    }
    const bool canEditTuning=connected&&fresh&&selected&&canReadTuning&&m_rollHoldTuning[axis].requested<0;
    for(std::size_t field=0;field<m_rollHoldInputs.size();++field)
        m_rollHoldInputs[field]->setEnabled(canReadTuning?
            canEditTuning&&(field!=RollHoldPreviewField||withPreview)&&(field!=RollHoldEngageSpeedField||withEngage):
            canConfigure&&((field==0&&adjustableRate)||(field==1&&status.gainSupported)));
    const QString tuningBlock=rollHoldTuningBlockReason(axis,now);
    m_applyRollHoldTuning->setEnabled(connected&&selected&&tuningBlock.isEmpty());
    QString tuningDetails=tuningBlock;
    if(canReadTuning&&fresh){
        QStringList values;
        for(std::size_t field=0;field<RollHoldPreviewField;++field){
            const auto &spec=rollHoldInputs[field];
            values.append(QString::number(double(status.tuning.*spec.member)/spec.scale,'f',1));
        }
        const auto &tuning=m_rollHoldTuning[axis];
        if(tuningDetails.isEmpty()){
            if(!tuning.result.isEmpty())tuningDetails=tuning.result;
            else if(rollHoldTuningForVersion(tuning.draft,tuningVersion)!=status.tuning)
                tuningDetails=QStringLiteral("待应用 · 投入稳台使用已回读值。");
        }
        const QString preview=withPreview?QStringLiteral("%1 ms").arg(status.tuning.previewMs):
            QStringLiteral("主板版本不支持");
        const QString engage=withEngage?(status.tuning.engageSpeedTenths>0?
            QStringLiteral("±%1 °/s").arg(QString::number(status.tuning.engageSpeedTenths/10.0,'f',1)):
            QStringLiteral("0.0 °/s（严格静止）")):QStringLiteral("主板版本不支持");
        tuningDetails=QStringLiteral("主板回读（按上方顺序）\n%1\n陀螺提前减速 · %2\n允许切入转速 · %3\n%4")
            .arg(values.join(QStringLiteral(" / ")),preview,engage,tuningDetails);
    }
    m_rollHoldTuningStatus->setText(tuningDetails);
    m_rollHoldTuningStatus->setToolTip(tuningDetails);
    if(m_telemetry1kSwitch){
        m_telemetry1kSwitch->setEnabled(connected&&profile()==tt::Profile::Document);
        if(!connected){
            const QSignalBlocker blk(m_telemetry1kSwitch);
            m_telemetry1kSwitch->setChecked(false);
        }
    }
    if(m_rollHoldInnerPidStatus&&axis>=0){
        const auto &d=m_dualRollHold[axis];
        if(m_applyStabVelPid)m_applyStabVelPid->setEnabled(connected&&fresh&&selected);
        if(m_applyRollHoldCageLimit)m_applyRollHoldCageLimit->setEnabled(connected&&fresh&&selected);
        if(m_rollHoldCageRecover)m_rollHoldCageRecover->setEnabled(connected&&fresh&&selected);
        if(m_rollHoldAutoStart)m_rollHoldAutoStart->setEnabled(connected&&fresh&&selected);
        for(auto *sp:m_stabVelPid)if(sp)sp->setEnabled(connected&&fresh&&selected);
        if(axis!=m_stabPidInputsAxis&&d.stabPidDraftInit){
            m_stabPidInputsAxis=axis;
            for(int k=0;k<3;++k){const QSignalBlocker blk(m_stabVelPid[k]);m_stabVelPid[k]->setValue(d.stabPidDraft[k]);}
            if(m_rollHoldCageRecover){const QSignalBlocker blk(m_rollHoldCageRecover);m_rollHoldCageRecover->setValue(d.cageRecoverDraft);}
        }
        const auto limitRangeText=[this](int ax){
            const auto &al=m_axes[ax].angleLimit;
            const bool hasLo=(m_axes[ax].lastAngleLimit>=0)&&(al.flags&1u);
            const bool hasHi=(m_axes[ax].lastAngleLimit>=0)&&(al.flags&2u);
            if(!hasLo&&!hasHi)return QStringLiteral("±25°(默认)");
            const double lo=hasLo?al.lower:-25.0;
            const double hi=hasHi?al.upper:25.0;
            return QStringLiteral("[%1° ~ +%2°]").arg(lo,0,'f',1).arg(hi,0,'f',1);
        };
        if(d.stabPidReceived>=0){
            if(m_rollHoldAutoStart){
                const QSignalBlocker blk(m_rollHoldAutoStart);
                m_rollHoldAutoStart->setChecked(d.stabPid.autoStartEnabled);
            }
            if(m_telemetry1kSwitch){
                const QSignalBlocker blk(m_telemetry1kSwitch);
                m_telemetry1kSwitch->setChecked(d.stabPid.telemetry1kEnabled);
            }
            const QString autoText=!d.stabPid.autoStartEnabled?QStringLiteral("关")
                :(d.stabPid.autoStartWaiting?QStringLiteral("开 · 待命中")
                :(d.stabPid.autoStartSuppressed?QStringLiteral("开 · 已人工暂停"):QStringLiteral("开")));
            const QString lockText=d.stabPid.axisLocked
                ?QStringLiteral(" · 锁紧(%1=0)").arg(axis==0?QStringLiteral("DIN1"):QStringLiteral("DIN5"))
                :QStringLiteral(" · 已解锁");
            m_rollHoldInnerPidStatus->setText(QStringLiteral("主板回读（CH%1 · %2）：P=%3  I=%4  D=%5\n限位 %6 · 恢复 %7 s · 自动稳台:%8%9")
                .arg(axis).arg(d.stabPid.custom?QStringLiteral("独立稳台PID"):QStringLiteral("当前沿用运动控制PID"))
                .arg(display(d.stabPid.kp,4),display(d.stabPid.ki,4),display(d.stabPid.kd,4))
                .arg(limitRangeText(axis)).arg(d.stabPid.cageRecoverSeconds).arg(autoText,lockText));
        }else{
            m_rollHoldInnerPidStatus->setText(QStringLiteral("等待主板回读 CH%1 稳台速度环 PID…").arg(axis));
        }
        const bool filterEnabled=connected&&selected;
        if(m_gyroLpfEnable)m_gyroLpfEnable->setEnabled(filterEnabled);
        if(m_gyroLpfHz)m_gyroLpfHz->setEnabled(filterEnabled);
        if(m_applyGyroLpf)m_applyGyroLpf->setEnabled(filterEnabled);
        if(m_gyroNotchEnable)m_gyroNotchEnable->setEnabled(filterEnabled);
        if(m_gyroNotchHz)m_gyroNotchHz->setEnabled(filterEnabled);
        if(m_applyGyroNotch)m_applyGyroNotch->setEnabled(filterEnabled);
        if(m_queryGyroFilter)m_queryGyroFilter->setEnabled(filterEnabled);
        if(axis!=m_gyroFilterInputsAxis&&d.gyroFilterDraftInit){
            m_gyroFilterInputsAxis=axis;
            if(m_gyroLpfEnable){const QSignalBlocker blk(m_gyroLpfEnable);m_gyroLpfEnable->setChecked(d.lpfDraftEnabled);}
            if(m_gyroLpfHz){const QSignalBlocker blk(m_gyroLpfHz);m_gyroLpfHz->setValue(d.lpfDraftHz);}
            if(m_gyroNotchEnable){const QSignalBlocker blk(m_gyroNotchEnable);m_gyroNotchEnable->setChecked(d.notchDraftEnabled);}
            if(m_gyroNotchHz){const QSignalBlocker blk(m_gyroNotchHz);m_gyroNotchHz->setValue(d.notchDraftHz);}
        }
        if(m_gyroFilterStatus){
            if(d.gyroFilterReceived>=0){
                const QString lpfTxt=d.gyroFilter.lpfEnabled
                    ?QStringLiteral("低通:%1Hz").arg(d.gyroFilter.lpfFreqHz):QStringLiteral("低通:关");
                const QString notchTxt=d.gyroFilter.notchEnabled
                    ?QStringLiteral("陷波:%1Hz").arg(d.gyroFilter.notchFreqHz):QStringLiteral("陷波:关");
                const QString errTxt=d.gyroFilter.result==0?QString()
                    :(d.gyroFilter.result==2?QStringLiteral("（频率超限1~450Hz）"):QStringLiteral("（轴号无效）"));
                m_gyroFilterStatus->setText(QStringLiteral("CH%1 回读：%2 · %3%4").arg(axis).arg(lpfTxt,notchTxt,errTxt));
            }else{
                m_gyroFilterStatus->setText(QStringLiteral("等待 CH%1 滤波器回读（默认关闭）").arg(axis));
            }
        }
    }
    refreshRollHoldFlash();
    if(m_rollHoldCageBanner){
        QStringList cageAlerts;
        if(connected){
            for(int ax:{0,2}){
                const auto &da=m_dualRollHold[ax];
                if(da.received>=0&&now-da.received<=RollHoldStatusMaxAge&&da.status.state==1&&da.status.reason==10){
                    const auto &al=m_axes[ax].angleLimit;
                    const bool hasLo=(m_axes[ax].lastAngleLimit>=0)&&(al.flags&1u);
                    const bool hasHi=(m_axes[ax].lastAngleLimit>=0)&&(al.flags&2u);
                    const QString rangeStr=(!hasLo&&!hasHi)?QStringLiteral("±25°")
                        :QStringLiteral("[%1° ~ +%2°]").arg(hasLo?al.lower:-25.0,0,'f',1).arg(hasHi?al.upper:25.0,0,'f',1);
                    const int recS=(da.stabPidReceived>=0&&da.stabPid.cageRecoverSeconds>=1)?da.stabPid.cageRecoverSeconds:60;
                    cageAlerts.append(QStringLiteral("⚠ %1 超出角度限位 %2，已进入编码器回零保持（回零且惯导姿态在限位内持续 %3 s 后自动恢复稳台）")
                        .arg(axisNames[ax],rangeStr).arg(recS));
                }
                if(da.stabPidReceived>=0&&da.stabPid.axisLocked){
                    cageAlerts.append(QStringLiteral("🔒 %1 机构已锁紧（%2=0），禁止进入稳台")
                        .arg(axisNames[ax]).arg(ax==0?QStringLiteral("DIN1"):QStringLiteral("DIN5")));
                }else if(da.stabPidReceived>=0&&da.stabPid.autoStartWaiting){
                    cageAlerts.append(QStringLiteral("⏳ %1 上电自动稳台待命中（等待惯导就绪/工作区内自动投入）").arg(axisNames[ax]));
                }
            }
        }
        m_rollHoldCageBanner->setText(cageAlerts.join("\n"));
        m_rollHoldCageBanner->setVisible(!cageAlerts.isEmpty());
    }
    QString hint=(!active||!selected)?block:QString{};
    if((axis==0||axis==2)&&!active&&m_dualRollHold[axis].stabPidReceived>=0&&m_dualRollHold[axis].stabPid.axisLocked){
        hint=QStringLiteral("CH%1 机构已锁紧（%2=0），请先解锁后再投入稳台。")
            .arg(axis).arg(axis==0?QStringLiteral("DIN1"):QStringLiteral("DIN5"));
    }
    if(axis==2&&!active){
        if(m_ch2RollHoldLockCheck>=0)hint=QStringLiteral("正在读取 CH2 外框锁紧信号（DIN5）…");
        else if(!m_ch2RollHoldLockHint.isEmpty())hint=m_ch2RollHoldLockHint;
    }
    const int exitAxis=axis<0?m_selectedAxis:axis;
    const auto &exit=m_axes[exitAxis];
    if(connected&&exit.rollExitRequested>=0){
        hint=now-exit.rollExitRequested>RollHoldExitConfirmTimeout?
            QStringLiteral("CH%1 退出未确认，请核对反馈或点击上方停车。").arg(exitAxis):
            QStringLiteral("正在等待主板确认 CH%1 退出稳定。").arg(exitAxis);
    }else if(connected&&exit.rollExitConfirmed>=0&&now-exit.rollExitConfirmed<3.0){
        hint=QStringLiteral("CH%1 已退出稳定并撤使能。").arg(exitAxis);
    }
    m_rollHoldHint->setText(hint);
    m_rollHoldHint->setToolTip(hint);
    const QString statusSource=QStringLiteral("惯导数据由主板 RS422-3 接收并回读。");
    if(!fresh){
        m_rollHoldStatus->clear();
        m_rollHoldStatus->setToolTip(statusSource);
        return;
    }
    const QString component=rollHoldAttitudes.value(status.attitude);
    QString state=active?QStringLiteral("稳定中"):(status.state==2?QStringLiteral("已故障退出"):QStringLiteral("未启动"));
    if(status.reason!=0)
        state+=QStringLiteral(" · ")+rollHoldReasons.value(status.reason,QStringLiteral("原因码 %1").arg(status.reason));
    if(active)
        state+=QStringLiteral(" · CH%1 正向使%2角%3").arg(status.axis).arg(component,
            status.direction==1?QStringLiteral("增大"):QStringLiteral("减小"));
    const QString angle=(status.flags&tt::RollHoldHasSample)?display(status.rollDeg,4)+QStringLiteral("°"):QStringLiteral("—");
    const QString nav=(status.flags&tt::RollHoldHasSample)?
        QStringLiteral("%1（0x%2）").arg(rollNavigationStates.value(status.navStatus,QStringLiteral("未知")),
            QString::number(status.navStatus,16).rightJustified(2,QChar('0')).toUpper()):QStringLiteral("—");
    QString details=QStringLiteral("%1\n主板回读 · 惯导%2 %3 · 目标 0°\n导航 %4\n速度指令 %5°/s")
        .arg(state,component,angle,nav,display(status.commandDps,3));
    if(active||!adjustableRate)
        details+=QStringLiteral(" · 稳定限速 ±%1°/s").arg(display(status.rateLimitDps,1));
    if(active&&status.gainSupported)
        details+=QStringLiteral("\n外环比例 %1 s⁻¹").arg(display(status.kpPerSecond,1));
    if(m_rollHoldDual){
        const int otherAxis=axis==0?2:0;
        const auto &other=m_dualRollHold[otherAxis];
        QString otherState;
        if(m_axes[otherAxis].rollExitConfirmed>=0)otherState=QStringLiteral("稳定未投入");
        else if(other.startRequested>=0)otherState=QStringLiteral("等待稳定启动确认");
        else if(other.received<0||now-other.received>.6)otherState=QStringLiteral("稳定状态待回读");
        else if(other.status.state==1)otherState=QStringLiteral("正在稳定%1").arg(rollHoldAttitudes.value(other.status.attitude));
        else if(other.status.state==2)otherState=QStringLiteral("稳定故障退出");
        else otherState=QStringLiteral("稳定未投入");
        details+=QStringLiteral("\nCH%1 %2").arg(otherAxis).arg(otherState);
    }
    m_rollHoldStatus->setText(details);
    m_rollHoldStatus->setToolTip(statusSource+QLatin1Char('\n')+details);
}
void MainWindow::sendRollHoldStatusQuery(double now,const QString &description){
    m_lastRollHoldPoll=now;
    const auto fresh=[now](double received){return received>=0&&now-received<=RollHoldStatusMaxAge;};
    const bool keepEngage=m_lastRollHoldEngageStatus>=0&&now-m_lastRollHoldEngageStatus<=3.0;
    const int confirmed=keepEngage?7:fresh(m_lastRollHoldPreviewStatus)?6:
        fresh(m_lastRollHoldTuningStatus)?5:fresh(m_lastRollHoldWideStatus)?4:
        fresh(m_lastRollHoldExtendedStatus)?3:fresh(m_lastRollHoldGainStatus)?2:0;
    const auto probeDue=[now](double last){return last<0||now-last>=RollHoldTuningProbeInterval;};
    int version=confirmed?confirmed:m_nextRollHoldProbe;
    if(confirmed<5&&probeDue(m_lastRollHoldTuningProbe))version=5;
    if(confirmed<6&&probeDue(m_lastRollHoldPreviewProbe))version=6;
    if(confirmed<7&&probeDue(m_lastRollHoldEngageProbe))version=7;
    if(!confirmed||version!=confirmed)m_nextRollHoldProbe=version==1?7:version-1;
    if(version==7){m_lastRollHoldEngageProbe=now;send(tt::buildRollHoldTuningQuery(true,true),description);}
    else if(version==6){m_lastRollHoldPreviewProbe=now;send(tt::buildRollHoldTuningQuery(true),description);}
    else if(version==5){m_lastRollHoldTuningProbe=now;send(tt::buildRollHoldTuningQuery(),description);}
    else if(version==4)send(tt::buildRollHoldWideQuery(),description);
    else if(version>=2)send(tt::buildRollHoldGainQuery(version==3),description);
    else send(tt::buildRollHold(QueryRollHold),description);
}
void MainWindow::sendRollHoldStart(int axis,double now){
    const QString block=rollHoldStartBlockReason(now);
    if(!block.isEmpty()){log(block);return;}
    const int attitude=m_rollHoldDual?m_dualRollHold[axis].attitude:tt::RollHoldRoll;
    const auto &status=m_rollHoldDual?m_dualRollHold[axis].status:m_rollHold;
    const int direction=m_rollHoldDirection->currentData().toInt();
    QByteArray frame;
    if(status.protocolVersion>=5&&(status.flags&tt::RollHoldRateConfig)){
        frame=tt::buildRollHoldTuningStart(direction,axis,attitude,status.tuning,
            status.protocolVersion>=6,status.protocolVersion>=7);
    }else{
        m_rollHoldRate->interpretText();
        m_rollHoldKp->interpretText();
        const int rateTenths=(status.flags&tt::RollHoldRateConfig)?int(std::lround(m_rollHoldRate->value()*10)):0;
        const int kpTenths=status.gainSupported?int(std::lround(m_rollHoldKp->value()*10)):0;
        frame=tt::buildRollHold(StartRollHold,direction,axis,attitude,rateTenths,kpTenths);
    }
    if(send(frame,QStringLiteral("CH%1 投入稳定闭环").arg(axis))){
        m_axes[axis].rollExitConfirmed=-1;
        if(m_rollHoldDual)m_dualRollHold[axis].startRequested=now;
        else{
            m_rollHoldStartRequested=now;
            m_rollHoldRequestedAxis=axis;
        }
    }
}
void MainWindow::requestRollHold(int action){
    if(profile()!=tt::Profile::Document)return;
    const double now=m_clock.nsecsElapsed()/1e9;
    const int axis=rollHoldAxis();
    if(action==StartRollHold){
        if(axis==2){
            if(rollHoldOwnsAxis(2))return;
            if(!digitalIoQueryReady()){
                m_ch2RollHoldLockHint=QStringLiteral("暂时无法读取 CH2 锁紧信号，请待串口空闲后重试。");
                log(m_ch2RollHoldLockHint);
            }else{
                m_ch2RollHoldLockHint.clear();
                const bool sent=send(tt::buildDigitalStatusQuery(),QStringLiteral("CH2 启动前读取锁紧信号"));
                if(sent)m_lastDigitalIoPoll=now;
                if(sent||m_demo)
                    m_ch2RollHoldLockCheck=now;
            }
        }else sendRollHoldStart(axis,now);
    }else if(action==UpdateRollHold){
        const QString block=rollHoldTuningBlockReason(axis,now);
        if(!block.isEmpty()){log(block);return;}
        const auto &status=m_rollHoldDual?m_dualRollHold[axis].status:m_rollHold;
        auto &tuning=m_rollHoldTuning[axis];
        for(auto *input:m_rollHoldInputs)input->interpretText();
        const bool withPreview=status.protocolVersion>=6;
        const bool withEngage=status.protocolVersion>=7;
        const auto draft=rollHoldTuningForVersion(tuning.draft,status.protocolVersion);
        if(draft==status.tuning){
            tuning.result=QStringLiteral("本轴参数与主板回读一致。");
        }else{
            const bool rampChanged=draft.accelTenths!=status.tuning.accelTenths||
                draft.brakeTenths!=status.tuning.brakeTenths||draft.slewTenths!=status.tuning.slewTenths;
            if(rampChanged&&(draft.accelTenths<=0||draft.brakeTenths<=0||draft.slewTenths<=0||
                            draft.brakeTenths>2*draft.slewTenths)){
                tuning.result=QStringLiteral("加速和制动参数须大于零，刹车包络系数不能超过制动下降斜率的两倍。");
                log(tuning.result);
            }else if(send(tt::buildRollHoldTuningUpdate(axis,draft,withPreview,withEngage),QStringLiteral("CH%1 应用稳台参数").arg(axis))){
                tuning.submitted=draft;
                tuning.submittedPreview=withPreview;
                tuning.submittedEngage=withEngage;
                tuning.previousTick=status.tick;
                tuning.previousRejected=(status.flags&tt::RollHoldTuningRejected)!=0;
                tuning.requested=now;
                tuning.result.clear();
            }
        }
    }else if(action==StopRollHold){
        if(axis>=0&&!m_rollHoldDual&&!(m_rollHold.flags&tt::RollHoldSelectableAxis)&&m_selectedAxis!=axis)return;
        const int exitAxis=axis<0?m_selectedAxis:axis;
        if(exitAxis==2){m_ch2RollHoldLockCheck=-1;m_ch2RollHoldLockHint.clear();}
        QByteArray frame;
        if(m_rollHoldDual||axis<0){
            std::array<tt::AxisCommand,3> commands{};
            commands[exitAxis].opcode=0x62;
            frame=tt::buildControl(commands,activeContract(),nullptr);
        }else{
            frame=tt::buildRollHold(StopRollHold,0,exitAxis);
        }
        auto &state=m_axes[exitAxis];
        const double previousRequested=state.rollExitRequested,previousConfirmed=state.rollExitConfirmed;
        const bool previouslySent=state.rollExitSent;
        state.rollExitRequested=now;
        state.rollExitConfirmed=-1;
        state.rollExitSent=false;
        state.rollExitRetried=false;
        if(send(frame,QStringLiteral("CH%1 退出稳定").arg(exitAxis),true)){
            if(m_rollHoldDual)m_dualRollHold[exitAxis].startRequested=-1;
            else{
                m_rollHoldStartRequested=-1;
                m_rollHoldRequestedAxis=-1;
            }
        }else{
            state.rollExitRequested=previousRequested;
            state.rollExitConfirmed=previousConfirmed;
            state.rollExitSent=previouslySent;
        }
    }else if(action==QueryRollHold){
        sendRollHoldStatusQuery(now,QStringLiteral("读取稳定状态"));
    }
    refreshRollHold(now);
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
    if(d.axis==m_selectedAxis){
        if(m_batchReceiving)m_debugViewDirty=true;
        else refreshDebugView();
    }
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
    setStyleIfChanged(m_controlAxisLabel,m_selectedAxis==0?
        "font-weight:bold;color:#145a83;background:#e8f4fb;border:1px solid #72aaca;border-radius:4px;padding:4px 7px;":
        "font-weight:bold;color:#1b6544;background:#eaf6ef;border:1px solid #73aa8b;border-radius:4px;padding:4px 7px;");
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
    m_planningState->setText(text);setStyleIfChanged(m_planningState,current?"color:#1d7b56":"color:#b64629");
}
void MainWindow::updateUi(){
    if(m_serial.isOpen()&&m_serial.bytesAvailable()>0)receive(m_serial.readAll());
    refreshAngleLimits();
    refreshProtection();
    const double now=m_clock.nsecsElapsed()/1e9;const auto &s=m_parser.stats();
    refreshRollHold(now);
    if(m_serial.isOpen()&&profile()==tt::Profile::Document&&
       !m_exporting&&!m_pidStorePending&&!m_pidStoreUncertain&&
       !m_waiting&&m_queue.isEmpty()&&m_serial.bytesToWrite()==0){
        for(int ax:{0,2}){
            auto &st=m_axes[ax];
            if(st.rollExitRequested>=0&&st.rollExitSent&&!st.rollExitRetried&&
               now-st.rollExitRequested>=0.35&&now-st.rollExitRequested<1.5){
                st.rollExitRetried=true;
                st.rollExitSent=false;
                send(tt::buildRollHold(StopRollHold,0,ax),
                     QStringLiteral("CH%1 自动重发退出稳定").arg(ax),true);
                break;
            }
        }
    }
    if(m_serial.isOpen()&&profile()==tt::Profile::Document&&
       (m_rollHoldPanel->isVisible()||rollHoldOwnsAxis(0)||rollHoldOwnsAxis(2))&&
       m_ch2RollHoldLockCheck<0&&!m_exporting&&!m_pidStorePending&&!m_pidStoreUncertain&&
       !m_waiting&&m_queue.isEmpty()&&m_serial.bytesToWrite()==0&&
       (m_lastRollHoldPoll<0||now-m_lastRollHoldPoll>=.2)){
        sendRollHoldStatusQuery(now);
    }
    if(m_serial.isOpen()&&profile()==tt::Profile::Document&&m_lastRollHold>=0&&
       !m_angleLimitRequestId&&!m_exporting&&!m_pidStorePending&&!m_pidStoreUncertain&&
       !m_waiting&&m_queue.isEmpty()&&m_serial.bytesToWrite()==0){
        for(int ax:{0,2}){
            const quint8 bit=quint8(1u<<ax);
            if(!(m_autoLimitQueryMask&bit)&&m_axes[ax].lastAngleLimit<0){
                m_autoLimitQueryMask|=bit;
                send(tt::buildAngleLimit(ax+1,tt::AngleLimitOperation::Query,0),
                     QStringLiteral("自动读取 CH%1 角度限位").arg(ax));
                send(tt::buildFilterQuery(ax+1,0),
                     QStringLiteral("自动读取 CH%1 惯导陀螺滤波器").arg(ax));
                break;
            }
        }
    }
    if(m_digitalIoView->isVisible()){
        if(m_autoDigitalIo->isChecked())requestDigitalIoStatus(false);
        refreshDigitalIo(now);
    }
    if(now-m_lastRateTime>=1){m_frameRate=(s.frames-m_lastFrameCount)/(now-m_lastRateTime);m_lastFrameCount=s.frames;m_lastRateTime=now;
        if(m_csv.isOpen() && (!m_csv.flush() || !m_raw.flush() || !m_debugCsv.flush() || (m_displayCsv.isOpen()&&!m_displayCsv.flush()))){log(QStringLiteral("记录刷新失败，停止记录。"));stopRecording();}}
    const bool stale=!m_haveFeedback || m_lastFeedback<0 || now-m_lastFeedback>.5;
    const QString state=m_demo?QStringLiteral("离线演示 · 模拟数据"):(m_serial.isOpen()?QStringLiteral("串口已连接"):QStringLiteral("串口未连接"));
    m_connection->setText(state+" | "+(stale?QStringLiteral("反馈超时/无有效反馈"):QStringLiteral("正在接收有效反馈"))+
        (m_lastFeedback>=0?QStringLiteral(" | 距最后反馈 %1 ms").arg((now-m_lastFeedback)*1000,0,'f',0):QString()));
    setStyleIfChanged(m_connection,stale?"color:#b64629;font-weight:600":"color:#1d7b56;font-weight:600");
    if(stale)m_controlAxisLabel->setText(QStringLiteral("状态待反馈"));
    else if(!m_latest.hasStatus)m_controlAxisLabel->setText(QStringLiteral("状态由旧协议查询"));
    else{
        const quint8 status=m_dashboard->displayStatus(m_selectedAxis);
        m_controlAxisLabel->setText(QStringLiteral("%1 · %2%3")
            .arg(status&32?QStringLiteral("闭环"):QStringLiteral("未闭环"),
                 status&16?QStringLiteral("运动"):QStringLiteral("停止"),
                 status&128?QStringLiteral(" · 报警"):QString()));
    }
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
    if((m_pidStoreUncertain||(m_pidStorePending&&m_pidStoreOperation!=QueryFlash))&&!priority&&!storageQuery){log(QStringLiteral("Flash 保存进行中或结果未确认。先读取 Flash 状态，暂不发送运动或参数设置。"));return false;}
    std::array<bool,3> needsFeedback{{false,false,false}};
    if(profile()==tt::Profile::Document){
        QString error;if(!binaryReady(false,&error)){log(error);return false;}
        if(b.startsWith(QByteArray::fromHex("a5a5"))&&(b.size()==32||b.size()==35)){
            if(b.size()!=32){log(QStringLiteral("未发送：配套H743仅支持32字节控制帧，其他候选仅供预览。"));return false;}
            bool motion=false,safety=false,enable=false;
            for(int axis=0;axis<3;++axis){const quint8 op=quint8(b.at(2+9*axis));
                if(axis==1&&op!=0){log(QStringLiteral("未发送：CH1仅测角，不支持控制。"));return false;}
                if(op!=0&&op!=0x62&&op!=0x65&&rollHoldOwnsAxis(axis)){
                    log(QStringLiteral("CH%1 正在启动或执行稳定，请先退出稳定。").arg(axis));return false;}
                if(!m_rollHoldDual&&axis==2&&op!=0&&op!=0x62&&op!=0x65&&rollHoldOwnsAxis(0)){
                    log(QStringLiteral("CH0 稳定期间，CH2 须保持退出闭环。"));return false;}
                if(axis==m_mechanicalZeroAxis&&op!=0&&op!=0x62&&op!=0x65){
                    log(axisNames[axis]+QStringLiteral(" · 等待机械零位确认后再使能或运动。"));return false;}
                if(axis==m_angleLimitRequestAxis&&m_angleLimitWriting&&op!=0&&op!=0x62&&op!=0x65){
                    log(axisNames[axis]+QStringLiteral(" · 等待限位装订确认后再使能或运动。"));return false;}
                if(axis==m_protectionRequestAxis&&m_protectionWriting&&op!=0&&op!=0x62&&op!=0x65){
                    log(axisNames[axis]+QStringLiteral(" · 等待防护阈值回读后再使能或运动。"));return false;}
                if(axis==m_directionRequestAxis&&m_directionKind!=tt::DirectionKind::Query&&op!=0&&op!=0x62&&op!=0x65){
                    log(axisNames[axis]+QStringLiteral(" · 等待方向回读后再使能或运动。"));return false;}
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
            const quint8 type=quint8(b.at(2)),axis=quint8(b.at(6)),sel=quint8(b.at(7));
            if(type==0xc6||type==0xd1||type==0xd3){
                if(axis!=1&&axis!=3){log(QStringLiteral("未发送：参数轴仅支持横滚CH0或俯仰CH2。"));return false;}
                const bool stabOnline=(type==0xd3&&(sel==4||sel==5||sel==6));
                if(rollHoldOwnsAxis(axis-1)&&!stabOnline){
                    log(QStringLiteral("CH%1 正在启动或执行稳定，请退出稳定后再装订参数。").arg(axis-1));return false;}
            }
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
        const int rollStopAxis=rollHoldActionAxis(b,StopRollHold);
        if(profile()==tt::Profile::Document&&rollStopAxis>=0)cancelAxis[rollStopAxis]=true;
        if(cancelAxis[2])m_ch2RollHoldLockCheck=-1;
        for(int axis:{0,2}){
            auto &tuning=m_rollHoldTuning[axis];
            if(cancelAxis[axis]&&tuning.requested>=0){
                tuning.requested=-1;
                tuning.result=QStringLiteral("本轴已请求停车，参数以主板回读为准。");
            }
        }
        const bool scoped=cancelAxis[0]||cancelAxis[2];
        auto remaining=[&](const Pending &pending){
            Pending kept=pending;
            if(!scoped)return Pending{}; // 旧ASCII的停车/开环只控制CH2，沿用原先的整队取消。
            const int rollStartAxis=rollHoldActionAxis(kept.bytes,StartRollHold);
            if(rollStartAxis>=0&&cancelAxis[rollStartAxis])return Pending{};
            const int rollUpdateAxis=rollHoldActionAxis(kept.bytes,UpdateRollHold);
            if(rollUpdateAxis>=0&&cancelAxis[rollUpdateAxis])return Pending{};
            if(kept.bytes.startsWith(QByteArray::fromHex("a5a5"))){
                if(kept.bytes.size()==32){
                    bool changed=false,hasCommand=false;
                    for(int axis=0;axis<3;++axis){const int offset=2+9*axis;
                        if(cancelAxis[axis]&&quint8(kept.bytes.at(offset))!=0){kept.bytes.replace(offset,9,QByteArray(9,0));changed=true;}
                        hasCommand=hasCommand||quint8(kept.bytes.at(offset))!=0;
                    }
                    if(changed&&!hasCommand)return Pending{};
                    if(changed)kept.bytes[31]=char(tt::sum(kept.bytes,0,31));
                }else if(kept.bytes.size()==24||kept.bytes.size()==20){
                    const quint8 type=quint8(kept.bytes.at(2)),wireAxis=quint8(kept.bytes.at(6));
                    const bool setting=(kept.bytes.size()==24&&(type==0xc6||type==0xd1||type==0xd3))||
                                       (kept.bytes.size()==20&&(type==0xc4||type==0xc8||type==0xc9));
                    if(setting&&wireAxis>=1&&wireAxis<=3&&cancelAxis[wireAxis-1])return Pending{};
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
            if(op==0x62||op==0x64||op==0x65)m_axes[axis].requiredFeedbackGeneration=m_feedbackGeneration+1;
            if(op==0x62&&m_axes[axis].rollExitRequested>=0)m_axes[axis].rollExitSent=true;
        }
    }
    const int rollStopAxis=rollHoldActionAxis(m_pending.bytes,StopRollHold);
    if(profile()==tt::Profile::Document&&rollStopAxis>=0){
        m_axes[rollStopAxis].requiredFeedbackGeneration=m_feedbackGeneration+1;
        if(m_axes[rollStopAxis].rollExitRequested>=0)m_axes[rollStopAxis].rollExitSent=true;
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
        if(!m_pending.description.isEmpty())log(QStringLiteral("TX已提交 [%1] %2%3").arg(m_pending.description,QString::fromLatin1(m_pending.bytes.toHex(' ').toUpper()),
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
        *why=QStringLiteral("未发送：控制帧布局、负数编码或参数映射尚未确认。");return false;}
    const auto c=activeContract();const int pos=m_sessionLocked?m_sessionPosMap:m_posMap->currentIndex();const int vel=m_sessionLocked?m_sessionVelMap:m_velMap->currentIndex();
    if(c.length!=32||c.negative!=tt::NegativeEncoding::TwosComplement||pos!=1||vel!=2){
        *why=QStringLiteral("未发送：配套H743使用32字节小端补码、位置P1=角度/P2=速度、速率P1=速度/P2=加速度。其他候选仅供预览，不能连接发送。");return false;}
    return true;
}
bool MainWindow::motionReady(int axis,QString *why,bool requireClosedLoop)const{
    const double age=m_clock.nsecsElapsed()/1e9-m_lastFeedback;
    if(!m_haveFeedback||!m_latest.hasStatus||m_lastFeedback<0||age>.5){
        *why=(requireClosedLoop?QStringLiteral("未发送运动：CH%1闭环反馈缺失或已超时，请等待新鲜状态反馈后重新操作；指令未缓存。"):
            QStringLiteral("等待 CH%1 新鲜状态反馈。")).arg(axis);return false;}
    if(m_feedbackGeneration<m_axes[axis].requiredFeedbackGeneration||(requireClosedLoop&&!(m_latest.status[axis]&0x20))){
        *why=(requireClosedLoop?QStringLiteral("未发送运动：尚未收到CH%1已闭环的新反馈；使能提交不代表已执行，请确认反馈后重新操作，指令未缓存。"):
            QStringLiteral("等待 CH%1 新鲜状态反馈。")).arg(axis);return false;}
    if(m_latest.status[axis]&0x80){
        *why=(requireClosedLoop?QStringLiteral("未发送运动：CH%1反馈报警，请先检查本轴状态。"):
            QStringLiteral("CH%1 反馈报警，请先检查本轴状态。")).arg(axis);return false;}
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
void MainWindow::ingestPlatformTelemetry(const tt::PlatformTelemetryFrame &f){
    if(!m_platformCsv.isOpen())return;
    const double hostSec=m_clock.nsecsElapsed()/1e9;
    const QByteArray line=QStringLiteral("%1,%2,%3,%4,%5,%6,%7,%8,%9,%10,%11,%12,%13,%14,%15,%16,%17\n")
        .arg(hostSec,0,'f',6)
        .arg(f.tick)
        .arg(f.counter)
        .arg((f.flags&1u)?1:0)
        .arg(f.navStatus)
        .arg(f.insSequence)
        .arg(f.rollDeg,0,'f',6)
        .arg(f.pitchDeg,0,'f',6)
        .arg(f.gyroDps[0],0,'f',6)
        .arg(f.gyroDps[1],0,'f',6)
        .arg(f.gyroDps[2],0,'f',6)
        .arg(f.encoderDeg[0],0,'f',6)
        .arg(f.encoderDeg[1],0,'f',6)
        .arg(f.daVolts[0],0,'f',4)
        .arg(f.daVolts[1],0,'f',4)
        .arg((f.flags&2u)?1:0)
        .arg((f.flags&4u)?1:0)
        .toLatin1();
    if(m_platformCsv.write(line)!=line.size()){
        log(QStringLiteral("100Hz 平台 CSV 写入失败，停止记录。"));
        stopRecording();
        return;
    }
    if((++m_platformCsvRows%50u)==0u)m_platformCsv.flush();
}
void MainWindow::recordToggle(){
    if(m_platformCsv.isOpen()||m_csv.isOpen()){stopRecording();return;}
    if(!m_serial.isOpen() && !m_demo){log(QStringLiteral("先连接串口或开启离线演示。"));return;}
    if(profile()==tt::Profile::Document){
        const QString path=chooseSavePath(this,QStringLiteral("保存 100Hz 平台数据（惯导姿态/三轴陀螺/编码器/DA）"),"platform_100hz_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss")+".csv","CSV (*.csv)");
        if(path.isEmpty())return;
        if(!m_serial.isOpen()&&!m_demo){log(QStringLiteral("串口已断开，未开始记录。"));return;}
        m_platformCsv.setFileName(path);
        if(!m_platformCsv.open(QIODevice::WriteOnly|QIODevice::Truncate)){log(m_platformCsv.errorString());return;}
        const QByteArray header="host_rx_seconds,device_tick_ms,counter,ins_valid,nav_status,ins_seq,roll_deg,pitch_deg,gyro_x_dps,gyro_y_dps,gyro_z_dps,ch0_enc_deg,ch2_enc_deg,ch0_da_v,ch2_da_v,ch0_enabled,ch2_enabled\n";
        if(m_platformCsv.write(header)!=header.size()){log(QStringLiteral("100Hz 平台 CSV 表头写入失败。"));stopRecording();return;}
        m_platformCsvRows=0;
        m_record->setText(QStringLiteral("停止 CSV 记录"));
        log(QStringLiteral("100Hz 平台 CSV 记录开始：%1（惯导横滚/俯仰、三轴陀螺、编码器角、DA电压）。").arg(path));
        return;
    }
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
void MainWindow::stopRecording(){if(m_platformCsv.isOpen()){m_platformCsv.flush();m_platformCsv.close();}if(m_csv.isOpen()){m_csv.flush();m_csv.close();}if(m_raw.isOpen()){m_raw.flush();m_raw.close();}if(m_debugCsv.isOpen()){m_debugCsv.flush();m_debugCsv.close();}if(m_displayCsv.isOpen()){m_displayCsv.flush();m_displayCsv.close();}if(m_record)m_record->setText(QStringLiteral("开始 CSV 记录"));}
void MainWindow::closeEvent(QCloseEvent *event){finishCaptureExport(QStringLiteral("窗口关闭，取消采样导出。"));stopRecording();m_txTimer.stop();m_demoTimer.stop();m_serial.close();event->accept();}
void MainWindow::saveSmokeScreenshot(const QString &path){
    startDemo();QTimer::singleShot(5000,this,[this,path]{
        auto *views=findChild<QTabWidget *>("dataViews");auto *controls=findChild<QTabWidget *>("controlTabs");
        auto *motion=findChild<QTabWidget *>("motionTaskTabs");motion->setCurrentIndex(1);views->setCurrentIndex(0);controls->setCurrentIndex(0);
        updateUi();QApplication::processEvents();bool ok=grab().save(path);
        controls->setCurrentWidget(m_controlPage);motion->setCurrentWidget(m_tuningScroll);QApplication::processEvents();ok=grab().save(path+".tuning.png")&&ok;
        controls->setCurrentIndex(m_angleLimitTabIndex+1);QApplication::processEvents();ok=grab().save(path+".rate.png")&&ok;
        views->setCurrentIndex(1);QApplication::processEvents();ok=grab().save(path+".debug.png")&&ok;
        if(profile()==tt::Profile::Document){
            m_demoTimer.stop();views->setCurrentIndex(0);controls->setCurrentIndex(0);motion->setCurrentIndex(0);
            tt::Telemetry t;t.hasStatus=true;t.status[0]=0x60;t.status[2]=0x29;
            for(int i=0;i<120;++i){tt::DebugData d;d.axis=0;d.tick=20000+i*100;d.target=104;d.referencePosition=104;d.enabled=1;d.inPosition=1;d.zone=2;d.encoderStatus=11;
                d.rawPosition[0]=quint32((104+.00003*std::sin(i*.3))*33554432./360.);d.output=.005;d.hasMotionParameters=true;d.vmax=d.acc=d.dec=d.jerk=10;
                t.position[0]=d.rawPosition[0]*360./33554432.;t.position[2]=50;t.hasVelocity.fill(true);ingest(t);ingestDebug(d);}
            m_dashboard->ingestOvershoot({1,tt::OvershootState::Complete,1,104.,.108},m_clock.nsecsElapsed()/1e9);
            m_dashboard->setTask(0);updateUi();QApplication::processEvents();ok=grab().save(path+".position.png")&&ok;
            // Offline regression scene: cross a full turn, then settle near 200deg.
            // An unwrapped curve used to show 560deg while the card showed 200deg.
            t.status[0]=0x20;
            for(int i=0;i<=350;++i){tt::DebugData d;d.axis=0;d.tick=40000+i*50;d.target=d.referencePosition=200;d.enabled=1;d.zone=2;d.encoderStatus=11;
                const double rawAngle=i<=100?250.+i*3.1006376:560.06376+.00003*std::sin(i*.3);
                d.rawPosition[0]=quint32(std::fmod(rawAngle,360.)*33554432./360.);d.hasMotionParameters=true;d.vmax=d.acc=d.dec=d.jerk=10;
                t.position[0]=d.rawPosition[0]*360./33554432.;ingest(t);ingestDebug(d);}
            updateUi();QApplication::processEvents();ok=grab().save(path+".angle.png")&&ok;
            tt::RollHoldStatus steady;
            steady.axis=0;steady.state=1;steady.navStatus=0x04;steady.flags=tt::RollHoldReady|tt::RollHoldHasSample|
                tt::RollHoldDualAxis|tt::RollHoldSelectableAxis|tt::RollHoldRateConfig;
            steady.rollDeg=0.0007;steady.direction=1;steady.protocolVersion=6;steady.tick=22000;
            steady.tuning={250,250,50,150,150,150,12};ingestRollHold(steady);
            controls->setCurrentWidget(m_rollHoldControlPage);
            const tt::InsAttitudeStatus attitude{steady.tick,steady.rollDeg,0.000279,1,steady.navStatus,true};
            m_dashboard->ingestInsAttitude(attitude,m_clock.nsecsElapsed()/1e9);
            updateUi();QApplication::processEvents();ok=grab().save(path+".steady.png")&&ok;
            tt::AngleLimitStatus limits;
            limits.axis=1;limits.result=tt::AngleLimitResult::Success;limits.flags=tt::AngleLimitUpperEnabled|tt::AngleLimitLowerEnabled;
            limits.lower=-15.;limits.upper=25.;limits.alarm=tt::AngleLimitAlarm::Upper;ingestAngleLimit(limits);
            m_limitValidity->setCurrentIndex(m_limitValidity->findData(true));m_limitAngle->setValue(25.);
            controls->setCurrentIndex(m_angleLimitTabIndex);QApplication::processEvents();ok=grab().save(path+".limits.png")&&ok;
            tt::ProtectionStatus protection;
            protection.axis=1;protection.result=tt::ProtectionResult::Success;protection.flags=7;
            protection.threshold={{.3,60.,80.}};protection.alarm=tt::ProtectionType::Acceleration;protection.tripValue=83.12;
            ingestProtection(protection);m_protectionType->setCurrentIndex(2);
            m_protectionValidity->setCurrentIndex(m_protectionValidity->findData(true));m_protectionValue->setValue(80.);
            m_calibrationViews->setCurrentWidget(findChild<QWidget *>("protectionPage"));
            QApplication::processEvents();ok=grab().save(path+".protection.png")&&ok;
            m_limitAxis->setCurrentIndex(m_limitAxis->findData(2));
            m_directionType->setCurrentIndex(1);
            ingestDirection({3,tt::DirectionResult::Success,tt::DirectionKind::Query,
                tt::Direction::Positive,tt::Direction::Positive,true,1});
            m_calibrationViews->setCurrentWidget(findChild<QWidget *>("directionPage"));
            QApplication::processEvents();ok=grab().save(path+".direction.png")&&ok;
            resize(1366,768);controls->setCurrentIndex(0);QApplication::processEvents();ok=grab().save(path+".compact.png")&&ok;
        }
        QApplication::exit(ok?0:2);
    });
}

QWidget *MainWindow::buildRateTuningPanel(){
    auto *w=new QWidget;auto *l=new QVBoxLayout(w);
    m_actualValues=new QLabel;m_actualValues->setObjectName("actualControlParameters");m_actualValues->setWordWrap(true);m_actualValues->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto *details=new QGroupBox(QStringLiteral("完整参数明细（勾选展开）"));details->setCheckable(true);details->setChecked(false);auto *detailsLayout=new QVBoxLayout(details);detailsLayout->addWidget(m_actualValues);m_actualValues->hide();connect(details,&QGroupBox::toggled,m_actualValues,&QWidget::setVisible);l->addWidget(details);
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
    return w;
}
QWidget *MainWindow::buildRateTestTab(){
    auto *w=new QWidget;w->setObjectName("rateTestPage");auto *layout=new QVBoxLayout(w);
    auto *capture=new QGroupBox(QStringLiteral("主板高速采样 · 1 kHz"));auto *l=new QVBoxLayout(capture);layout->addWidget(capture);
    auto *intro=new QLabel(QStringLiteral("同一时间采一个轴，保留最近 2.048 秒。准备采样时转台可保持当前位置。"));intro->setWordWrap(true);l->addWidget(intro);
    m_captureMode=new QComboBox;
    m_captureMode->addItem(QStringLiteral("手动冻结"),tt::CaptureManual);
    m_captureMode->addItem(QStringLiteral("自动：斜坡结束后采 1.024 秒"),tt::CaptureRateSettled);
    m_captureMode->addItem(QStringLiteral("自动：CH0 保持异常"),tt::CaptureCh0Hold);
    m_captureMode->setItemData(2,QStringLiteral("连续到位 10 秒后，残差超过主板的采样门限或主板报告掉标时冻结。"),Qt::ToolTipRole);
    m_captureMode->addItem(QStringLiteral("惯导与稳台响应（1 kHz，手动冻结）"),tt::CaptureIns);
    m_captureMode->setCurrentIndex(1);l->addWidget(m_captureMode);
    m_captureStatus=new QLabel;m_captureStatus->setObjectName("captureStatus");m_captureStatus->setWordWrap(true);l->addWidget(m_captureStatus);
    auto *captureActions=new QHBoxLayout;l->addLayout(captureActions);
    auto *arm=button(QStringLiteral("准备当前轴"),captureActions);connect(arm,&QPushButton::clicked,this,[this]{captureAction(0);});
    auto *freeze=button(QStringLiteral("冻结采样"),captureActions);connect(freeze,&QPushButton::clicked,this,[this]{captureAction(1);});
    auto *exportButton=button(QStringLiteral("导出冻结数据"),l);
    exportButton->setToolTip(QStringLiteral("导出主板冻结数据前，须让两轴退出闭环并停稳。"));
    connect(exportButton,&QPushButton::clicked,this,[this]{const QString path=chooseSavePath(this,QStringLiteral("保存1kHz主板采样"),QString("CH%1_capture_%2.csv").arg(m_selectedAxis).arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss")),"CSV (*.csv)");if(!path.isEmpty())startCaptureExport(path);});
    auto *cancel=button(QStringLiteral("取消导出 / 清除本轴采样"),l);connect(cancel,&QPushButton::clicked,this,[this]{if(m_exporting)finishCaptureExport(QStringLiteral("已取消导出，主板冻结数据仍保留。"));else captureAction(3);});
    auto *csv=new QGroupBox(QStringLiteral("连续反馈记录"));auto *csvLayout=new QVBoxLayout(csv);layout->addWidget(csv);
    auto *csvNote=new QLabel(QStringLiteral("窗口顶部的「开始 CSV 记录」用于连续保存串口反馈。"));csvNote->setWordWrap(true);csvLayout->addWidget(csvNote);
    layout->addStretch();return w;
}
void MainWindow::ingestParameters(const tt::ActualParameters &d){
    if(d.axis!=0&&d.axis!=2)return;
    if(m_axes[d.axis].lastActual>=0&&quint32(d.tick-m_axes[d.axis].actual.tick)>0x80000000u)
        invalidateBoardTuning();
    m_axes[d.axis].actual=d;m_axes[d.axis].lastActual=m_clock.nsecsElapsed()/1e9;m_dashboard->ingestParameters(d,m_axes[d.axis].lastActual);refreshRateTest();
}
void MainWindow::requestMechanicalZero(){
    if(profile()!=tt::Profile::Document||!m_serial.isOpen()||m_mechanicalZeroAxis>=0)return;
    const int axis=m_selectedAxis;
    auto &state=m_axes[axis];
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool fresh=m_haveFeedback&&m_latest.hasStatus&&now-m_lastFeedback<=.5&&
        m_feedbackGeneration>=state.requiredFeedbackGeneration;
    const bool stabilizing=(m_latest.status[axis]&0x0f)==RollHoldMotionMode&&(m_latest.status[axis]&0x20)!=0;
    if((m_angleLimitRequestAxis==axis&&m_angleLimitWriting)||(m_protectionRequestAxis==axis&&m_protectionWriting)||
       (m_directionRequestAxis==axis&&m_directionKind!=tt::DirectionKind::Query)){
        state.mechanicalZeroStatus=QStringLiteral("请等本轴装订回读后再设置零位。");
    }else if(state.lastAngleLimit>=0&&now-state.lastAngleLimit<=2.5&&state.angleLimit.flags!=0){
        state.mechanicalZeroStatus=QStringLiteral("请先关闭本轴限位，再装订零位及新的限位角度。");
    }else if(!fresh||((m_latest.status[axis]&0x30)&&!stabilizing)){
        state.mechanicalZeroStatus=QStringLiteral("请退出所选装订轴闭环并停稳，或处于稳台状态后再装订。");
    }else if(m_exporting||m_waiting||!m_queue.isEmpty()||m_serial.bytesToWrite()>0){
        state.mechanicalZeroStatus=QStringLiteral("请等串口发送或采样导出完成后再装订。");
    }else{
        const quint16 requestId=++m_mechanicalZeroRequestId;
        const auto bytes=tt::buildMechanicalZero(axis+1,requestId);
        if(send(bytes,axisNames[axis]+QStringLiteral(" · 装订机械零位"))){
            m_mechanicalZeroAxis=axis;
            state.mechanicalZeroStatus=QStringLiteral("等待主板确认装订结果…");
            m_mechanicalZeroTimer.start();
        }else{
            state.mechanicalZeroStatus=QStringLiteral("装订请求未发送，请查看通信日志。");
        }
    }
    refreshMechanicalZero();
}
void MainWindow::ingestMechanicalZero(const tt::MechanicalZeroAck &data){
    const int axis=m_mechanicalZeroAxis;
    if(axis<0||data.axis!=axis+1||data.requestId!=m_mechanicalZeroRequestId)return;
    m_mechanicalZeroTimer.stop();
    m_mechanicalZeroAxis=-1;
    using Result=tt::MechanicalZeroResult;
    auto &status=m_axes[axis].mechanicalZeroStatus;
    switch(data.result){
    case Result::Success:
        rebaseAxisDisplay(axis,0.);
        status=QStringLiteral("主板已将当前位置设为机械零位，当前在 RAM 生效。");
        break;
    case Result::InvalidAxis:
        status=QStringLiteral("装订被拒绝：主板不支持该轴。");
        break;
    case Result::NotStopped:
        status=QStringLiteral("装订被拒绝：请退出所选装订轴闭环并停稳，或先投入正常稳台后再装订。");
        break;
    case Result::FeedbackInvalid:
        status=QStringLiteral("装订被拒绝：编码器反馈无效或未更新，请核对后重试。");
        break;
    case Result::Busy:
        status=QStringLiteral("装订被拒绝：主板忙，请结束正在进行的采样、导出或保存后重试。");
        break;
    case Result::LimitsActive:
        status=QStringLiteral("装订被拒绝：请先关闭本轴限位，再重新装订机械零位。");
        break;
    }
    log(axisNames[axis]+QStringLiteral(" · ")+status);
    refreshMechanicalZero();
}
void MainWindow::refreshMechanicalZero(){
    m_setMechanicalZero->setEnabled(profile()==tt::Profile::Document&&m_serial.isOpen()&&m_mechanicalZeroAxis<0);
    const auto &status=m_axes[m_selectedAxis].mechanicalZeroStatus;
    m_mechanicalZeroStatus->setText(status.isEmpty()?
        QStringLiteral("当前操作轴：%1。装订后，本轴编码器角度回读与位置指令使用新零位。").arg(axisNames[m_selectedAxis]) : status);
}
void MainWindow::rebaseAxisDisplay(int axis,double target){
    auto &state=m_axes[axis];
    state.position=target;
    if(axis==m_selectedAxis)m_pos->setValue(target);
    if(m_rawOpcode[axis]->currentData().toInt()==0x61)m_rawP1[axis]->setValue(target);
    state.debugSamples.clear();
    state.debugLatest={};
    state.lastDebug=-1;
    state.requiredFeedbackGeneration=m_feedbackGeneration+1;
    m_localTargets[axis]=NaN;
    m_latest.position[axis]=NaN;
    m_displayNumbers[axis].clear();
    for(auto &sample:m_samples){
        sample.position[axis]=NaN;
        sample.error[axis]=NaN;
    }
    m_dashboard->clearAxis(axis);
    if(axis==m_selectedAxis)refreshDebugView();
    m_dirty=true;
}
void MainWindow::loadAngleLimitInput(){
    const int axis=m_limitAxis->currentData().toInt();
    const int side=m_limitBound->currentIndex();
    const auto &input=m_axes[axis].limitInputs[side];
    const QSignalBlocker angleBlock(m_limitAngle),validityBlock(m_limitValidity);
    m_limitValidity->setCurrentIndex(m_limitValidity->findData(input.enabled));
    const bool upper=side==0;
    m_limitAngle->setRange(upper?0.:-179.99999,upper?179.99999:0.);
    m_limitAngle->setValue(input.angle);
    m_limitAngle->setEnabled(input.enabled);
}
void MainWindow::requestAngleLimit(bool write){
    if(profile()!=tt::Profile::Document||!m_serial.isOpen()||m_angleLimitRequestAxis>=0)return;
    const int axis=m_limitAxis->currentData().toInt();
    const auto bound=tt::AngleLimitBound(m_limitBound->currentData().toInt());
    auto &state=m_axes[axis];
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool fresh=m_haveFeedback&&m_latest.hasStatus&&now-m_lastFeedback<=.5&&
        m_feedbackGeneration>=state.requiredFeedbackGeneration;
    if(write&&(!fresh||(m_latest.status[axis]&0x30))){
        state.angleLimitMessage=QStringLiteral("请退出所选轴闭环，等主板确认停稳后再装订。");
    }else if(write&&(m_exporting||m_mechanicalZeroAxis==axis||(m_protectionRequestAxis==axis&&m_protectionWriting)||
                   (m_directionRequestAxis==axis&&m_directionKind!=tt::DirectionKind::Query)||
                   m_waiting||!m_queue.isEmpty()||m_serial.bytesToWrite()>0)){
        state.angleLimitMessage=QStringLiteral("请等当前装订、串口发送或采样导出完成。");
    }else{
        const AngleLimitInput input{m_limitAngle->value(),m_limitValidity->currentData().toBool()};
        if(++m_angleLimitRequestId==0)++m_angleLimitRequestId;
        const auto query=tt::buildAngleLimit(axis+1,tt::AngleLimitOperation::Query,m_angleLimitRequestId);
        const auto setup=write?tt::buildAngleLimitBound(axis+1,input.enabled,bound,input.angle):QByteArray();
        if(write&&setup.isEmpty()){
            state.angleLimitMessage=QStringLiteral("限位角度无效，请核对所选上限或下限及其符号。");
        }else if(write&&!send(setup,axisNames[axis]+QStringLiteral(" · C3 装订所选限位"))){
            state.angleLimitMessage=QStringLiteral("限位请求未发送，请查看通信日志。");
        }else if(send(query,axisNames[axis]+QStringLiteral(" · D9 读取实际限位"))){
            m_angleLimitRequestAxis=axis;
            m_angleLimitWriting=write;
            m_requestedLimitBound=bound;
            m_requestedLimit=input;
            m_angleLimitWriteResult=tt::AngleLimitResult::Success;
            m_angleLimitTimer.start();
            state.angleLimitMessage=QStringLiteral("等待读取主板限位…");
        }else{
            state.angleLimitMessage=write?QStringLiteral("装订已提交，回读请求未发送，请点击「读取限位」核对。"):
                QStringLiteral("回读请求未发送，请查看通信日志。");
        }
    }
    refreshAngleLimits();
}
void MainWindow::ingestAngleLimit(const tt::AngleLimitStatus &data){
    const int axis=int(data.axis)-1;
    if(axis!=0&&axis!=2)return;
    auto &state=m_axes[axis];
    if(state.angleLimit.alarm!=data.alarm&&data.alarm!=tt::AngleLimitAlarm::None){
        log(axisNames[axis]+(data.alarm==tt::AngleLimitAlarm::Lower?QStringLiteral(" · 下限报警"):QStringLiteral(" · 上限报警")));
    }
    state.angleLimit=data;
    state.lastAngleLimit=m_clock.nsecsElapsed()/1e9;
    using Result=tt::AngleLimitResult;
    if(axis==m_angleLimitRequestAxis&&m_angleLimitWriting&&data.requestId==0&&data.result!=Result::Success)
        m_angleLimitWriteResult=data.result;
    if(axis!=m_angleLimitRequestAxis||data.requestId==0||data.requestId!=m_angleLimitRequestId){
        refreshAngleLimits();
        return;
    }
    m_angleLimitTimer.stop();
    m_angleLimitRequestAxis=-1;
    const bool upper=m_requestedLimitBound==tt::AngleLimitBound::Upper;
    const auto flag=upper?tt::AngleLimitUpperEnabled:tt::AngleLimitLowerEnabled;
    const double angle=upper?data.upper:data.lower;
    const bool enabled=(data.flags&flag)!=0;
    const auto result=data.result==Result::Success&&m_angleLimitWriting?m_angleLimitWriteResult:data.result;
    switch(result){
    case Result::Success: {
        if(m_angleLimitWriting){
            const bool matches=enabled==m_requestedLimit.enabled&&
                (!enabled||qRound64(angle*100000.)==qRound64(m_requestedLimit.angle*100000.));
            state.angleLimitMessage=matches?(upper?QStringLiteral("主板回读确认，RAM 中的上限已为所设状态。"):
                QStringLiteral("主板回读确认，RAM 中的下限已为所设状态。")):
                QStringLiteral("所选限位回读与设定不一致，请核对实际状态。");
        }else{
            state.angleLimitMessage=QStringLiteral("已读取所选轴的上下限。");
            state.limitInputs[upper?0:1]={angle,enabled};
            if(axis==m_limitAxis->currentData().toInt()&&m_limitBound->currentData().toInt()==int(m_requestedLimitBound))
                loadAngleLimitInput();
        }
        break;
    }
    case Result::InvalidAxis: state.angleLimitMessage=QStringLiteral("主板不支持该轴限位。");break;
    case Result::InvalidRange: state.angleLimitMessage=QStringLiteral("限位被拒绝：区间无效，或当前位置不在拟装订区间内。");break;
    case Result::NotStopped: state.angleLimitMessage=QStringLiteral("限位被拒绝：请退出当前轴闭环并停稳。");break;
    case Result::FeedbackInvalid: state.angleLimitMessage=QStringLiteral("限位被拒绝：主板编码器反馈无效。");break;
    case Result::Busy: state.angleLimitMessage=QStringLiteral("限位被拒绝：主板忙，请结束采样、导出或保存后重试。");break;
    }
    if(!state.angleLimitMessage.isEmpty())log(axisNames[axis]+QStringLiteral(" · ")+state.angleLimitMessage);
    refreshAngleLimits();
}
void MainWindow::refreshAngleLimits(){
    const bool connected=profile()==tt::Profile::Document&&m_serial.isOpen();
    const bool available=connected&&m_angleLimitRequestAxis<0;
    m_applyAngleLimit->setEnabled(available);
    m_queryAngleLimit->setEnabled(available);
    const double now=m_clock.nsecsElapsed()/1e9;
    QStringList alarms;
    using Alarm=tt::AngleLimitAlarm;
    for(int axis:{0,2}){
        const auto &state=m_axes[axis];
        if(state.lastAngleLimit<0||state.angleLimit.alarm==Alarm::None)continue;
        const bool lower=state.angleLimit.alarm==Alarm::Lower;
        const QString age=connected&&now-state.lastAngleLimit<=2.5?QString():QStringLiteral("（历史）");
        alarms<<QStringLiteral("CH%1 %2报警 %3°%4").arg(axis).arg(lower?QStringLiteral("下限"):QStringLiteral("上限"))
            .arg(display(lower?state.angleLimit.lower:state.angleLimit.upper,5),age);
    }
    m_angleLimitAlarm->setText(alarms.join(QStringLiteral("  |  ")));
    m_angleLimitAlarm->setVisible(profile()==tt::Profile::Document&&!alarms.isEmpty());
    const auto &state=m_axes[m_limitAxis->currentData().toInt()];
    const bool stale=!connected||now-state.lastAngleLimit>2.5;
    for(int side=0;side<2;++side){
        if(state.lastAngleLimit<0){m_limitReadbacks[side]->setText(QStringLiteral("等待回读"));continue;}
        const bool upper=side==0;
        const bool enabled=(state.angleLimit.flags&(upper?tt::AngleLimitUpperEnabled:tt::AngleLimitLowerEnabled))!=0;
        const auto value=enabled?QStringLiteral("有效 · %1°").arg(display(upper?state.angleLimit.upper:state.angleLimit.lower,5)):
            QStringLiteral("无效");
        m_limitReadbacks[side]->setText(stale?value+QStringLiteral("（历史）"):value);
    }
    m_angleLimitFeedback->setText(state.angleLimitMessage.isEmpty()?QStringLiteral("退出所选轴闭环并停稳后装订。"):
        state.angleLimitMessage);
}
void MainWindow::loadProtectionInput(){
    const int type=m_protectionType->currentIndex();
    const auto &input=m_axes[m_limitAxis->currentData().toInt()].protectionInputs[type];
    const QSignalBlocker valueBlock(m_protectionValue),validityBlock(m_protectionValidity);
    m_protectionValidity->setCurrentIndex(m_protectionValidity->findData(input.enabled));
    m_protectionValue->setSuffix(QStringLiteral(" ")+protectionUnits[type]);
    m_protectionValue->setValue(input.value);
    m_protectionValue->setEnabled(input.enabled);
}
void MainWindow::requestProtection(bool write){
    if(profile()!=tt::Profile::Document||!m_serial.isOpen()||m_protectionRequestAxis>=0)return;
    const int axis=m_limitAxis->currentData().toInt(),type=m_protectionType->currentIndex();
    auto &state=m_axes[axis];
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool fresh=m_haveFeedback&&m_latest.hasStatus&&now-m_lastFeedback<=.5&&
        m_feedbackGeneration>=state.requiredFeedbackGeneration;
    if(write&&(!fresh||(m_latest.status[axis]&0x30))){
        state.protectionMessage=QStringLiteral("请退出所选轴闭环并停稳后装订。");
    }else if(write&&(m_exporting||m_mechanicalZeroAxis==axis||(m_angleLimitRequestAxis==axis&&m_angleLimitWriting)||
                     (m_directionRequestAxis==axis&&m_directionKind!=tt::DirectionKind::Query)||
                     m_waiting||!m_queue.isEmpty()||m_serial.bytesToWrite()>0)){
        state.protectionMessage=QStringLiteral("请等当前装订、串口发送或采样导出完成。");
    }else{
        const ProtectionInput input{m_protectionValue->value(),m_protectionValidity->currentData().toBool()};
        if(++m_protectionRequestId==0)++m_protectionRequestId;
        const auto setup=write?tt::buildProtectionThreshold(axis+1,input.enabled,tt::ProtectionType(type+1),input.value):QByteArray();
        const auto query=tt::buildProtectionQuery(axis+1,m_protectionRequestId);
        const auto name=axisNames[axis]+QStringLiteral(" · ");
        if(write&&setup.isEmpty()){
            state.protectionMessage=QStringLiteral("请输入 0 到 1000 之间的有效阈值。");
        }else if(write&&!send(setup,name+QStringLiteral("C4 装订")+protectionNames[type])){
            state.protectionMessage=QStringLiteral("装订请求未发送，请查看通信日志。");
        }else if(send(query,name+QStringLiteral("DB 读取防护阈值"))){
            m_protectionRequestAxis=axis;m_protectionWriting=write;m_requestedProtection=type;
            m_requestedProtectionInput=input;m_protectionWriteResult=tt::ProtectionResult::Success;
            m_protectionTimer.start();state.protectionMessage=QStringLiteral("等待读取主板防护阈值…");
        }else{
            state.protectionMessage=write?QStringLiteral("装订已提交，请点击「读取阈值」核对。"):
                QStringLiteral("回读请求未发送，请查看通信日志。");
        }
    }
    refreshProtection();
}
void MainWindow::ingestProtection(const tt::ProtectionStatus &data){
    const int axis=int(data.axis)-1;
    if(axis!=0&&axis!=2)return;
    auto &state=m_axes[axis];
    const QString alarm=protectionAlarmText(data);
    if(state.protection.alarm!=data.alarm&&!alarm.isEmpty())log(axisNames[axis]+QStringLiteral(" · ")+alarm);
    state.protection=data;state.lastProtection=m_clock.nsecsElapsed()/1e9;
    using Result=tt::ProtectionResult;
    if(axis==m_protectionRequestAxis&&m_protectionWriting&&data.requestId==0&&data.result!=Result::Success)
        m_protectionWriteResult=data.result;
    if(axis!=m_protectionRequestAxis||data.requestId==0||data.requestId!=m_protectionRequestId){refreshProtection();return;}

    m_protectionTimer.stop();m_protectionRequestAxis=-1;
    const int type=m_requestedProtection;
    const bool enabled=(data.flags&(1u<<type))!=0;
    const double value=data.threshold[type];
    const auto result=data.result==Result::Success&&m_protectionWriting?m_protectionWriteResult:data.result;
    switch(result){
    case Result::Success:
        if(m_protectionWriting){
            const bool matches=enabled==m_requestedProtectionInput.enabled&&
                (!enabled||qRound64(value*100.)==qRound64(m_requestedProtectionInput.value*100.));
            state.protectionMessage=matches?QStringLiteral("主板回读确认，%1阈值已为所设状态。").arg(protectionNames[type]):
                QStringLiteral("所选阈值回读与设定不一致，请核对实际状态。");
        }else{
            state.protectionInputs[type]={value,enabled};
            if(axis==m_limitAxis->currentData().toInt()&&type==m_protectionType->currentIndex())loadProtectionInput();
            state.protectionMessage=QStringLiteral("已读取所选轴的三类防护阈值。");
        }
        break;
    case Result::InvalidAxis: state.protectionMessage=QStringLiteral("主板不支持该轴防护阈值。");break;
    case Result::InvalidRange: state.protectionMessage=QStringLiteral("阈值被拒绝：参数超出范围。");break;
    case Result::NotStopped: state.protectionMessage=QStringLiteral("阈值被拒绝：请退出所选轴闭环并停稳。");break;
    case Result::FeedbackInvalid: state.protectionMessage=QStringLiteral("阈值被拒绝：主板反馈无效。");break;
    case Result::Busy: state.protectionMessage=QStringLiteral("主板忙，请结束采样、导出或保存后重试。");break;
    }
    log(axisNames[axis]+QStringLiteral(" · ")+state.protectionMessage);
    refreshProtection();
}
void MainWindow::refreshProtection(){
    const bool connected=profile()==tt::Profile::Document&&m_serial.isOpen();
    const bool available=connected&&m_protectionRequestAxis<0;
    m_applyProtection->setEnabled(available);m_queryProtection->setEnabled(available);
    const double now=m_clock.nsecsElapsed()/1e9;
    QStringList alarms;
    for(int axis:{0,2}){
        const auto &state=m_axes[axis];
        QString alarm=protectionAlarmText(state.protection);
        if(state.lastProtection<0||alarm.isEmpty())continue;
        if(!connected||now-state.lastProtection>2.5)alarm+=QStringLiteral("（历史）");
        alarms<<QStringLiteral("CH%1 %2").arg(axis).arg(alarm);
    }
    m_protectionAlarm->setText(alarms.join(QStringLiteral("  |  ")));
    m_protectionAlarm->setVisible(profile()==tt::Profile::Document&&!alarms.isEmpty());
    const auto &state=m_axes[m_limitAxis->currentData().toInt()];
    for(int type=0;type<3;++type){
        if(state.lastProtection<0){m_protectionReadbacks[type]->setText(QStringLiteral("等待回读"));continue;}
        QString value=state.protection.flags&(1u<<type)?QStringLiteral("有效 · %1 %2").arg(display(state.protection.threshold[type],2),protectionUnits[type]):QStringLiteral("无效");
        if(!connected||now-state.lastProtection>2.5)value+=QStringLiteral("（历史）");
        m_protectionReadbacks[type]->setText(value);
    }
    m_protectionFeedback->setText(state.protectionMessage.isEmpty()?
        QStringLiteral("超过已启用的阈值会让该轴停车。装订前请退出闭环并停稳。"):state.protectionMessage);
}
void MainWindow::loadDirectionInput(){
    const auto &state=m_axes[m_limitAxis->currentData().toInt()];
    const int type=m_directionType->currentIndex();
    auto selected=state.directionInputs[type];
    if(selected==tt::Direction::Unknown&&state.haveDirections)
        selected=type==0?state.directions.da:state.directions.measurement;
    const QSignalBlocker block(m_directionPolarity);
    m_directionPolarity->setCurrentIndex(m_directionPolarity->findData(int(selected)));
}
void MainWindow::requestDirection(bool write){
    if(profile()!=tt::Profile::Document||!m_serial.isOpen()||m_directionRequestAxis>=0)return;
    const int axis=m_limitAxis->currentData().toInt();
    auto &state=m_axes[axis];
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool fresh=m_haveFeedback&&m_latest.hasStatus&&now-m_lastFeedback<=.5&&
        m_feedbackGeneration>=state.requiredFeedbackGeneration;
    if(write&&(!fresh||(m_latest.status[axis]&0x30))){
        state.directionMessage=QStringLiteral("请退出所选轴闭环并停稳后装订。");
    }else if(write&&(m_exporting||m_mechanicalZeroAxis==axis||(m_angleLimitRequestAxis==axis&&m_angleLimitWriting)||
                     (m_protectionRequestAxis==axis&&m_protectionWriting)||m_waiting||!m_queue.isEmpty()||m_serial.bytesToWrite()>0)){
        state.directionMessage=QStringLiteral("请等当前装订、串口发送或采样导出完成。");
    }else{
        using Kind=tt::DirectionKind;
        const auto kind=!write?Kind::Query:(m_directionType->currentIndex()==0?Kind::DaOutput:Kind::Measurement);
        const auto sign=tt::Direction(m_directionPolarity->currentData().toInt());
        if(++m_directionRequestId==0)++m_directionRequestId;
        const auto setup=write?tt::buildDirectionConfig(axis+1,kind,sign):QByteArray();
        const auto query=tt::buildDirectionQuery(axis+1,m_directionRequestId);
        const auto name=axisNames[axis]+QStringLiteral(" · ");
        if(write&&setup.isEmpty()){
            state.directionMessage=QStringLiteral("请选择正向或反向。");
        }else if(write&&!send(setup,name+QStringLiteral("装订方向"))){
            state.directionMessage=QStringLiteral("装订请求未发送，请查看通信日志。");
        }else if(send(query,name+QStringLiteral("读取 DA 与测角方向"))){
            m_directionRequestAxis=axis;m_directionKind=kind;m_requestedDirection=sign;
            m_directionWriteResult=tt::DirectionResult::Success;
            m_directionTimer.start();state.directionMessage=QStringLiteral("等待读取主板方向…");
        }else{
            state.directionMessage=write?QStringLiteral("装订已提交，请点击「读取方向」核对。"):
                QStringLiteral("回读请求未发送，请查看通信日志。");
        }
    }
    refreshDirections();
}
void MainWindow::ingestDirection(const tt::DirectionStatus &data){
    const int axis=int(data.axis)-1;
    if(axis!=0&&axis!=2)return;
    auto &state=m_axes[axis];
    using Result=tt::DirectionResult;
    using Kind=tt::DirectionKind;
    const bool confirms=axis==m_directionRequestAxis&&data.operation==Kind::Query&&
        data.requestId!=0&&data.requestId==m_directionRequestId;
    const bool reportsMeasurement=data.operation==Kind::Measurement&&data.requestId==0&&data.result==Result::Success;
    const bool verifiedMeasurement=confirms&&m_directionKind==Kind::Measurement&&data.result==Result::Success&&
        m_directionWriteResult==Result::Success&&data.measurement==m_requestedDirection;
    const bool changed=state.haveDirections?state.directions.measurement!=data.measurement:
        reportsMeasurement||verifiedMeasurement;
    if(changed){
        rebaseAxisDisplay(axis,0.);
        state.parkPositionInputOnFeedback=true;
    }
    state.directions=data;state.haveDirections=true;
    if(axis==m_directionRequestAxis&&data.operation==m_directionKind&&m_directionKind!=Kind::Query&&data.requestId==0)
        m_directionWriteResult=data.result;
    if(confirms){
        m_directionTimer.stop();m_directionRequestAxis=-1;
    m_directionProbeText.fill(QString());m_directionProbeState.fill(0);
        const auto result=data.result==Result::Success&&m_directionKind!=Kind::Query?m_directionWriteResult:data.result;
        switch(result){
        case Result::Success:
            if(m_directionKind==Kind::Query){
                state.directionInputs={{data.da,data.measurement}};
                state.directionMessage=QStringLiteral("已读取 DA 与测角方向。");
            }else{
                const auto actual=m_directionKind==Kind::DaOutput?data.da:data.measurement;
                state.directionMessage=actual==m_requestedDirection?QStringLiteral("主板回读确认，所选方向已生效，当前为 RAM 参数。"):
                    QStringLiteral("回读方向与设定不一致，请核对实际值。");
            }
            break;
        case Result::InvalidAxis: state.directionMessage=QStringLiteral("主板不支持该轴方向装订。");break;
        case Result::InvalidDirection: state.directionMessage=QStringLiteral("主板拒绝该方向值。");break;
        case Result::NotStopped: state.directionMessage=QStringLiteral("请让所选轴退出闭环并停稳后重试。");break;
        case Result::FeedbackInvalid: state.directionMessage=QStringLiteral("主板反馈无效，请核对编码器后重试。");break;
        case Result::Busy: state.directionMessage=QStringLiteral("请结束采样、导出或保存后重试。");break;
        case Result::LimitsActive: state.directionMessage=QStringLiteral("请先停用该轴角度限位，切换测角方向后重新装订限位。");break;
        }
        log(axisNames[axis]+QStringLiteral(" · ")+state.directionMessage);
    }
    if(axis==m_limitAxis->currentData().toInt())loadDirectionInput();
    refreshDirections();
}
void MainWindow::requestDirectionProbe(){
    requestDirectionProbeForAxis(m_limitAxis->currentData().toInt());
}
void MainWindow::requestDirectionProbeForAxis(int axis){
    if(profile()!=tt::Profile::Document||!m_serial.isOpen()||(axis!=0&&axis!=2))return;
    const double now=m_clock.nsecsElapsed()/1e9;
    const bool fresh=m_haveFeedback&&m_latest.hasStatus&&now-m_lastFeedback<=.5&&
        m_feedbackGeneration>=m_axes[axis].requiredFeedbackGeneration;
    if(!fresh||(m_latest.status[axis]&0x30)){
        m_directionProbeState[axis]=5;
        m_directionProbeText[axis]=QStringLiteral("请先退出所选轴闭环并停稳后再执行安全方向自检。");
        log(axisNames[axis]+QStringLiteral(" · ")+m_directionProbeText[axis]);
        refreshDirections();return;
    }
    if(++m_directionRequestId==0)++m_directionRequestId;
    const auto frame=tt::buildDirectionProbe(axis+1,1,m_directionRequestId);
    if(send(frame,axisNames[axis]+QStringLiteral(" 安全低电压方向自检"))){
        m_directionProbeState[axis]=1;
        m_directionProbeText[axis]=QStringLiteral("正在执行安全低电压方向自检（≤0.8V，位移达 0.35° 立即归零停机）…");
    }
    refreshDirections();
}
void MainWindow::ingestDirectionProbe(const tt::DirProbeStatus &data){
    const int axis=data.axis;
    if(axis!=0&&axis!=2)return;
    m_directionProbeState[axis]=data.state;
    QString insNote;
    if(data.insDir==1||data.insDir==2){
        m_dualRollHold[axis].direction=data.insDir;
        const QString attName=m_dualRollHold[axis].attitude==tt::RollHoldPitch?QStringLiteral("俯仰"):QStringLiteral("横滚");
        insNote=QStringLiteral("；惯导安装方向已自动识别为「CH%1 正向使%2角%3」（保存稳台参数到 Flash 后上电自动记忆）")
            .arg(axis).arg(attName,data.insDir==1?QStringLiteral("增大"):QStringLiteral("减小"));
        if(axis==rollHoldAxis()){
            updateRollHoldAxis(axis);
            refreshRollHold(m_clock.nsecsElapsed()/1e9);
        }
    }
    switch(data.state){
    case 1:
        m_directionProbeText[axis]=QStringLiteral("正在执行安全低电压方向自检…");
        break;
    case 2:
        m_directionProbeText[axis]=QStringLiteral("自检通过（负反馈正常）：输出 +%1 V，编码器同向位移 %2°（%3 ms），可安全投入闭环%4。")
            .arg(data.peakV,0,'f',2).arg(data.deltaDeg,0,'f',2).arg(data.elapsedMs).arg(insNote);
        break;
    case 3:
        m_directionProbeText[axis]=QStringLiteral("方向相反！输出 +%1 V，编码器反向位移 %2°（%3 ms）。禁止直接投入闭环！请将「测角输出 (C9)」或「DA 输出 (C8)」翻转为相反方向，复测通过后再保存 Flash%4。")
            .arg(data.peakV,0,'f',2).arg(data.deltaDeg,0,'f',2).arg(data.elapsedMs).arg(insNote);
        break;
    case 4:
        m_directionProbeText[axis]=QStringLiteral("自检超时未检测到足够位移（峰值 +%1 V，位移 %2°），请确认电机驱动已上电且未锁死。")
            .arg(data.peakV,0,'f',2).arg(data.deltaDeg,0,'f',2);
        break;
    case 5:
        m_directionProbeText[axis]=QStringLiteral("主板拒绝自检：请先退出闭环并确保所选轴停稳。");
        break;
    case 6:
        m_directionProbeText[axis]=QStringLiteral("安全方向自检已中止（输出已归零）。");
        break;
    default:
        m_directionProbeText[axis].clear();
        break;
    }
    if(data.state>=2)log(axisNames[axis]+QStringLiteral(" · ")+m_directionProbeText[axis]);
    refreshDirections();
}
void MainWindow::refreshDirections(){
    const bool connected=profile()==tt::Profile::Document&&m_serial.isOpen();
    const bool available=connected&&m_directionRequestAxis<0;
    const int axis=m_limitAxis->currentData().toInt();
    m_queryDirection->setEnabled(available);
    m_applyDirection->setEnabled(available&&m_directionPolarity->currentIndex()>=0);
    m_probeDirection->setEnabled(available&&m_directionProbeState[axis]!=1);
    const auto &state=m_axes[axis];
    const auto history=connected||!state.haveDirections?QString():QStringLiteral("（历史）");
    m_directionReadbacks[0]->setText(directionName(state.directions.da)+history);
    m_directionReadbacks[1]->setText(directionName(state.directions.measurement)+history);
    const bool blocked=state.haveDirections&&state.directions.rearmBlocked;
    m_directionPairStatus->setText(!state.haveDirections?QString():blocked?
        QStringLiteral("方向未配对，本轴禁止重新使能。")+history:QStringLiteral("方向配对正常。")+history);
    setStyleIfChanged(m_directionPairStatus,blocked?QStringLiteral("color:#b0302a;font-weight:700"):QString());
    m_directionProbeStatus->setText(m_directionProbeText[axis]);
    m_directionProbeStatus->setVisible(!m_directionProbeText[axis].isEmpty());
    const int ps=m_directionProbeState[axis];
    setStyleIfChanged(m_directionProbeStatus,ps==2?QStringLiteral("color:#176b50;font-weight:700"):
        (ps==3?QStringLiteral("color:#b0302a;font-weight:700"):QStringLiteral("color:#a54d28")));
    m_directionFeedback->setText(state.directionMessage.isEmpty()?
        QStringLiteral("所选轴停稳并退出闭环后可装订。DA 输出与测角输出可独立装订正向/反向并保存到 Flash，投入闭环前请确认物理负反馈方向一致。"):
        state.directionMessage);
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
    setStyleIfChanged(m_actualValues,fresh?"color:#176b50":"color:#a54d28");
    m_i->setEnabled(m_pidLoop->currentIndex()==0||direct);
    m_pidLoop->setItemText(1,direct?QStringLiteral("位置直驱PID（V）"):QStringLiteral("位置环"));
    m_pidInfo->setText(direct?QStringLiteral("CH0直驱试验：P为V/°，I为V/(°·s)，D为V/(°/s)，I参与计算。先读实际参数并复制；退出CH0闭环后用D3选择器3发送。旧位置PID及Flash保存被固件拒绝。DA试验限幅±1V，位置指令速度上限50°/s，上电默认1°/s；上限不代表实测性能。"):
        m_pidLoop->currentIndex()==1?QStringLiteral("位置环 I 预留。"):QString());
    m_pidInfo->setVisible(!m_pidInfo->text().isEmpty());
    if(direct)m_actualValues->setText(m_actualValues->text().replace(QStringLiteral("（预留）"),QStringLiteral("（直驱有效）")));
    if(!fresh)m_pidPendingStatus->setText(QStringLiteral("等待当前轴新鲜回读；输入框仅为待发送值。"));
    else{const int base=m_pidLoop->currentIndex()==0?0:3;const bool same=std::abs(m_p->value()-d.value[base])<1.e-6&&std::abs(m_i->value()-d.value[base+1])<1.e-6&&std::abs(m_d->value()-d.value[base+2])<1.e-6;
        m_pidPendingStatus->setText(same?QStringLiteral("输入值与当前主板回读一致（RAM参数）。"):QStringLiteral("输入值与主板回读不同；请发送后再核对，不能据输入框判断生效。"));setStyleIfChanged(m_pidPendingStatus,same?"color:#176b50":"color:#a45b1b");}
    if(m_exporting)m_captureStatus->setText(QStringLiteral("正在导出 CH%1 · 采样ID %2 · %3/%4 点").arg(m_exportAxis).arg(m_exportId).arg(m_exportNext).arg(m_exportTotal));
    else if(s.lastActual<0)m_captureStatus->setText(QStringLiteral("采样状态：等待D4回读"));
    else {const QStringList states={QStringLiteral("空闲"),QStringLiteral("环形采样/等待触发"),QStringLiteral("触发后采样"),QStringLiteral("已冻结")};
        m_captureStatus->setText(QStringLiteral("共享采样缓冲：%1 · CH%2 · ID %3 · %4/2048 点%5").arg(states.value(d.captureState)).arg(d.captureAxis==255?QStringLiteral("—"):QString::number(d.captureAxis)).arg(d.captureId).arg(d.captureCount).arg(fresh?QString():QStringLiteral("（历史状态）")));}
}
void MainWindow::addCalibrationFlashSave(QLayout *layout,int operation,const QString &text,const char *objectName){
    auto *save=button(text,layout);
    save->setObjectName(objectName);
    save->setEnabled(false);
    m_calibrationFlashSave[operation-SaveZero]=save;
    connect(save,&QPushButton::clicked,this,[this,operation]{requestPidStorage(operation,operation==SaveZero?m_selectedAxis:m_limitAxis->currentData().toInt());});
}
QString MainWindow::flashSaveBlockReason(int operation,int axis) const{
    if(profile()!=tt::Profile::Document||(!m_demo&&!m_serial.isOpen()))
        return QStringLiteral("请先连接配套二进制固件。");
    if(m_pidStorePending)return QStringLiteral("正在等待上一项 Flash 操作。");
    if(m_pidStoreUncertain)return QStringLiteral("请先读取 CH%1 的 Flash 状态，确认上次保存结果。").arg(m_pidStoreAxis);
    const auto &store=operation==SaveRollHold?m_rollHoldFlashStores[axis]:m_pidStores[axis];
    if(store.received<0)return QStringLiteral("请先读取所选轴的 Flash 状态。");
    if(operation==SaveRollHold&&store.data.format<3)return QStringLiteral("当前主板固件不支持保存稳台参数。");
    if(operation==SaveRollHold&&store.data.busy)return QStringLiteral("主板正在保存，请重新读取稳台 Flash 状态。");
    if(store.data.format<2)return QStringLiteral("请更新主板固件以使用分项保存。");
    if(store.data.health==4)return flashResults.at(6);
    if(operation==SavePid&&directPositionCandidate(axis))
        return QStringLiteral("直驱试验 PID 在 RAM 生效。");
    if(m_exporting)return QStringLiteral("请先结束采样导出。");
    const double now=m_clock.nsecsElapsed()/1e9;
    if(!m_haveFeedback||!m_latest.hasStatus||now-m_lastFeedback>.5)
        return QStringLiteral("请等待新鲜状态反馈。");
    for(int a:{0,2}){
        const auto &state=m_axes[a];
        if(state.lastActual<0||now-state.lastActual>2||state.actual.enabled||
           (m_latest.status[a]&0x30)||state.actual.captureState==1||state.actual.captureState==2)
            return QStringLiteral("请等待两轴状态回读，并让两轴退出闭环、停稳且结束采样。");
    }
    if(operation==SaveRollHold){
        const auto &status=m_rollHoldDual?m_dualRollHold[axis].status:m_rollHold;
        const double received=m_rollHoldDual?m_dualRollHold[axis].received:m_lastRollHold;
        const auto &tuning=m_rollHoldTuning[axis];
        if(status.axis!=axis||received<0||now-received>RollHoldStatusMaxAge||!tuning.initialized||
           !tuning.revisionKnown||tuning.confirmedRevision!=m_axes[axis].actual.revision||tuning.requested>=0)
            return QStringLiteral("请等待本轴稳台参数与 RAM 版本回读。");
        if(rollHoldTuningForVersion(tuning.draft,status.protocolVersion)!=status.tuning)
            return QStringLiteral("有尚未应用的稳台参数，请先应用并确认回读。");
    }
    if(axis==m_mechanicalZeroAxis||(axis==m_angleLimitRequestAxis&&m_angleLimitWriting)||
       (axis==m_protectionRequestAxis&&m_protectionWriting)||
       (axis==m_directionRequestAxis&&m_directionKind!=tt::DirectionKind::Query))
        return QStringLiteral("请等待所选轴装订回读完成。");
    return {};
}
void MainWindow::requestPidStorage(int operation,int axis,FlashQuery query){
    if((axis!=0&&axis!=2)||operation<QueryFlash||operation>SaveRollHold)return;
    if(profile()!=tt::Profile::Document||m_pidStorePending){
        log(QStringLiteral("Flash 保存需要配套二进制固件。每次处理一条保存或查询请求。"));
        return;
    }
    const auto &actual=m_axes[axis].actual;
    if(operation==QueryFlash){
        if(m_pidStoreUncertain&&axis!=m_pidStoreAxis){
            log(QStringLiteral("请先读取 CH%1 的 Flash 状态，确认上次保存结果。").arg(m_pidStoreAxis));
            return;
        }
    }else{
        const auto reason=flashSaveBlockReason(operation,axis);
        if(!reason.isEmpty()){log(reason);return;}
        if(operation==SavePid){
            const int base=m_pidLoop->currentIndex()==0?0:3;
            if(std::abs(m_p->value()-actual.value[base])>1.e-6||std::abs(m_i->value()-actual.value[base+1])>1.e-6||
               std::abs(m_d->value()-actual.value[base+2])>1.e-6){
                log(QStringLiteral("输入与实际回读不同。请先发送并确认，或复制实际值后再保存。"));
                return;
            }
        }
    }
    const quint32 token=++m_pidStoreToken;
    const bool queryRollHold=operation==QueryFlash&&query!=FlashQuery::Standard;
    const auto bytes=tt::buildPidStorage(axis+1,operation,token,operation==QueryFlash?0:actual.revision,
        query==FlashQuery::RollHold);
    const auto description=queryRollHold?QStringLiteral("读取稳台 Flash 状态"):
        operation==QueryFlash?QStringLiteral("读取 Flash 状态"):
        QStringLiteral("保存%1到 Flash").arg(flashSections.at(operation));
    if(send(bytes,axisNames[axis]+QStringLiteral(" · ")+description)){
        m_pidStorePending=true;m_pidStoreAxis=axis;m_pidStoreOperation=operation;
        m_pidStoreQueryKind=query;
        m_pidStoreTimer.start(query==FlashQuery::RollHold?1500:10000);refreshPidStorage();
    }
}
void MainWindow::ingestPidStorage(const tt::PidStorageStatus &d){
    if(d.token!=m_pidStoreToken||d.axis!=m_pidStoreAxis||d.operation!=m_pidStoreOperation||(!m_pidStorePending&&!m_pidStoreUncertain)){
        log(QStringLiteral("忽略轴号、类别或令牌不匹配的 Flash 应答。"));return;
    }
    m_pidStoreTimer.stop();m_pidStorePending=false;
    auto &store=d.operation==SaveRollHold||m_pidStoreQueryKind!=FlashQuery::Standard?
        m_rollHoldFlashStores[d.axis]:m_pidStores[d.axis];
    store.data=d;store.received=m_clock.nsecsElapsed()/1e9;
    if(!d.busy)m_pidStoreUncertain=false;
    const auto action=d.operation==QueryFlash?QStringLiteral("读取 Flash 状态"):flashSections.at(d.operation);
    const auto result=d.operation==QueryFlash&&d.result==0?QStringLiteral("完成"):flashResults.value(d.result);
    log(QStringLiteral("%1 · %2 · %3。保存版本 %4，令牌 %5")
        .arg(axisNames[d.axis],action,result).arg(d.generation).arg(d.token));
    refreshPidStorage();
}
void MainWindow::refreshRollHoldFlash(){
    const int axis=m_selectedAxis;
    const bool connected=(m_serial.isOpen()||m_demo)&&profile()==tt::Profile::Document;
    m_queryRollHoldFlash->setEnabled(connected&&!m_pidStorePending&&(!m_pidStoreUncertain||m_pidStoreAxis==axis));
    const QString block=flashSaveBlockReason(SaveRollHold,axis);
    m_saveRollHoldFlash->setEnabled(block.isEmpty());
    m_saveRollHoldFlash->setToolTip(block);

    const auto &store=m_rollHoldFlashStores[axis];
    const auto &data=store.data;
    QString status;
    if(m_pidStoreAxis==axis&&m_pidStorePending&&
       (m_pidStoreOperation==SaveRollHold||m_pidStoreQueryKind!=FlashQuery::Standard)){
        status=m_pidStoreOperation==SaveRollHold?QStringLiteral("正在保存 CH%1 稳台参数。").arg(axis):
            QStringLiteral("正在读取 CH%1 稳台 Flash。").arg(axis);
    }else if(m_pidStoreAxis==axis&&m_pidStoreUncertain&&
             (m_pidStoreOperation==SaveRollHold||m_pidStoreQueryKind!=FlashQuery::Standard)){
        status=QStringLiteral("CH%1 稳台保存结果未确认，请读取稳台 Flash。").arg(axis);
    }else if(store.received<0||!connected){
        status=QStringLiteral("CH%1 稳台 Flash 待回读。").arg(axis);
    }else if(data.format<3){
        status=QStringLiteral("当前主板固件不支持保存稳台参数。");
    }else if(data.health==4){
        status=flashResults.at(6);
    }else{
        constexpr quint8 section=1u<<(SaveRollHold-1);
        const bool saved=data.savedSections&section;
        const bool loaded=data.loadedSections&section;
        status=QStringLiteral("CH%1 · %2 · 保存版本 %3\n%4")
            .arg(axis).arg(saved?QStringLiteral("已保存"):QStringLiteral("无稳台记录")).arg(data.generation)
            .arg(loaded?QStringLiteral("本次启动从 Flash 加载。"):QStringLiteral("本次启动使用默认稳台参数。"));
        if(data.operation==SaveRollHold)status.prepend(flashResults.value(data.result)+QLatin1Char('\n'));
    }
    m_rollHoldFlashStatus->setText(status);
    m_rollHoldFlashStatus->setToolTip(status);
}
QString MainWindow::flashStorageStatus(int axis,bool calibration) const{
    if(m_pidStorePending){
        if(m_pidStoreOperation==QueryFlash)return QStringLiteral("正在读取 CH%1 的 Flash 状态。").arg(m_pidStoreAxis);
        return QStringLiteral("正在保存 CH%1 的%2到 Flash。").arg(m_pidStoreAxis).arg(flashSections.at(m_pidStoreOperation));
    }
    if(m_pidStoreUncertain)
        return QStringLiteral("CH%1 保存结果未确认。请读取该轴 Flash 状态。").arg(m_pidStoreAxis);
    const auto &store=m_pidStores[axis];
    const auto &d=store.data;
    if(store.received<0)return QStringLiteral("CH%1 尚未读取 Flash 状态。").arg(axis);
    const QStringList health={QStringLiteral("记录有效"),QStringLiteral("无保存记录"),QStringLiteral("记录无效，启动用默认值"),
        QStringLiteral("读取异常，已检查备用记录"),QStringLiteral("不支持当前 Flash 配置")};
    auto text=QStringLiteral("CH%1 · Flash %2 · 保存版本 %3").arg(axis).arg(health.value(d.health)).arg(d.generation);
    if(d.format<2)text+=QStringLiteral("\n分项保存需要更新主板固件。");
    if(calibration&&d.format>=2){
        const auto sectionNames=[](quint8 mask){
            QStringList names;
            for(int op=SaveZero;op<=SaveDirections;++op)if(mask&(1u<<(op-1)))names<<flashSections.at(op);
            return names.isEmpty()?QStringLiteral("无"):names.join(QStringLiteral("、"));
        };
        text+=QStringLiteral("\n已保存 %1。本次加载 %2。").arg(sectionNames(d.savedSections),sectionNames(d.loadedSections));
    }else if(!calibration){
        const bool loaded=d.format>=2?(d.loadedSections&1u):(d.loadedMask&(1u<<axis));
        text+=loaded?QStringLiteral("\n本次启动 PID 从 Flash 加载。"):QStringLiteral("\n本次启动 PID 使用源码默认值。");
    }
    if(d.operation!=QueryFlash&&((d.operation!=SavePid)==calibration))
        text.prepend(QStringLiteral("%1 · %2\n").arg(flashSections.at(d.operation),flashResults.value(d.result)));
    if(!calibration&&directPositionCandidate(axis))
        text.prepend(QStringLiteral("CH0 直驱试验 PID 在 RAM 生效。下方 Flash 记录属于原串级控制。\n"));
    return text;
}
void MainWindow::refreshPidStorage(){
    refreshRollHoldFlash();
    const int calibrationAxis=m_limitAxis->currentData().toInt();
    const auto canQuery=[this](int axis){
        return !m_pidStorePending&&(!m_pidStoreUncertain||axis==m_pidStoreAxis)&&profile()==tt::Profile::Document;
    };
    const auto refreshSave=[this](QPushButton *save,int operation,int axis){
        const auto reason=flashSaveBlockReason(operation,axis);
        save->setEnabled(reason.isEmpty());
        save->setToolTip(reason);
    };
    m_pidStoreQuery->setEnabled(canQuery(m_selectedAxis));
    m_calibrationFlashQuery->setEnabled(canQuery(calibrationAxis));
    refreshSave(m_pidStoreSave,SavePid,m_selectedAxis);
    for(int op=SaveZero;op<=SaveDirections;++op)refreshSave(m_calibrationFlashSave[op-SaveZero],op,op==SaveZero?m_selectedAxis:calibrationAxis);
    m_pidStoreStatus->setText(flashStorageStatus(m_selectedAxis,false));
    m_calibrationFlashStatus->setText(flashStorageStatus(calibrationAxis,true));
    const char *style=m_pidStoreUncertain?"color:#b54728":"color:#47617a";
    setStyleIfChanged(m_pidStoreStatus,style);
    setStyleIfChanged(m_calibrationFlashStatus,style);
    const auto &store=m_pidStores[m_selectedAxis];
    const auto &d=store.data;
    const bool saved=d.format>=2?(d.savedSections&1u):(d.savedMask&(1u<<m_selectedAxis));
    if(store.received>=0&&saved)m_pidStoreValues->setText(QStringLiteral("Flash 速度 PID %1 / %2 / %3\nFlash 位置 PID %4 / %5（I 预留） / %6")
        .arg(display(d.pid[0])).arg(display(d.pid[1])).arg(display(d.pid[2])).arg(display(d.pid[3])).arg(display(d.pid[4])).arg(display(d.pid[5])));
    else m_pidStoreValues->clear();
}
void MainWindow::captureAction(int op){
    const auto &s=m_axes[m_selectedAxis];const auto &d=s.actual;
    if(m_exporting){log(QStringLiteral("导出中，先取消导出再操作采样。"));return;}
    if(profile()!=tt::Profile::Document||s.lastActual<0||m_clock.nsecsElapsed()/1e9-s.lastActual>2){log(QStringLiteral("需要新鲜的D4回读才能操作采样。"));return;}
    if(op!=0&&(d.captureAxis!=m_selectedAxis||!d.captureState)){log(QStringLiteral("当前轴没有可操作的采样；请查看采样轴。"));return;}
    const int mode=op==0?m_captureMode->currentData().toInt():tt::CaptureManual;
    if(mode==tt::CaptureCh0Hold&&m_selectedAxis!=0){log(QStringLiteral("请切到横滚 CH0，再准备保持异常采样。"));return;}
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
    if(d.first==0){
        m_exportMetadata=d;
        const QByteArray common="index,axis,capture_id,revision,tick_ms,relative_s,trigger_index,shape,raw_position,angle_deg,sample_seq,flags";
        const QByteArray fields=d.ins?
            ",ins_present,ins_sequence,ins_navigation_status,stabilization_active,axis_enabled,controls_pitch,ins_roll_deg,ins_pitch_deg,gyro_x_dps,gyro_y_dps,gyro_z_dps,attitude_command_dps,filtered_velocity_dps,output_V,velocity_ramp_dps,ins_age_ms\n":
            ",command_dps,raw_velocity_dps,filtered_velocity_dps,p_V,i_candidate_V,d_V,unclamped_V,output_V,command_acc_dps2,target_dps,velocity_kp,velocity_ki,velocity_kd,position_kp,position_ki,position_kd,velocity_acc,velocity_jerk,lpf_alpha,position_vmax,position_acc,position_dec,position_jerk,velocity_i_limit_V,direct_position,reference_position_deg\n";
        const auto header=common+fields;
        if(m_captureFile.write(header)!=header.size()){finishCaptureExport(QStringLiteral("采样文件写入失败。"));return;}
    }else if(d.revision!=m_exportMetadata.revision||d.oldestTick!=m_exportMetadata.oldestTick||
             d.trigger!=m_exportMetadata.trigger||d.shape!=m_exportMetadata.shape||d.ins!=m_exportMetadata.ins){
        finishCaptureExport(QStringLiteral("采样会话元数据发生变化，取消导出。"));return;
    }
    m_captureTimer.stop();
    for(int j=0;j<d.samples.size();++j){const auto &r=d.samples[j];QByteArray line=QByteArray::number(d.first+j)+","+QByteArray::number(d.axis)+","+QByteArray::number(d.id)+","+QByteArray::number(d.revision)+","+QByteArray::number(r.tick)+","+QByteArray::number((d.first+j)*.001,'f',3)+","+QByteArray::number(d.trigger==65535?-1:int(d.trigger))+","+QByteArray::number(d.shape)+","+QByteArray::number(r.rawPosition)+","+QByteArray::number(r.rawPosition*(360./33554432.),'f',9)+","+QByteArray::number(r.sequence)+","+QByteArray::number(r.flags);
        if(d.ins){
            const bool present=r.flags&8u;
            line+=","+QByteArray::number(int(present))+","+(present?QByteArray::number(r.flags>>8):QByteArray());
            line+=","+(present?QByteArray::number(r.flags&7u):QByteArray());
            for(const unsigned mask:{16u,32u,64u})line+=","+QByteArray::number(int(bool(r.flags&mask)));
            for(int k=0;k<10;++k){
                const bool needsIns=k<5||k==9;
                line+=","+(needsIns&&!present?QByteArray():QByteArray::number(r.value[k],'g',10));
            }
        }else{
            const bool direct=(r.flags&128u)!=0;
            for(int k=0;k<10;++k)line+=","+(direct&&k==9?QByteArray():QByteArray::number(r.value[k],'g',10));
            for(double v:m_exportMetadata.parameters)line+=","+QByteArray::number(v,'g',10);
            line+=direct?",1,"+QByteArray::number(r.value[9],'g',10):QByteArray(",0,");
        }
        line+='\n';
        if(m_captureFile.write(line)!=line.size()){finishCaptureExport(QStringLiteral("采样CSV写入失败，取消导出。"));return;}}
    m_exportNext=quint16(d.first+d.samples.size());m_exportRetries=0;
    if(m_exportNext==m_exportTotal)finishCaptureExport();else requestCaptureChunk();
}
void MainWindow::finishCaptureExport(const QString &error){
    m_captureTimer.stop();if(!m_exporting)return;m_exporting=false;
    if(!error.isEmpty()){m_captureFile.cancelWriting();m_captureFile.commit();log(error);}
    else if(!m_captureFile.commit())log(QStringLiteral("采样文件提交失败：")+m_captureFile.errorString());
    else log((m_exportMetadata.ins?
        QStringLiteral("惯导与稳台采样CSV已保存：%1，共%2点，1ms/点。"):
        QStringLiteral("采样CSV已保存：%1，共%2点，1ms/点；含实际参数快照。"))
        .arg(m_captureFile.fileName()).arg(m_exportTotal));
}
