#include "telemetryrecorder.h"
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSerialPortInfo>
#include <QStandardPaths>
#include <QVBoxLayout>
#include <cstdio>

namespace {
const char *const navNames[]={"准备","粗对准","精对准","自主","组合"};
QString navText(quint8 s){return s<5?QString::fromUtf8(navNames[s]):QStringLiteral("0x%1").arg(s,2,16,QChar('0'));}
}

TelemetryRecorder::TelemetryRecorder(QWidget *parent):QWidget(parent){
    setObjectName("telemetryRecorder");
    auto *layout=new QVBoxLayout(this);

    auto *link=new QGroupBox(QStringLiteral("RS422-1 串口（主板 1000Hz 记录帧 EB 90 31）"));
    auto *linkRow=new QHBoxLayout(link);
    m_port=new QComboBox;m_port->setObjectName("recorderPort");m_port->setMinimumWidth(220);
    m_refresh=new QPushButton(QStringLiteral("刷新"));
    m_baud=new QComboBox;m_baud->setObjectName("recorderBaud");
    for(int b:{921600,460800,115200})m_baud->addItem(QString::number(b),b);
    m_connect=new QPushButton(QStringLiteral("打开串口"));m_connect->setObjectName("recorderConnect");
    linkRow->addWidget(new QLabel(QStringLiteral("端口")));linkRow->addWidget(m_port,1);linkRow->addWidget(m_refresh);
    linkRow->addWidget(new QLabel(QStringLiteral("波特率")));linkRow->addWidget(m_baud);linkRow->addWidget(m_connect);
    layout->addWidget(link);

    auto *store=new QGroupBox(QStringLiteral("txt 存储（每字段一列，制表符分隔，首行为列名，满 200 MB 自动分卷）"));
    auto *storeRow=new QHBoxLayout(store);
    m_path=new QLineEdit;m_path->setObjectName("recorderPath");
    m_path->setPlaceholderText(QStringLiteral("留空则自动保存到程序目录 records\\RS422-1_日期_时间.txt"));
    m_browse=new QPushButton(QStringLiteral("浏览…"));
    m_record=new QPushButton(QStringLiteral("开始记录"));m_record->setObjectName("recorderRecord");
    storeRow->addWidget(m_path,1);storeRow->addWidget(m_browse);storeRow->addWidget(m_record);
    layout->addWidget(store);

    m_state=new QLabel;m_state->setObjectName("recorderState");m_state->setWordWrap(true);
    m_stats=new QLabel;m_stats->setObjectName("recorderStats");m_stats->setWordWrap(true);
    m_values=new QLabel;m_values->setObjectName("recorderValues");
    m_values->setTextInteractionFlags(Qt::TextSelectableByMouse);
    QFont mono=m_values->font();mono.setFamily(QStringLiteral("Consolas"));m_values->setFont(mono);
    layout->addWidget(m_state);
    layout->addWidget(m_stats);
    auto *valuesBox=new QGroupBox(QStringLiteral("最新一帧"));
    auto *valuesLayout=new QVBoxLayout(valuesBox);valuesLayout->addWidget(m_values);
    layout->addWidget(valuesBox);
    layout->addStretch(1);

    connect(m_refresh,&QPushButton::clicked,this,&TelemetryRecorder::refreshPorts);
    connect(m_connect,&QPushButton::clicked,this,&TelemetryRecorder::toggleConnection);
    connect(m_record,&QPushButton::clicked,this,&TelemetryRecorder::toggleRecording);
    connect(m_browse,&QPushButton::clicked,this,&TelemetryRecorder::browse);
    connect(&m_serial,&QSerialPort::readyRead,this,&TelemetryRecorder::readSerial);
    connect(&m_serial,&QSerialPort::errorOccurred,this,[this](QSerialPort::SerialPortError e){
        if(e==QSerialPort::NoError||e==QSerialPort::TimeoutError)return;
        if(e==QSerialPort::ResourceError){
            m_state->setText(QStringLiteral("串口异常断开：%1").arg(m_serial.errorString()));
            m_serial.close();m_connect->setText(QStringLiteral("打开串口"));
        }
    });
    m_viewTimer.setInterval(200);
    connect(&m_viewTimer,&QTimer::timeout,this,&TelemetryRecorder::refreshView);
    m_viewTimer.start();
    m_rateClock.start();
    refreshPorts();
    refreshView();
}

TelemetryRecorder::~TelemetryRecorder(){stopRecording();if(m_serial.isOpen())m_serial.close();}

void TelemetryRecorder::refreshPorts(){
    const QString current=m_port->currentData().toString();
    m_port->clear();
    for(const auto &info:QSerialPortInfo::availablePorts())
        m_port->addItem(QStringLiteral("%1 · %2").arg(info.portName(),info.description()),info.portName());
    const int index=m_port->findData(current);
    if(index>=0)m_port->setCurrentIndex(index);
}

void TelemetryRecorder::toggleConnection(){
    if(m_serial.isOpen()){
        m_serial.close();
        m_connect->setText(QStringLiteral("打开串口"));
        m_state->setText(QStringLiteral("串口已关闭。"));
        return;
    }
    const QString name=m_port->currentData().toString();
    if(name.isEmpty()){m_state->setText(QStringLiteral("请选择 RS422-1 对应的串口。"));return;}
    m_serial.setPortName(name);
    m_serial.setBaudRate(m_baud->currentData().toInt());
    m_serial.setDataBits(QSerialPort::Data8);m_serial.setParity(QSerialPort::NoParity);
    m_serial.setStopBits(QSerialPort::OneStop);m_serial.setFlowControl(QSerialPort::NoFlowControl);
    if(!m_serial.open(QIODevice::ReadOnly)){
        m_state->setText(QStringLiteral("打开 %1 失败：%2（不能与调试口为同一串口）").arg(name,m_serial.errorString()));
        return;
    }
    m_serial.clear();
    m_parser.reset();m_haveLatest=false;m_rateFrames=0;m_rateHz=0;m_rateClock.restart();
    m_connect->setText(QStringLiteral("关闭串口"));
    m_state->setText(QStringLiteral("已打开 %1 @ %2 bps。").arg(name).arg(m_serial.baudRate()));
}

QString TelemetryRecorder::defaultPath() const{
    const QString dir=QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("records"));
    return QDir(dir).filePath(QStringLiteral("RS422-1_%1.txt").arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss")));
}

void TelemetryRecorder::browse(){
    const QString path=QFileDialog::getSaveFileName(this,QStringLiteral("选择记录文件"),
        m_path->text().isEmpty()?defaultPath():m_path->text(),QStringLiteral("文本文件 (*.txt)"));
    if(!path.isEmpty())m_path->setText(path);
}

void TelemetryRecorder::toggleRecording(){
    if(recording()){stopRecording();refreshView();return;}
    QString error;
    const QString path=m_path->text().trimmed().isEmpty()?defaultPath():m_path->text().trimmed();
    if(!startRecording(path,&error))m_state->setText(error);
    else if(m_path->text().trimmed().isEmpty())m_path->setPlaceholderText(path);
    refreshView();
}

QByteArray TelemetryRecorder::headerLine(){
    return QStringLiteral("PC时间\t主板时间(ms)\t循环计数\t惯导帧序号\t导航状态\t惯导有效\tCH0使能\tCH2使能\t"
        "载体X轴角速度(°/s)\t载体Y轴角速度(°/s)\t载体Z轴角速度(°/s)\t横滚角(°)\t俯仰角(°)\t"
        "CH0编码器角(°)\tCH2编码器角(°)\tCH0_DA指令(V)\tCH2_DA指令(V)\r\n").toUtf8();
}

QByteArray TelemetryRecorder::formatLine(const tt::Telemetry1kFrame &f,const QString &pcTime){
    char buf[320];
    const QByteArray t=pcTime.toLatin1();
    const int n=std::snprintf(buf,sizeof(buf),
        "%s\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%.6f\t%.6f\t%.6f\t%.6f\t%.6f\t%.7f\t%.7f\t%.5f\t%.5f\r\n",
        t.constData(),unsigned(f.tick),unsigned(f.counter),unsigned(f.insSequence),unsigned(f.navStatus),
        unsigned(f.insValid()),unsigned(f.ch0Enabled()),unsigned(f.ch2Enabled()),
        f.gyroDps[0],f.gyroDps[1],f.gyroDps[2],f.rollDeg,f.pitchDeg,
        f.encoderDeg[0],f.encoderDeg[1],f.daVolts[0],f.daVolts[1]);
    return QByteArray(buf,n>0?qMin(n,int(sizeof(buf))-1):0);
}

QString TelemetryRecorder::partPath(int part) const{
    if(part<=1)return m_basePath;
    const QFileInfo info(m_basePath);
    const QString suffix=info.suffix().isEmpty()?QStringLiteral("txt"):info.suffix();
    return QDir(info.absolutePath()).filePath(QStringLiteral("%1_%2.%3")
        .arg(info.completeBaseName()).arg(part,3,10,QChar('0')).arg(suffix));
}

bool TelemetryRecorder::openPart(int part,QString *error){
    if(m_file.isOpen()){
        if(!m_pending.isEmpty()){m_file.write(m_pending);m_pending.clear();}
        m_file.flush();m_file.close();
    }
    const QString path=partPath(part);
    QDir().mkpath(QFileInfo(path).absolutePath());
    m_file.setFileName(path);
    if(!m_file.open(QIODevice::WriteOnly|QIODevice::Truncate)){
        if(error)*error=QStringLiteral("无法创建记录文件 %1：%2").arg(path,m_file.errorString());
        return false;
    }
    const QByteArray bom("\xEF\xBB\xBF",3);
    const QByteArray hdr=headerLine();
    m_file.write(bom); // UTF-8 BOM，Excel 打开中文列名不乱码。
    m_file.write(hdr);
    m_part=part;
    m_partBytes=bom.size()+hdr.size();
    m_pending.clear();
    return true;
}

bool TelemetryRecorder::startRecording(const QString &path,QString *error){
    stopRecording();
    m_basePath=path;
    m_lines=0;
    return openPart(1,error);
}

void TelemetryRecorder::stopRecording(){
    if(!m_file.isOpen())return;
    if(!m_pending.isEmpty()){m_file.write(m_pending);m_partBytes+=m_pending.size();m_pending.clear();}
    m_file.flush();m_file.close();
}

void TelemetryRecorder::readSerial(){processBytes(m_serial.readAll());}

void TelemetryRecorder::processBytes(const QByteArray &bytes){
    const auto frames=m_parser.feed(bytes);
    if(frames.isEmpty())return;
    m_rateFrames+=quint64(frames.size());
    m_latest=frames.last();m_haveLatest=true;
    if(!m_file.isOpen())return;
    const QString pcTime=QTime::currentTime().toString(QStringLiteral("HH:mm:ss.zzz"));
    for(const auto &f:frames){
        const QByteArray line=formatLine(f,pcTime);
        if(m_partBytes+m_pending.size()+line.size()>m_maxFileBytes&&m_partBytes+m_pending.size()>headerLine().size()+3){
            QString err;
            if(!openPart(m_part+1,&err)){
                m_state->setText(err);
                return;
            }
        }
        m_pending+=line;
        ++m_lines;
        if(m_pending.size()>=64*1024){
            m_file.write(m_pending);
            m_partBytes+=m_pending.size();
            m_pending.clear();
        }
    }
}

void TelemetryRecorder::refreshView(){
    const qint64 ms=m_rateClock.elapsed();
    if(ms>=1000){m_rateHz=m_rateFrames*1000.0/ms;m_rateFrames=0;m_rateClock.restart();}
    if(m_file.isOpen()&&!m_pending.isEmpty()){
        m_file.write(m_pending);m_partBytes+=m_pending.size();m_pending.clear();m_file.flush();
    }
    m_record->setText(recording()?QStringLiteral("停止记录"):QStringLiteral("开始记录"));
    m_path->setEnabled(!recording());m_browse->setEnabled(!recording());
    m_port->setEnabled(!m_serial.isOpen());m_baud->setEnabled(!m_serial.isOpen());
    const auto &s=m_parser.stats();
    QString recordText=recording()?
        QStringLiteral("● 记录中（第 %1 卷）：%2 · 累计 %3 行 · 本卷 %4 / %5 MB")
            .arg(m_part).arg(QDir::toNativeSeparators(m_file.fileName()))
            .arg(m_lines).arg(QString::number(m_partBytes/1048576.0,'f',2))
            .arg(QString::number(m_maxFileBytes/1048576.0,'f',0)):
        QStringLiteral("未记录");
    m_stats->setText(QStringLiteral("帧率 %1 Hz · 有效帧 %2 · 丢帧 %3（计数跳变 %4 次） · 校验错 %5 · 丢弃字节 %6 · AA AA DD %7 帧\n%8")
        .arg(QString::number(m_rateHz,'f',1)).arg(s.frames).arg(s.lostFrames).arg(s.counterGaps)
        .arg(s.badChecksums).arg(s.discarded).arg(s.boardFrames).arg(recordText));
    if(!m_haveLatest){m_values->setText(QStringLiteral("等待数据…"));return;}
    const auto &f=m_latest;
    m_values->setText(QStringLiteral(
        "主板时间 %1 ms   循环计数 %2   惯导序号 %3   导航 %4   惯导%5\n"
        "角速度 X %6   Y %7   Z %8  °/s\n"
        "横滚 %9°   俯仰 %10°\n"
        "编码器 CH0 %11°   CH2 %12°\n"
        "DA 指令 CH0 %13 V%14   CH2 %15 V%16")
        .arg(f.tick).arg(f.counter).arg(f.insSequence).arg(navText(f.navStatus))
        .arg(f.insValid()?QStringLiteral("有效"):QStringLiteral("无效"))
        .arg(f.gyroDps[0],0,'f',4).arg(f.gyroDps[1],0,'f',4).arg(f.gyroDps[2],0,'f',4)
        .arg(f.rollDeg,0,'f',5).arg(f.pitchDeg,0,'f',5)
        .arg(f.encoderDeg[0],0,'f',6).arg(f.encoderDeg[1],0,'f',6)
        .arg(f.daVolts[0],0,'f',4).arg(f.ch0Enabled()?QString():QStringLiteral("（未使能）"))
        .arg(f.daVolts[1],0,'f',4).arg(f.ch2Enabled()?QString():QStringLiteral("（未使能）")));
}
