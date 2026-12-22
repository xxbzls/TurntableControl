#pragma once
#include "protocol.h"
#include <QElapsedTimer>
#include <QFile>
#include <QSerialPort>
#include <QTimer>
#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;

// RS422-1 1000Hz 记录帧（EB 90 31）接收与 txt 存盘。独立于调试口串口。
class TelemetryRecorder : public QWidget {
    Q_OBJECT
public:
    explicit TelemetryRecorder(QWidget *parent=nullptr);
    ~TelemetryRecorder() override;
    // 供测试/离线回放：按串口收到的原始字节处理。
    void processBytes(const QByteArray &bytes);
    bool startRecording(const QString &path,QString *error=nullptr);
    void stopRecording();
    bool recording() const { return m_file.isOpen(); }
    quint64 recordedLines() const { return m_lines; }
    int filePart() const { return m_part; }
    void setMaxFileBytes(qint64 bytes) { m_maxFileBytes=bytes>0?bytes:DefaultMaxFileBytes; }
    static constexpr qint64 DefaultMaxFileBytes=200LL*1024*1024;
    const tt::Telemetry1kStats &stats() const { return m_parser.stats(); }
    static QByteArray headerLine();
    static QByteArray formatLine(const tt::Telemetry1kFrame &f,const QString &pcTime);
private:
    void refreshPorts();
    void toggleConnection();
    void toggleRecording();
    void browse();
    void readSerial();
    void refreshView();
    QString defaultPath() const;
    QString partPath(int part) const;
    bool openPart(int part,QString *error=nullptr);

    QSerialPort m_serial;
    tt::Telemetry1kParser m_parser;
    QFile m_file;
    QString m_basePath;
    int m_part=1;
    qint64 m_maxFileBytes=DefaultMaxFileBytes;
    qint64 m_partBytes=0;
    QByteArray m_pending;
    quint64 m_lines=0;
    tt::Telemetry1kFrame m_latest;
    bool m_haveLatest=false;
    QElapsedTimer m_rateClock;
    quint64 m_rateFrames=0;
    double m_rateHz=0;
    QTimer m_viewTimer;

    QComboBox *m_port=nullptr,*m_baud=nullptr;
    QPushButton *m_refresh=nullptr,*m_connect=nullptr,*m_record=nullptr,*m_browse=nullptr;
    QLineEdit *m_path=nullptr;
    QLabel *m_state=nullptr,*m_stats=nullptr,*m_values=nullptr;
};
