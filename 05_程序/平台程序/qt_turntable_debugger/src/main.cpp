#include "mainwindow.h"
#include <QApplication>
#include <QCommandLineParser>
#include <QFont>
#include <QLocale>
#include <QComboBox>

int main(int argc,char **argv){
    QApplication app(argc,argv);QApplication::setApplicationName("TurntableDebugger");QApplication::setOrganizationName("TurntableControl");
    QLocale::setDefault(QLocale::c());app.setFont(QFont(QStringLiteral("Microsoft YaHei UI"),9));
    QCommandLineParser args;args.setApplicationDescription(QStringLiteral("Qt C++ 转台调试程序"));args.addHelpOption();
    args.addOption({"demo",QStringLiteral("启动离线模拟，不打开串口")});
    args.addOption({"profile",QStringLiteral("协议：document 或 h743（默认document）"),"name","document"});
    args.addOption({"smoke-test",QStringLiteral("离线演示后截图并退出，不打开串口"),"png"});args.process(app);
    if(args.value("profile")!="document" && args.value("profile")!="h743")args.showHelp(1);
    MainWindow window;if(args.value("profile")=="h743")window.findChild<QComboBox *>("protocolProfile")->setCurrentIndex(1);
    window.show();if(args.isSet("smoke-test"))window.saveSmokeScreenshot(args.value("smoke-test"));else if(args.isSet("demo"))window.startDemo();
    return app.exec();
}
