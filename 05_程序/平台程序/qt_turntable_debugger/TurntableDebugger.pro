QT += core gui widgets serialport
CONFIG += c++14
TEMPLATE = app
TARGET = TurntableDebugger
SOURCES += src/main.cpp src/mainwindow.cpp src/debugdashboard.cpp src/plotwidget.cpp src/protocol.cpp src/telemetryrecorder.cpp
HEADERS += src/displayaverage.h src/mainwindow.h src/debugdashboard.h src/plotwidget.h src/protocol.h src/telemetryrecorder.h
INCLUDEPATH += src
msvc: QMAKE_CXXFLAGS += /utf-8
