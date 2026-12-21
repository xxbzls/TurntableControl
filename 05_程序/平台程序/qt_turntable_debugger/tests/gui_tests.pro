QT += core gui widgets serialport testlib
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = gui_tests
SOURCES += gui_tests.cpp ../src/mainwindow.cpp ../src/debugdashboard.cpp ../src/plotwidget.cpp ../src/protocol.cpp ../src/telemetryrecorder.cpp
HEADERS += ../src/mainwindow.h ../src/debugdashboard.h ../src/plotwidget.h ../src/protocol.h ../src/telemetryrecorder.h
INCLUDEPATH += ../src
msvc: QMAKE_CXXFLAGS += /utf-8
