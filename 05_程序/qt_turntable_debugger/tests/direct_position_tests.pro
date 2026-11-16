QT += core testlib
QT -= gui
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = direct_position_tests
isEmpty(FIRMWARE): FIRMWARE = $$PWD/../../转台程序20261028/H743_baseApp/Core/App
DEFINES += POS_CTRL_CH0_DIRECT_ENABLE=1 VEL_CTRL_CH0_AVERAGE_MS=100
INCLUDEPATH += motion_stubs ../src $$FIRMWARE/pos_ctrl $$FIRMWARE/vel_ctrl $$FIRMWARE/fpga_io $$FIRMWARE/function
SOURCES += direct_position_tests.cpp ../src/protocol.cpp $$FIRMWARE/function/turntable_wire.c $$FIRMWARE/pos_ctrl/pos_ctrl.c $$FIRMWARE/vel_ctrl/vel_ctrl.c
HEADERS += ../src/protocol.h $$FIRMWARE/pos_ctrl/pos_direct.h $$FIRMWARE/function/turntable_wire.h
msvc: QMAKE_CXXFLAGS += /utf-8
