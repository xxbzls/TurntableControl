QT += core testlib
QT -= gui
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = terminal_brake_tests
isEmpty(FIRMWARE): FIRMWARE = $$PWD/../../转台程序20261028/H743_baseApp/Core/App
isEmpty(TERMINAL_BRAKE): TERMINAL_BRAKE = 1
isEmpty(TERMINAL_I_DEADBAND): TERMINAL_I_DEADBAND = 0
isEmpty(I_DISPLACEMENT): I_DISPLACEMENT = 0
isEmpty(AVERAGE_ENABLE): AVERAGE_ENABLE = 1
DEFINES += POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE=$$TERMINAL_BRAKE VEL_CTRL_CH0_AVERAGE_MS=10
DEFINES += POS_CTRL_CH0_TERMINAL_I_DEADBAND_ENABLE=$$TERMINAL_I_DEADBAND
DEFINES += VEL_CTRL_CH0_I_DISPLACEMENT_ENABLE=$$I_DISPLACEMENT VEL_CTRL_CH0_AVERAGE_ENABLE=$$AVERAGE_ENABLE
INCLUDEPATH += motion_stubs $$FIRMWARE/pos_ctrl $$FIRMWARE/vel_ctrl $$FIRMWARE/fpga_io
SOURCES += terminal_brake_tests.cpp $$FIRMWARE/pos_ctrl/pos_ctrl.c $$FIRMWARE/vel_ctrl/vel_ctrl.c
HEADERS += $$FIRMWARE/pos_ctrl/pos_ctrl.h $$FIRMWARE/pos_ctrl/pos_terminal.h $$FIRMWARE/vel_ctrl/vel_ctrl.h $$FIRMWARE/vel_ctrl/vel_integral.h
HEADERS += $$FIRMWARE/vel_ctrl/vel_integral_feedback.h
msvc: QMAKE_CXXFLAGS += /utf-8
