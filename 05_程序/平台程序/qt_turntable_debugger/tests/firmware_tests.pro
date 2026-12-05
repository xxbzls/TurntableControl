QT += core testlib
QT -= gui
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = firmware_tests
isEmpty(FIRMWARE): FIRMWARE = $$PWD/../../H743_baseApp/Core/App
DEFINES += TT_HOST_TEST VEL_CTRL_CH0_OUTPUT_CONFIRMED=1 FPGA_IO_CH0_BISS18_NORMALIZE=1
DEFINES += FPGA_IO_CH2_BISS18_NORMALIZE=1 FPGA_IO_CH2_ZERO_COUNT=4657291
INCLUDEPATH += ../src $$PWD $$FIRMWARE/function $$FIRMWARE/fpga_io $$FIRMWARE/vel_ctrl $$FIRMWARE/pos_ctrl
SOURCES += pid_flash_mock.c $$FIRMWARE/function/pid_store.c firmware_tests.cpp ../src/protocol.cpp $$FIRMWARE/function/turntable_wire.c $$FIRMWARE/function/turntable_binary_app.c
HEADERS += ../src/protocol.h firmware_test_shim.h $$FIRMWARE/function/turntable_wire.h $$FIRMWARE/function/turntable_binary_app.h
msvc: QMAKE_CXXFLAGS += /utf-8
