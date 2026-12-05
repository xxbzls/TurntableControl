QT += core testlib
QT -= gui
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = fpga_safety_tests
isEmpty(FIRMWARE): FIRMWARE = $$PWD/../../H743_baseApp/Core/App
DEFINES += TT_FPGA_IO_HOST_TEST FPGA_IO_CH0_BISS18_NORMALIZE=1
DEFINES += FPGA_IO_CH2_BISS18_NORMALIZE=1 FPGA_IO_CH2_ZERO_COUNT=4657291
DEFINES += FPGA_IO_CH2_REVERSE_COORDINATE=1 FPGA_IO_CH2_REVERSE_DAC=0
INCLUDEPATH += fpga_stubs $$FIRMWARE/fpga_io
SOURCES += fpga_safety_tests.cpp $$FIRMWARE/fpga_io/fpga_io.c
HEADERS += fpga_stubs/stm32h7xx.h $$FIRMWARE/fpga_io/fpga_io.h
