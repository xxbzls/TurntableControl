QT += core testlib
QT -= gui
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = motion_defaults_tests
isEmpty(FIRMWARE): FIRMWARE = $$PWD/../../H743_baseApp/Core/App
# Both output routes are simulated by the offline GPIO/DAC stubs.
DEFINES += TT_HOST_TEST VEL_CTRL_CH0_OUTPUT_CONFIRMED=1 VEL_CTRL_CH0_AVERAGE_MS=10
# Keep Qt moc consistent with vel_ctrl.h when it cannot open Unicode include paths.
DEFINES += VEL_CTRL_CH0_AVERAGE_ENABLE=1
INCLUDEPATH += . ../src $$FIRMWARE/function motion_stubs $$FIRMWARE/fpga_io $$FIRMWARE/vel_ctrl $$FIRMWARE/pos_ctrl
SOURCES += pid_flash_mock.c $$FIRMWARE/function/pid_store.c motion_defaults_tests.cpp ../src/protocol.cpp $$FIRMWARE/function/turntable_wire.c $$FIRMWARE/function/turntable_binary_app.c $$FIRMWARE/vel_ctrl/vel_ctrl.c $$FIRMWARE/pos_ctrl/pos_ctrl.c
HEADERS += ../src/protocol.h firmware_test_shim.h motion_stubs/gpio.h $$FIRMWARE/vel_ctrl/vel_ctrl.h $$FIRMWARE/pos_ctrl/pos_ctrl.h
msvc: QMAKE_CXXFLAGS += /utf-8
