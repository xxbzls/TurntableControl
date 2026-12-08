QT += core testlib
QT -= gui
CONFIG += console testcase c++14
TEMPLATE = app
TARGET = motion_defaults_tests
isEmpty(FIRMWARE): FIRMWARE = $$PWD/../../H743_baseApp/Core/App
# Both output routes are simulated by the offline GPIO/DAC stubs.
DEFINES += TT_HOST_TEST VEL_CTRL_CH0_OUTPUT_CONFIRMED=1 VEL_CTRL_CH0_AVERAGE_MS=10
# The comparison build uses the platform's original IIR/integral path.
equals(CH0_STABILIZATION_PD_TEST, 1) {
    DEFINES += VEL_CTRL_CH0_AVERAGE_ENABLE=0 VEL_CTRL_CH0_I_DISPLACEMENT_ENABLE=1
    DEFINES += VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE=1
} else:equals(STABILIZATION_GYRO_TEST, 1) {
    DEFINES += VEL_CTRL_CH0_AVERAGE_ENABLE=0 VEL_CTRL_CH0_I_DISPLACEMENT_ENABLE=1
    DEFINES += VEL_CTRL_STABILIZATION_GYRO_FEEDBACK=1 TT_ROLL_HOLD_FAST_SETTLE=1
    equals(STABILIZATION_SPLIT_BRAKE_TEST, 1): DEFINES += TT_ROLL_HOLD_SPLIT_BRAKE=1
    equals(STABILIZATION_RATE_PREVIEW_TEST, 1): DEFINES += TT_ROLL_HOLD_RATE_PREVIEW=1
    # Match the default moving-base firmware rather than the commissioning stop.
    ROLL_HOLD_GYRO_DAMPING = 0
} else {
    # Match the fallback when Windows moc cannot open Unicode include paths.
    DEFINES += VEL_CTRL_CH0_AVERAGE_ENABLE=1
}
equals(STABILIZATION_NATIVE18_TEST, 1) {
    DEFINES += FPGA_IO_CH0_BISS18_NORMALIZE=1 FPGA_IO_CH2_BISS18_NORMALIZE=1
    DEFINES += FPGA_IO_CH0_SYNC_DIAG=1 FPGA_IO_CH0_SYNC_CLOSED_LOOP=1 FPGA_IO_CH2_SYNC_CLOSED_LOOP=1
}
isEmpty(ROLL_HOLD_SINGLE_RAMP): ROLL_HOLD_SINGLE_RAMP = 1
isEmpty(ROLL_HOLD_GYRO_DAMPING): ROLL_HOLD_GYRO_DAMPING = $$ROLL_HOLD_SINGLE_RAMP
isEmpty(ROLL_HOLD_NEAR_LEVEL_BOOST): ROLL_HOLD_NEAR_LEVEL_BOOST = $$ROLL_HOLD_SINGLE_RAMP
DEFINES += TT_ROLL_HOLD_AXIS=0 TT_ROLL_HOLD_SELECTABLE=1 TT_ROLL_HOLD_SINGLE_RAMP=$$ROLL_HOLD_SINGLE_RAMP
DEFINES += TT_ROLL_HOLD_GYRO_DAMPING=$$ROLL_HOLD_GYRO_DAMPING
DEFINES += TT_ROLL_HOLD_NEAR_LEVEL_BOOST=$$ROLL_HOLD_NEAR_LEVEL_BOOST
INCLUDEPATH += . ../src $$FIRMWARE/function motion_stubs $$FIRMWARE/fpga_io $$FIRMWARE/vel_ctrl $$FIRMWARE/pos_ctrl
SOURCES += pid_flash_mock.c $$FIRMWARE/function/pid_store.c motion_defaults_tests.cpp ../src/protocol.cpp $$FIRMWARE/function/turntable_wire.c $$FIRMWARE/function/turntable_binary_app.c $$FIRMWARE/vel_ctrl/vel_ctrl.c $$FIRMWARE/pos_ctrl/pos_ctrl.c
HEADERS += ../src/protocol.h firmware_test_shim.h motion_stubs/gpio.h $$FIRMWARE/vel_ctrl/vel_ctrl.h $$FIRMWARE/pos_ctrl/pos_ctrl.h
msvc: QMAKE_CXXFLAGS += /utf-8
