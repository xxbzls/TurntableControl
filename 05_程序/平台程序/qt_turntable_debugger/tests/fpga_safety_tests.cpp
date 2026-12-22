#include <QtTest>
#include <array>
extern "C" {
#include "fpga_io.h"
#include "fpga_fmc_regmap.h"
}
namespace {
std::array<uint16_t,256> registers;
std::array<uint32_t,256> registerWrites;
uint32_t milliseconds,reads,writes,interruptMask;
bool forceDoutStatus;
#if FPGA_IO_CH0_SYNC_DIAG
uint32_t ch0Triggers, snapshotReadsAtTrigger;
uint16_t ch0Configuration;
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
constexpr uint16_t ch2Control = FPGA_REG_ENC0_CONTROL + 2 * FPGA_REG_ENC_CHANNEL_STRIDE;
uint32_t ch2Triggers, snapshotReadsAtCh2Trigger;
uint16_t ch2Configuration;
#endif
void updateDoutStatus(){
    if (forceDoutStatus) return;
    const bool enabled = (registers[FPGA_REG_GLOBAL_CONTROL] & FPGA_GLOBAL_CONTROL_DOUT_ENABLE) != 0u;
    registers[FPGA_REG_DOUT_STATUS] = enabled ? FPGA_DOUT_STATUS_GLOBAL_ENABLE : FPGA_DOUT_STATUS_SAFE_ACTIVE;
}
void healthyRegisters(){
    registers.fill(0);milliseconds=reads=writes=interruptMask=0;
    registerWrites.fill(0);
    forceDoutStatus = false;
#if FPGA_IO_CH0_SYNC_DIAG
    ch0Triggers = snapshotReadsAtTrigger = ch0Configuration = 0;
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    ch2Triggers = snapshotReadsAtCh2Trigger = ch2Configuration = 0;
#endif
    registers[FPGA_REG_DEVICE_ID]=FPGA_DEVICE_ID_VALUE;
    registers[FPGA_REG_FPGA_VERSION]=FPGA_FPGA_VERSION_VALUE;
    registers[FPGA_REG_REGMAP_VERSION]=FPGA_REGMAP_VERSION_VALUE;
    registers[FPGA_REG_GLOBAL_STATUS]=FPGA_GLOBAL_STATUS_READY;
    updateDoutStatus();
    registers[FPGA_REG_DOUT_APPLIED]=FPGA_DOUT_DEFAULT_SAFE_VALUE;
    for(int a=0;a<3;++a)registers[FPGA_REG_DAC0_VALUE_APPLIED+a*4]=FPGA_DAC_DEFAULT_SAFE_CODE;
}
void assertNoRuntimeBusAccess(){
    const auto previousReads=reads,previousWrites=writes;
    QCOMPARE(FPGA_IO_DAC_Set(2,0),-1);FPGA_IO_DAC_WriteIsr(2,0);FPGA_IO_DAC_CommitIsr(0x05u);FPGA_IO_1msIsrService();
    QCOMPARE(reads,previousReads);QCOMPARE(writes,previousWrites);
}
constexpr uint32_t encoderControlStep(int axis){
    return ((axis == 0 && FPGA_IO_CH0_BISS18_NORMALIZE) ||
            (axis == 2 && FPGA_IO_CH2_BISS18_NORMALIZE)) ? 1u << FPGA_IO_BISS_TO_CONTROL_SHIFT : 1u;
}
constexpr uint32_t encoderRawMask(int axis){
    return FPGA_IO_ENC_CONTROL_POSITION_MASK / encoderControlStep(axis);
}
constexpr uint32_t encoderRawFactoryOrigin(int axis){
    return axis == 2 ? FPGA_IO_CH2_ZERO_COUNT / encoderControlStep(axis) : 0u;
}
constexpr uint32_t encoderFactoryOriginResidual(int axis){
    if (axis != 2) return 0u;
    const uint32_t remainder = FPGA_IO_CH2_ZERO_COUNT % encoderControlStep(axis);
    return (FPGA_IO_CH2_REVERSE_COORDINATE ? remainder : 0u - remainder) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
}
}
extern "C" {
uint16_t TT_TestFPGARead(uint16_t address){++reads;return registers.at(address);}
void TT_TestFPGAWrite(uint16_t address,uint16_t value){
#if FPGA_IO_CH0_SYNC_DIAG
    if (address == FPGA_REG_ENC0_CONTROL) {
        if (value & FPGA_ENC_CONTROL_COMMIT) ch0Configuration = value;
        if (value == FPGA_ENC_CONTROL_START_ONCE) {
            ++ch0Triggers;
            snapshotReadsAtTrigger = reads;
        }
    }
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    if (address == ch2Control) {
        if (value & FPGA_ENC_CONTROL_COMMIT) ch2Configuration = value;
        if (value == FPGA_ENC_CONTROL_START_ONCE) {
            ++ch2Triggers;
            snapshotReadsAtCh2Trigger = reads;
        }
    }
#endif
    ++writes;
    ++registerWrites.at(address);
    registers.at(address) = value;
    if (address == FPGA_REG_GLOBAL_CONTROL) updateDoutStatus();
}
uint32_t HAL_GetTick(){return milliseconds;}
void HAL_Delay(uint32_t duration){milliseconds+=duration;}
uint32_t __get_PRIMASK(){return interruptMask;}
void __disable_irq(){interruptMask=1;}
void __set_PRIMASK(uint32_t value){interruptMask=value;}
void __DMB(){}
void __DSB(){}
}
class FpgaSafetyTests:public QObject {
    Q_OBJECT
private slots:
    void init(){healthyRegisters();}
    void incompatibleVersionNeverWrites(){
        registers[FPGA_REG_REGMAP_VERSION]^=1;
        QCOMPARE(FPGA_IO_Init(),int(FPGA_IO_ERR_GLOBAL));QCOMPARE(FPGA_IO_Ready(),uint8_t(0));
        QCOMPARE(FPGA_IO_InitErrors(),uint8_t(FPGA_IO_ERR_GLOBAL));QCOMPARE(writes,uint32_t(0));assertNoRuntimeBusAccess();
    }
    void missingDeviceNeverWrites(){
        registers[FPGA_REG_DEVICE_ID]=0;
        QCOMPARE(FPGA_IO_Init(),int(FPGA_IO_ERR_GLOBAL));QVERIFY(milliseconds>=500);QCOMPARE(writes,uint32_t(0));assertNoRuntimeBusAccess();
    }
    void dacFailureRestoresHardwareSafeRequests(){
        registers[FPGA_REG_DAC_GLOBAL_STATUS]=1u<<2;
        QCOMPARE(FPGA_IO_Init(),int(FPGA_IO_ERR_DAC));QCOMPARE(FPGA_IO_InitErrors(),uint8_t(FPGA_IO_ERR_DAC));
        QVERIFY(registers[FPGA_REG_DAC_GLOBAL_CONTROL]&FPGA_DAC_SAFE_REQUEST);
        QVERIFY(!(registers[FPGA_REG_GLOBAL_CONTROL]&FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
        QCOMPARE(FPGA_IO_Ready(),uint8_t(0));assertNoRuntimeBusAccess();
    }
    void encoderConfigurationFailureStaysInhibited(){
        registers[FPGA_REG_ENC0_STATUS+2*FPGA_REG_ENC_CHANNEL_STRIDE]=1u<<9;
        QCOMPARE(FPGA_IO_Init(),int(FPGA_IO_ERR_ENC));QCOMPARE(FPGA_IO_Ready(),uint8_t(0));
        QVERIFY(registers[FPGA_REG_DAC_GLOBAL_CONTROL]&FPGA_DAC_SAFE_REQUEST);assertNoRuntimeBusAccess();
    }
    void successfulInitializationEnablesPeriodicService(){
        QCOMPARE(FPGA_IO_Init(),0);QCOMPARE(FPGA_IO_Ready(),uint8_t(1));QCOMPARE(FPGA_IO_InitErrors(),uint8_t(0));
        const std::array<uint16_t,8> bissConfiguration={
            uint16_t(FPGA_ENC_PROTOCOL_BISSC|(18u<<4)|FPGA_ENC_CFG_ENABLE),
            24u,50000u,0u,2000u,5000u,0u,
            uint16_t(FPGA_ENC_CONTROL_COMMIT|FPGA_ENC_CONTROL_AUTO_ENABLE)
        };
        for(int offset=0;offset<8;++offset){
#if FPGA_IO_CH0_SYNC_DIAG
            if (offset == 7) {
                QCOMPARE(ch0Configuration, uint16_t(FPGA_ENC_CONTROL_COMMIT));
                QCOMPARE(registers[FPGA_REG_ENC0_CONTROL], uint16_t(FPGA_ENC_CONTROL_START_ONCE));
                QCOMPARE(ch0Triggers, uint32_t(1));
            } else
#endif
            QCOMPARE(registers[FPGA_REG_ENC0_CFG_BASIC+offset],bissConfiguration[offset]);
            QCOMPARE(registers[FPGA_REG_ENC0_CFG_BASIC+FPGA_REG_ENC_CHANNEL_STRIDE+offset],bissConfiguration[offset]);
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
            if (offset == 7) {
                QCOMPARE(ch2Configuration, uint16_t(FPGA_ENC_CONTROL_COMMIT));
                QCOMPARE(registers[ch2Control], uint16_t(FPGA_ENC_CONTROL_START_ONCE));
                QCOMPARE(ch2Triggers, uint32_t(1));
            } else
#endif
            QCOMPARE(registers[FPGA_REG_ENC0_CFG_BASIC+2*FPGA_REG_ENC_CHANNEL_STRIDE+offset],bissConfiguration[offset]);
        }
        QCOMPARE(FPGA_IO_DAC_Set(2,FPGA_DAC_DEFAULT_SAFE_CODE),0);const auto previousWrites=writes;FPGA_IO_1msIsrService();
        QVERIFY(writes>previousWrites);QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW],uint16_t(FPGA_DAC_DEFAULT_SAFE_CODE));
    }
    void successfulReinitializationClearsLatchedFailure(){
        registers[FPGA_REG_DAC_GLOBAL_STATUS]=1u<<2;QVERIFY(FPGA_IO_Init()!=0);
        healthyRegisters();QCOMPARE(FPGA_IO_Init(),0);QCOMPARE(FPGA_IO_Ready(),uint8_t(1));QCOMPARE(FPGA_IO_InitErrors(),uint8_t(0));
    }
    void startupGlobalErrorRequestsSafetyBeforeRoutineWrites(){
        registers[FPGA_REG_GLOBAL_ERROR] = FPGA_GLOBAL_ERROR_INVALID_WRITE;
        QCOMPARE(FPGA_IO_Init(), int(FPGA_IO_ERR_GLOBAL));
        QCOMPARE(FPGA_IO_FaultReason(), uint8_t(FPGA_IO_FAULT_GLOBAL_ERROR));
        QCOMPARE(FPGA_IO_GlobalError(), uint16_t(FPGA_GLOBAL_ERROR_INVALID_WRITE));
        QCOMPARE(FPGA_IO_Ready(), uint8_t(0));
        QVERIFY(registers[FPGA_REG_DAC_GLOBAL_CONTROL] & FPGA_DAC_SAFE_REQUEST);
        QVERIFY(!(registers[FPGA_REG_GLOBAL_CONTROL] & FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
        QCOMPARE(registerWrites[FPGA_REG_DAC0_VALUE_SHADOW], uint32_t(0));
        QCOMPARE(registerWrites[FPGA_REG_DAC2_VALUE_SHADOW], uint32_t(0));
        assertNoRuntimeBusAccess();
    }
    void startupDoutErrorInhibitsService(){
        forceDoutStatus = true;
        registers[FPGA_REG_DOUT_STATUS] = FPGA_DOUT_STATUS_GLOBAL_ENABLE | FPGA_DOUT_STATUS_ERROR_ACTIVE;
        QCOMPARE(FPGA_IO_Init(), int(FPGA_IO_ERR_DOUT));
        QCOMPARE(FPGA_IO_FaultReason(), uint8_t(FPGA_IO_FAULT_DOUT_STATUS));
        QCOMPARE(FPGA_IO_Ready(), uint8_t(0));
        QVERIFY(registers[FPGA_REG_DAC_GLOBAL_CONTROL] & FPGA_DAC_SAFE_REQUEST);
        QVERIFY(!(registers[FPGA_REG_GLOBAL_CONTROL] & FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
        assertNoRuntimeBusAccess();
    }
    void commandedDoutDisableAndReenableDoNotLatch(){
        QCOMPARE(FPGA_IO_Init(), 0);
        FPGA_IO_DOUT_Enable(0);
        FPGA_IO_1msIsrService();
        FPGA_IO_1msIsrService();
        QCOMPARE(FPGA_IO_DOUT_SafeActive(), uint8_t(1));
        QCOMPARE(FPGA_IO_Fault(), uint8_t(0));
        FPGA_IO_DOUT_Enable(1);
        FPGA_IO_1msIsrService();
        FPGA_IO_1msIsrService();
        QCOMPARE(FPGA_IO_DOUT_SafeActive(), uint8_t(0));
        QCOMPARE(FPGA_IO_Fault(), uint8_t(0));
        QVERIFY(registers[FPGA_REG_GLOBAL_CONTROL] & FPGA_GLOBAL_CONTROL_DOUT_ENABLE);
    }
    void digitalSnapshotPublishesAllSixLinesOnFirstTick(){
        QCOMPARE(FPGA_IO_Init(), 0);
        FPGA_IO_DigitalSnapshot_t snapshot{0xff, 0xff, 0xff, 0xff};
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.valid, uint8_t(0));
        QCOMPARE(snapshot.din_filtered, uint8_t(0));
        QCOMPARE(snapshot.din_active, uint8_t(0));
        QCOMPARE(snapshot.dout_applied, uint8_t(0));

        registers[FPGA_REG_DIN_FILTERED] = 0xffdau;
        registers[FPGA_REG_DIN_ACTIVE] = 0xffe5u;
        registers[FPGA_REG_DOUT_APPLIED] = 0xffe9u;
        FPGA_IO_DOUT_Set(FPGA_DOUT_VALID_MASK, 0x06u);
        FPGA_IO_1msIsrService();

        const auto readsAfterService = reads;
        const auto writesAfterService = writes;
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.valid, uint8_t(1));
        QCOMPARE(snapshot.din_filtered, uint8_t(0x1a));
        QCOMPARE(snapshot.din_active, uint8_t(0x25));
        QCOMPARE(snapshot.dout_applied, uint8_t(0x29));
        QCOMPARE(FPGA_IO_DIN_Level(), snapshot.din_active);
        QCOMPARE(FPGA_IO_DOUT_GetApplied(), snapshot.dout_applied);
        QCOMPARE(FPGA_IO_DOUT_GetShadow(), uint8_t(0x06));
        QCOMPARE(reads, readsAfterService);
        QCOMPARE(writes, writesAfterService);

        registers[FPGA_REG_DIN_FILTERED] = 0x25u;
        registers[FPGA_REG_DIN_ACTIVE] = 0x1au;
        registers[FPGA_REG_DOUT_APPLIED] = 0x16u;
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.din_filtered, uint8_t(0x1a));
        QCOMPARE(snapshot.din_active, uint8_t(0x25));
        QCOMPARE(snapshot.dout_applied, uint8_t(0x29));
        FPGA_IO_1msIsrService();
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.din_filtered, uint8_t(0x25));
        QCOMPARE(snapshot.din_active, uint8_t(0x1a));
        QCOMPARE(snapshot.dout_applied, uint8_t(0x16));
    }
    void digitalSnapshotInvalidatedWhenInitializationFails(){
        QCOMPARE(FPGA_IO_Init(), 0);
        FPGA_IO_1msIsrService();
        FPGA_IO_DigitalSnapshot_t snapshot{};
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.valid, uint8_t(1));

        registers[FPGA_REG_REGMAP_VERSION] ^= 1u;
        QCOMPARE(FPGA_IO_Init(), int(FPGA_IO_ERR_GLOBAL));
        FPGA_IO_1msIsrService();
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.valid, uint8_t(0));
        QCOMPARE(snapshot.din_filtered, uint8_t(0));
        QCOMPARE(snapshot.din_active, uint8_t(0));
        QCOMPARE(snapshot.dout_applied, uint8_t(0));
    }
    void runtimeFaultCancelsPendingOutputs_data(){
        QTest::addColumn<quint16>("globalError");
        QTest::addColumn<quint16>("doutStatus");
        QTest::addColumn<quint8>("reason");
        QTest::newRow("global-error") << quint16(FPGA_GLOBAL_ERROR_INVALID_WRITE)
            << quint16(FPGA_DOUT_STATUS_GLOBAL_ENABLE) << quint8(FPGA_IO_FAULT_GLOBAL_ERROR);
        QTest::newRow("unexpected-safe") << quint16(0)
            << quint16(FPGA_DOUT_STATUS_SAFE_ACTIVE) << quint8(FPGA_IO_FAULT_DOUT_STATUS);
        QTest::newRow("dout-error") << quint16(0)
            << quint16(FPGA_DOUT_STATUS_GLOBAL_ENABLE | FPGA_DOUT_STATUS_ERROR_ACTIVE)
            << quint8(FPGA_IO_FAULT_DOUT_STATUS);
        QTest::newRow("both-errors") << quint16(FPGA_GLOBAL_ERROR_INVALID_WRITE)
            << quint16(FPGA_DOUT_STATUS_ERROR_ACTIVE | FPGA_DOUT_STATUS_SAFE_ACTIVE)
            << quint8(FPGA_IO_FAULT_GLOBAL_ERROR | FPGA_IO_FAULT_DOUT_STATUS);
    }
    void runtimeFaultCancelsPendingOutputs(){
        QFETCH(quint16, globalError);
        QFETCH(quint16, doutStatus);
        QFETCH(quint8, reason);
        QCOMPARE(FPGA_IO_Init(), 0);
        const uint16_t queuedDacCode = FPGA_IO_CH0_SYNC_DIAG_ONLY ? FPGA_DAC_DEFAULT_SAFE_CODE : 0x3210u;
        QCOMPARE(FPGA_IO_DAC_Set(0, queuedDacCode), 0);
        QCOMPARE(FPGA_IO_DAC_Set(2, queuedDacCode), 0);
        FPGA_IO_DOUT_Set(FPGA_DOUT_VALID_MASK, 0u);
        FPGA_IO_DOUT_Enable(1);
        const auto beforeFault = registerWrites;

        forceDoutStatus = true;
        registers[FPGA_REG_GLOBAL_ERROR] = globalError;
        registers[FPGA_REG_DOUT_STATUS] = doutStatus;
        FPGA_IO_1msIsrService();
        QCOMPARE(FPGA_IO_Fault(), uint8_t(1));
        QCOMPARE(FPGA_IO_FaultReason(), uint8_t(reason));
        QCOMPARE(FPGA_IO_GlobalError(), uint16_t(globalError));
        QCOMPARE(registers[FPGA_REG_DAC_GLOBAL_CONTROL], uint16_t(FPGA_DAC_GLOBAL_ENABLE |
            FPGA_DAC_AUTO_REFRESH_ENABLE | FPGA_DAC_SAFE_REQUEST));
        QVERIFY(!(registers[FPGA_REG_GLOBAL_CONTROL] & FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
        QCOMPARE(registers[FPGA_REG_DOUT_SAFE_VALUE], uint16_t(FPGA_DOUT_DEFAULT_SAFE_VALUE));
        QCOMPARE(registerWrites[FPGA_REG_GLOBAL_CONTROL], beforeFault[FPGA_REG_GLOBAL_CONTROL] + 1u);
        QCOMPARE(registerWrites[FPGA_REG_DOUT_VALUE], beforeFault[FPGA_REG_DOUT_VALUE]);
        for (const auto address : {FPGA_REG_DAC0_VALUE_SHADOW, FPGA_REG_DAC1_VALUE_SHADOW, FPGA_REG_DAC2_VALUE_SHADOW}) {
            QCOMPARE(registerWrites[address], beforeFault[address]);
        }

        forceDoutStatus = false;
        updateDoutStatus();
        registers[FPGA_REG_GLOBAL_ERROR] = 0;
        registers[FPGA_REG_DIN_FILTERED] = 0x3au;
        registers[FPGA_REG_DIN_ACTIVE] = 0x05u;
        const auto latched = registerWrites;
        QCOMPARE(FPGA_IO_DAC_Set(0, queuedDacCode), -1);
        FPGA_IO_DAC_WriteIsr(2, queuedDacCode);
        FPGA_IO_DOUT_Set(FPGA_DOUT_VALID_MASK, 0u);
        FPGA_IO_DOUT_Enable(1);
        FPGA_IO_1msIsrService();
        QCOMPARE(FPGA_IO_GlobalError(), uint16_t(0));
        QCOMPARE(FPGA_IO_FaultReason(), uint8_t(reason));
        QCOMPARE(FPGA_IO_DIN_Level(), uint8_t(0x05u));
        FPGA_IO_DigitalSnapshot_t snapshot{};
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        QCOMPARE(snapshot.valid, uint8_t(1));
        QCOMPARE(snapshot.din_filtered, uint8_t(0x3a));
        QCOMPARE(snapshot.din_active, uint8_t(0x05));
        QCOMPARE(snapshot.dout_applied, uint8_t(FPGA_DOUT_DEFAULT_SAFE_VALUE));
        for (const auto address : {FPGA_REG_DAC0_VALUE_SHADOW, FPGA_REG_DAC1_VALUE_SHADOW,
                                   FPGA_REG_DAC2_VALUE_SHADOW, FPGA_REG_DOUT_VALUE,
                                   FPGA_REG_GLOBAL_CONTROL, FPGA_REG_DAC_GLOBAL_CONTROL}) {
            QCOMPARE(registerWrites[address], latched[address]);
        }

        healthyRegisters();
        QCOMPARE(FPGA_IO_Init(), 0);
        QCOMPARE(FPGA_IO_FaultReason(), uint8_t(0));
        QCOMPARE(FPGA_IO_DAC_Set(0, queuedDacCode), 0);
        FPGA_IO_1msIsrService();
        QCOMPARE(registers[FPGA_REG_DAC0_VALUE_SHADOW], queuedDacCode);
    }
    void ch0RejectsBadFrameAndKeepsLastAcceptedPosition(){
        QCOMPARE(FPGA_IO_Init(), 0);
        const auto publish = [](uint16_t window, uint16_t seq, uint16_t position, uint16_t status) {
            const int base = FPGA_REG_ENC_AUTO_WINDOW_BASE;
            registers[base] = position;
            registers[base + 2] = seq;
            registers[base + 3] = status;
            registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | window;
            FPGA_IO_1msIsrService();
        };
        publish(1u, 0u, 1000u, 0x0003u);
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(0)));
        QCOMPARE(FPGA_IO_ENC_Position(0), uint32_t(0));
        publish(2u, 0u, 1001u, 0x000bu);
        QVERIFY(FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(0)));
        QCOMPARE(FPGA_IO_ENC_Position(0), 1001u * encoderControlStep(0));
        publish(3u, 1u, 2000u, 0x001bu);
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(0)));
        QCOMPARE(FPGA_IO_ENC_Position(0), 1001u * encoderControlStep(0));
        QCOMPARE(FPGA_IO_ENC_Data(0)->sample_seq, uint16_t(0));
        publish(4u, 1u, 1002u, 0x000bu);
        QVERIFY(FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(0)));
        QCOMPARE(FPGA_IO_ENC_Position(0), 1002u * encoderControlStep(0));
        QCOMPARE(FPGA_IO_ENC_Data(0)->sample_seq, uint16_t(1));
    }
#if FPGA_IO_CH0_BISS18_NORMALIZE
    void ch0NativeWrapUsesOneControlStepAcrossMechanicalZero(){
        QCOMPARE(FPGA_IO_Init(), 0);
        const auto publishCH0 = [](uint16_t sequence, uint32_t raw) {
            const int base = FPGA_REG_ENC_AUTO_WINDOW_BASE;
            registers[base] = uint16_t(raw);
            registers[base + 1] = uint16_t(raw >> 16);
            registers[base + 2] = sequence;
            registers[base + 3] = 0x000bu;
            registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | sequence;
            FPGA_IO_1msIsrService();
        };
        constexpr uint32_t lastNativeCount = (1u << 18) - 1u;
        constexpr uint32_t lastPosition = (1u << 25) - 128u;
        publishCH0(1u, lastNativeCount);
        QCOMPARE(FPGA_IO_ENC_Position(0), lastPosition);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(0), uint8_t(1));
        QCOMPARE(FPGA_IO_ENC_Position(0), uint32_t(0));

        publishCH0(2u, 0u);
        QCOMPARE(FPGA_IO_ENC_Position(0), uint32_t(128));
        QCOMPARE(FPGA_IO_SetDirectionAxis(0, 1u, 2u), uint8_t(1));
        QCOMPARE(FPGA_IO_ENC_Position(0), lastPosition);

        publishCH0(3u, lastNativeCount);
        QCOMPARE(FPGA_IO_ENC_Position(0), uint32_t(0));
        publishCH0(4u, lastNativeCount - 1u);
        QCOMPARE(FPGA_IO_ENC_Position(0), uint32_t(128));
    }
#endif
    void ch2CommitsOnlyFreshValidCalibratedSamples(){
        QCOMPARE(FPGA_IO_Init(), 0);
        const auto publish = [](uint16_t window, uint16_t seq, uint32_t ch2Raw, uint16_t ch2Status) {
            const int base = FPGA_REG_ENC_AUTO_WINDOW_BASE;
            registers[base] = 1234u;
            registers[base + 2] = seq;
            registers[base + 3] = 0x000bu;
            registers[base + 10] = uint16_t(ch2Raw);
            registers[base + 11] = uint16_t(ch2Raw >> 16);
            registers[base + 12] = seq;
            registers[base + 13] = ch2Status;
            registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | window;
            FPGA_IO_1msIsrService();
        };
        constexpr uint32_t rawOrigin = encoderRawFactoryOrigin(2);
        constexpr uint32_t basePosition = encoderFactoryOriginResidual(2);
        constexpr uint32_t controlStep = encoderControlStep(2);
        publish(1u, 0u, rawOrigin, 0x0003u);
        QCOMPARE(FPGA_IO_ENC_Position(2), uint32_t(0));
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(2)));
        publish(2u, 0u, rawOrigin, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_Position(0), 1234u * encoderControlStep(0));
        QCOMPARE(FPGA_IO_ENC_Data(2)->position, basePosition);
        QVERIFY(FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(2)));
        constexpr uint32_t rawMask = encoderRawMask(2);
        constexpr uint32_t step = FPGA_IO_CH2_REVERSE_COORDINATE ? rawMask : 1u;
        const uint32_t positive = (rawOrigin + step) & rawMask;
        const uint32_t negative = (rawOrigin - step) & rawMask;
        constexpr uint32_t expectedPositive = (basePosition + controlStep) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
        constexpr uint32_t expectedNegative = (basePosition - controlStep) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
        publish(3u, 1u, positive, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_Position(2), expectedPositive);
        publish(4u, 1u, negative, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_Position(2), expectedPositive);
        publish(5u, 1u, rawOrigin, 0u);
        QCOMPARE(FPGA_IO_ENC_Position(2), expectedPositive);
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(2)));
        publish(6u, 1u, negative, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_Position(2), expectedPositive);
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(2)));
        publish(7u, 2u, negative, 0x001bu);
        QCOMPARE(FPGA_IO_ENC_Position(2), expectedPositive);
        QCOMPARE(FPGA_IO_ENC_Data(2)->sample_seq, uint16_t(1));
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(2)));
        publish(8u, 2u, negative, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_Position(2), expectedNegative);
        QCOMPARE(FPGA_IO_ENC_Data(2)->sample_seq, uint16_t(2));
        QVERIFY(FPGA_IO_ENC_FeedbackValid(FPGA_IO_ENC_Data(2)));
    }
#if FPGA_IO_CH2_BISS18_NORMALIZE
    void ch2NativeWrapPreservesFactoryCoordinateAndRejectsOutOfRangeFeedback(){
        QCOMPARE(FPGA_IO_Init(),0);
        const auto publish=[](uint16_t seq,uint32_t raw){
            const int base=FPGA_REG_ENC_AUTO_WINDOW_BASE+10;
            registers[base]=uint16_t(raw);
            registers[base+1]=uint16_t(raw>>16);
            registers[base+2]=seq;
            registers[base+3]=0x000bu;
            registers[FPGA_REG_ENC_AUTO_INFO]=FPGA_ENC_SNAPSHOT_VALID|seq;
            FPGA_IO_1msIsrService();
        };
        constexpr uint32_t rawMax=FPGA_IO_BISS_POSITION_MASK;
        constexpr uint32_t mask=FPGA_IO_ENC_CONTROL_POSITION_MASK;
        constexpr uint32_t scale=encoderControlStep(2);
        constexpr uint32_t forwardStep=FPGA_IO_CH2_REVERSE_COORDINATE ? (0u-scale)&mask : scale;
        const auto *sample=FPGA_IO_ENC_Data(2);

        publish(1,rawMax);
        const uint32_t scaled=rawMax*scale;
        const uint32_t factoryPosition=FPGA_IO_CH2_REVERSE_COORDINATE ? FPGA_IO_CH2_ZERO_COUNT-scaled :
                                                                     scaled-FPGA_IO_CH2_ZERO_COUNT;
        QCOMPARE(sample->position,factoryPosition&mask);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(2),uint8_t(1));
        QCOMPARE(sample->position,uint32_t(0));

        publish(2,0);
        QCOMPARE(sample->position,forwardStep);
        QVERIFY(FPGA_IO_ENC_FeedbackValid(sample));
        publish(3,rawMax+1u);
        QCOMPARE(sample->position,forwardStep);
        QCOMPARE(sample->sample_seq,uint16_t(2));
        QVERIFY(!FPGA_IO_ENC_FeedbackValid(sample));
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(2),uint8_t(0));

        publish(4,1);
        QCOMPARE(sample->position,(2u*forwardStep)&mask);
        QCOMPARE(sample->sample_seq,uint16_t(4));
        QVERIFY(FPGA_IO_ENC_FeedbackValid(sample));
        publish(5,rawMax);
        QCOMPARE(sample->position,uint32_t(0));
    }
#endif
    void mechanicalZeroUsesFreshValidSamples_data(){
        QTest::addColumn<int>("axis");
        QTest::newRow("azimuth") << 0;
        QTest::newRow("roll") << 2;
    }
    void mechanicalZeroUsesFreshValidSamples(){
        QFETCH(int, axis);
        QCOMPARE(FPGA_IO_Init(), 0);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t(axis)), uint8_t(0));
        constexpr uint32_t mask = FPGA_IO_ENC_CONTROL_POSITION_MASK;
        const uint32_t controlStep = encoderControlStep(axis);
        const uint32_t rawMask = encoderRawMask(axis);
        const uint32_t step = axis == 2 && FPGA_IO_CH2_REVERSE_COORDINATE ? rawMask : 1u;
        const uint32_t origin = encoderRawFactoryOrigin(axis);
        const uint32_t basePosition = (encoderFactoryOriginResidual(axis) + 12345u * controlStep) & mask;
        const uint32_t rawAtZero = (origin + 12345u * step) & rawMask;
        const uint32_t rawAhead = (rawAtZero + step) & rawMask;
        const uint32_t rawBehind = (rawAtZero - step) & rawMask;
        const uint8_t other = uint8_t(2 - axis);
        const auto publish = [axis, other](uint16_t window, uint16_t seq, uint32_t raw,
                                          uint16_t status) {
            const int base = FPGA_REG_ENC_AUTO_WINDOW_BASE + 5 * axis;
            registers[base] = uint16_t(raw);
            registers[base + 1] = uint16_t(raw >> 16);
            registers[base + 2] = seq;
            registers[base + 3] = status;
            const int otherBase = FPGA_REG_ENC_AUTO_WINDOW_BASE + 5 * other;
            registers[otherBase] = 4321u;
            registers[otherBase + 2] = window;
            registers[otherBase + 3] = 0x000bu;
            registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | window;
            FPGA_IO_1msIsrService();
        };

        publish(1u, 0xffffu, rawAtZero, 0x000bu);
        const auto *sample = FPGA_IO_ENC_Data(uint8_t(axis));
        const uint32_t otherPosition = FPGA_IO_ENC_Position(other);
        const auto readsBefore = reads, writesBefore = writes;
        QCOMPARE(sample->position, basePosition);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(1u), uint8_t(0));
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t(axis)), uint8_t(1));
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t(axis)), uint8_t(1));
        QCOMPARE(reads, readsBefore);
        QCOMPARE(writes, writesBefore);
        QCOMPARE(sample->position, uint32_t(0));
        QCOMPARE(sample->sample_seq, uint16_t(0xffffu));
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), basePosition);
        QCOMPARE(FPGA_IO_ENC_Position(other), otherPosition);

        publish(2u, 0u, rawAhead, 0x000bu);
        QCOMPARE(sample->position, controlStep);
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), (basePosition + controlStep) & mask);
        publish(3u, 0u, rawBehind, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t(axis)), uint8_t(0));
        QCOMPARE(sample->position, controlStep);
        publish(4u, 1u, rawBehind, 0x001bu);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t(axis)), uint8_t(0));
        QCOMPARE(sample->position, controlStep);
        publish(5u, 1u, rawBehind, 0x000bu);
        QCOMPARE(sample->position, (0u - controlStep) & mask);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t(axis)), uint8_t(1));
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), (basePosition - controlStep) & mask);

        healthyRegisters();
        QCOMPARE(FPGA_IO_Init(), 0);
        publish(1u, 0u, rawAtZero, 0x000bu);
        QCOMPARE(FPGA_IO_ENC_Position(uint8_t(axis)), basePosition);
    }
    void runtimeDirectionPreservesCalibratedPositionAndZero_data(){
        QTest::addColumn<int>("axis");
        QTest::newRow("azimuth") << 0;
        QTest::newRow("roll") << 2;
    }
    void runtimeDirectionPreservesCalibratedPositionAndZero(){
        QFETCH(int, axis);
        QCOMPARE(FPGA_IO_Init(), 0);
        constexpr uint32_t mask = FPGA_IO_ENC_CONTROL_POSITION_MASK;
        const uint32_t controlStep = encoderControlStep(axis);
        const uint8_t defaultMeasurement = axis == 2 && FPGA_IO_CH2_REVERSE_COORDINATE ? 2u : 1u;
        const uint8_t defaultDac = axis == 2 && FPGA_IO_CH2_REVERSE_DAC ? 2u : 1u;
        const uint8_t other = uint8_t(2 - axis);
        const uint8_t otherMeasurement = FPGA_IO_DirectionAxis(other, 1u);
        const uint8_t otherDac = FPGA_IO_DirectionAxis(other, 0u);
        QCOMPARE(FPGA_IO_DirectionAxis(axis, 1u), defaultMeasurement);
        QCOMPARE(FPGA_IO_DirectionAxis(axis, 0u), defaultDac);
        QCOMPARE(FPGA_IO_DirectionsMatchedAxis(axis), uint8_t(1));
        QCOMPARE(FPGA_IO_SetDirectionAxis(1u, 1u, 2u), uint8_t(0));
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 2u, 1u), uint8_t(0));
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 1u, 0u), uint8_t(0));

        const uint32_t rawMask = encoderRawMask(axis);
        const uint32_t step = defaultMeasurement == 2u ? rawMask : 1u;
        const uint32_t origin = encoderRawFactoryOrigin(axis);
        const uint32_t basePosition = encoderFactoryOriginResidual(axis);
        const auto publish = [axis, step, origin, rawMask](uint16_t seq, uint32_t baseCount) {
            const int base = FPGA_REG_ENC_AUTO_WINDOW_BASE + 5 * axis;
            const uint32_t raw = (origin + step * baseCount) & rawMask;
            registers[base] = uint16_t(raw);
            registers[base + 1] = uint16_t(raw >> 16);
            registers[base + 2] = seq;
            registers[base + 3] = 0x000bu;
            registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | seq;
            FPGA_IO_1msIsrService();
        };
        publish(1u, 100u);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(axis), uint8_t(1));
        publish(2u, 101u);
        const auto *sample = FPGA_IO_ENC_Data(axis);
        QCOMPARE(sample->position, controlStep);

        const auto readsBefore = reads, writesBefore = writes;
        const uint8_t reversedMeasurement = uint8_t(3u - defaultMeasurement);
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 1u, reversedMeasurement), uint8_t(1));
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 1u, reversedMeasurement), uint8_t(1));
        QCOMPARE(FPGA_IO_DirectionAxis(axis, 1u), reversedMeasurement);
        QCOMPARE(sample->position, (0u - controlStep) & mask);
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), (basePosition + 101u * controlStep) & mask);
        QCOMPARE(sample->sample_seq, uint16_t(2));
        QVERIFY(FPGA_IO_ENC_FeedbackValid(sample));
        QCOMPARE(FPGA_IO_DirectionsMatchedAxis(axis), uint8_t(1));
        const uint8_t reversedDac = uint8_t(3u - defaultDac);
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 0u, reversedDac), uint8_t(1));
        QCOMPARE(FPGA_IO_DirectionsMatchedAxis(axis), uint8_t(1));
        QCOMPARE(FPGA_IO_DAC_Voltage(axis,1.5f), reversedDac == 2u ? -1.5f : 1.5f);
        QCOMPARE(FPGA_IO_DAC_Voltage(axis,0.f), 0.f);
        QCOMPARE(reads, readsBefore);
        QCOMPARE(writes, writesBefore);
        QCOMPARE(FPGA_IO_DirectionAxis(other, 1u), otherMeasurement);
        QCOMPARE(FPGA_IO_DirectionAxis(other, 0u), otherDac);

        publish(3u, 100u);
        QCOMPARE(sample->position, uint32_t(0));
        publish(4u, 102u);
        QCOMPARE(sample->position, (0u - 2u * controlStep) & mask);
        QCOMPARE(FPGA_IO_ENC_SetMechanicalZeroNow(axis), uint8_t(1));
        publish(5u, 103u);
        QCOMPARE(sample->position, (0u - controlStep) & mask);
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), (basePosition + 103u * controlStep) & mask);
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 1u, defaultMeasurement), uint8_t(1));
        QCOMPARE(sample->position, controlStep);
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), (basePosition + 103u * controlStep) & mask);

        healthyRegisters();
        QCOMPARE(FPGA_IO_Init(), 0);
        QCOMPARE(FPGA_IO_DirectionAxis(axis, 1u), defaultMeasurement);
        QCOMPARE(FPGA_IO_DirectionAxis(axis, 0u), defaultDac);
        QCOMPARE(FPGA_IO_DirectionsMatchedAxis(axis), uint8_t(1));
        publish(1u, 103u);
        QCOMPARE(FPGA_IO_ENC_Position(axis), (basePosition + 103u * controlStep) & mask);

        healthyRegisters();
        QCOMPARE(FPGA_IO_Init(), 0);
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 0u, reversedDac), uint8_t(1));
        QCOMPARE(FPGA_IO_SetDirectionAxis(axis, 1u, reversedMeasurement), uint8_t(1));
        const uint32_t savedZero = (0u - (basePosition + 102u * controlStep)) & mask;
        QCOMPARE(FPGA_IO_ENC_RestoreMechanicalZero(axis, mask + 1u), uint8_t(0));
        QCOMPARE(FPGA_IO_ENC_RestoreMechanicalZero(1u, savedZero), uint8_t(0));
        QCOMPARE(FPGA_IO_ENC_RestoreMechanicalZero(axis, savedZero), uint8_t(1));
        publish(1u, 103u);
        QCOMPARE(FPGA_IO_ENC_Position(axis), (0u - controlStep) & mask);
        QCOMPARE(FPGA_IO_ENC_BasePosition(sample), (basePosition + 103u * controlStep) & mask);
        QCOMPARE(FPGA_IO_ENC_RestoreMechanicalZero(axis, 0u), uint8_t(0));
        publish(2u, 102u);
        QCOMPARE(FPGA_IO_ENC_Position(axis), uint32_t(0));
    }
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    void synchronizedCh2ReadsPreviousFrameBeforeTriggeringNext(){
        QCOMPARE(FPGA_IO_Init(), 0);
        const auto publish = [](uint16_t window, uint16_t sample){
            registers[FPGA_REG_ENC_AUTO_WINDOW_BASE+12] = sample;
            registers[FPGA_REG_ENC_AUTO_WINDOW_BASE+13] = 0x000bu;
            registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | window;
        };
        publish(1u, 0xffffu);
        const auto readsBeforeTick = reads;
        FPGA_IO_1msIsrService();
        QCOMPARE(ch2Triggers, uint32_t(2));
        QCOMPARE(snapshotReadsAtCh2Trigger - readsBeforeTick, uint32_t(19));
        QCOMPARE(FPGA_IO_ENC_Data(2)->sample_seq, uint16_t(0xffffu));
        publish(2u, 0u);
        FPGA_IO_1msIsrService();
        QCOMPARE(FPGA_IO_ENC_Data(2)->sample_seq, uint16_t(0));
        FPGA_IO_1msIsrService();
        publish(3u, 2u);
        FPGA_IO_1msIsrService();
        QCOMPARE(ch2Triggers, uint32_t(5));
        QCOMPARE(uint32_t(fpga_ch2_sync_diag.ticks), uint32_t(4));
        QCOMPARE(uint32_t(fpga_ch2_sync_diag.no_new_sample_ticks), uint32_t(1));
        QCOMPARE(uint32_t(fpga_ch2_sync_diag.sequence_gap_ticks), uint32_t(1));
    }
#endif
#if FPGA_IO_CH0_SYNC_DIAG
    void syncDiagnosticTriggersAfterReadingAndCountsSequenceErrors(){
        QCOMPARE(FPGA_IO_Init(), 0);
        registers[FPGA_REG_ENC_AUTO_WINDOW_BASE + 3] = 0x000bu;
        registers[FPGA_REG_ENC_AUTO_WINDOW_BASE + 2] = 0xffffu;
        registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | 1u;
        const auto readsBeforeTick = reads;
        FPGA_IO_1msIsrService();
        QCOMPARE(ch0Triggers, uint32_t(2));
        QCOMPARE(snapshotReadsAtTrigger - readsBeforeTick, uint32_t(19));
        QCOMPARE(FPGA_IO_ENC_Data(0)->sample_seq, uint16_t(0xffffu));
        registers[FPGA_REG_ENC_AUTO_WINDOW_BASE + 2] = 0u;
        registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | 2u;
        FPGA_IO_1msIsrService();
        FPGA_IO_1msIsrService();
        registers[FPGA_REG_ENC_AUTO_WINDOW_BASE + 2] = 2u;
        registers[FPGA_REG_ENC_AUTO_INFO] = FPGA_ENC_SNAPSHOT_VALID | 3u;
        FPGA_IO_1msIsrService();
        QCOMPARE(ch0Triggers, uint32_t(5));
        QCOMPARE(uint32_t(fpga_ch0_sync_diag.ticks), uint32_t(4));
        QCOMPARE(uint32_t(fpga_ch0_sync_diag.no_new_sample_ticks), uint32_t(1));
        QCOMPARE(uint32_t(fpga_ch0_sync_diag.sequence_gap_ticks), uint32_t(1));
    }
#endif
#if FPGA_IO_CH0_SYNC_DIAG && !FPGA_IO_CH0_SYNC_CLOSED_LOOP
    void syncDiagnosticRejectsNonSafeDacWrites(){
        QCOMPARE(FPGA_IO_Init(), 0);
        for (uint8_t axis : {0u, 2u}) {
            QCOMPARE(FPGA_IO_DAC_Set(axis, 0x1234u), -1);
            FPGA_IO_DAC_WriteIsr(axis, 0x5678u);
        }
        FPGA_IO_1msIsrService();
        QCOMPARE(registers[FPGA_REG_DAC0_VALUE_SHADOW], uint16_t(FPGA_DAC_DEFAULT_SAFE_CODE));
        QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW], uint16_t(FPGA_DAC_DEFAULT_SAFE_CODE));
    }
#else
    void dualAxisDacWritesRemainIndependent(){
        QCOMPARE(FPGA_IO_Init(),0);
        QCOMPARE(FPGA_IO_DAC_Set(0,0x1234),0);
        interruptMask=1;QCOMPARE(FPGA_IO_DAC_Set(2,0xabcd),0);QCOMPARE(interruptMask,uint32_t(1));interruptMask=0;
        FPGA_IO_1msIsrService();
        QCOMPARE(registers[FPGA_REG_DAC0_VALUE_SHADOW],uint16_t(0x1234));
        QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW],uint16_t(0xabcd));
        FPGA_IO_DAC_WriteIsr(0,0x4567);FPGA_IO_DAC_WriteIsr(2,0xcdef);
        const auto commitsBefore=registerWrites[FPGA_REG_DAC_COMMIT];
        FPGA_IO_DAC_CommitIsr(0x05u);
        QCOMPARE(registerWrites[FPGA_REG_DAC_COMMIT],commitsBefore+1u);
        QCOMPARE(registers[FPGA_REG_DAC_COMMIT],uint16_t(0x0005u));
        FPGA_IO_DAC_CommitIsr(0u);
        QCOMPARE(registerWrites[FPGA_REG_DAC_COMMIT],commitsBefore+1u);
        FPGA_IO_1msIsrService();
        QCOMPARE(registers[FPGA_REG_DAC0_VALUE_SHADOW],uint16_t(0x4567));
        QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW],uint16_t(0xcdef));
        QCOMPARE(registers[FPGA_REG_DAC1_VALUE_SHADOW],uint16_t(FPGA_DAC_DEFAULT_SAFE_CODE));
    }
#endif
};
QTEST_GUILESS_MAIN(FpgaSafetyTests)
#include "fpga_safety_tests.moc"
