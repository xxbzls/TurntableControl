#include <QtTest>
#include <array>
extern "C" {
#include "fpga_io.h"
#include "fpga_fmc_regmap.h"
}
namespace {
std::array<uint16_t,256> registers;
uint32_t milliseconds,reads,writes,interruptMask;
void healthyRegisters(){
    registers.fill(0);milliseconds=reads=writes=interruptMask=0;
    registers[FPGA_REG_DEVICE_ID]=FPGA_DEVICE_ID_VALUE;
    registers[FPGA_REG_FPGA_VERSION]=FPGA_FPGA_VERSION_VALUE;
    registers[FPGA_REG_REGMAP_VERSION]=FPGA_REGMAP_VERSION_VALUE;
    registers[FPGA_REG_GLOBAL_STATUS]=FPGA_GLOBAL_STATUS_READY;
    registers[FPGA_REG_DOUT_APPLIED]=FPGA_DOUT_DEFAULT_SAFE_VALUE;
    for(int a=0;a<3;++a)registers[FPGA_REG_DAC0_VALUE_APPLIED+a*4]=FPGA_DAC_DEFAULT_SAFE_CODE;
}
void assertNoRuntimeBusAccess(){
    const auto previousReads=reads,previousWrites=writes;
    QCOMPARE(FPGA_IO_DAC_Set(2,0),-1);FPGA_IO_DAC_WriteIsr(2,0);FPGA_IO_1msIsrService();
    QCOMPARE(reads,previousReads);QCOMPARE(writes,previousWrites);
}
}
extern "C" {
uint16_t TT_TestFPGARead(uint16_t address){++reads;return registers.at(address);}
void TT_TestFPGAWrite(uint16_t address,uint16_t value){++writes;registers.at(address)=value;}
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
        const std::array<uint16_t,8> endatConfiguration={
            uint16_t(FPGA_ENC_PROTOCOL_ENDAT22|(25u<<4)|FPGA_ENC_CFG_ENABLE),
            24u,50000u,0u,250u,5000u,0u,
            uint16_t(FPGA_ENC_CONTROL_COMMIT|FPGA_ENC_CONTROL_AUTO_ENABLE)
        };
        auto bissConfiguration=endatConfiguration;
        bissConfiguration[0]=uint16_t(FPGA_ENC_PROTOCOL_BISSC|(24u<<4)|FPGA_ENC_CFG_ENABLE);
        bissConfiguration[4]=2000u;
        for(int offset=0;offset<8;++offset){
            QCOMPARE(registers[FPGA_REG_ENC0_CFG_BASIC+offset],endatConfiguration[offset]);
            QCOMPARE(registers[FPGA_REG_ENC0_CFG_BASIC+FPGA_REG_ENC_CHANNEL_STRIDE+offset],bissConfiguration[offset]);
            QCOMPARE(registers[FPGA_REG_ENC0_CFG_BASIC+2*FPGA_REG_ENC_CHANNEL_STRIDE+offset],endatConfiguration[offset]);
        }
        QCOMPARE(FPGA_IO_DAC_Set(2,0x1234),0);const auto previousWrites=writes;FPGA_IO_1msIsrService();
        QVERIFY(writes>previousWrites);QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW],uint16_t(0x1234));
    }
    void successfulReinitializationClearsLatchedFailure(){
        registers[FPGA_REG_DAC_GLOBAL_STATUS]=1u<<2;QVERIFY(FPGA_IO_Init()!=0);
        healthyRegisters();QCOMPARE(FPGA_IO_Init(),0);QCOMPARE(FPGA_IO_Ready(),uint8_t(1));QCOMPARE(FPGA_IO_InitErrors(),uint8_t(0));
    }
    void dualAxisDacWritesRemainIndependent(){
        QCOMPARE(FPGA_IO_Init(),0);
        QCOMPARE(FPGA_IO_DAC_Set(0,0x1234),0);
        interruptMask=1;QCOMPARE(FPGA_IO_DAC_Set(2,0xabcd),0);QCOMPARE(interruptMask,uint32_t(1));interruptMask=0;
        FPGA_IO_1msIsrService();
        QCOMPARE(registers[FPGA_REG_DAC0_VALUE_SHADOW],uint16_t(0x1234));
        QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW],uint16_t(0xabcd));
        FPGA_IO_DAC_WriteIsr(0,0x4567);FPGA_IO_DAC_WriteIsr(2,0xcdef);
        FPGA_IO_1msIsrService();
        QCOMPARE(registers[FPGA_REG_DAC0_VALUE_SHADOW],uint16_t(0x4567));
        QCOMPARE(registers[FPGA_REG_DAC2_VALUE_SHADOW],uint16_t(0xcdef));
        QCOMPARE(registers[FPGA_REG_DAC1_VALUE_SHADOW],uint16_t(FPGA_DAC_DEFAULT_SAFE_CODE));
    }
};
QTEST_GUILESS_MAIN(FpgaSafetyTests)
#include "fpga_safety_tests.moc"
