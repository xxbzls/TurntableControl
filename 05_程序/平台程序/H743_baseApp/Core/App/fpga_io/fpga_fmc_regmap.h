#ifndef FPGA_FMC_REGMAP_H
#define FPGA_FMC_REGMAP_H

#include <stdint.h>

#define FPGA_FMC_BASE_ADDR             0x60000000u
#define FPGA_FMC_WORD_OFFSET(addr)     ((uint32_t)(addr) * 2u)
#define FPGA_FMC_REG16(addr)           (*(volatile uint16_t *)(FPGA_FMC_BASE_ADDR + FPGA_FMC_WORD_OFFSET(addr)))
#define FPGA_FMC_READ(addr)            FPGA_FMC_REG16(addr)
#define FPGA_FMC_WRITE(addr, value)    (FPGA_FMC_REG16(addr) = (uint16_t)(value))

#define FPGA_REG_DEVICE_ID             0x00u
#define FPGA_REG_FPGA_VERSION          0x01u
#define FPGA_REG_REGMAP_VERSION        0x02u
#define FPGA_REG_GLOBAL_STATUS         0x04u
#define FPGA_REG_GLOBAL_ERROR          0x05u
#define FPGA_REG_GLOBAL_CONTROL        0x10u
#define FPGA_REG_GLOBAL_COMMAND        0x11u
/* FPGA_RUN_LED_OUT_IO为硬件心跳；FPGA_STATUS_LED_OUT_IO反映全局错误。 */
#define FPGA_REG_DOUT_VALUE            0x70u
#define FPGA_REG_DOUT_APPLIED          0x71u
#define FPGA_REG_DOUT_SET              0x72u
#define FPGA_REG_DOUT_CLEAR            0x73u
#define FPGA_REG_DOUT_TOGGLE           0x74u
#define FPGA_REG_DOUT_ENABLE           0x75u
#define FPGA_REG_DOUT_SAFE_VALUE       0x76u
#define FPGA_REG_DOUT_STATUS           0x77u
#define FPGA_REG_DIN_RAW               0x78u
#define FPGA_REG_DIN_FILTERED          0x79u
#define FPGA_REG_DIN_RISING            0x7Au
#define FPGA_REG_DIN_FALLING           0x7Bu
#define FPGA_REG_DIN_FILTER_CFG        0x7Cu
#define FPGA_REG_DIN_ACTIVE            0x7Du
#define FPGA_REG_DIN_ACTIVE_LOW_MASK   0x7Eu
#define FPGA_REG_FMC_WRITE_COUNT_LO    0x80u
#define FPGA_REG_FMC_WRITE_COUNT_HI    0x81u
#define FPGA_REG_INVALID_WRITE_COUNT   0x84u
#define FPGA_REG_LAST_WRITE_ADDR       0x86u
#define FPGA_REG_LAST_WRITE_DATA       0x87u
#define FPGA_REG_LAST_COMMAND          0x88u
#define FPGA_REG_DAC0_VALUE_SHADOW     0x60u
/* DAC寄存器区0x60~0x6F：三路影子/已发送/配置/状态及公共控制。 */
#define FPGA_REG_DAC0_VALUE_APPLIED    0x61u
#define FPGA_REG_DAC0_CFG_BASIC        0x62u
#define FPGA_REG_DAC0_CONTROL_STATUS   0x63u
#define FPGA_REG_DAC1_VALUE_SHADOW     0x64u
#define FPGA_REG_DAC1_VALUE_APPLIED    0x65u
#define FPGA_REG_DAC1_CFG_BASIC        0x66u
#define FPGA_REG_DAC1_CONTROL_STATUS   0x67u
#define FPGA_REG_DAC2_VALUE_SHADOW     0x68u
#define FPGA_REG_DAC2_VALUE_APPLIED    0x69u
#define FPGA_REG_DAC2_CFG_BASIC        0x6Au
#define FPGA_REG_DAC2_CONTROL_STATUS   0x6Bu
#define FPGA_REG_DAC_GLOBAL_CONTROL    0x6Cu
#define FPGA_REG_DAC_COMMIT            0x6Du
#define FPGA_REG_DAC_GLOBAL_STATUS     0x6Eu
#define FPGA_REG_DAC_REFRESH_PERIOD    0x6Fu
#define FPGA_REG_ENC0_POS_LO            0x20u
#define FPGA_REG_ENC0_STATUS            0x22u
#define FPGA_REG_ENC0_SAMPLE_SEQ        0x24u
#define FPGA_REG_ENC0_CFG_BASIC         0x38u
#define FPGA_REG_ENC0_CLOCK_DIV         0x39u
#define FPGA_REG_ENC0_PERIOD_LO         0x3Au
#define FPGA_REG_ENC0_PERIOD_HI         0x3Bu
#define FPGA_REG_ENC0_ACK_TIMEOUT       0x3Cu
#define FPGA_REG_ENC0_FRAME_TIMEOUT     0x3Du
#define FPGA_REG_ENC0_CONTROL           0x3Fu
#define FPGA_REG_ENC_CHANNEL_STRIDE     0x08u
#define FPGA_REG_ENC_GLOBAL_COMMAND      0x50u
#define FPGA_REG_ENC_SNAPSHOT_INFO       0x51u
#define FPGA_REG_ENC_MULTITURN_BASE       0x52u
#define FPGA_REG_ENC_RAW_MULTITURN_RT_BASE 0x58u
#define FPGA_REG_ENC_MULTITURN_SNAPSHOT_BASE 0xB0u
#define FPGA_REG_ENC_RAW_MULTITURN_SNAPSHOT_BASE 0xB6u
#define FPGA_REG_ENC_RAW_BASE            0xC0u
#define FPGA_REG_ENC_RAW_CRC5_BASE       0xD8u
#define FPGA_REG_ENC_RAW_CRC_BASE        FPGA_REG_ENC_RAW_CRC5_BASE
#define FPGA_REG_ENC_CRC_ERROR_COUNT_BASE 0xDBu
#define FPGA_REG_ENC_VALID_SNAPSHOT_BASE 0xE0u
/* FPGA自动最新值连续窗口：0x90为{VALID,发布序号}，0x91~0x9F共15个half-word。 */
#define FPGA_REG_ENC_AUTO_INFO           0x90u
#define FPGA_REG_ENC_AUTO_WINDOW_BASE    0x91u
#define FPGA_REG_BACKUP_TEST_BASE      0xA0u
#define FPGA_REG_BACKUP_TEST_COUNT     16u

#define FPGA_DEVICE_ID_VALUE           0x4650u
#define FPGA_REGMAP_VERSION_VALUE      0x0106u
#define FPGA_FPGA_VERSION_VALUE        0x0105u
#define FPGA_GLOBAL_STATUS_READY       (1u << 0)
#define FPGA_GLOBAL_ERROR_INVALID_WRITE (1u << 0)
#define FPGA_GLOBAL_CONTROL_DOUT_ENABLE (1u << 3)

#define FPGA_DOUT_VALID_MASK           0x003Fu
#define FPGA_DOUT_DEFAULT_SAFE_VALUE   0x003Fu
#define FPGA_DOUT_STATUS_GLOBAL_ENABLE (1u << 0)
#define FPGA_DOUT_STATUS_ERROR_ACTIVE  (1u << 1)
#define FPGA_DOUT_STATUS_SAFE_ACTIVE   (1u << 2)

#define FPGA_DOUT_INNER_ALARM          (1u << 0)
#define FPGA_DOUT_INNER_ENABLE         (1u << 1)
#define FPGA_DOUT_MID_ALARM            (1u << 2)
#define FPGA_DOUT_MID_ENABLE           (1u << 3)
#define FPGA_DOUT_OUTER_ALARM          (1u << 4)
#define FPGA_DOUT_OUTER_ENABLE         (1u << 5)

#define FPGA_DIN_VALID_MASK            0x003Fu
#define FPGA_DIN_DEFAULT_FILTER_CFG    0x8064u
#define FPGA_DIN_DEFAULT_ACTIVE_LOW    0x003Fu

/* DAC8560配置位与公共控制位。影子模式为默认模式，自动刷新边界读取最新值。 */
#define FPGA_DAC_TYPE_DAC8560          0x0001u
#define FPGA_DAC_CFG_AUTO_REFRESH_SHADOW (1u << 4)
#define FPGA_DAC_CFG_ENABLE            (1u << 12)
#define FPGA_DAC_CFG_COMMIT_MODE       (1u << 13)
#define FPGA_DAC_GLOBAL_ENABLE         (1u << 0)
#define FPGA_DAC_SAFE_REQUEST          (1u << 1)
#define FPGA_DAC_AUTO_REFRESH_ENABLE   (1u << 2)
#define FPGA_DAC_DEFAULT_SAFE_CODE     0x8000u
#define FPGA_DAC_DEFAULT_REFRESH_10US  100u

#define FPGA_ENC_PROTOCOL_BISSC          0x0001u
#define FPGA_ENC_PROTOCOL_ENDAT22        0x0003u
#define FPGA_ENC_CFG_ENABLE             (1u << 10)
#define FPGA_ENC_CONTROL_COMMIT         (1u << 0)
#define FPGA_ENC_CONTROL_START_ONCE     (1u << 1)
#define FPGA_ENC_CONTROL_AUTO_ENABLE    (1u << 5)
#define FPGA_ENC_GLOBAL_SYNC_START       (1u << 0)
#define FPGA_ENC_GLOBAL_SNAPSHOT         (1u << 1)
#define FPGA_ENC_SNAPSHOT_VALID          (1u << 15)

#endif
