#ifndef INS_RECEIVER_H
#define INS_RECEIVER_H

#include <stdint.h>

/* An already-open Keil project may still pass the previous option name.
 * In this firmware either enabled option selects the physical RS422-3 (UART4). */
#ifndef TT_INS_RS422_3_RX
#if defined(TT_INS_RS422_2_RX)
#define TT_INS_RS422_3_RX TT_INS_RS422_2_RX
#else
#define TT_INS_RS422_3_RX 0
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define INS_FRAME_BYTES 32u
enum { INS_NAV_FINE_ALIGNMENT = 0x02, INS_NAV_AUTONOMOUS = 0x03, INS_NAV_INTEGRATED = 0x04 };

typedef struct {
    float gyroDps[3];
    float accelG[3];
    float rollDeg;
    float pitchDeg;
    float headingDeg;
    uint8_t status;   /* Raw navigation status byte. */
    uint8_t sequence;
} InsSample;

typedef struct {
    InsSample latest;
    uint32_t lastReceiveMs; /* MCU processing tick of the last checksum-valid frame. */
    uint32_t lastSampleMs;  /* MCU processing tick of the last non-duplicate sample. */
    uint32_t frames;        /* Includes duplicates. Zero means no frame received. */
    uint32_t checksumErrors;
    uint32_t sequenceGaps;  /* Discontinuities between different sequences. */
    uint32_t duplicates;
    uint8_t buffer[INS_FRAME_BYTES];
    uint8_t buffered;
} InsReceiver;

extern InsReceiver g_ins_receiver;

/* Initialize the receiver to zero, then feed arbitrary chunks of the byte stream. */
void InsReceiver_Feed(InsReceiver *receiver, const uint8_t *data, uint16_t length,
                      uint32_t nowMs);

#ifdef __cplusplus
}
#endif

#endif
