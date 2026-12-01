#include "ins_receiver.h"

#include <string.h>

#define INS_HEADER_BYTE 0xaau
#define INS_STATUS_OFFSET 29u
#define INS_SEQUENCE_OFFSET 30u
#define INS_CHECKSUM_OFFSET 31u

InsReceiver g_ins_receiver;

static void increment_counter(uint32_t *value)
{
    if (*value != UINT32_MAX) {
        ++*value;
    }
}

static uint32_t read_unsigned24(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) | ((uint32_t)bytes[2] << 16);
}

static int32_t read_signed24(const uint8_t *bytes)
{
    const int32_t value = (int32_t)read_unsigned24(bytes);
    return (value & 0x800000) != 0 ? value - 0x1000000 : value;
}

static int checksum_valid(const uint8_t *frame)
{
    uint8_t sum = 0u;
    for (unsigned i = 2u; i < INS_CHECKSUM_OFFSET; ++i) {
        sum = (uint8_t)(sum + frame[i]);
    }
    return sum == frame[INS_CHECKSUM_OFFSET];
}

static void accept_frame(InsReceiver *receiver, uint32_t nowMs)
{
    const uint8_t *frame = receiver->buffer;
    const uint8_t sequence = frame[INS_SEQUENCE_OFFSET];
    const int hasPrevious = receiver->frames != 0u;
    increment_counter(&receiver->frames);
    receiver->lastReceiveMs = nowMs;
    if (hasPrevious) {
        if (sequence == receiver->latest.sequence) {
            increment_counter(&receiver->duplicates);
            return;
        }
        if (sequence != (uint8_t)(receiver->latest.sequence + 1u)) {
            increment_counter(&receiver->sequenceGaps);
        }
    }

    for (unsigned axis = 0u; axis < 3u; ++axis) {
        receiver->latest.gyroDps[axis] = read_signed24(frame + 2u + 3u * axis) * (600.0f / 8388608.0f);
        receiver->latest.accelG[axis] = read_signed24(frame + 11u + 3u * axis) * (10.0f / 8388608.0f);
    }
    receiver->latest.rollDeg = read_signed24(frame + 20u) * (180.0f / 8388608.0f);
    receiver->latest.pitchDeg = read_signed24(frame + 23u) * (180.0f / 8388608.0f);
    receiver->latest.headingDeg = read_unsigned24(frame + 26u) * (360.0f / 16777216.0f);
    receiver->latest.status = frame[INS_STATUS_OFFSET];
    receiver->latest.sequence = sequence;
    receiver->lastSampleMs = nowMs;
}

static void recover_header(InsReceiver *receiver)
{
    /* A dropped byte can place the start of the next frame inside this candidate. */
    for (unsigned start = 1u; start + 1u < INS_FRAME_BYTES; ++start) {
        if (receiver->buffer[start] == INS_HEADER_BYTE &&
            receiver->buffer[start + 1u] == INS_HEADER_BYTE) {
            receiver->buffered = (uint8_t)(INS_FRAME_BYTES - start);
            memmove(receiver->buffer, receiver->buffer + start, receiver->buffered);
            return;
        }
    }
    receiver->buffered = receiver->buffer[INS_FRAME_BYTES - 1u] == INS_HEADER_BYTE ? 1u : 0u;
    if (receiver->buffered != 0u) {
        receiver->buffer[0] = INS_HEADER_BYTE;
    }
}

void InsReceiver_Feed(InsReceiver *receiver, const uint8_t *data, uint16_t length,
                      uint32_t nowMs)
{
    for (uint16_t i = 0u; i < length; ++i) {
        const uint8_t byte = data[i];
        if (receiver->buffered < 2u && byte != INS_HEADER_BYTE) {
            receiver->buffered = 0u;
            continue;
        }
        receiver->buffer[receiver->buffered++] = byte;
        if (receiver->buffered != INS_FRAME_BYTES) {
            continue;
        }
        if (checksum_valid(receiver->buffer)) {
            accept_frame(receiver, nowMs);
            receiver->buffered = 0u;
        } else {
            increment_counter(&receiver->checksumErrors);
            recover_header(receiver);
        }
    }
}
