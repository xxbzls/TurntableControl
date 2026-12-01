#include "bsp_fifo.h"
#include "main.h"
#include <string.h>

/* IRQ producers and main-loop consumers share count and slot ownership.
 * Keep copying inside this bounded (at most 500 bytes) critical section:
 * publishing/freeing a slot before its copy completes permits an IRQ to reuse it.
 * Restore the caller's mask, including when called inside an existing section. */
static uint32_t Queue_lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

void InitQueue1(queue1 *pQ)
{
    uint32_t mask = Queue_lock();
    pQ->in = pQ->out = pQ->count = 0;
    __set_PRIMASK(mask);
}

unsigned char InQueue1(queue1 *pQ, unsigned char value, unsigned int capacity)
{
    uint32_t mask;
    if (!pQ || !capacity || capacity > QUEUE1_BUF_NUM) return 0;
    mask = Queue_lock();
    if (pQ->count >= capacity) { __set_PRIMASK(mask); return 0; }
    pQ->cBuff[pQ->in] = value;
    pQ->in = (pQ->in + 1u) % capacity;
    ++pQ->count;
    __set_PRIMASK(mask);
    return 1;
}

unsigned char OutQueue1(queue1 *pQ, unsigned char *value, unsigned int capacity)
{
    uint32_t mask;
    if (!pQ || !value || !capacity || capacity > QUEUE1_BUF_NUM) return 0;
    mask = Queue_lock();
    if (!pQ->count) { __set_PRIMASK(mask); return 0; }
    *value = pQ->cBuff[pQ->out];
    pQ->out = (pQ->out + 1u) % capacity;
    --pQ->count;
    __set_PRIMASK(mask);
    return 1;
}

void InitQueue2(queue2 *pQ)
{
    uint32_t mask = Queue_lock();
    pQ->in = pQ->out = pQ->count = 0;
    pQ->readOffset = 0;
    __set_PRIMASK(mask);
}

unsigned char InQueue2(queue2 *pQ, FIFO_SUT_TYPE *data, uint32_t capacity)
{
    uint32_t mask;
    if (!pQ || !data || !capacity || capacity > QUEUE2_BUF_NUM ||
        !data->bufLen || data->bufLen > QUEUE2_BUF_LEN) return 0;
    mask = Queue_lock();
    if (pQ->count >= capacity) { __set_PRIMASK(mask); return 0; }
    memcpy(pQ->cBuff[pQ->in].buf, data->buf, data->bufLen);
    pQ->cBuff[pQ->in].bufLen = data->bufLen;
    pQ->in = (pQ->in + 1u) % capacity;
    ++pQ->count;
    __set_PRIMASK(mask);
    return 1;
}

unsigned char OutQueue2(queue2 *pQ, FIFO_SUT_TYPE *data, uint32_t capacity)
{
    uint32_t mask;
    if (!pQ || !data || !capacity || capacity > QUEUE2_BUF_NUM) return 0;
    mask = Queue_lock();
    if (!pQ->count) { __set_PRIMASK(mask); return 0; }
    data->bufLen = pQ->cBuff[pQ->out].bufLen - pQ->readOffset;
    memcpy(data->buf, pQ->cBuff[pQ->out].buf + pQ->readOffset, data->bufLen);
    pQ->readOffset = 0;
    pQ->out = (pQ->out + 1u) % capacity;
    --pQ->count;
    __set_PRIMASK(mask);
    return 1;
}

uint16_t ReadQueue2(queue2 *pQ, uint8_t *buf, uint16_t maxBufLen, uint32_t capacity)
{
    uint32_t mask;
    uint16_t length;
    if (!pQ || !buf || !maxBufLen || !capacity || capacity > QUEUE2_BUF_NUM) return 0;
    mask = Queue_lock();
    if (!pQ->count) { __set_PRIMASK(mask); return 0; }
    length = (uint16_t)(pQ->cBuff[pQ->out].bufLen - pQ->readOffset);
    if (length > maxBufLen) length = maxBufLen;
    memcpy(buf, pQ->cBuff[pQ->out].buf + pQ->readOffset, length);
    pQ->readOffset += length;
    if (pQ->readOffset == pQ->cBuff[pQ->out].bufLen)
    {
        pQ->readOffset = 0;
        pQ->out = (pQ->out + 1u) % capacity;
        --pQ->count;
    }
    __set_PRIMASK(mask);
    return length;
}
