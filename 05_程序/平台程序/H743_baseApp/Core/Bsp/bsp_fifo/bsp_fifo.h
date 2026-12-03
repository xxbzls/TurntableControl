#ifndef __FIFO_H
#define __FIFO_H

//#include "sys.h"
#include "stdint.h"


//================================================================================================================
//= * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
//================================================================================================================
#define         QUEUE2_BUF_NUM      20
#define			QUEUE2_BUF_LEN		500

//定义FIFO_SUT类型，用于结构体fifo，此fifo结构用于串口发送
typedef struct{
	uint8_t buf[QUEUE2_BUF_LEN];		//数据个数
	uint32_t bufLen;		//有效数据长度
}FIFO_SUT_TYPE;

//FIFO类型定义
typedef struct
{
	FIFO_SUT_TYPE cBuff[QUEUE2_BUF_NUM];
	volatile unsigned char in,out,count;
	uint16_t readOffset; /* Bytes already consumed from the oldest block. */
}queue2;
//================================================================================================================
//= * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
//================================================================================================================
#define         QUEUE1_BUF_NUM      500

typedef struct
{
    volatile unsigned int in,out,count;
    uint8_t cBuff[QUEUE1_BUF_NUM];     //	
}queue1;

//---------------------------------------------------------------------------------------------------


//---------------------------------------------------------------------------------------------------
void InitQueue1(queue1 *pQ);
unsigned char InQueue1(queue1 *pQ, unsigned char cInData, unsigned int fifo_MaxSize);    
unsigned char OutQueue1(queue1 *pQ, unsigned char *cOutData, unsigned int fifo_MaxSize);    

//================================================================================================================
void InitQueue2(queue2 *pQ);
unsigned char InQueue2(queue2 *pQ, FIFO_SUT_TYPE *cInData, uint32_t fifo_MaxSize);
unsigned char OutQueue2(queue2 *pQ, FIFO_SUT_TYPE *cOutData, uint32_t fifo_MaxSize);
/* Read at most maxBufLen bytes; retain an incomplete block for the next call. */
uint16_t ReadQueue2(queue2 *pQ, uint8_t *buf, uint16_t maxBufLen, uint32_t fifo_MaxSize);


#endif /* __FIFO_H */

