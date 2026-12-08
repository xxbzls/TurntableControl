#include <QtTest>
#include <cstring>
#include <functional>
#include <deque>
extern "C" {
#include "usart.h"
#include "bsp_fifo.h"
#include "bsp_usart.h"
#include "ins_receiver.h"
#include "turntable_wire.h"
void USART6_IRQHandler(void);
void UART4_IRQHandler(void);
}

namespace {
uint32_t mask, disables, restores, receiveStarts, transmitStarts;
bool rejectTransmitStart;
std::function<void()> beforeDisable, duringDisable, duringCounter;
std::deque<std::function<void()>> pending;
void deliverPending(){while(!mask&&!pending.empty()){auto f=pending.front();pending.pop_front();f();}}
void requestIrq(std::function<void()> f){pending.push_back(f);deliverPending();}
DMA_Stream_TypeDef rxStreams[7],txStreams[7];
UART_HandleTypeDef *const uarts[]={&huart1,&huart2,&huart3,&huart4,&huart5,&huart6,&huart7};
DMA_HandleTypeDef *const rxDmas[]={&hdma_usart1_rx,&hdma_usart2_rx,&hdma_usart3_rx,&hdma_uart4_rx,&hdma_uart5_rx,&hdma_usart6_rx,&hdma_uart7_rx};
DMA_HandleTypeDef *const txDmas[]={&hdma_usart1_tx,&hdma_usart2_tx,&hdma_usart3_tx,&hdma_uart4_tx,&hdma_uart5_tx,&hdma_usart6_tx,&hdma_uart7_tx};
FIFO_SUT_TYPE block(const QByteArray &b){FIFO_SUT_TYPE f={};f.bufLen=uint32_t(b.size());std::memcpy(f.buf,b.constData(),size_t(b.size()));return f;}
QByteArray pattern(int length,int first=0){QByteArray r(length,0);for(int i=0;i<length;++i)r[i]=char((first+i)%251);return r;}
QByteArray command(uint8_t opcode){QByteArray r(32,0);r[0]=r[1]=char(0xa5);r[20]=char(opcode);uint8_t sum=0;for(int i=0;i<31;++i)sum+=uint8_t(r[i]);r[31]=char(sum);return r;}
void setInsCount(QByteArray &frame,int offset,int32_t count){
    const uint32_t bits=uint32_t(count);
    for(unsigned byte=0;byte<3;++byte)frame[offset+int(byte)]=char((bits>>(8u*byte))&0xffu);
}
void setInsChecksum(QByteArray &frame){
    uint8_t checksum=0u;
    for(int i=2;i<31;++i)checksum=uint8_t(checksum+uint8_t(frame[i]));
    frame[31]=char(checksum);
}
QByteArray insFrame(uint8_t sequence){
    QByteArray frame(INS_FRAME_BYTES,0);
    frame[0]=frame[1]=char(0xaa);
    frame[30]=char(sequence);
    setInsChecksum(frame);
    return frame;
}
void feedIns(InsReceiver &receiver,const QByteArray &bytes,uint32_t timeMs){
    InsReceiver_Feed(&receiver,reinterpret_cast<const uint8_t *>(bytes.constData()),
                     uint16_t(bytes.size()),timeMs);
}
void idle(unsigned u=0){tt_test_uart_registers[u].ISR|=UART_FLAG_IDLE;if(u==0)USART1_IRQHandler();else USART2_IRQHandler();}
void feed(const QByteArray &bytes,bool callbacks=true,unsigned u=0){
    auto *dma=rxDmas[u];auto &stream=rxStreams[u];
    for(char value:bytes){unsigned pos=(QUEUE1_BUF_NUM-stream.NDTR)%QUEUE1_BUF_NUM;dma->rxData[pos]=uint8_t(value);pos=(pos+1u)%QUEUE1_BUF_NUM;stream.NDTR=QUEUE1_BUF_NUM-pos;
        if(callbacks&&pos==QUEUE1_BUF_NUM/2)HAL_UART_RxHalfCpltCallback(uarts[u]);
        if(callbacks&&pos==0)HAL_UART_RxCpltCallback(uarts[u]);
    }
}
QByteArray drain(unsigned u=0,int capacity=300){QByteArray r;uint8_t b[500];uint16_t n;while((n=Uart_rxData_get(UartType(u),b,uint16_t(capacity))))r+=QByteArray(reinterpret_cast<char *>(b),n);return r;}
}
extern "C" {
USART_TypeDef tt_test_uart_registers[7];
UART_HandleTypeDef huart1,huart2,huart3,huart4,huart5,huart6,huart7;
DMA_HandleTypeDef hdma_usart1_rx,hdma_usart2_rx,hdma_usart3_rx,hdma_uart4_rx,hdma_uart5_rx,hdma_usart6_rx,hdma_uart7_rx;
DMA_HandleTypeDef hdma_usart1_tx,hdma_usart2_tx,hdma_usart3_tx,hdma_uart4_tx,hdma_uart5_tx,hdma_usart6_tx,hdma_uart7_tx;
uint32_t tt_test_get_primask(){uint32_t saved=mask;if(beforeDisable){auto f=beforeDisable;beforeDisable={};requestIrq(f);}return saved;}
void tt_test_disable_irq(){mask=1;++disables;if(duringDisable){auto f=duringDisable;duringDisable={};requestIrq(f);}}
void tt_test_set_primask(uint32_t value){mask=value;++restores;deliverPending();}
uint32_t tt_test_dma_counter(DMA_HandleTypeDef *dma){uint32_t n=static_cast<DMA_Stream_TypeDef *>(dma->Instance)->NDTR;if(duringCounter){auto f=duringCounter;duringCounter={};requestIrq(f);}return n;}
int HAL_DMA_Start(DMA_HandleTypeDef *dma,uint32_t,uint32_t,uint32_t length){
    ++transmitStarts;
    if(rejectTransmitStart)return HAL_ERROR;
    auto *stream=static_cast<DMA_Stream_TypeDef *>(dma->Instance);
    stream->NDTR=length;
    stream->CR|=DMA_SxCR_EN;
    return HAL_OK;
}
int HAL_UART_Receive_DMA(UART_HandleTypeDef *uart,uint8_t *bytes,uint16_t length){
    ++receiveStarts;uart->hdmarx->rxData=bytes;auto *stream=static_cast<DMA_Stream_TypeDef *>(uart->hdmarx->Instance);stream->NDTR=length;stream->CR|=DMA_SxCR_EN;uart->RxState=HAL_UART_STATE_BUSY_RX;uart->Instance->CR3|=USART_CR3_DMAR;return 0;
}
void HAL_NVIC_SetPriority(IRQn_Type,uint32_t,uint32_t){}
void HAL_NVIC_EnableIRQ(IRQn_Type){}
}
class TransportTests:public QObject {
    Q_OBJECT
private slots:
    void init(){
        transmitStarts=0;rejectTransmitStart=false;
        mask=disables=restores=receiveStarts=0;beforeDisable={};duringDisable={};duringCounter={};pending.clear();
        std::memset(tt_test_uart_registers,0,sizeof(tt_test_uart_registers));
        std::memset(rxStreams,0,sizeof(rxStreams));std::memset(txStreams,0,sizeof(txStreams));
        for(unsigned u=0;u<7;++u){*rxDmas[u]={};*txDmas[u]={};rxDmas[u]->Instance=&rxStreams[u];txDmas[u]->Instance=&txStreams[u];*uarts[u]={};uarts[u]->Instance=&tt_test_uart_registers[u];uarts[u]->hdmarx=rxDmas[u];}
        Uart_TxRx_init();QCOMPARE(receiveStarts,uint32_t(7));
    }
    void fifoPartialReadAndSlotOwnership();
    void fifoFullEmptyAndWrap();
    void preservesInterruptMask();
    void producerInterruptBeforeAndDuringPop();
    void partialReadProtectsSlotAgainstIrq();
    void uart500ReadAs300And200();
    void stopAfterNineNopsAcross300Boundary();
    void circularDmaWrapAndIdleDeduplication();
    void nestedDmaAndUartIrqsDoNotRepeatBytes();
    void queueOverflowAndUartErrorsRecover();
    void halStoppedReceiverRestartsAfterError();
    void invalidReadsLeaveDataQueued();
    void transmitReportsBusyOrDmaFailure();
    void insDecodesSignedAndUnsignedFields();
    void insRecoversAcrossFragmentationAndChecksumErrors();
    void insReportsGapsAndDoesNotRefreshDuplicateSamples();
    void insUsesSeparateDmaChannelFromCommands();
    void uartRxPollDrainsCircularDmaWithoutIdleIrq();
};
void TransportTests::insDecodesSignedAndUnsignedFields(){
    InsReceiver receiver={};
    auto frame=insFrame(7u);
    setInsCount(frame,2,-8388608);
    setInsCount(frame,5,-1);
    setInsCount(frame,8,4194304);
    setInsCount(frame,11,-4194304);
    setInsCount(frame,14,2097152);
    setInsCount(frame,17,8388607);
    setInsCount(frame,20,-2097152);
    setInsCount(frame,23,4194304);
    setInsCount(frame,26,0xc00000);
    frame[29]=char(0x84);
    setInsChecksum(frame);

    feedIns(receiver,frame.left(1),10u);
    feedIns(receiver,frame.mid(1,25),11u);
    QCOMPARE(receiver.frames,0u);
    feedIns(receiver,frame.mid(26),12u);
    QCOMPARE(receiver.frames,1u);
    QCOMPARE(receiver.checksumErrors,0u);
    QCOMPARE(receiver.lastReceiveMs,12u);
    QCOMPARE(receiver.lastSampleMs,12u);
    QCOMPARE(receiver.latest.sequence,uint8_t(7));
    QCOMPARE(receiver.latest.status,uint8_t(0x84));
    QCOMPARE(receiver.latest.gyroDps[0],-600.0f);
    QCOMPARE(receiver.latest.gyroDps[1],-600.0f/8388608.0f);
    QCOMPARE(receiver.latest.gyroDps[2],300.0f);
    QCOMPARE(receiver.latest.accelG[0],-5.0f);
    QCOMPARE(receiver.latest.accelG[1],2.5f);
    QCOMPARE(receiver.latest.accelG[2],8388607.0f*(10.0f/8388608.0f));
    QCOMPARE(receiver.latest.rollDeg,-45.0f);
    QCOMPARE(receiver.latest.pitchDeg,90.0f);
    QCOMPARE(receiver.latest.headingDeg,270.0f);
}
void TransportTests::insRecoversAcrossFragmentationAndChecksumErrors(){
    InsReceiver receiver={};
    auto damaged=insFrame(9u);
    damaged[11]=char(1); // Leave the original checksum.
    auto embedded=insFrame(19u);
    setInsCount(embedded,2,0x00aaaa);
    setInsChecksum(embedded);
    const auto stream=QByteArray::fromHex("53aa12")+damaged+insFrame(50u).left(13)+
        insFrame(18u)+embedded;
    uint32_t timeMs=0u;
    for(int offset=0;offset<stream.size();){
        const int step=1+offset%11;
        feedIns(receiver,stream.mid(offset,step),++timeMs);
        offset+=step;
    }
    QCOMPARE(receiver.frames,2u);
    QCOMPARE(receiver.checksumErrors,2u);
    QCOMPARE(receiver.sequenceGaps,0u);
    QCOMPARE(receiver.latest.sequence,uint8_t(19));
    QCOMPARE(receiver.latest.gyroDps[0],float(0xaaaa)*(600.0f/8388608.0f));
    QCOMPARE(receiver.lastSampleMs,timeMs);
}
void TransportTests::insReportsGapsAndDoesNotRefreshDuplicateSamples(){
    InsReceiver receiver={};
    feedIns(receiver,insFrame(254u),20u);
    feedIns(receiver,insFrame(255u)+insFrame(0u),21u);
    QCOMPARE(receiver.frames,3u);
    QCOMPARE(receiver.sequenceGaps,0u);
    auto duplicate=insFrame(0u);
    setInsCount(duplicate,20,2097152);
    setInsChecksum(duplicate);
    feedIns(receiver,duplicate,22u);
    QCOMPARE(receiver.duplicates,1u);
    QCOMPARE(receiver.lastReceiveMs,22u);
    QCOMPARE(receiver.lastSampleMs,21u);
    QCOMPARE(receiver.latest.rollDeg,0.0f);

    feedIns(receiver,insFrame(3u),23u);
    auto damaged=insFrame(4u);
    damaged[31]=char(0x44);
    feedIns(receiver,damaged,99u);
    QCOMPARE(receiver.frames,5u);
    QCOMPARE(receiver.checksumErrors,1u);
    QCOMPARE(receiver.sequenceGaps,1u);
    QCOMPARE(receiver.latest.sequence,uint8_t(3));
    QCOMPARE(receiver.lastReceiveMs,23u);
    QCOMPARE(receiver.lastSampleMs,23u);
}
void TransportTests::insUsesSeparateDmaChannelFromCommands(){
    constexpr unsigned insUart=5; // USART6 / RS422-2
    InsReceiver receiver={};
    const auto ins=insFrame(4u);
    const auto stop=command(0x62);
    const auto flushIns=[]{
        tt_test_uart_registers[insUart].ISR|=UART_FLAG_IDLE;
        USART6_IRQHandler();
    };
    feed(ins.left(17),true,insUart);
    flushIns();
    feed(stop);
    idle();

    const auto firstChunk=drain(insUart);
    QCOMPARE(firstChunk,ins.left(17));
    feedIns(receiver,firstChunk,10u);
    QCOMPARE(receiver.frames,0u);
    QCOMPARE(drain(),stop);

    feed(ins.mid(17)+insFrame(5u),true,insUart);
    flushIns();
    feedIns(receiver,drain(insUart),11u);
    QCOMPARE(receiver.frames,2u);
    QCOMPARE(receiver.latest.sequence,uint8_t(5));
    QCOMPARE(receiver.checksumErrors,0u);
    QVERIFY(drain().isEmpty());
}

void TransportTests::transmitReportsBusyOrDmaFailure(){
    uint8_t bytes[]={0xa5,0xa5,0xd8};
    txStreams[0].CR=DMA_SxCR_EN;
    QCOMPARE(Uart_try_send(Uart1,bytes,sizeof(bytes)),quint8(0));
    QCOMPARE(transmitStarts,0u);

    txStreams[0].CR=0;
    rejectTransmitStart=true;
    QCOMPARE(Uart_try_send(Uart1,bytes,sizeof(bytes)),quint8(0));
    QCOMPARE(transmitStarts,1u);
    QCOMPARE(tt_test_uart_registers[0].CR3&USART_CR3_DMAT,0u);
    QCOMPARE(Uart_tx_busy(Uart1),quint8(0));
    QCOMPARE(mask,0u);

    rejectTransmitStart=false;
    QCOMPARE(Uart_try_send(Uart1,bytes,sizeof(bytes)),quint8(1));
    QCOMPARE(transmitStarts,2u);
    QCOMPARE(txStreams[0].NDTR,quint32(sizeof(bytes)));
    QCOMPARE(Uart_tx_busy(Uart1),quint8(1));
    QVERIFY(tt_test_uart_registers[0].CR3&USART_CR3_DMAT);
}

void TransportTests::fifoPartialReadAndSlotOwnership(){
    queue2 q;InitQueue2(&q);const auto bytes=pattern(500);auto a=block(bytes);auto b=block(QByteArray("next"));uint8_t out[500];
    QVERIFY(InQueue2(&q,&a,1));QCOMPARE(ReadQueue2(&q,out,300,1),uint16_t(300));QCOMPARE(QByteArray(reinterpret_cast<char *>(out),300),bytes.left(300));
    QCOMPARE(uint8_t(q.count),uint8_t(1));QVERIFY(!InQueue2(&q,&b,1));
    QCOMPARE(ReadQueue2(&q,out,300,1),uint16_t(200));QCOMPARE(QByteArray(reinterpret_cast<char *>(out),200),bytes.mid(300));
    QCOMPARE(uint8_t(q.count),uint8_t(0));QCOMPARE(ReadQueue2(&q,out,300,1),uint16_t(0));
    QVERIFY(InQueue2(&q,&b,1));FIFO_SUT_TYPE result;QVERIFY(OutQueue2(&q,&result,1));QCOMPARE(QByteArray(reinterpret_cast<char *>(result.buf),int(result.bufLen)),QByteArray("next"));
}
void TransportTests::fifoFullEmptyAndWrap(){
    queue2 q;InitQueue2(&q);FIFO_SUT_TYPE out;
    for(unsigned cycle=0;cycle<3;++cycle){
        for(unsigned i=0;i<QUEUE2_BUF_NUM;++i){auto f=block(QByteArray(500,char(cycle*20+i)));QVERIFY(InQueue2(&q,&f,QUEUE2_BUF_NUM));}
        auto f=block(QByteArray("overflow"));QVERIFY(!InQueue2(&q,&f,QUEUE2_BUF_NUM));QCOMPARE(uint8_t(q.count),uint8_t(QUEUE2_BUF_NUM));
        for(unsigned i=0;i<QUEUE2_BUF_NUM;++i){QVERIFY(OutQueue2(&q,&out,QUEUE2_BUF_NUM));QCOMPARE(QByteArray(reinterpret_cast<char *>(out.buf),int(out.bufLen)),QByteArray(500,char(cycle*20+i)));}
        QVERIFY(!OutQueue2(&q,&out,QUEUE2_BUF_NUM));
    }
    auto f=block(pattern(500));uint8_t bytes[37];QVERIFY(InQueue2(&q,&f,QUEUE2_BUF_NUM));QCOMPARE(ReadQueue2(&q,bytes,37,QUEUE2_BUF_NUM),uint16_t(37));
    QVERIFY(OutQueue2(&q,&out,QUEUE2_BUF_NUM));QCOMPARE(out.bufLen,uint32_t(463));QCOMPARE(QByteArray(reinterpret_cast<char *>(out.buf),463),pattern(500).mid(37));
}
void TransportTests::preservesInterruptMask(){
    for(uint32_t incoming:{0u,1u}){
        mask=incoming;queue2 q;InitQueue2(&q);QCOMPARE(mask,incoming);auto f=block(QByteArray("abc"));FIFO_SUT_TYPE out;uint8_t bytes[500];
        QVERIFY(!OutQueue2(&q,&out,1));QCOMPARE(mask,incoming);QVERIFY(InQueue2(&q,&f,1));QCOMPARE(mask,incoming);QVERIFY(!InQueue2(&q,&f,1));QCOMPARE(mask,incoming);
        QCOMPARE(ReadQueue2(&q,bytes,1,1),uint16_t(1));QCOMPARE(mask,incoming);QVERIFY(OutQueue2(&q,&out,1));QCOMPARE(mask,incoming);QCOMPARE(ReadQueue2(&q,bytes,500,1),uint16_t(0));QCOMPARE(mask,incoming);
        queue1 q1;InitQueue1(&q1);QVERIFY(InQueue1(&q1,0x42,1));QVERIFY(!InQueue1(&q1,0x43,1));QVERIFY(OutQueue1(&q1,bytes,1));QCOMPARE(bytes[0],uint8_t(0x42));QVERIFY(!OutQueue1(&q1,bytes,1));QCOMPARE(mask,incoming);
    }
    mask=0;QCOMPARE(disables,restores);
}
void TransportTests::producerInterruptBeforeAndDuringPop(){
    queue2 q;InitQueue2(&q);auto a=block(QByteArray(500,'A'));auto b=block(QByteArray(500,'B'));FIFO_SUT_TYPE out;QVERIFY(InQueue2(&q,&a,2));bool inserted=false;
    beforeDisable=[&]{inserted=InQueue2(&q,&b,2);};QVERIFY(OutQueue2(&q,&out,2));QVERIFY(inserted);QCOMPARE(uint8_t(q.count),uint8_t(1));QCOMPARE(QByteArray(reinterpret_cast<char *>(out.buf),500),QByteArray(500,'A'));
    QVERIFY(OutQueue2(&q,&out,2));QCOMPARE(out.buf[0],uint8_t('B'));
    InitQueue2(&q);QVERIFY(InQueue2(&q,&a,1));inserted=false;
    duringDisable=[&]{inserted=InQueue2(&q,&b,1);};QVERIFY(OutQueue2(&q,&out,1));QVERIFY(inserted);QCOMPARE(uint8_t(q.count),uint8_t(1));QCOMPARE(QByteArray(reinterpret_cast<char *>(out.buf),500),QByteArray(500,'A'));
    QVERIFY(OutQueue2(&q,&out,1));QCOMPARE(QByteArray(reinterpret_cast<char *>(out.buf),500),QByteArray(500,'B'));QVERIFY(pending.empty());
}
void TransportTests::partialReadProtectsSlotAgainstIrq(){
    queue2 q;InitQueue2(&q);auto a=block(QByteArray(500,'A'));auto b=block(QByteArray(500,'B'));QVERIFY(InQueue2(&q,&a,1));uint8_t out[500];bool inserted=true;
    duringDisable=[&]{inserted=InQueue2(&q,&b,1);};QCOMPARE(ReadQueue2(&q,out,300,1),uint16_t(300));QVERIFY(!inserted);QCOMPARE(uint8_t(q.count),uint8_t(1));QCOMPARE(QByteArray(reinterpret_cast<char *>(out),300),QByteArray(300,'A'));
    duringDisable=[&]{inserted=InQueue2(&q,&b,1);};QCOMPARE(ReadQueue2(&q,out,300,1),uint16_t(200));QVERIFY(inserted);QCOMPARE(QByteArray(reinterpret_cast<char *>(out),200),QByteArray(200,'A'));
    QCOMPARE(ReadQueue2(&q,out,500,1),uint16_t(500));QCOMPARE(QByteArray(reinterpret_cast<char *>(out),500),QByteArray(500,'B'));
}
void TransportTests::uart500ReadAs300And200(){
    // NDTR=0 is the transfer-complete boundary before circular reload.
    const auto expected=pattern(500);feed(expected,false);rxStreams[0].NDTR=0;HAL_UART_RxCpltCallback(&huart1);
    uint8_t bytes[300];QCOMPARE(Uart_rxData_get(Uart1,bytes,300),uint16_t(300));QCOMPARE(QByteArray(reinterpret_cast<char *>(bytes),300),expected.left(300));
    rxStreams[0].NDTR=500;idle();HAL_UART_RxCpltCallback(&huart1); // Same position after reload must add no duplicate.
    QCOMPARE(Uart_rxData_get(Uart1,bytes,300),uint16_t(200));QCOMPARE(QByteArray(reinterpret_cast<char *>(bytes),200),expected.mid(300));QCOMPARE(Uart_rxData_get(Uart1,bytes,300),uint16_t(0));
    QCOMPARE(receiveStarts,uint32_t(7));
}
void TransportTests::stopAfterNineNopsAcross300Boundary(){
    QByteArray expected;for(unsigned i=0;i<9;++i)expected+=command(0);expected+=command(0x62);QCOMPARE(expected.size(),320);
    // One delayed service creates a 320-byte block. The STOP spans the read boundary.
    feed(expected,false);idle();HAL_UART_RxHalfCpltCallback(&huart1);
    TT_Parser parser;TT_ParserInit(&parser);TT_Event event;int valid=0,stops=0;uint8_t bytes[300];
    auto consume=[&](uint16_t n){for(unsigned i=0;i<n;++i)if(TT_Feed(&parser,bytes[i],&event)){++valid;if(event.command[2].opcode==0x62)++stops;}};
    uint16_t n=Uart_rxData_get(Uart1,bytes,300);QCOMPARE(n,uint16_t(300));consume(n);QCOMPARE(valid,9);QCOMPARE(stops,0);
    n=Uart_rxData_get(Uart1,bytes,300);QCOMPARE(n,uint16_t(20));consume(n);QCOMPARE(valid,10);QCOMPARE(stops,1);QCOMPARE(parser.bad_checksum,uint32_t(0));QCOMPARE(Uart_rxData_get(Uart1,bytes,300),uint16_t(0));
}
void TransportTests::circularDmaWrapAndIdleDeduplication(){
    const auto expected=pattern(2347);QByteArray actual;
    for(int at=0;at<expected.size();at+=73){feed(expected.mid(at,73));idle();HAL_UART_RxHalfCpltCallback(&huart1);actual+=drain(0,37);}
    QCOMPARE(actual,expected);QCOMPARE(receiveStarts,uint32_t(7));QCOMPARE(huart1.RxState,uint32_t(HAL_UART_STATE_BUSY_RX));QVERIFY(tt_test_uart_registers[0].CR3&USART_CR3_DMAR);
    feed(pattern(501),true,1);idle(1);QCOMPARE(drain(1,19),pattern(501));QVERIFY(drain().isEmpty());
    feed(pattern(250));idle();HAL_UART_RxHalfCpltCallback(&huart1);QCOMPARE(drain(),pattern(250));
}
void TransportTests::nestedDmaAndUartIrqsDoNotRepeatBytes(){
    feed(pattern(320),false);duringCounter=[&]{QCOMPARE(mask,uint32_t(0));HAL_UART_RxHalfCpltCallback(&huart1);};idle();
    QCOMPARE(drain(),pattern(320));QVERIFY(pending.empty());QCOMPARE(mask,uint32_t(0));
    feed(pattern(200,320),false);duringCounter=[&]{HAL_UART_RxCpltCallback(&huart1);};idle();QCOMPARE(drain(),pattern(200,320));
    mask=1;feed(pattern(10),false);idle();QCOMPARE(mask,uint32_t(1));QCOMPARE(drain(),pattern(10));QCOMPARE(mask,uint32_t(1));mask=0;
}
void TransportTests::queueOverflowAndUartErrorsRecover(){
    feed(pattern(5500));QCOMPARE(drain(),pattern(5000)); // 20 queued half-blocks; later two rejected.
    feed(command(0x62));tt_test_uart_registers[0].ISR|=USART_ISR_ORE|USART_ISR_NE|USART_ISR_FE|USART_ISR_PE;idle();
    QCOMPARE(tt_test_uart_registers[0].ICR,uint32_t(USART_ICR_ORECF|USART_ICR_NECF|USART_ICR_FECF|USART_ICR_PECF));QCOMPARE(drain(),command(0x62));
    feed(pattern(900));idle();QCOMPARE(drain(),pattern(900));QCOMPARE(receiveStarts,uint32_t(7));
}
void TransportTests::invalidReadsLeaveDataQueued(){
    feed(pattern(20));idle();uint8_t bytes[500];QCOMPARE(Uart_rxData_get(Uart1,nullptr,10),uint16_t(0));QCOMPARE(Uart_rxData_get(Uart1,bytes,0),uint16_t(0));QCOMPARE(Uart_rxData_get(UartType(-1),bytes,10),uint16_t(0));QCOMPARE(Uart_rxData_get(Uart_Number,bytes,10),uint16_t(0));QCOMPARE(drain(),pattern(20));
    queue2 q;InitQueue2(&q);auto a=block(pattern(2));QVERIFY(!InQueue2(&q,&a,0));QVERIFY(!InQueue2(&q,&a,QUEUE2_BUF_NUM+1));a.bufLen=501;QVERIFY(!InQueue2(&q,&a,1));QCOMPARE(uint8_t(q.count),uint8_t(0));
}
void TransportTests::halStoppedReceiverRestartsAfterError(){
    feed(pattern(17));idle();QCOMPARE(drain(),pattern(17));
    HAL_UART_ErrorCallback(&huart1);QCOMPARE(receiveStarts,uint32_t(7)); // Healthy receiver is left running.
    // Match this HAL's DMA transfer error: stream stopped, UART READY, DMAR still set.
    feed(pattern(19),false);huart1.RxState=HAL_UART_STATE_READY;rxStreams[0].CR&=~DMA_SxCR_EN;
    mask=1;HAL_UART_ErrorCallback(&huart1);QCOMPARE(mask,uint32_t(1));mask=0;
    QCOMPARE(receiveStarts,uint32_t(8));QCOMPARE(huart1.RxState,uint32_t(HAL_UART_STATE_BUSY_RX));QCOMPARE(rxStreams[0].NDTR,uint32_t(500));
    feed(command(0x62));idle();QCOMPARE(drain(),command(0x62));feed(pattern(777));idle();QCOMPARE(drain(),pattern(777));
}
void TransportTests::uartRxPollDrainsCircularDmaWithoutIdleIrq(){
    const auto frame=insFrame(19u);
    feed(frame,false,Uart4);
    Uart_rxPoll(Uart4);
    QCOMPARE(drain(Uart4),frame);
    // A subsequent IDLE IRQ at the same DMA counter must not duplicate bytes.
    tt_test_uart_registers[Uart4].ISR|=UART_FLAG_IDLE;
    UART4_IRQHandler();
    QVERIFY(drain(Uart4).isEmpty());
    Uart_rxPoll(Uart_Number);
}
QTEST_GUILESS_MAIN(TransportTests)
#include "transport_tests.moc"
