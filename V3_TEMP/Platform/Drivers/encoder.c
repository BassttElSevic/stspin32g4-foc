#include "encoder.h"
#include "encoder_protocol.h"
#include "board_config.h"
#include "spi.h"
#include "i2c.h"
#include <stddef.h>
#include <string.h>
static uint8_t tx[4]={0xff,0xff,0xff,0xff},rx[4];
static volatile bool busy,transport_failed;
static uint32_t request_tick;
#if BOARD_AUX_ENABLED
static uint8_t aux_rx[2];
static bool aux_busy;
static uint32_t aux_request_tick,aux_started_ms,last_aux_ms;
#endif
static EncoderSample_t rotor_samples[2],aux_sample;
static volatile uint8_t published;
static uint32_t rotor_sequence;

bool Encoder_DecodeSSI(const uint8_t frame[3],uint16_t *angle,uint8_t *status)
{
    return Encoder_DecodeSSIWithSeed(frame,BOARD_ENCODER_CRC_INITIAL,angle,status);
}

/* This board profile discards the first captured bit of the 32-clock transfer. */
static void unpack_rotor_frame(const uint8_t bytes[4],uint8_t frame[3])
{
    for (unsigned i=0;i<3;++i) frame[i]=(uint8_t)((bytes[i]<<1)|(bytes[i+1]>>7));
}

#ifdef M3508_AXIS_PROBE
size_t Encoder_ProbeRecord(uint8_t *out,size_t capacity)
{
    enum { READS=3, HEADER=12, STRIDE=6, LENGTH=HEADER+READS*STRIDE };
    if (!out || capacity<LENGTH) return 0;
    uint8_t header[HEADER]={'E','N','C','1',1,0,0,READS,0xff,0xff,
                            (uint8_t)BOARD_ENCODER_COUNTS,(uint8_t)(BOARD_ENCODER_COUNTS>>8)};
    memcpy(out,header,HEADER);
    uint16_t count=0;
    for (unsigned i=0;i<READS;++i) {
        uint8_t *slot=out+HEADER+i*STRIDE;
        memset(slot,0,STRIDE);
        slot[4]=(uint8_t)HAL_BUSY;
        if (HAL_SPI_GetState(&hspi1)!=HAL_SPI_STATE_READY) continue;
        HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_RESET);
        uint32_t tick=Board_NowTicks();
        while (Board_NowTicks()-tick<100u) {}
        slot[4]=(uint8_t)HAL_SPI_TransmitReceive(&hspi1,tx,slot,4u,1u);
        HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET);
        if (slot[4]!=HAL_OK) continue;
        uint8_t frame[3];
        unpack_rotor_frame(slot,frame);
        slot[5]=Encoder_SSIFlags(frame,BOARD_ENCODER_CRC_INITIAL);
        if (slot[5]!=(ENCODER_SSI_ACTIVITY|ENCODER_SSI_CRC_OK|ENCODER_SSI_FIELD_OK)) continue;
        ++out[6];
        count=(uint16_t)(((uint16_t)frame[0]<<6)|(frame[1]>>2));
    }
    if (out[6]==READS) {
        out[5]=1;
        out[8]=(uint8_t)count;
        out[9]=(uint8_t)(count>>8);
    }
    return LENGTH;
}
#endif

PlatformStatus_t Encoder_Init(void)
{
    if (HAL_SPI_GetState(&hspi1)!=HAL_SPI_STATE_READY ||
        HAL_DMA_GetState(hspi1.hdmarx)!=HAL_DMA_STATE_READY ||
        HAL_DMA_GetState(hspi1.hdmatx)!=HAL_DMA_STATE_READY) return PLATFORM_BUSY;
    busy=false; transport_failed=false; published=0; rotor_sequence=0;
#if BOARD_AUX_ENABLED
    aux_busy=false;
#endif
    request_tick=Board_NowTicks();
    rotor_samples[0]=(EncoderSample_t){0}; rotor_samples[1]=(EncoderSample_t){0};
    aux_sample=(EncoderSample_t){0};
    HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET); return PLATFORM_OK;
}
PlatformStatus_t Encoder_RequestRotor(uint32_t tick)
{
    if (transport_failed) return PLATFORM_IO_ERROR;
    /* The SPI receive callback may precede the transmit DMA completion IRQ. */
    if (busy || HAL_SPI_GetState(&hspi1)!=HAL_SPI_STATE_READY ||
        HAL_DMA_GetState(hspi1.hdmarx)!=HAL_DMA_STATE_READY ||
        HAL_DMA_GetState(hspi1.hdmatx)!=HAL_DMA_STATE_READY) {
        if ((uint32_t)(tick-request_tick)>BOARD_ENCODER_TIMEOUT_TICKS) {
            HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET);
            transport_failed=true;
            rotor_samples[published].valid=false;
            (void)HAL_SPI_Abort_IT(&hspi1);
            return PLATFORM_TIMEOUT;
        }
        return PLATFORM_BUSY;
    }
    busy=true; request_tick=tick;
    HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_RESET);
    /* Match the MT6701 select-to-clock setup used by diantiao3. */
    uint32_t selected=Board_NowTicks();
    while (Board_NowTicks()-selected<100u) {}
    if (HAL_SPI_TransmitReceive_DMA(&hspi1,tx,rx,sizeof(rx))!=HAL_OK) {
        HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET); busy=false; return PLATFORM_IO_ERROR;
    }
    return PLATFORM_OK;
}
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi)
{
    if (spi->Instance!=SPI1) return;
    HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET);
    uint8_t slot=(uint8_t)(published^1u),status=0;
    EncoderSample_t next={0};
    uint8_t frame[3];
    unpack_rotor_frame(rx,frame);
    next.valid=Encoder_DecodeSSI(frame,&next.count,&status);
    next.counts_per_turn=BOARD_ENCODER_COUNTS; next.status_bits=status;
    next.sequence=++rotor_sequence; next.sample_tick=request_tick; next.done_tick=Board_NowTicks();
    next.timestamp_valid=!transport_failed && (uint32_t)(next.done_tick-request_tick)<=BOARD_ENCODER_TIMEOUT_TICKS;
    rotor_samples[slot]=next; __DMB(); published=slot;
    busy=false;
}
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)
{
    if (spi->Instance!=SPI1) return;
    HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET);
    transport_failed=true; rotor_samples[published].valid=false;
    (void)HAL_SPI_Abort_IT(&hspi1); /* Quarantine incomplete DMA until explicit reinitialization. */
}
PlatformStatus_t Encoder_ReadRotor(EncoderSample_t *out)
{
    if (!out) return PLATFORM_BAD_CONFIG;
    uint32_t key=Board_EnterCritical(); *out=rotor_samples[published]; Board_ExitCritical(key);
    if (!out->sequence) return PLATFORM_NO_DATA;
    return out->valid?PLATFORM_OK:PLATFORM_INVALID_DATA;
}
void Encoder_PollAux(uint32_t now)
{
#if BOARD_AUX_ENABLED
    if (aux_busy) {
        if (HAL_I2C_GetError(&hi2c2)!=HAL_I2C_ERROR_NONE || (uint32_t)(now-aux_started_ms)>20u) {
            aux_sample.valid=false; return;
        }
        if (HAL_I2C_GetState(&hi2c2)!=HAL_I2C_STATE_READY) return;
        EncoderSample_t sample={0};
        sample.count=(uint16_t)((((uint16_t)aux_rx[0]<<8)|aux_rx[1])>>2);
        sample.counts_per_turn=BOARD_ENCODER_COUNTS; sample.sequence=aux_sample.sequence+1;
        sample.sample_tick=aux_request_tick; sample.done_tick=Board_NowTicks();
        sample.valid=true; sample.timestamp_valid=true;
        uint32_t key=Board_EnterCritical(); aux_sample=sample; Board_ExitCritical(key);
        aux_busy=false; last_aux_ms=now;
    }
    if ((uint32_t)(now-last_aux_ms)<BOARD_AUX_PERIOD_MS) return;
    aux_request_tick=Board_NowTicks(); aux_started_ms=now;
    if (HAL_I2C_Mem_Read_IT(&hi2c2,BOARD_AUX_ADDRESS_7BIT<<1,0x03,I2C_MEMADD_SIZE_8BIT,aux_rx,2)==HAL_OK)
        aux_busy=true;
    else { aux_sample.valid=false; last_aux_ms=now; }
#else
    (void)now;
#endif
}
PlatformStatus_t Encoder_ReadAux(EncoderSample_t *out)
{
    if (!out) return PLATFORM_BAD_CONFIG;
    uint32_t key=Board_EnterCritical(); *out=aux_sample; Board_ExitCritical(key);
    return BOARD_AUX_ENABLED && out->valid?PLATFORM_OK:PLATFORM_NO_DATA;
}
void Encoder_Stop(void)
{
    HAL_GPIO_WritePin(ENCODER_CS_GPIO_Port,ENCODER_CS_Pin,GPIO_PIN_SET);
    (void)HAL_SPI_Abort_IT(&hspi1);
}
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *spi)
{ if (spi->Instance==SPI1) busy=false; }
