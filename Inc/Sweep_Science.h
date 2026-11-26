#ifndef SWEEP_SCIENCE_H_
#define SWEEP_SCIENCE_H_

#include <stdbool.h>
#include <stdint.h>

#define SCIENCE_FMC_BASE_ADDRESS              0x60000000UL


#define SCIENCE_RECORD_SIZE_BYTES             8U // counter + measurement
#define SCIENCE_COUNTER_SIZE_BYTES            2U
#define SCIENCE_MEASUREMENT_SIZE_BYTES        6U // gain1(1B) value1(2B) gain2(1B) value2(2B)


#define SCIENCE_DMA_BLOCK_BYTES               512U // half FPGA FIFO
#define SCIENCE_TOTAL_BUFFER_BYTES            3072U

#if ((SCIENCE_DMA_BLOCK_BYTES % SCIENCE_RECORD_SIZE_BYTES) != 0U)
#error "SCIENCE_DMA_BLOCK_BYTES must be a multiple of SCIENCE_RECORD_SIZE_BYTES"
#endif
#define SCIENCE_RECORDS_PER_DMA_BLOCK         (SCIENCE_DMA_BLOCK_BYTES / SCIENCE_RECORD_SIZE_BYTES)

#if ((SCIENCE_TOTAL_BUFFER_BYTES % SCIENCE_DMA_BLOCK_BYTES) != 0U)
#error "SCIENCE_TOTAL_BUFFER_BYTES must be a multiple of SCIENCE_DMA_BLOCK_BYTES"
#endif

#define SCIENCE_DMA_BLOCK_COUNT               (SCIENCE_TOTAL_BUFFER_BYTES / SCIENCE_DMA_BLOCK_BYTES)

#define SCIENCE_INVALID_BLOCK                  0xFFU

extern uint8_t Sweep_Science_DMA_Buffer
    [SCIENCE_DMA_BLOCK_COUNT]
    [SCIENCE_DMA_BLOCK_BYTES];

/*
 * TM_data layout:
 *   1 byte  Science ID
 *   2 bytes first counter
 *   N * 6 bytes measurements
*/
#define SCIENCE_PACKET_MAX_MEASUREMENTS       40U
#define SCIENCE_TM_FIXED_BYTES                3U // ID + counter
#define SCIENCE_TM_MAX_DATA_BYTES             (SCIENCE_TM_FIXED_BYTES + (SCIENCE_MEASUREMENT_SIZE_BYTES * SCIENCE_PACKET_MAX_MEASUREMENTS))


typedef enum
{
    SCIENCE_BLOCK_FREE = 0,
    SCIENCE_BLOCK_FILLING,
    SCIENCE_BLOCK_READY,
    SCIENCE_BLOCK_PROCESSING
} Sweep_Science_Block_State_t;

extern volatile Sweep_Science_Block_State_t Sweep_Science_Block_State[SCIENCE_DMA_BLOCK_COUNT];

extern volatile uint8_t Sweep_Science_Acquisition_Active;
extern volatile uint8_t Sweep_Science_DMA_In_Progress;
extern volatile uint8_t Sweep_Science_Overflow;
extern volatile uint8_t Sweep_Science_Current_DMA_Block;

void Sweep_Science_Reset_Block_States(void);
void Sweep_Science_Reset_Packet_Builder(void);
uint8_t Sweep_Science_Get_Next_Free_Block(void);
void handle_Sweep_Science(void const * argument);
void Sweep_Science_Reset_End_Detection(void);

#endif /* SWEEP_SCIENCE_H_ */