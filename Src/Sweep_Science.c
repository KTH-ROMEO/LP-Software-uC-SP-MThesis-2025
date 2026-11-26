#include "Sweep_Science.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "General_Functions.h"
#include <string.h>

extern QueueHandle_t UART_OBC_Out_Queue;
QueueHandle_t Science_Ready_Queue;

static UART_OUT_OBC_msg Sweep_Science_Packet = {0};
static uint8_t Sweep_Science_Packet_Measurement_Count = 0U;
static uint16_t Sweep_Science_Expected_Counter = 0U;
static uint8_t Sweep_Science_Packet_Active = 0U;
static const uint8_t Sweep_Science_End_A[SCIENCE_RECORD_SIZE_BYTES] = {0xFF, 0xFF, 0xA5, 0x5A, 0xC3, 0x3C, 0x96, 0x69};
static const uint8_t Sweep_Science_End_B[SCIENCE_RECORD_SIZE_BYTES] = {0xFF, 0xFF, 0x5A, 0xA5, 0x3C, 0xC3, 0x69, 0x96};
static uint8_t Sweep_Science_End_A_Pending = 0U;

uint8_t Sweep_Science_DMA_Buffer[SCIENCE_DMA_BLOCK_COUNT][SCIENCE_DMA_BLOCK_BYTES]__attribute__((aligned(4)));

volatile Sweep_Science_Block_State_t Sweep_Science_Block_State[SCIENCE_DMA_BLOCK_COUNT] = {SCIENCE_BLOCK_FREE};


volatile uint8_t Sweep_Science_Acquisition_Active = 0U;
volatile uint8_t Sweep_Science_DMA_In_Progress = 0U;
volatile uint8_t Sweep_Science_Overflow = 0U;
volatile uint8_t Sweep_Science_Current_DMA_Block = SCIENCE_INVALID_BLOCK;

static uint8_t Sweep_Science_Next_Block_Index = 0U;

// reset helpers
void Sweep_Science_Reset_Block_States(void)
{
    uint8_t block_index;

    for (block_index = 0U; block_index < SCIENCE_DMA_BLOCK_COUNT; block_index++)
    {
        Sweep_Science_Block_State[block_index] = SCIENCE_BLOCK_FREE;
    }
    Sweep_Science_Next_Block_Index = 0U;
}
void Sweep_Science_Reset_Packet_Builder(void)
{
    memset(&Sweep_Science_Packet, 0, sizeof(Sweep_Science_Packet));
    Sweep_Science_Packet_Measurement_Count = 0U;
    Sweep_Science_Expected_Counter = 0U;
    Sweep_Science_Packet_Active = 0U;
}
void Sweep_Science_Reset_End_Detection(void)
{
    Sweep_Science_End_A_Pending = 0U;
}


// returns the index of the next free block
uint8_t Sweep_Science_Get_Next_Free_Block(void)
{
    uint8_t checked_blocks = 0U;
    uint8_t block_index = Sweep_Science_Next_Block_Index;

    while (checked_blocks < SCIENCE_DMA_BLOCK_COUNT)
    {
        if (Sweep_Science_Block_State[block_index] == SCIENCE_BLOCK_FREE)
        {
            Sweep_Science_Next_Block_Index = block_index + 1U;

            if (Sweep_Science_Next_Block_Index >= SCIENCE_DMA_BLOCK_COUNT)
            {
                Sweep_Science_Next_Block_Index = 0U;
            }

            return block_index;
        }

        block_index++;

        if (block_index >= SCIENCE_DMA_BLOCK_COUNT)
        {
            block_index = 0U;
        }

        checked_blocks++;
    }

    return SCIENCE_INVALID_BLOCK;
}


uint8_t Sweep_Science_Prepare_Acquisition(void)
{
    uint8_t block_index;

    if (Sweep_Science_Acquisition_Active != 0U || Sweep_Science_DMA_In_Progress != 0U)
    {
        return 0U;
    }

    for (block_index = 0U; block_index < SCIENCE_DMA_BLOCK_COUNT; block_index++)
    {
        if (Sweep_Science_Block_State[block_index] != SCIENCE_BLOCK_FREE)
        {
            return 0U;
        }
    }

    xQueueReset(Science_Ready_Queue);

    Sweep_Science_Reset_Block_States();
    Sweep_Science_Reset_Packet_Builder();
    Sweep_Science_Reset_End_Detection();

    Sweep_Science_Acquisition_Active = 0U;
    Sweep_Science_DMA_In_Progress = 0U;
    Sweep_Science_Overflow = 0U;
    Sweep_Science_Current_DMA_Block = SCIENCE_INVALID_BLOCK;

    return 1U;
}


static void Sweep_Science_Queue_Current_Packet(void)
{
    if (Sweep_Science_Packet_Active == 0U || Sweep_Science_Packet_Measurement_Count == 0U)
    {
        return;
    }

    // 3U = ID + counter
    Sweep_Science_Packet.TM_data_len = 3U + SCIENCE_MEASUREMENT_SIZE_BYTES * Sweep_Science_Packet_Measurement_Count;
    xQueueSend(UART_OBC_Out_Queue, &Sweep_Science_Packet, portMAX_DELAY);

    Sweep_Science_Reset_Packet_Builder();
}

static void Sweep_Science_Start_Packet(const uint8_t *record, uint16_t counter)
{
    memset(&Sweep_Science_Packet, 0, sizeof(Sweep_Science_Packet));

    Sweep_Science_Packet.PUS_HEADER_PRESENT = 0U;
    Sweep_Science_Packet.TM_data[0] = SC_BIAS;
    Sweep_Science_Packet.TM_data[1] = record[0];
    Sweep_Science_Packet.TM_data[2] = record[1];

    Sweep_Science_Packet_Measurement_Count = 0U;
    Sweep_Science_Expected_Counter = counter;
    Sweep_Science_Packet_Active = 1U;
}

static void Sweep_Science_Add_Record(const uint8_t *record)
{
    uint16_t counter = ((uint16_t)record[0] << 8) | (uint16_t)record[1];
    uint16_t data_index;

    if (Sweep_Science_Packet_Active == 0U)
    {
        Sweep_Science_Start_Packet(record, counter);
    }
    else if (counter != Sweep_Science_Expected_Counter)
    {
        Sweep_Science_Queue_Current_Packet();
        Sweep_Science_Start_Packet(record, counter);
    }

    // 3U = ID + counter
    data_index = 3U + SCIENCE_MEASUREMENT_SIZE_BYTES * Sweep_Science_Packet_Measurement_Count;
    memcpy(&Sweep_Science_Packet.TM_data[data_index], &record[2], SCIENCE_MEASUREMENT_SIZE_BYTES);

    Sweep_Science_Packet_Measurement_Count++;
    Sweep_Science_Expected_Counter = (uint16_t)(counter + 1U);

    if (Sweep_Science_Packet_Measurement_Count >= SCIENCE_PACKET_MAX_MEASUREMENTS)
    {
        Sweep_Science_Queue_Current_Packet();
    }
}

static uint8_t Sweep_Science_Process_Record(const uint8_t *record)
{
    if (Sweep_Science_End_A_Pending != 0U)
    {
        Sweep_Science_End_A_Pending = 0U;

        if (memcmp(record, Sweep_Science_End_B, SCIENCE_RECORD_SIZE_BYTES) == 0)
        {
            return 1U;
        }

        Sweep_Science_Add_Record(Sweep_Science_End_A);
    }

    if (memcmp(record, Sweep_Science_End_A, SCIENCE_RECORD_SIZE_BYTES) == 0)
    {
        Sweep_Science_End_A_Pending = 1U;
        return 0U;
    }

    Sweep_Science_Add_Record(record);
    return 0U;
}


static void Sweep_Science_Stop_Acquisition(void)
{
    Sweep_Science_Acquisition_Active = 0U;
    Sweep_Science_Overflow = 0U;

    HAL_NVIC_DisableIRQ(FPGA_BUF_INT_EXTI_IRQn);
    __HAL_GPIO_EXTI_CLEAR_IT(FPGA_BUF_INT_Pin);
    NVIC_ClearPendingIRQ(FPGA_BUF_INT_EXTI_IRQn);
}

void handle_Sweep_Science(void const * argument)
{
    uint8_t block_index;
    uint8_t record_index;
    uint8_t end_detected;
    uint8_t *record;

    for (;;)
    {
        if (xQueueReceive(Science_Ready_Queue, &block_index, portMAX_DELAY) == pdPASS)
        {
            if (block_index >= SCIENCE_DMA_BLOCK_COUNT || Sweep_Science_Block_State[block_index] != SCIENCE_BLOCK_READY)
            {
                continue;
            }

            if (Sweep_Science_Acquisition_Active == 0U && Sweep_Science_Overflow == 0U)
            {
                Sweep_Science_Block_State[block_index] = SCIENCE_BLOCK_FREE;
                continue;
            }

            Sweep_Science_Block_State[block_index] = SCIENCE_BLOCK_PROCESSING;
            end_detected = 0U;

            for (record_index = 0U; record_index < SCIENCE_RECORDS_PER_DMA_BLOCK; record_index++)
            {
                record = &Sweep_Science_DMA_Buffer[block_index][record_index * SCIENCE_RECORD_SIZE_BYTES];

                if (Sweep_Science_Process_Record(record) != 0U)
                {
                    Sweep_Science_Stop_Acquisition();
                    Sweep_Science_Queue_Current_Packet();
                    Sweep_Science_Reset_End_Detection();
                    end_detected = 1U;
                    break;
                }
            }

            Sweep_Science_Block_State[block_index] = SCIENCE_BLOCK_FREE;

            if (end_detected != 0U)
            {
                continue;
            }

            if (Sweep_Science_Overflow != 0U && uxQueueMessagesWaiting(Science_Ready_Queue) == 0U)
            {
                Sweep_Science_Queue_Current_Packet();
                Sweep_Science_Reset_End_Detection();
            }
        }
    }
}