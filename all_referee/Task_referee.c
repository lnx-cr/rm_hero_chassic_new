#include "task_referee.h"
#include "bsp_uart6.h"
#include "fifo.h"
#include "CRC8_CRC16.h"
#include "referee.h"

extern UART_HandleTypeDef huart6;

uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];

fifo_s_t referee_fifo;
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
unpack_data_t referee_unpack_obj;
unpack_data_t *p_obj = &referee_unpack_obj;

/* 可选：用于统计FIFO写入失败次数（不影响原有流程） */
static uint32_t fifo_put_fail_cnt = 0;

void referee_unpack_fifo_data(void)
{
    uint8_t byte;

    while (fifo_s_used(&referee_fifo))
    {
        byte = fifo_s_get(&referee_fifo);

        switch (p_obj->unpack_step)
        {
            case STEP_HEADER_SOF:
            {
                if (byte == HEADER_SOF)
                {
                    p_obj->unpack_step = STEP_LENGTH_LOW;
                    p_obj->protocol_packet[p_obj->index++] = byte;
                }
                else
                {
                    p_obj->index = 0;
                }
            }
            break;

            case STEP_LENGTH_LOW:
            {
                p_obj->data_len = byte;
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step = STEP_LENGTH_HIGH;
            }
            break;

            case STEP_LENGTH_HIGH:
            {
                p_obj->data_len |= (byte << 8);
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->data_len < (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN))
                {
                    p_obj->unpack_step = STEP_FRAME_SEQ;
                }
                else
                {
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index = 0;
                }
            }
            break;

            case STEP_FRAME_SEQ:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step = STEP_HEADER_CRC8;
            }
            break;

            case STEP_HEADER_CRC8:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->index == REF_PROTOCOL_HEADER_SIZE)
                {
                    if (verify_CRC8_check_sum(p_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE))
                    {
                        p_obj->unpack_step = STEP_DATA_CRC16;
                    }
                    else
                    {
                        p_obj->unpack_step = STEP_HEADER_SOF;
                        p_obj->index = 0;
                    }
                }
            }
            break;

            case STEP_DATA_CRC16:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;

                /* 修正：总长度 = 帧头 + 数据段长度(含cmd_id) + CRC16 */
                uint16_t total_len = REF_PROTOCOL_HEADER_SIZE + p_obj->data_len + REF_PROTOCOL_CRC16_SIZE;
                if (p_obj->index >= total_len)
                {
                    /* 帧接收完毕，复位状态机 */
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index = 0;

                    /* 校验整帧CRC16 */
                    if (verify_CRC16_check_sum(p_obj->protocol_packet, total_len))
                    {
                        referee_data_solve(p_obj->protocol_packet);
                    }
                }
            }
            break;

            default:
            {
                p_obj->unpack_step = STEP_HEADER_SOF;
                p_obj->index = 0;
            }
            break;
        }
    }
}

void USART6_IRQHandler(void)
{
    if (USART6->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);

        static uint16_t this_time_rx_len = 0;

        if ((huart6.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(huart6.hdmarx);
            this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
            __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
            huart6.hdmarx->Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(huart6.hdmarx);

            int written = fifo_s_puts(&referee_fifo, (char*)usart6_buf[0], this_time_rx_len);
            if (written < this_time_rx_len)
            {
                fifo_put_fail_cnt++;   /* FIFO满，记录错误（可选） */
            }
        }
        else
        {
            __HAL_DMA_DISABLE(huart6.hdmarx);
            this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
            __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
            huart6.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(huart6.hdmarx);

            int written = fifo_s_puts(&referee_fifo, (char*)usart6_buf[1], this_time_rx_len);
            if (written < this_time_rx_len)
            {
                fifo_put_fail_cnt++;
            }
        }
    }
}

void referee_init(void)
{
    init_referee_struct_data();
    fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);
    usart6_init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
}