#include "remote_task.h"
#include "usart.h"

RC_Ctl_t RC_Ctl;
uint8_t sbus_rx_buffer[18]; 
int keyboard=0;

void Remote_init(void)
{
    HAL_UART_Receive_DMA(&huart1,sbus_rx_buffer,18);
}

