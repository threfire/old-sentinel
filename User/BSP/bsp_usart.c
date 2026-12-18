#include "bsp_usart.h"

#include "usart.h"
#include "remote_control.h"
#include "gimbal_task.h"
#include "hwt_imu.h"
#include "imu_interface.h"
#include "fifo.h"
uint8_t usart1_buf[2][USART_RX_BUF_LENGHT];
uint8_t gimbal_receive_data[CHASSIS_DATA_LENGTH];
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
fifo_s_t referee_fifo;
uint8_t referee_fifo_ready = 0;
static uint8_t usart1_buf_index = 0;


uint8_t remote_buff[SBUS_RX_BUF_NUM];
remoter_t remoter;

uint8_t usart7_buf[ USART_RX_BUF_LENGHT ];
uint8_t data_send_from_pc[ USART_RX_BUF_LENGHT] = {0};
uint8_t data_send_from_chassis[ USART_RX_BUF_LENGHT] = {0};
uint8_t restart_array[10]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

uint8_t usart10_buf[ USART_RX_BUF_LENGHT ];

void USART1_Transmit_DMA(uint8_t *pData, uint16_t Size)
{
  HAL_UART_Transmit_DMA(&huart1, pData, Size);
}

void USART1_Transmit_IT(uint8_t *pData, uint16_t Size)
{
  HAL_UART_Transmit_IT(&huart1, pData, Size);
}

void USART1_Transmit(uint8_t *pData, uint16_t Size)
{
  HAL_UART_Transmit(&huart1, pData, Size, 50);
}

void USART7_Transmit(uint8_t *pData, uint16_t Size)
{
  if (huart7.gState == HAL_UART_STATE_READY)
  {
    HAL_UART_Transmit_DMA(&huart7, pData, Size);
  }
}

void USART8_Transmit(uint8_t *pData, uint16_t Size)
{
  if (huart8.gState == HAL_UART_STATE_READY)
  {
    HAL_UART_Transmit_DMA(&huart8, pData, Size);
  }
}

gimbal_data_t gimbal;



float yaw_motor_relative_angle, GIMBAL_INS_yaw;


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == UART7) {
	}
	else if (huart->Instance == USART10) {

	}
}
/*绌洪棽涓柇鍥炶皟*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{
	if(huart->Instance == USART1)
	{
		if((referee_fifo_ready != 0) && (Size <= USART_RX_BUF_LENGHT))
		{
			fifo_s_puts(&referee_fifo, (char *)usart1_buf[usart1_buf_index], Size);
		}
		usart1_buf_index ^= 1U;
		memset(usart1_buf[usart1_buf_index], 0, USART_RX_BUF_LENGHT);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1_buf[usart1_buf_index], USART_RX_BUF_LENGHT);
	}
	if(huart->Instance == UART5)
	{
		if (Size <= RC_FRAME_LENGTH)
		{
			sbus_to_rc(remote_buff, &rc_ctrl, &remoter);
		}
		else if(Size > RC_FRAME_LENGTH)
		{
			memset(remote_buff, 0, SBUS_RX_BUF_NUM);
		}

		HAL_UARTEx_ReceiveToIdle_DMA(&huart5, remote_buff, SBUS_RX_BUF_NUM);
	}
	if(huart->Instance == UART7)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart7, usart7_buf, USART_RX_BUF_LENGHT);
	}

	if(huart->Instance == USART10)
	{
		#if (IMU_DATA_SOURCE == IMU_SOURCE_HWT906)
		hwt906_rx_parse(usart10_buf, Size);
		#endif
		HAL_UARTEx_ReceiveToIdle_DMA(&huart10, usart10_buf, USART_RX_BUF_LENGHT);
	}

}

void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
	if(huart->Instance == USART1){
		memset(usart1_buf, 0,  USART_RX_BUF_LENGHT * 2);
		usart1_buf_index = 0;
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1_buf[usart1_buf_index], USART_RX_BUF_LENGHT);
	}
	if(huart->Instance == UART5)
	{
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, remote_buff, SBUS_RX_BUF_NUM);
		memset(remote_buff, 0, SBUS_RX_BUF_NUM);
	}
	if(huart->Instance == UART7)
	{
		memset(usart7_buf, 0, USART_RX_BUF_LENGHT);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart7, usart7_buf, USART_RX_BUF_LENGHT);
	}
	if(huart->Instance == USART10)
	{
		memset(usart10_buf, 0, USART_RX_BUF_LENGHT);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart10, usart10_buf, USART_RX_BUF_LENGHT);

	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    /* removed: uart_dma_tx_cplt_handler */
}

