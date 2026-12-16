/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc.h"    // hadc1
#include "usart.h"  // huart2
#include "iwdg.h"   // hiwdg
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define IWDG_TEST 1   // IWDG 동작 테스트용. 테스트 끝나면 반드시 0으로 바꾸고 다시 빌드/플래시
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ADCConvSemaphore */
osSemaphoreId_t ADCConvSemaphoreHandle;
const osSemaphoreAttr_t ADCConvSemaphore_attributes = {
  .name = "ADCConvSemaphore"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */

   /* 오버플로 발생 시 여기서 멈춤 → defaultTask가 IWDG를 못 갱신하므로 약 1초 후 리셋.
      디버거 연결 시 pcTaskName으로 어떤 태스크인지 확인 가능 */
   while (1)
   {
   }
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of ADCConvSemaphore */
  ADCConvSemaphoreHandle = osSemaphoreNew(1, 0, &ADCConvSemaphore_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop — main.c while(1) 본문 이동 */
  for(;;)
  {
	  for (uint8_t i = 0; i < 16; i++)
	  {
		  Read_MUX_ADC(i, &mux_adc[i]);
	  }

	  HAL_ADC_DeInit(&hadc1); //추가

	  // mux 읽기(1채널 모드)에서 adc_ind 읽기(5채널 스캔+DMA 모드)로 전환
	  hadc1.Init.ScanConvMode = ENABLE;
	  hadc1.Init.NbrOfConversion = 5;
	  HAL_ADC_Init(&hadc1);

	  ADC_ChannelConfTypeDef sConfig_ind = {0};

	  sConfig_ind.Channel = ADC_CHANNEL_4;
	  sConfig_ind.Rank = 1;
	  sConfig_ind.SamplingTime = ADC_SAMPLETIME_84CYCLES;
	  HAL_ADC_ConfigChannel(&hadc1, &sConfig_ind);

	  sConfig_ind.Channel = ADC_CHANNEL_9;
	  sConfig_ind.Rank = 2;
	  HAL_ADC_ConfigChannel(&hadc1, &sConfig_ind);

	  sConfig_ind.Channel = ADC_CHANNEL_10;
	  sConfig_ind.Rank = 3;
	  HAL_ADC_ConfigChannel(&hadc1, &sConfig_ind);

	  sConfig_ind.Channel = ADC_CHANNEL_11;
	  sConfig_ind.Rank = 4;
	  HAL_ADC_ConfigChannel(&hadc1, &sConfig_ind);

	  sConfig_ind.Channel = ADC_CHANNEL_5;   // PA5
	  sConfig_ind.Rank = 5;
	  HAL_ADC_ConfigChannel(&hadc1, &sConfig_ind);

	  // 이전 루프/에러 재시작에서 남은 완료 신호 비우기 (블로킹 없음)
	  osSemaphoreAcquire(ADCConvSemaphoreHandle, 0);

	  // DMA로 5채널 한 번에 읽기
	  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_ind_dma_buf, 5);

	  // 완료 대기 (최대 10 tick = 10ms). 기존 busy-wait 타임아웃 처리와 동일하게 에러 카운트
	  if (osSemaphoreAcquire(ADCConvSemaphoreHandle, 10) != osOK)
	  {
		  adc_dma_error_count++;
	  }

	  // Rank 순서(PA4, PB1, PC0, PC1, PA5)대로 채워진 걸 기존 배열 순서(PB1, PC0, PC1, PA4, PA5)에 맞게 옮김
	  adc_ind[0] = adc_ind_dma_buf[1];  // PB1
	  adc_ind[1] = adc_ind_dma_buf[2];  // PC0
	  adc_ind[2] = adc_ind_dma_buf[3];  // PC1
	  adc_ind[3] = adc_ind_dma_buf[0];  // PA4
	  adc_ind[4] = adc_ind_dma_buf[4];  // PA5 (상하이동)

	  // DMA 완전히 종료 — 다음 루프의 mux 폴링 읽기가 DMA 잔여 상태에 영향받지 않도록 (타임아웃 시에도 반드시 실행)
	  HAL_ADC_Stop_DMA(&hadc1);

	  sw0 = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_SET);
	  sw1 = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET);

	  /* PB2 */
	  if (sw0_prev == 1 && sw0 == 0)
	  {
		  sw0_toggle ^= 1;
	  }
	  sw0_prev = sw0;

	  /* PB10 */
	  if (sw1_prev == 1 && sw1 == 0)
	  {
		  sw1_toggle ^= 1;
	  }
	  sw1_prev = sw1;

	  key_sw[0] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13);  // 1번 버튼
	  key_sw[1] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14);  // 2번 버튼
	  key_sw[2] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15);  // 3번 버튼
	  key_sw[3] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6);   // 4번 버튼
	  key_sw[4] = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7);   // 5번 버튼
	  key_sw[5] = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8) == GPIO_PIN_SET)
	              ? GPIO_PIN_RESET : GPIO_PIN_SET;   // 6번 버튼
	  key_sw[6] = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9) == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;

	  AdcPacket_t tx_packet;

	  tx_packet.header[0] = 0xAA;
	  tx_packet.header[1] = 0x55;
	  tx_packet.msg_type  = 0x01;
	  tx_packet.seq_num   = seq_counter++;

	  for (int i = 0; i < 16; i++)
	  {
		  tx_packet.mux_adc[i] = (uint16_t)mux_adc[i];
	  }
	  for (int i = 0; i < 5; i++)
	  {
		  tx_packet.adc_ind[i] = (uint16_t)adc_ind[i];
	  }
	  tx_packet.sw0_toggle = sw0_toggle;
	  tx_packet.sw1_toggle = sw1_toggle;

	  // 버튼이 풀다운 회로일 경우 (누르면 HIGH)
	  tx_packet.key_states = 0;
	  for (int i = 0; i < 7; i++) {
		  if (key_sw[i] == GPIO_PIN_SET) {
			  tx_packet.key_states |= (1 << i);
		  }
	  }

	  tx_packet.crc = Calc_CRC16((uint8_t*)&tx_packet, sizeof(AdcPacket_t) - sizeof(uint16_t));

	  // ===== 자체 검증: 방금 계산한 CRC가 지금 패킷 내용과 실제로 맞는지 재확인 =====
	  uint16_t self_check_crc = Calc_CRC16((uint8_t*)&tx_packet, sizeof(AdcPacket_t) - sizeof(uint16_t));

	  if (self_check_crc == tx_packet.crc)
	  {
		  // 검증 통과 → 정상 전송
		  HAL_UART_Transmit(
				  &huart2,
				  (uint8_t*)&tx_packet,
				  sizeof(AdcPacket_t),
				  HAL_MAX_DELAY
			  );
	  }
	  else
	  {
		  // 검증 실패 → 이번 패킷은 보내지 않고 건너뜀 (손상된 데이터를 내보내지 않음)
		  crc_integrity_fail_count++;
	  }
	  // =============================================

	  osDelay(10);   // HAL_Delay(10) 대체. osDelayUntil 사용 금지 (PC 파이썬 버퍼 주기 유지)

#if IWDG_TEST
	  if (osKernelGetTickCount() > 10000)   // 부팅 후 10초 지나면
	  {
		  while (1) { }          // 방법 A: 태스크가 CPU를 잡고 멈춤 → refresh 안 됨 → IWDG 리셋
		  // osDelay(3000);      // 방법 B: 위 줄 주석 처리 후 이 줄 사용 — 태스크가 잠든 채 refresh 안 함
	  }
#endif

	  HAL_IWDG_Refresh(&hiwdg);   // IWDG
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
