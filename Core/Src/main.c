/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <CoVAPSy_Lidar.h>
#include "CoVAPSy_moteurs.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
//////////////////////////////////////////////////////////////////////////
//////////////////////     Variables pour le LiDAR          //////////////
//////////////////////////////////////////////////////////////////////////



uint8_t dma_rx_buffer_1[BUFFER_SIZE_FIRST_TOUR];           // Buffer DMA pour la première trame (Descriptor + données de mesures)
uint8_t dma_rx_buffer_2[BUFFER_SIZE_NORMAL];              // Buffer DMA pour trames suivantes (données de mesures)
volatile float buffer_data_valid[LIDAR_DATA_SIZE_UTILE]; // Buffer des mesures de distances valides

uint8_t *active_buffer;      // Pointeur vers le buffer en cours de remplissage
uint8_t *processing_buffer;  // Pointeur vers le buffer à traiter

volatile uint8_t first_tour_complete = 0;   // Signal pour indiquer que le premier tour est terminé
volatile uint8_t data_ready = 0; // Signal pour indiquer que les mesures sont disponibles

volatile float angle_degre, vitesse_m_s; // Variables pour la propulsion et la direction
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

	//float vitesse_m_s = 0;
    //float angle_degre = 0;

	active_buffer     = dma_rx_buffer_1;
	processing_buffer = dma_rx_buffer_2;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  Lidar_init();
  Propulsion_init();
  Direction_init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  set_direction_degres(0);
  //__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1535);

  while (1)
  {
	  if (data_ready) {

		  angle_degre =  18*calculer_erreur_maximale_opt();

		  vitesse_m_s = 0.5 - fabsf(0.002*convert(angle_degre));

		  set_direction_degres(angle_degre);
		  set_vitesse_m_s(vitesse_m_s);

		  data_ready = 0;
	  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        if (!first_tour_complete) {
            first_tour_complete = 1; // Premier tour terminé, ignorer les 7 premiers octets
            HAL_UART_Receive_DMA(&huart1, active_buffer, BUFFER_SIZE_NORMAL); // Redémarrer la réception DMA avec la nouvelle taille de buffer (8000 octets)
        } else {
        	// Échange des buffers pour Ping-Pong
			uint8_t *temp     = processing_buffer;
			processing_buffer = active_buffer;
			active_buffer     = temp;
            HAL_UART_Receive_DMA(&huart1, active_buffer, BUFFER_SIZE_NORMAL);
            data_ready = 1;
        }
    }
}

// Limitation de l'angle

float convert(float angle_degre){

  if(angle_degre > DIR_ANGLE_MAX)
    return DIR_ANGLE_MAX;
  else if(angle_degre < -DIR_ANGLE_MAX)
    return -DIR_ANGLE_MAX;
  return angle_degre;

}

// Calcul l'erreur maximale en faisant la différence entre les distances des angles à droite et celle de leur opposé à gauche

float calculer_erreur_maximale_opt(void) {
	float max_erreur = 0, erreur, distance1, distance2;
	uint16_t pas = 20, max_iter = 20; // pas testé : 4.5, 9, 13.5, 18
	uint16_t index1, index2, last_point = 1580;

	mesure();

	for (int i = 0; i < max_iter; i++) {

		index1 = pas*i;  // Angles de pas * 0.225° à 90°

		index2 = last_point - pas*i;  // Angles de 270°(-90°) à 360° - pas * 0.225°

		// Récupération des distances
		distance1 = buffer_data_valid[index1];
		distance2 = buffer_data_valid[index2];


		// Calcul de l'erreur
		erreur = distance1 - distance2;

		// Mise à jour de l'erreur maximale
		if (fabs(erreur) > fabs(max_erreur)) max_erreur = erreur;
	}

    return max_erreur;
}

// Extraction des mesures de distances

void mesure(void){
	uint16_t angle_q6, indice, i;
	float angle_deg, distance;

	memset(buffer_data_valid, 0, sizeof(buffer_data_valid));

	for(i = 0; i < LIDAR_DATA_SIZE_UTILE; i++){
		angle_q6  = ( ( (uint16_t)processing_buffer[2 + 5*i] ) << 7 ) | ( ( (uint16_t)processing_buffer[1 + 5*i]) >> 1);
		angle_deg = fmod(angle_q6 / 64.0f + 0.1, 360);
		indice    = angle_deg / 0.225f;
		distance  = ( ( ( (uint16_t)processing_buffer[4 + 5*i]) << 8 ) | ((uint16_t)processing_buffer[3 + 5*i]) ) / 4.0f;
		buffer_data_valid[indice] = distance;
	}

}



/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
