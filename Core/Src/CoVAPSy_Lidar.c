#include <CoVAPSy_Lidar.h>
#include "tim.h"
#include "stdint.h"
#include "dma.h"
#include "usart.h"
#include "main.h"


// Initialisation du Lidar SLAMTECH A2M12
/*void Lidar_init(void) {
	// Arrêt du PWM
	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);  // <-- Ajoutez cette ligne
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);  // Force CCR à 0
	HAL_Delay(3000);  // Délai de sécurité

	// Redémarrage propre
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_Delay(100);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 300);
	HAL_Delay(100);

	// Démarrez la réception DMA avec le buffer unique
	HAL_UART_Receive_DMA(&huart1, active_buffer, BUFFER_SIZE_FIRST_TOUR);

	// Activer l'interruption de fin de transfert du DMA
	__HAL_DMA_ENABLE_IT(huart1.hdmarx, DMA_IT_TC);

	uint8_t packet_CMD_START_SCAN[2] = { 0xA5, 0x20 };
	uint8_t packet_CMD_STOP_SCAN[2] = { 0xA5, 0x25 };
	HAL_Delay(300);
	HAL_UART_Transmit(&huart1, packet_CMD_STOP_SCAN, 2, 100);	// Stop LiDAR
	HAL_Delay(300);

	HAL_UART_Transmit(&huart1, packet_CMD_START_SCAN, 2, 100);	// Start LiDAR
}*/

void Lidar_init(void) {
	// Arrêt du PWM
	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);  // <-- Ajoutez cette ligne
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);  // Force CCR à 0
	HAL_Delay(3000);  // Délai de sécurité


	// Démarrez la réception DMA avec le buffer en mode ping pond
	HAL_UART_Receive_DMA(&huart1, active_buffer, BUFFER_SIZE_FIRST_TOUR);

	// Activer l'interruption de fin de transfert du DMA
	__HAL_DMA_ENABLE_IT(huart1.hdmarx, DMA_IT_TC);

	uint8_t packet_CMD_START_SCAN[2] = { 0xA5, 0x20 };
	uint8_t packet_CMD_STOP_SCAN[2] = { 0xA5, 0x25 };
	HAL_Delay(300);
	HAL_UART_Transmit(&huart1, packet_CMD_STOP_SCAN, 2, 100);	// Stop LiDAR
	HAL_Delay(300);

	// Redémarrage propre
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_Delay(100);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 300);
	HAL_Delay(100);

	HAL_UART_Transmit(&huart1, packet_CMD_START_SCAN, 2, 100);	// Start LiDAR
}


