/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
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
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



//void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    //HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, can_rx_buff);
    //HAL_UART_Transmit(&huart2, can_rx_buff, 8, HAL_MAX_DELAY);

/* Thresholds (in g units) */


#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

double latitude = 0.0f;
double longitude = 0.0f;
uint8_t uart2_byte;


//double speed_knots = 0.0f;
double speed_kmh = 0.0f;

uint8_t can_lat[4];
uint8_t can_lon[4];
uint8_t can_speed[4];
//int can_data_ready = 1;
int can_data_ready = 0;

CAN_TxHeaderTypeDef txLat;
CAN_TxHeaderTypeDef txLon;
CAN_TxHeaderTypeDef txSpeed;

uint32_t txMailbox;

/*
// nmea_next_field potential issues
1) out length > 20 bytes??
2) use main loop flags instead of putting everything in the ISR --> slow rate 20 hz
*/
int nmea_next_field(char **ptr, char *out) //stores the appropriate field to out
	{
	    if (!*ptr) return 0;

	    char *p = *ptr;
	    int i = 0;

	    // end condition
	    if (*p == '\0')
	        return 0;

	    while (*p != ',' && *p != '\0' && *p != '*') // if you don't find a delimiter keep adding characters to string
	    {
	        out[i++] = *p++;
	    }

	    out[i] = '\0';

	    if (*p == ',')  // finish reading field increase pointer so you read the other field
	        *ptr = p + 1;
	    else
	        *ptr = NULL; //return empty string

	    return 1;
	}

// nmea_next_field potential issues
// if the field is empty or non numeric character how my atof, atoi is going to handle it ?? (check)
// overflow, underflow detection ?? --> we assume the input is valid (check)

	double my_atof(const char *s) //transforms a string to double
		{

		    if (*s == '\0') return 0.0;

		    if (!s) return 0.0;

		    double result = 0.0;
		    double sign = 1.0;
		    double frac = 0.1;

		    // skip spaces
		    while (*s == ' ') s++;

		    // sign
		    if (*s == '-') { sign = -1.0; s++; }
		    else if (*s == '+') { s++; }

		    // integer part
		    while (*s >= '0' && *s <= '9') // multiplies by 10  and then it subtracts from '0' to add the numerical difference
		    {
		        result = result * 10.0 + (*s - '0');
		        s++;
		    }

		    // fractional part
		    if (*s == '.')
		    {
		        s++;
		        while (*s >= '0' && *s <= '9')
		        {
		            result += (*s - '0') * frac; // same logic but for fraction
		            frac *= 0.1;
		            s++;
		        }
		    }

		    return result * sign;
		}



		void parse_gga(char *sentence) //extracts gga message
			{
			    char *p = sentence;
			    char field[20];

			    char lat_str[20] = {0};
			    char lon_str[20] = {0};
			    char lat_dir = 0;
			    char lon_dir = 0;
			    int fix_quality = 0;

			    int f = 0;

			    // Skip "$GPGGA" header
			    nmea_next_field(&p, field);

			    while (nmea_next_field(&p, field))
			    {
			        f++;

			        switch (f)
			        {
			            case 1: // UTC Time
			                break;
			            case 2: // Latitude
			                strcpy(lat_str, field);
			                break;
			            case 3: // Lat Direction
			                lat_dir = field[0];
			                break;
			            case 4: // Longitude
			                strcpy(lon_str, field);
			                break;
			            case 5: // Lon Direction
			                lon_dir = field[0];
			                break;
			            case 6: // Fix Quality (0 = Invalid, 1 = GPS fix, 2 = DGPS fix)
			                fix_quality = atoi(field);
			                break;
			            case 7: // Number of Satellites
			                break;
			            case 8: // HDOP
			                break;
			            case 9: // Altitude
			                break;
			        }
			    }

			    // Check if we actually have a fix
			    if (fix_quality == 0)
			    {
			        return;
			    }

			    // Convert Latitude
			    if (lat_str[0] != '\0')
			    {
			        double lat_raw = (float)my_atof(lat_str);
			        int lat_deg = (int)(lat_raw / 100);
			        double lat_min = lat_raw - (lat_deg * 100);
			        latitude = lat_deg + (lat_min / 60.0f);
			        if (lat_dir == 'S') latitude = -latitude;
			    }

			    // Convert Longitude
			    if (lon_str[0] != '\0')
			    {
			        double lon_raw = (float)my_atof(lon_str);
			        int lon_deg = (int)(lon_raw / 100);
			        double lon_min = lon_raw - (lon_deg * 100);
			        longitude = lon_deg + (lon_min / 60.0f);
			        if (lon_dir == 'W') longitude = -longitude;
			    }
			}

			void parse_rmc(char *sentence) //extracts rmc
			{
			    char *p = sentence;
			    char field[20];

			    char lat_str[20] = {0};
			    char lon_str[20] = {0};
			    char lat_dir = 0;
			    char lon_dir = 0;
			    char status = 0;
			    float speed_knots = 0;

			    int f = 0;

			    // Skip "$GPRMC" header
			    nmea_next_field(&p, field);

			    // Process fields by their actual RMC positions
			    while (nmea_next_field(&p, field))
			    {
			        f++;

			        switch (f)
			        {
			            case 1: // UTC Time (HHMMSS.SS)
			                break;

			            case 2: // Status: A = Valid, V = Warning
			                status = field[0];
			                break;

			            case 3: // Latitude (DDMM.MMMM)
			                strcpy(lat_str, field);
			                break;

			            case 4: // Latitude Direction (N/S)
			                lat_dir = field[0];
			                break;

			            case 5: // Longitude (DDDMM.MMMM)
			                strcpy(lon_str, field);
			                break;

			            case 6: // Longitude Direction (E/W)
			                lon_dir = field[0];
			                break;

			            case 7: // Speed over ground (knots)
			                speed_knots = (float)my_atof(field);
			                break;
			        }
			    }

			    // Validation check: Status 'A' means the GPS has a valid fix
			    if (status != 'A')
			    {
			        printf("NO VALID FIX (Status: %c)\n", status ? status : 'V');
			        return;
			    }

			    // Convert Latitude to Decimal Degrees
			    if (lat_str[0] != '\0')
			    {
			        float lat_raw = (float)my_atof(lat_str);
			        int lat_deg = (int)(lat_raw / 100);
			        float lat_min = lat_raw - (lat_deg * 100);
			        latitude = lat_deg + (lat_min / 60.0f);
			        if (lat_dir == 'S') latitude = -latitude;
			    }

			    // Convert Longitude to Decimal Degrees
			    if (lon_str[0] != '\0')
			    {
			        float lon_raw = (float)my_atof(lon_str);
			        int lon_deg = (int)(lon_raw / 100);
			        float lon_min = lon_raw - (lon_deg * 100);
			        longitude = lon_deg + (lon_min / 60.0f);
			        if (lon_dir == 'W') longitude = -longitude;
			    }

			    // Convert Knots to Kilometers per Hour
			    speed_kmh = speed_knots * 1.852f;
			}
			/*
			 * unused nmea parser
			void parse_nmea(char *sentence) { // extracts nmea
			    if (strncmp(sentence, "$GPRMC", 6) == 0) {
			        parse_rmc(sentence);
			    } else if (strncmp(sentence, "$GPGGA", 6) == 0) {
			        parse_gga(sentence);
			    }
			}
			*/

			void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
				{
				    static char nmea_sentence[100];
				    static uint8_t index = 0;

				    if (huart->Instance == USART2)
				    {
				        char c = uart2_byte;

				        // prevent overflow
				        if (index < sizeof(nmea_sentence) - 1)
				        {
				            nmea_sentence[index++] = c;
				        }

				        if (c == '\n')
				        {
				            nmea_sentence[index] = '\0';

				            if (strstr(nmea_sentence, "GGA")) //it returns a pointer to first occurance of GGA in ther nmea sentence
				            {
				                parse_gga(nmea_sentence);
				            }

				            if (strstr(nmea_sentence, "RMC")) // //it returns a pointer to first occurance of RMC in ther nmea sentence
				            {
				                parse_rmc(nmea_sentence);
				            }
				            if(strstr(nmea_sentence, "RMC")||strstr(nmea_sentence, "GGA")){ //no data upload delay


				            // uart_test
				           char out[128];

				           int len = sprintf(out,
				                "%.6f, %.6f, %.2f \r\n",
				                latitude, longitude, speed_kmh);

				          // HAL_UART_Transmit(&huart6, (uint8_t*)out, len, HAL_MAX_DELAY); debug_test

				            	  uint32_t lat_scaled = (uint32_t)(latitude*10000000);
				            	  uint32_t lon_scaled = (uint32_t)(longitude*10000000);
				            	  uint32_t spe_scaled = (uint32_t)(speed_kmh*10000000);

				            	  can_lat[0] = (lat_scaled >> 24) & 0xFF;
				            	  can_lat[1] = (lat_scaled >> 16) & 0xFF;
				            	  can_lat[2] = (lat_scaled >> 8) & 0xFF;
				            	  can_lat[3] = (lat_scaled) & 0xFF;


				            	  can_lon[0] = (lon_scaled >> 24) & 0xFF;
				            	  can_lon[1] = (lon_scaled >> 16) & 0xFF;
				            	  can_lon[2] = (lon_scaled >> 8) & 0xFF;
				            	  can_lon[3] = (lon_scaled) & 0xFF;

				            	 // uint8_t speed = spe;
				            	  can_speed[0] = (spe_scaled >> 24) & 0xFF;
				            	  can_speed[1] = (spe_scaled >> 16) & 0xFF;
				            	  can_speed[2] = (spe_scaled >> 8) & 0xFF;
				            	  can_speed[3] = (spe_scaled) & 0xFF;
				                  can_data_ready = 1;
				            }
				            index = 0;
				        }


			        HAL_UART_Receive_IT(&huart2, &uart2_byte, 1);
				    }
				}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	//uint32_t txMailbox;

/* flags to know when all data arrived */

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
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */



  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);


  txLat.StdId = 0x7F2;
  txLat.IDE = CAN_ID_STD;
  txLat.RTR = CAN_RTR_DATA;
  txLat.DLC = 4;
  txLat.TransmitGlobalTime = DISABLE;


  txLon.StdId = 0x7F3;
  txLon.IDE = CAN_ID_STD;
  txLon.RTR = CAN_RTR_DATA;
  txLon.DLC = 4;
  txLon.TransmitGlobalTime = DISABLE;


  txSpeed.StdId = 0X7F4;
  txSpeed.IDE = CAN_ID_STD;
  txSpeed.RTR = CAN_RTR_DATA;
  txSpeed.DLC = 4;
  txSpeed.TransmitGlobalTime = DISABLE;

  HAL_UART_Receive_IT(&huart2, &uart2_byte, 1);

  char lat_str[4];
  char lon_str[4];
  char speed_str[4];

  while (1)
  {

	   char msg[32];
	   snprintf(msg, sizeof(msg), "hello\n");
	   //HAL_UART_Transmit(&huart6, (uint8_t*)msg, strlen(msg), 100);
	   if (can_data_ready)
	      {

             if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
           	          	         	       if (HAL_CAN_AddTxMessage(&hcan1, &txSpeed, can_speed, &txMailbox)== HAL_OK)
           	          	         	        {
           	          	         	            // debug here
           	          	         	    	//uint16_t stdId =
           	          	         	    	  //  (CAN1->sTxMailBox[0].TIR >> 21) & 0x7FF;

           	          	         	        /* serial debug
           	          	         	        char msg[32];
           	          	         	        snprintf(msg, sizeof(msg), "Mailbox ID: 0x%03X\r\n", stdId);
           	          	         	        HAL_UART_Transmit(&huart6, (uint8_t*)msg, strlen(msg), 100);
           	          	         	      	*/
           	          	         	        }
           	          }




	          if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {

	        	   if (HAL_CAN_AddTxMessage(&hcan1, &txLat, can_lat, &txMailbox) == HAL_OK){

    	         	    	//uint16_t stdId =
    	         	    	  //  (CAN1->sTxMailBox[0].TIR >> 21) & 0x7FF;

    	         	    	/* serial debug
    	         	    	char msg[32];
    	         	    	snprintf(msg, sizeof(msg), "Mailbox ID: 0x%03X\r\n", stdId);
    	         	    	HAL_UART_Transmit(&huart6, (uint8_t*)msg, strlen(msg), 100);
    	         	    	*/
	        		  }
	          }



	          if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
	        	         	                   if (HAL_CAN_AddTxMessage(&hcan1, &txLon, can_lon, &txMailbox)==HAL_OK)
	        	         	                   {
	              	          	//         	    	uint16_t stdId =
	              	          	  //       	    	    (CAN1->sTxMailBox[0].TIR >> 21) & 0x7FF;

	              	          	         		/* serial debug
	              	          	         	    char msg[32];
	              	          	         	    snprintf(msg, sizeof(msg), "Mailbox ID: 0x%03X\r\n", stdId);
	              	          	         	    HAL_UART_Transmit(&huart6, (uint8_t*)msg, strlen(msg), 100);
	              	          	         	    */
	        	         	                   }

	        	   }

	          can_data_ready = 0;

            }

	    }



    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_HSI, RCC_MCODIV_1);
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 4;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
  CAN_FilterTypeDef canfilterconfig;
  canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
  canfilterconfig.FilterBank = 10;
  canfilterconfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  canfilterconfig.FilterIdHigh = 0;
  canfilterconfig.FilterIdLow = 0x0000;
  canfilterconfig.FilterMaskIdHigh = 0;
  canfilterconfig.FilterMaskIdLow = 0x0000;
  canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
  canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;
  canfilterconfig.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan1, &canfilterconfig);
  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_MCO;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
