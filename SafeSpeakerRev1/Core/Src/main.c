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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CHUNK_SIZE 512 //How much audio to process at once
#define HALF_CHUNK_SIZE 256 //Half the size of a chunk
#define BUFFER_SIZE 512 //Size of the shift buffers
#define HALF_BUFFER_SIZE 256 //Half the size of the shift buffers
#define NUM_FILTER_BANDS 7 //The number of regions to break the audio into
#define NUM_FILTER_STAGES 4
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

DAC_HandleTypeDef hdac1;
DMA_HandleTypeDef hdma_dac1_ch1;

TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */
uint16_t adc_buffer[CHUNK_SIZE * 2]; // 12-bit ADC data (0-4095)
uint16_t dac_buffer[CHUNK_SIZE * 2]; // 12-bit DAC data (0-4095)
uint16_t* process_ptr_adc;
uint16_t* process_ptr_dac;

int16_t shift_buffers[NUM_FILTER_BANDS][BUFFER_SIZE];
float shift_rptrs[NUM_FILTER_BANDS];
uint16_t shift_wptrs[NUM_FILTER_BANDS];
int16_t shift_outputs[NUM_FILTER_BANDS][CHUNK_SIZE];

// Filter Parameters
arm_biquad_casd_df1_inst_q31 filters[NUM_FILTER_BANDS];
// The coeffs are in the following order: [b0, 0, b1, b2, a1, a2]
const q31_t f1_coeffs[5 * NUM_FILTER_STAGES] = {
		7655, -15331, 7665, 967691129, -437551780,
		536870912, 1073808640, 536937732, 1018440549, -491669314,
		536870912, 1073675008, 536804100, 1056416433, -519729836,
		536870912, -1073741822, 536870913, 1068355265, -531615226,
};
q31_t f1_state[4 * NUM_FILTER_STAGES];
// Filter 2
const q31_t f2_coeffs[5 * NUM_FILTER_STAGES] = {
		87420, 174840, 87420, 905506163, -393703775,
		536870912, -1073741837, 536870922, 952240879, -463512156,
		536870912, 1073741817, 536870910, 996520004, -465389640,
		536870912, -1073741811, 536870902, 1050319354, -516794710,
};
q31_t f2_state[4 * NUM_FILTER_STAGES];
// Filter 3
const q31_t f3_coeffs[5 * NUM_FILTER_STAGES] = {
		2375855, -4751711, 2375855, 612267809, -255302804,
		536870912, 1073808640, 536937732, 813765713, -345618347,
		536870912, 1073675008, 536804100, 587412604, -388461035,
		536870912, -1073741822, 536870913, 965286580, -474335903,
};
q31_t f3_state[4 * NUM_FILTER_STAGES];
// Filter 4
const q31_t f4_coeffs[5 * NUM_FILTER_STAGES] = {
		10114873, -20229746, 10114873, 14516340, -190907277,
		536870912, 1073808640, 536937732, 333141537, -215908454,
		536870912, 1073675008, 536804100, -206310997, -375910839,
		536870912, -1073741822, 536870913, 583134774, -403356022,
};
q31_t f4_state[4 * NUM_FILTER_STAGES];
// Filter 5
const q31_t f5_coeffs[5 * NUM_FILTER_STAGES] = {
		1034804, -2069608, 1034804, -706537177, -307190950,
		536870912, -1073741822, 536870913, -853120632, -375710706,
		536870912, 1073808640, 536937732, -706673829, -416515826,
		536870912, 1073675008, 536804100, -980198668, -483533564,
};
q31_t f5_state[4 * NUM_FILTER_STAGES];
// Filter 6
const q31_t f6_coeffs[5 * NUM_FILTER_STAGES] = {
		1034804, -2069608, 1034804, -706537177, -307190950,
		536870912, -1073741822, 536870913, -853120632, -375710706,
		536870912, 1073808640, 536937732, -706673829, -416515826,
		536870912, 1073675008, 536804100, -980198668, -483533564,
};
q31_t f6_state[4 * NUM_FILTER_STAGES];
// Filter 7
const q31_t f7_coeffs[5 * NUM_FILTER_STAGES] = {
		1034804, -2069608, 1034804, -706537177, -307190950,
		536870912, -1073741822, 536870913, -853120632, -375710706,
		536870912, 1073808640, 536937732, -706673829, -416515826,
		536870912, 1073675008, 536804100, -980198668, -483533564,
};
q31_t f7_state[4 * NUM_FILTER_STAGES];
// Filter 8
const q31_t f8_coeffs[5 * NUM_FILTER_STAGES] = {
		1034804, -2069608, 1034804, -706537177, -307190950,
		536870912, -1073741822, 536870913, -853120632, -375710706,
		536870912, 1073808640, 536937732, -706673829, -416515826,
		536870912, 1073675008, 536804100, -980198668, -483533564,
};
q31_t f8_state[4 * NUM_FILTER_STAGES];
// Filter 9
const q31_t f9_coeffs[5 * NUM_FILTER_STAGES] = {
		1034804, -2069608, 1034804, -706537177, -307190950,
		536870912, -1073741822, 536870913, -853120632, -375710706,
		536870912, 1073808640, 536937732, -706673829, -416515826,
		536870912, 1073675008, 536804100, -980198668, -483533564,
};
q31_t f9_state[4 * NUM_FILTER_STAGES];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_DAC1_Init(void);
/* USER CODE BEGIN PFP */
void shift_audio(int32_t* chunk, float shift, int16_t buf[NUM_FILTER_BANDS][BUFFER_SIZE], float* rptr, uint16_t* wptr, int16_t output[NUM_FILTER_BANDS][CHUNK_SIZE], uint8_t mod_index);
void processAudio();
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
  MX_ADC1_Init();
  MX_TIM6_Init();
  MX_DAC1_Init();
  /* USER CODE BEGIN 2 */
  // Initialize the read and write pointers
  for (uint8_t i = 0; i < NUM_FILTER_BANDS; i++) {
    shift_rptrs[i] = 0.0;
    shift_wptrs[i] = 0;
  }
  // Initialize the buffers
  for (uint32_t i = 0; i < 2*CHUNK_SIZE; i++) {
  	  adc_buffer[i] = 2048; // 12-bit mid-point
  	  dac_buffer[i] = 2048;
    }
  // Initialize the filters
  arm_biquad_cascade_df1_init_q31(&filters[0], NUM_FILTER_STAGES, f1_coeffs, f1_state, 2);
  arm_biquad_cascade_df1_init_q31(&filters[1], NUM_FILTER_STAGES, f2_coeffs, f2_state, 2);
  arm_biquad_cascade_df1_init_q31(&filters[2], NUM_FILTER_STAGES, f3_coeffs, f3_state, 2);
  arm_biquad_cascade_df1_init_q31(&filters[3], NUM_FILTER_STAGES, f4_coeffs, f4_state, 2);
  arm_biquad_cascade_df1_init_q31(&filters[4], NUM_FILTER_STAGES, f5_coeffs, f5_state, 2);
  arm_biquad_cascade_df1_init_q31(&filters[5], NUM_FILTER_STAGES, f6_coeffs, f6_state, 2);
  arm_biquad_cascade_df1_init_q31(&filters[6], NUM_FILTER_STAGES, f7_coeffs, f7_state, 2);
  //arm_biquad_cascade_df1_init_q31(&filters[7], NUM_FILTER_STAGES, f8_coeffs, f8_state, 2);
  //arm_biquad_cascade_df1_init_q31(&filters[8], NUM_FILTER_STAGES, f9_coeffs, f9_state, 2);

  // Start the microphone DMA
//  HAL_I2S_Receive_DMA(&hi2s2, (uint16_t*)audio_buffer_rx, CHUNK_SIZE*4);
//  HAL_I2S_Transmit_DMA(&hi2s3, (uint16_t*)audio_buffer_tx, CHUNK_SIZE*4);
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);


  HAL_TIM_Base_Start(&htim6);
    HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (uint32_t*)dac_buffer, CHUNK_SIZE * 2, DAC_ALIGN_12B_R);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, CHUNK_SIZE * 2);


  //HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (uint32_t*)dac_value, 3200, DAC_ALIGN_12B_R);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_BOTH;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 84;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 124;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AudioCollected_Pin|AudioProcessed_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : USART2_TX_Pin USART2_RX_Pin */
  GPIO_InitStruct.Pin = USART2_TX_Pin|USART2_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : AudioCollected_Pin AudioProcessed_Pin LD2_Pin */
  GPIO_InitStruct.Pin = AudioCollected_Pin|AudioProcessed_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void shift_audio(int32_t* chunk, float shift, int16_t buf[NUM_FILTER_BANDS][BUFFER_SIZE], float* rptr, uint16_t* wptr, int16_t output[NUM_FILTER_BANDS][CHUNK_SIZE], uint8_t mod_index)
{
	// Get the rptr value from the pointer
	float temp_rptr = rptr[mod_index];
	uint16_t temp_wptr = wptr[mod_index];

	// Generate one shifted sample for every original sample (maintains duration!)
	for(uint16_t audio_ptr = 0; audio_ptr < CHUNK_SIZE; audio_ptr++) { //There may be an issue with the sizing here...
		// Write a sample from the current chunk into the buffer
		buf[mod_index][temp_wptr] = (int16_t)(chunk[audio_ptr] >> 16);

		// Get a value from the buffer from the current temp_rptr value and from temp_rptr+1
		int16_t read1 = buf[mod_index][(uint16_t)temp_rptr];
		int16_t read2 = buf[mod_index][((uint16_t)(temp_rptr)+1) % BUFFER_SIZE];
		// Determine the interpolation weights
		float frac = temp_rptr - (uint16_t)(temp_rptr);
		// Interpolate between the two read pointer values
		read1 = (int16_t)(read1 * (1-frac) + read2 * frac);

		// Do the above again to get a value on the other side of the buffer. This will help reduce the artifacts
		// when the read and write pointers cross over one another
		read2 = buf[mod_index][(uint16_t)(temp_rptr+HALF_BUFFER_SIZE) % BUFFER_SIZE];
		int16_t read3 = buf[mod_index][((uint16_t)(temp_rptr)+HALF_BUFFER_SIZE+1) % BUFFER_SIZE];
		// Interpolate between the two read pointer values (should be able to use the same weights)
		read2 = (int16_t)(read2 * (1-frac) + read3 * frac);

		// Now interpolate between the samples on opposite sides of the buffer using the distance from the write pointer
		// as the weight
		int16_t dist1 = (int16_t)(temp_rptr-temp_wptr + BUFFER_SIZE) % BUFFER_SIZE;
		int16_t dist2 = (int16_t)(temp_wptr-temp_rptr + BUFFER_SIZE) % BUFFER_SIZE;
		if (dist2 < dist1) {
			dist1 = dist2;
		}
		frac = (float)dist1 / HALF_BUFFER_SIZE;
		if (frac > 1) {
			frac = 1.0;
		}
		// Do the actual interpolation
		output[mod_index][audio_ptr] = (int16_t)(read1 * frac + read2 * (1-frac));
		//output[mod_index][audio_ptr*2+1] = 0;

		// Increment the pointer
		temp_wptr = (temp_wptr + 1);
		if (temp_wptr >= BUFFER_SIZE) {
		  temp_wptr = temp_wptr - BUFFER_SIZE;
		}
		temp_rptr = (temp_rptr + shift);
		if (temp_rptr >= BUFFER_SIZE) {
		  temp_rptr = temp_rptr - BUFFER_SIZE;
		}
	}

	// Update the saved write pointer and read pointer
	wptr[mod_index] = temp_wptr;
	rptr[mod_index] = temp_rptr;
}

void processAudio()
{
  HAL_GPIO_WritePin(GPIOB, AudioProcessed_Pin, GPIO_PIN_SET);

  q31_t input_audio_chunk_mono[CHUNK_SIZE];

  for (uint16_t i = 0; i < CHUNK_SIZE; i++) {
      int16_t centered_sample = (int16_t)process_ptr_adc[i] - 2048;
      input_audio_chunk_mono[i] = (q31_t)(centered_sample << 16);
  }

  for (uint8_t i = 0; i < NUM_FILTER_BANDS; i++) {
      q31_t temp_filter_output[CHUNK_SIZE];
      arm_biquad_cascade_df1_q31(&filters[i], input_audio_chunk_mono, temp_filter_output, CHUNK_SIZE);
      shift_audio((int32_t*)&temp_filter_output[0], 1.5, shift_buffers, shift_rptrs, shift_wptrs, shift_outputs, i);
  }

  for (uint16_t i = 0; i < CHUNK_SIZE; i++) {
      int32_t mixed_sample = 0;
      for (uint8_t j = 0; j < NUM_FILTER_BANDS; j++) {
          mixed_sample += shift_outputs[j][i];
      }

      mixed_sample = mixed_sample;// / 30;

      mixed_sample += 2048;
      if (mixed_sample > 4095) mixed_sample = 4095;
      if (mixed_sample < 0) mixed_sample = 0;

      process_ptr_dac[i] = (uint16_t)mixed_sample;
  }

  HAL_GPIO_WritePin(GPIOB, AudioProcessed_Pin, GPIO_PIN_RESET);
}

//void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
//{
//  HAL_GPIO_WritePin(GPIOB,AudioCollected_Pin, GPIO_PIN_SET);
//  memcpy(&intermediate_buffer[0], &audio_buffer_rx[0], 2 * CHUNK_SIZE * sizeof(int16_t));
//  audio_buffer_ptr = &intermediate_buffer[0];
//  processAudio();
//  HAL_GPIO_WritePin(GPIOB,AudioCollected_Pin, GPIO_PIN_RESET);
//  //HAL_GPIO_WritePin(GPIOB,AudioCollected_Pin, GPIO_PIN_SET);
//}
//
//void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s)
//{
//  memcpy(&intermediate_buffer[2 * CHUNK_SIZE], &audio_buffer_rx[2 * CHUNK_SIZE], 2 * CHUNK_SIZE * sizeof(int16_t));
//  audio_buffer_ptr = &intermediate_buffer[2 * CHUNK_SIZE];
//  processAudio();
//  //HAL_GPIO_WritePin(GPIOB, AudioCollected_Pin, GPIO_PIN_RESET);
//}
//
//void HAL_I2S_TxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
//{
//  memcpy(&audio_buffer_tx[0], &intermediate_buffer[0], 2 * CHUNK_SIZE * sizeof(int16_t));
//  //HAL_GPIO_WritePin(GPIOB,AudioProcessed_Pin, GPIO_PIN_SET);
//}
//
//void HAL_I2S_TxCpltCallback(I2S_HandleTypeDef *hi2s)
//{
//  memcpy(&audio_buffer_tx[2 * CHUNK_SIZE], &intermediate_buffer[2 * CHUNK_SIZE], 2 * CHUNK_SIZE * sizeof(int16_t));
//  //HAL_GPIO_WritePin(GPIOB,AudioProcessed_Pin, GPIO_PIN_RESET);
//}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc) {
    process_ptr_adc = &adc_buffer[0];
    process_ptr_dac = &dac_buffer[0];
    processAudio();
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    process_ptr_adc = &adc_buffer[CHUNK_SIZE];
    process_ptr_dac = &dac_buffer[CHUNK_SIZE];
    processAudio();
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
