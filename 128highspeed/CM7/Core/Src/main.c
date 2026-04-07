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
#include <stdio.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc3;

DAC_HandleTypeDef hdac1;
DMA_HandleTypeDef hdma_dac1_ch1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC3_Init(void);
static void MX_DAC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
double FastArcTan(double x);
void InitLUT(unsigned int pulse_per_elec_cycle, unsigned int angle_on, unsigned int angle_off);
void SensorlessLUT(void);
float LowPassFilter(float x,float x_prev);
void generate_L_sin();
float calculate_average(float *values, int count);
void measure_intervals(void);
float fit_L(float L_raw, float min_L, float max_L);
int ten_us_flag=0, hundred_us_flag=0, ms_flag=0,hundred_ms_flag=0, hfpi_start=0;
int duty=35, duty1=10,duty2=20,duty3=20, duty_a=0, duty_b=0, duty_c=0, duty_pre=0;


const double kp=1.0, ki=0.1;
const double Ts=0.001;
int rpm=0;


float Kp= 0.1, Ki=0.1, Kp_par1=0.005, Ki_par1= 0.000;

uint16_t enc_c = 0;
uint16_t adc_val[7];
uint16_t uvw_val[1];
uint16_t adc_en_val[3];
uint16_t current_offset[7]={0};
uint16_t uvw_offset[1]={0};
int hfp_1=0,hfp_2=0,hfp_3=0,dt_old=0,dt_new=0,dt=0;

int current=0, current_error=0, current_ref=6000, Kp_current=2, current_error_sum=0;


float L_a =0, L_b=0,L_c=0,L_a_prev=0,L_b_prev=0,L_c_prev=0,L_af=0,L_cf=0,L_bf, Lma=0 , Lna=0, Lmb=0,Lnb=0,Lnc=0,Lmc=0;
float theta_a = 0, angle_a = 0, theta_b = 0, angle_b = 0,theta_c = 0, angle_c = 0;




int tim8_count,tim8_start,tim8_finish, tim8_count2, tim1_count3,tim8_start2,tim8_finish2,tim1_start3,tim1_finish3;


uint16_t enc_c_count=0;

int sicid_start=0;
int A_switch=0 ,B_switch=0 ,C_switch=0, prev_A_switch = 0;


float max_i_a =0, min_i_a =50000,max_i_b =0, min_i_b =50000,max_i_c =0, min_i_c =50000;

int encoder =0;



int count5=10000;

uint16_t first_triggered = 0;  // 첫 번째 트리거 여부
uint16_t min_recon=600;
uint16_t converted_a_ready=0,converted_b_ready=0,converted_c_ready=0;
uint16_t converted_lut_angle=0;
uint16_t current_value=0;

uint16_t adc_trigger_cnt =0, checking_adc =0;

uint16_t hfi_a=0,hfi_b=0,hfi_c=0;

int maximum_adc_a=0,first_adc_a=0,last_adc_a=0,to_rising_adc_a=0; float rising_didt_a=0,falling_didt_a=0;
int maximum_adc_b=0,first_adc_b=0,last_adc_b=0,to_rising_adc_b=0; float rising_didt_b=0,falling_didt_b=0;
int maximum_adc_c=0,first_adc_c=0,last_adc_c=0,to_rising_adc_c=0; float rising_didt_c=0,falling_didt_c=0;

int measure_minmax=0, reset_minmax=0;
int switch_mode =0;
float ref_L_ca=0,ref_L_ba=0,ref_L_ab=0,ref_L_cb=0,ref_L_bc=0,ref_L_ac=0;
uint16_t energized_a=0,energized_b=0,energized_c=0;
uint16_t en_a=0,en_b=0,en_c=0;
int A_recon_1=0,A_recon_2=0,A_recon_3=0,A_val=0,A_start=0,A_finish=0, A_tick=1;
int B_recon_1=0,B_recon_2=0,B_recon_3=0,B_val=0,B_start=0,B_finish=0, B_tick=1;
int C_recon_1=0,C_recon_2=0,C_recon_3=0,C_val=0,C_start=0,C_finish=0, C_tick=1;

float L_dt_tick=0,L_sin_tick=0;



uint16_t thrA_sta_low = 500, thrA_sta_high = 1220, thrB_sta_low = 500, thrB_sta_high = 1220, thrC_sta_low = 500, thrC_sta_high =1220;
uint16_t lpf_var =10;
uint16_t first_commutation =0;




uint16_t interval_check_al = 0,interval_check_ah = 0,dt_output=0;
uint16_t a_trigger =0,b_trigger =0,c_trigger =0;
uint16_t adc_count=0, adc_total_count=0;
uint16_t adc_a_val[10] = {0,}, adc_b_val[10] = {0,},adc_c_val[10] = {0,}, adc_a_val2[10] = {0,},adc_b_val2[10] = {0,},adc_c_val2[10] = {0,};
uint16_t adc_adc_a[10] = {0,}, adc_adc_b[10] = {0,}, adc_adc_c[10] = {0,}, adc_adc_a2[10] = {0,}, adc_adc_b2[10] = {0,}, adc_adc_c2[10] = {0,},count_using_tim6[10] = {0.1};


#define ENC_PPR               4096u      // 엔코더 펄스 수 (한 바퀴당)
#define ENC_CNT_PERIOD       65536u      // TIM4->ARR+1 (0…65535 → 65536 카운트)
#define ENC_CNT_HALF_PERIOD  (ENC_CNT_PERIOD/2u)

#define SPEED_LOOP_HZ        5000u       // 1/200μs = 5kHz 속도 제어 주기
#define SPEED_SCALE          (60.0 * 5000 / 4096)
// → delta_counts × SPEED_SCALE = RPM

float Kp_spd = 50;
float Ki_spd = 4;
float speed_error_sum = 0.0f;


float final_a_sin =0, final_b_sin=0, final_c_sin = 0;
int fuckingshit=0;
uint16_t adc_a_val_0=0, adc_b_val_0=0,adc_c_val_0=0;
float speed_ang =1300;


float table_max_a=0, table_average_max_a=0;
uint16_t convert_table_average_max_a =0;
float table_min_a=0, table_average_min_a=0;
int table_index = 0;
uint16_t renewal_a=0,renewal_b=0,renewal_c=0, checking_aaba=0;


#define CLAMP0(x) ((x) < 0 ? 0 : (x))
uint16_t past_adc_adc_a =0, prev_adc_adc_a =0;
uint16_t past_adc_adc_b =0, prev_adc_adc_b =0;
uint16_t past_adc_adc_c =0, prev_adc_adc_c =0;
uint16_t A_switch_count = 0;
uint16_t measure_speed=0;
uint32_t tim_speed_start = 0;
uint32_t tim_speed_finish = 0;
uint32_t delta_tick = 0;
uint16_t i90_a=0, i90_b=0, i90_c =0;

int speed_meas =0, stop_timer =0;
int tim8_ccr[3]= {0};

uint16_t motor_start =0;
uint16_t angle_fitting =0;
int p1_LUT[1024], p2_LUT[1024], p3_LUT[1024];
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
  int32_t timeout;
/* USER CODE END Boot_Mode_Sequence_0 */

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
  /* Wait until CPU2 boots and enters in stop mode or timeout*  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));9
  }
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  InitLUT(512, 256, 426);
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
/* When system initialization is finished, Cortex-M7 will release Cortex-M4 by means of
HSEM notification */
/*HW semaphore Clock enable*/
__HAL_RCC_HSEM_CLK_ENABLE();
/*Take HSEM */
HAL_HSEM_FastTake(HSEM_ID_0);
/*Release HSEM in order to notify the CPU2(CM4)*/
HAL_HSEM_Release(HSEM_ID_0,0);
/* wait until CPU2 wakes up from stop mode */
timeout = 0xFFFF;
while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET) && (timeout-- > 0));
if ( timeout < 0 )
{
Error_Handler();
}
/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */







  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC3_Init();
  MX_DAC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */


  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);

  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);


  HAL_TIM_Base_Start_IT(&htim2); // Timer 2 Start

  HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim8);
  HAL_TIM_Base_Start_IT(&htim3);
  //HAL_TIM_PWM_Start_DMA(&htim3, TIM_CHANNEL_1, &converted_L_b_filtered_average, 1);
  HAL_Delay(500);
  HAL_ADC_Start_DMA(&hadc3, &adc_val[0], 7);
  //HAL_ADC_Start_DMA(&hadc1, &adc_en_val[0], 3);

  HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, &current_value, 1, DAC_ALIGN_12B_R);
 // HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_2, &enc_c_count, 1, DAC_ALIGN_12B_R);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  // Start Motor
  HAL_Delay(1000);
  ////////////////////////////////////////////////////////
  TIM1->CNT = 0;
  TIM8->CNT =0;
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6, GPIO_PIN_SET);

  //essential paramater initialize!!!!!!!!!!!!!!!!!!!!!!!!
  TIM8->CCR1 = 30;
  TIM8->CCR2 = 0;
  TIM8->CCR3 = 0;
  HAL_Delay(2000);


  // Intialize the Encoder 2

   TIM4->CNT = 0;


   TIM1->CCR1 = 4;
   TIM8->CCR1 = 0;
   TIM8->CCR2 = 0;
   TIM8->CCR3 = 0;

   HAL_Delay(500);


   for(int i=0;i<10;i++){
      //for(int k=0;k<3;k++) adc_en_val[0]+=adc_en_val[0]/10;
     for(int j=1;j<7;j++) current_offset[j]+=adc_val[j]/10;
   }
   hfpi_start = 1;
   //sicid_start=1-encoder;

  /* USER CODE END 2 */

  /* Initialize leds */


  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
     //HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R,L_a);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


//   HAL_Delay(500);          // 1초 대기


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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 50;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC3_Init(void)
{

  /* USER CODE BEGIN ADC3_Init 0 */

  /* USER CODE END ADC3_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC3_Init 1 */

  /* USER CODE END ADC3_Init 1 */

  /** Common config
  */
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV2;
  hadc3.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.NbrOfConversion = 7;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T8_TRGO2;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_FALLING;
  hadc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc3.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc3.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc3.Init.OversamplingMode = DISABLE;
  hadc3.Init.Oversampling.Ratio = 2;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_8CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  sConfig.SamplingTime = ADC_SAMPLETIME_16CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC3_Init 2 */

  /* USER CODE END ADC3_Init 2 */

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
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T8_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 10-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 1;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_EXTERNAL1;
  sSlaveConfig.InputTrigger = TIM_TS_ITR1;
  if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC1REF;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_ENABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 4;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 200-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 2-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_ENABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 2-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 4096-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 2-1;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4096-1;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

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
  htim6.Init.Prescaler = 20000-1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535-1;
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
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 50-1;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_EXTERNAL1;
  sSlaveConfig.InputTrigger = TIM_TS_ITR1;
  if (HAL_TIM_SlaveConfigSynchro(&htim8, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_OC4REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_ENABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_LOW;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 10;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_SET);

  /*Configure GPIO pin : PF6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PC1 PC4 PC5 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA2 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PD14 */
  GPIO_InitStruct.Pin = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA11 PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG1_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PG11 PG13 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : PB7 PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//

void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef* hdac)
{
    if (hdac->Instance == DAC1)
    {	adc_total_count  = adc_count;
        adc_trigger_cnt = 0;  //  정확히 TIM8 Update 순간에 실행됨
        adc_count =0;
        GPIOB->ODR ^= GPIO_PIN_9; // PB7 반복 토글
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC3)
    {
        // 변환 완료된 값을 DAC로 바로 전송
    	//GPIOB->ODR ^= GPIO_PIN_8; // PB8 반복 토글
    	GPIOB->ODR ^= GPIO_PIN_8;

	       adc_adc_a[1]  = adc_val[1];
	       adc_adc_b[1]  = adc_val[2];
	       adc_adc_c[1]  = adc_val[3];
	       adc_adc_a2[1] = adc_val[4];
	       adc_adc_b2[1] = adc_val[5];
	       adc_adc_c2[1] = adc_val[6];




    }
}

/*
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == GPIO_PIN_14&& p1_LUT[enc_c]) {
        if (!first_triggered) {
            // 첫 번째 EXTI 발생 시: CNT 값을 enc_z_phase에 저장
            enc_z_phase = TIM4->CNT;
            first_triggered = 1;
        }
        else {
            // 첫 번째 트리거 이후에만 카운트
           trigger_count++;

            // 5번에 한 번씩만 TIM4->CNT를 enc_z_phase로 복원
            if (trigger_count >= 5) {
                TIM4->CNT = enc_z_phase;
                trigger_count = 0; // 카운터 초기화
            }
        }
    }
}
 */

// Timer 1,8 interrupt
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

	if(htim->Instance == htim8.Instance)
	{

    	GPIOB->ODR ^= GPIO_PIN_7;
	   tim8_start= TIM6->CNT;
	   tim8_start2= TIM6->CNT;


       if(encoder ==1)
       {

		    past_adc_adc_a = prev_adc_adc_a;      // 과거값 ← 이전값
		    prev_adc_adc_a = adc_adc_a[1];        // 이전값 ← 현재 측정값
		    past_adc_adc_b = prev_adc_adc_b;      // 과거값 ← 이전값
		    prev_adc_adc_b = adc_adc_b[1];        // 이전값 ← 현재 측정값
		    past_adc_adc_c = prev_adc_adc_c;      // 과거값 ← 이전값
		    prev_adc_adc_c = adc_adc_c[1];        // 이전값 ← 현재 측정값

    	   if(adc_adc_a[1]>max_i_a)
    	   adc_adc_a[1] =0;

    	   if(adc_adc_b[1]>max_i_b)
    	   adc_adc_b[1] =0;

    	   if(adc_adc_c[1]>max_i_c)
    	   adc_adc_c[1] =0;


       }

	   if(measure_speed)
	   {
		   tim_speed_finish = TIM6->CNT;

		   if (tim_speed_finish >= tim_speed_start)
		       delta_tick = tim_speed_finish - tim_speed_start;
		   else
		       delta_tick = (65536 - tim_speed_start) + tim_speed_finish;

		   tim_speed_start = tim_speed_finish;

		   if(delta_tick > 0)
		       speed_meas = 600000.0f / (float)delta_tick;
		   else
		       speed_meas = 0;

		   measure_speed = 0;
	   }

	   if(measure_minmax)
	  	         {
	  	         if(adc_adc_a[1]>max_i_a)  max_i_a=adc_adc_a[1];
	  	         if(adc_adc_a[1]<min_i_a&& adc_adc_a[1]>250) min_i_a=adc_adc_a[1];

	  	         if(adc_adc_b[1]>max_i_b)  max_i_b=adc_adc_b[1];
	  	         if(adc_adc_b[1]<min_i_b&& adc_adc_b[1]>250) min_i_b=adc_adc_b[1];

	  	         if(adc_adc_c[1]>max_i_c)  max_i_c=adc_adc_c[1];
	  	         if(adc_adc_c[1]<min_i_c&& adc_adc_c[1]>250) min_i_c=adc_adc_c[1];

	  	         i90_a = min_i_a + 0.9f * (max_i_a - min_i_a);
	  	         i90_b = min_i_b + 0.9f * (max_i_b - min_i_b);
	  	         i90_c = min_i_c + 0.9f * (max_i_c - min_i_c);
	  	         }
	  	         if(reset_minmax) { max_i_a = 0; min_i_a = 50000; max_i_b = 0; min_i_b = 50000; max_i_c = 0; min_i_c = 50000;}


	          		if(stop_timer<=30000)stop_timer++;
	          				if(stop_timer>29999)
	          					{
	          					hfpi_start       = (encoder == 0) ? 1 : 0;
	          					motor_start      = (encoder == 1) ? 1 : 0;
	          					sicid_start      = (encoder == 2) ? 1 : 0;


	          					}
	    	                TIM5->CCR1 = adc_adc_a2[1]/16;
	    	                TIM3->CCR1 = adc_adc_b2[1]/16;
	    	                TIM3->CCR2 = adc_adc_c2[1]/16;

	}


   if(htim->Instance == htim1.Instance)
   {
	   //GPIOB->ODR ^= GPIO_PIN_9; // PB8 반복 토글
      tim1_start3= TIM6->CNT;
      current_value = adc_val[1]/16;

	   if(p1_LUT[enc_c])
	   {
		     current_value = adc_val[1]/16;
	   }



      if (hfpi_start) {
      				if (adc_val[1] < current_offset[1] + count5) hfp_1 = duty1;
      				else hfp_1 = 0;
      				if (adc_val[2] < current_offset[2] + count5) hfp_2 = duty1;
      				else hfp_2 = 0;
      				if (adc_val[3] < current_offset[3] + count5) hfp_3 = duty1;
      				else hfp_3 = 0;

      				enc_c = TIM4->CNT % 512;


                    TIM8->CCR1 =duty1;
				    TIM8->CCR2 =duty2;
				    TIM8->CCR3 =duty3;

      				tim8_ccr[0] = TIM8->CCR1;
      				tim8_ccr[1] = TIM8->CCR2;
      				tim8_ccr[2] = TIM8->CCR3;


      				//enc_c_count = (uint16_t)enc_c * 1500 / 1024;

      }

      if(motor_start){
			if (adc_val[1] < current_offset[1] + count5) hfp_1 = duty1;
			else hfp_1 = 0;
			if (adc_val[2] < current_offset[2] + count5) hfp_2 = duty1;
			else hfp_2 = 0;
			if (adc_val[3] < current_offset[3] + count5) hfp_3 = duty1;
			else hfp_3 = 0;

    	  	  enc_c = ((TIM4->CNT)+angle_fitting) % 512  ;

               TIM8->CCR1 =p1_LUT[enc_c]*duty+hfp_1;
               TIM8->CCR2 =p2_LUT[enc_c]*duty+hfp_2;
               TIM8->CCR3 =p3_LUT[enc_c]*duty+hfp_3;
               tim8_ccr[0]=TIM8->CCR1;
               tim8_ccr[1]=TIM8->CCR2;
               tim8_ccr[2]=TIM8->CCR3;


               //enc_c_count = (uint16_t)enc_c*1500/1024;

            }

      if(sicid_start){ //?   ? sicid.

                     if(adc_adc_a[1]<current_offset[1]+count5) hfp_1 =duty1;
                     else hfp_1 =0;
                     if(adc_adc_b[1]<current_offset[2]+count5) hfp_2 =duty1;
                     else hfp_2 =0;
                     if(adc_adc_c[1]<current_offset[3]+count5) hfp_3 =duty1;
                     else hfp_3 =0;


                     if (A_switch)
                     {
                         if (adc_adc_b[1] >= i90_b && adc_adc_c[1] >= prev_adc_adc_c)
                         {
                             A_switch = 0;
                             B_switch = 1;
                             C_switch = 0;
                         }
                     }

                     // ----- B → C -----
                     else if (B_switch)
                     {
                         if (adc_adc_c[1] >=i90_c && adc_adc_a[1] >= prev_adc_adc_a)
                         {
                             A_switch = 0;
                             B_switch = 0;
                             C_switch = 1;
                         }
                     }

                     // ----- C → A -----
                     else if (C_switch)
                     {
                         if (adc_adc_a[1] >= i90_a && adc_adc_b[1] >= prev_adc_adc_b)
                         {
                             A_switch = 1;
                             B_switch = 0;
                             C_switch = 0;
                         }
                     }
                       if (prev_A_switch == 0 && A_switch == 1)
                       {
                    	   A_switch_count++;
                       }
                       prev_A_switch = A_switch;

if(A_switch_count >=8) {measure_speed = 1; A_switch_count = 0;}

                     if(first_commutation)
                     {
                         A_switch = 0;
                         B_switch = 1;
                         C_switch = 0;
                         first_commutation =0;
                     }
                         duty_a = A_switch * duty + hfp_1;
                         if (duty_a > 45) duty_a = 45;

                         duty_b = B_switch * duty + hfp_2;
                         if (duty_b > 45) duty_b = 45;

                         duty_c = C_switch * duty + hfp_3;
                         if (duty_c > 45) duty_c = 45;


                     TIM8->CCR1 =duty_a;
 				     TIM8->CCR2 =duty_b;
 				     TIM8->CCR3 =duty_c;
        				tim8_ccr[0] = TIM8->CCR1;
        				tim8_ccr[1] = TIM8->CCR2;
        				tim8_ccr[2] = TIM8->CCR3;

                  }
/*
      current = adc_val[4]+adc_val[5]+adc_val[6]- current_offset[4]- current_offset[5]-current_offset[6];
      	         if(current<=0) current=0;
      	         current_error = current_ref - current;
      	         current_error_sum += current_error/10;
      	         if(current_error_sum>20000) current_error_sum=20000;
      	         if(current_error_sum<-20000) current_error_sum=-20000;
      	         Kp = Kp_par1 * current_error;
      	         Ki = Ki_par1 * current_error_sum;
      	         duty_pre = (15 + Kp + Ki);

      	         if (duty_pre >= 40) duty = 40;
      	         else if (duty_pre<=23) duty = 23;
      	         else duty = duty_pre;
*/
      tim1_finish3=TIM6->CNT;
      tim1_count3=tim1_finish3-tim1_start3;
      //GPIOB->ODR ^= GPIO_PIN_9; // PB8 반복 토글
            }
   }


void InitLUT(unsigned int pulse_per_elec_cycle, unsigned int angle_on, unsigned int angle_off)
{
unsigned int phase_shift = pulse_per_elec_cycle / 3;

   for(unsigned int i = 0; i < pulse_per_elec_cycle; i++){
      p1_LUT[i] = (i % pulse_per_elec_cycle) >= angle_on && (i % pulse_per_elec_cycle) <= angle_off;
      p2_LUT[i] = ((i + pulse_per_elec_cycle - phase_shift) % pulse_per_elec_cycle) >= angle_on &&
                  ((i + pulse_per_elec_cycle - phase_shift) % pulse_per_elec_cycle) <= angle_off;
      p3_LUT[i] = ((i + phase_shift) % pulse_per_elec_cycle) >= angle_on &&
                  ((i + phase_shift) % pulse_per_elec_cycle) <= angle_off;
   }
}

/*double FastArcTan(double x){
   return 0.7853981633974483 * x - x * (fabs(x) - 1.0) * (0.2447 + 0.0663 * fabs(x));
} */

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
