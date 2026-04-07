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
void InitLUT(void);
void SensorlessLUT(void);
float LowPassFilter(float x,float x_prev);
void generate_L_sin();
float calculate_average(float *values, int count);
void measure_intervals(void);
int enc_count=0,  enc_z_phase=0, ten_us=0, hundred_us=0, ms=0, hundred_ms=0,us=0,ttsd_flag=0;
int ten_us_flag=0, hundred_us_flag=0, ms_flag=0,hundred_ms_flag=0, motor_start=0;
int duty=30, duty1=20,duty2=20,duty3=20, duty_a=0, duty_b=0, duty_c=0, duty_pre=0;
int hall_status1=0, hall_status2=0, hall_status3=0;
char MSG[50];

double rpm_ref=0, rpm_error=0, rpm_error_sum=0;
const double kp=1.0, ki=0.1;
double motor_rpm=0;
const double Ts=0.001;
int angle,old_angle;
int rpm=0;
double mod_angle_1=0,mod_angle_2=0,mod_angle_3=0;
uint16_t A,B,C;
double A1=0,A2=0,A3=0;
int current_count=0,last_count=0, initial_count =0, enc2_count_rpm=0;

float Kp= 0.1, Ki=0.1, Kp_par1=0.005, Ki_par1= 0.000;
int error_rpm = 0;
int error_rpm_sum = 0;
int setting_rpm = 5000;

unsigned int enc2_count=0, rotor_angle_a=0 ,rotor_angle_b=0 ,rotor_angle_c=0;
int p1_LUT[1024], p2_LUT[1024], p3_LUT[1024];
int p1_ssLUT[3000]={0,}, p2_ssLUT[3000]={0,}, p3_ssLUT[3000]={0,};
int enc_c = 0;
int angle_on = 512;  //orignal angle on 512, angle off 853
int angle_off = 883;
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

uint16_t timer_1_toggle;

int chai_a, chai_b,chai_c;
int example1=0,example2=0,example3=0,example4=0,example5=0,example6=0;
int chai_plus_a=0,chai_minus_a=0,chai_plus_b=0,chai_minus_b=0,chai_plus_c=0,chai_minus_c=0;
int example1_plus_a=0,example1_minus_a=0,example2_plus_a=0,example2_minus_a=0,example3_plus_b=0,example3_minus_b=0;
int example4_plus_b=0,example4_minus_b=0,example5_plus_c=0,example5_minus_c=0,example6_plus_c=0,example6_minus_c=0;
int stop_timer=0, sensorless_start=0;
uint16_t lut_angle=0,lpf_lut_angle;
float plus_di_dt_a=0,minus_di_dt_a=0,plus_di_dt_b=0,minus_di_dt_b=0,plus_di_dt_c=0,minus_di_dt_c=0;

float max_angle_a=0, min_angle_a=0;
float real_L_a=0;
uint16_t enc_c_count=0;


int sicid_start=0;
int A_switch=0 ,B_switch=0 ,C_switch=0;
float past_L_a=0,past_L_b=0,past_L_c=0;

int lut_angle_prev =0,dif_angle=0;
unsigned int gain_L_start =0, gain_L_wait =0,gain_L_stop=0, one_time =0, seq=0;

float max_L_a =0, min_L_a =5000,max_L_b =0, min_L_b =5000,max_L_c =0, min_L_c =5000;

float L_sin[4000];
uint16_t converted_L_sin;
float start_time=0, elapsed_time=0, final_time=0;
int trigger_count=0, measurement_complete=0;
int previous_elapsed_time =0, new_elapsed_time=0;

int L_a_sin_pre =0, L_b_sin_pre =0, L_c_sin_pre=0;
float tim8_nums=0;
int seq_a=0,seq_b=0,seq_c=0;
float inc=0,new_inc=0;
float L_a_sin=0,L_b_sin=0,L_c_sin=0;

float past2_L_a=0,past2_L_b=0,past2_L_c=0, avg_L_a=0,avg_L_b=0,avg_L_c=0;

int encoder =0;
uint16_t a_ready =0,b_ready =0,c_ready =0;
int check =0;
int sin_seq_a=0,sin_seq_b=0,sin_seq_c=0;

float used_L_a=0,used_L_b=0,used_L_c=0;

int prev_p1_ssLUT=0,prev_p2_ssLUT=0,prev_p3_ssLUT=0;
int p1=0,p2=0,p3=0;
int reconstruction=0;

float L_a_filtered=1;
float L_a_filtered_values[20] = {0};
int filtered_index_a=0;
float L_a_filtered_average=0,L_a_filtered_average_cac=0;

int temp_chai_a1=0,current_num_a1=0;
int temp_chai_a2=0,current_num_a2=0;
float prev_L_a=0;

float L_b_filtered=1;
float L_b_filtered_values[20] = {0};
int filtered_index_b=0;
float L_b_filtered_average=0,L_b_filtered_average_cac=0;

int temp_chai_b1=0,current_num_b1=0;
int temp_chai_b2=0,current_num_b2=0;
float prev_L_b=0;

float L_c_filtered=1;
float L_c_filtered_values[20] = {0};
int filtered_index_c=0;
float L_c_filtered_average=0,L_c_filtered_average_cac=0;

int temp_chai_c1=0,current_num_c1=0;
int temp_chai_c2=0,current_num_c2=0;
float prev_L_c=0;

int index_num=4;

int chai_a_prev=0;
int tim4_cnt=0;
int tim8_ccr[3]={0,};
float prev2_L_a=0,prev2_L_b=0,prev2_L_c=0;


int temp_a=20000000,temp_b=20000000,temp_c=20000000;
int temp_1[3]={28750000,28750000,28750000}, temp_2[3] = {2875000,2875000,2875000};


int counttt=750,countt=8500, countttt=50, count5=15000;
int sicid_val=2, sicid_val2=5;

int a_switchp=200,b_switchp=0,c_switchp=0;
uint16_t first_triggered = 0;  // 첫 번째 트리거 여부
uint16_t min_recon=600;

uint16_t converted_L_a=0, converted_L_a_filtered_average=0;
uint16_t converted_L_b=0, converted_L_b_filtered_average=0;
uint16_t converted_L_c=0, converted_L_c_filtered_average=0;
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

uint16_t thrA_low =  430, epsA_low = 30;
uint16_t thrA_high  = 1200, epsA_high  = 60;
uint16_t thrB_low =  430, epsB_low = 60;
uint16_t thrB_high  = 1200, epsB_high  = 60;
uint16_t thrC_low =  430, epsC_low = 30;
uint16_t thrC_high  = 1200, epsC_high  = 60;

uint16_t thrA_sta_low = 500, thrA_sta_high = 1220, thrB_sta_low = 500, thrB_sta_high = 1220, thrC_sta_low = 500, thrC_sta_high =1220;
uint16_t lpf_var =10;
uint16_t first_commutation =0;
#define IN_BAND(v, thr, eps)  (  ((v) >= (thr)-(eps)) && ((v) <= (thr)+(eps)))
#define OUT_LOW(v)  ((v) >  1300)
/* 고(1400) 밴드 진입 / 이탈 판정  (재무장은 값이 충분히 내려왔을 때) */
#define OUT_HIGH(v) ((v) >  1600)

typedef enum {
    EVT_A_L,  EVT_A_H,
    EVT_B_L,  EVT_B_H,
    EVT_C_L,  EVT_C_H,
    EVT_NONE
} EventID;

/* ---------- 3.  상태 ‑ 플래그(armed) ----------
 *     1 = 아직 해당 임계값을 통과하지 않음(대기)
 *     0 = 이미 통과하여 이번 주기 잠금(Latch) */
static uint8_t arm_A_L = 1, arm_A_H = 1;
static uint8_t arm_B_L = 1, arm_B_H = 1;
static uint8_t arm_C_L = 1, arm_C_H = 1;

/* ---------- 4.  직전 이벤트 기록 & 결과 ---------- */
static uint16_t last_time = 0;        /* TIM6 CNT 값                 */
static EventID  last_evt  = EVT_NONE; /* 직전 이벤트 종류            */

volatile uint16_t dt_tick = 0;        /* 방금 계산된 Δt (tick)       */
volatile EventID  evt_from = EVT_NONE, evt_to = EVT_NONE;

#define CALC_DT(now)   (((now) >= last_time) ? ((now) - last_time) : (0xFFFFu - last_time + (now) + 1))

/* ---------- 7. 허용된 순서인지 확인 ---------- */
static inline uint8_t is_expected(EventID prev, EventID now) {
    switch (prev) {
      case EVT_B_L: return now == EVT_C_H;
      case EVT_C_H: return now == EVT_C_L;
      case EVT_C_L: return now == EVT_A_H;
      case EVT_A_H: return now == EVT_A_L;
      case EVT_A_L: return now == EVT_B_H;
      case EVT_B_H: return now == EVT_B_L;
      default:      return 0;
    }
}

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

uint16_t prev_enc_cnt = 0;

uint16_t curr_cnt=0, delta=0;
float speed_ref =400, speed_meas =0, speed_error=0, speed_eeror_sum =0;
uint16_t speed_isr_counter=0,converted_speed_meas=0,recon_change=0;
uint16_t angle_fitting =880, margin_fitting=1500, amp_fitting= 0;
uint16_t max_lut_angle=0,min_lut_angle=5000, angle_error=0, error_fitting_1=1,error_fitting_2=0;
float final_a_sin =0, final_b_sin=0, final_c_sin = 0;
int fuckingshit=0;
uint16_t adc_a_val_0=0, adc_b_val_0=0,adc_c_val_0=0;
float speed_ang =1300;


float table_max_a=0, table_average_max_a=0;
uint16_t convert_table_average_max_a =0;
float table_min_a=0, table_average_min_a=0;
int table_index = 0;
uint16_t renewal_a=0,renewal_b=0,renewal_c=0, checking_aaba=0;

// 각 스위치의 순차적 상태를 기억하기 위한 '상태 변수'들
// (p2와 p3가 1이었는지 기억하는 변수 for switch_1)
uint16_t p2_seen_for_sw1 = 0;
uint16_t p3_seen_for_sw1 = 0;

// (p3와 p1이 1이었는지 기억하는 변수 for switch_2)
uint16_t p3_seen_for_sw2 = 0;
uint16_t p1_seen_for_sw2 = 0;

// (p1와 p2가 1이었는지 기억하는 변수 for switch_3)
uint16_t p1_seen_for_sw3 = 0;
uint16_t p2_seen_for_sw3 = 0;

float baseline_average = 0.0f; // 최초의 평균값을 저장할 기준값 변수
int is_baseline_set = 0;       // 기준값이 설정되었는지 확인하는 플래그
float normalized_lpf_output = 1.0f, current_normalized_value=0; // 최종 LPF 출력값 (초기값은 1.0)
float correct_L_a_sin =0, correct_L_b_sin=0, correct_L_c_sin=0;
uint16_t ttsd_L_a =0,ttsd_L_b=0,ttsd_L_c =0,count_armed=0,peak=0,armed_armed=1;

float L_a_filtered_average_ttsd=0,L_b_filtered_average_ttsd=0,L_c_filtered_average_ttsd=0,slope_L_a=0;;
float tlqkf =1, anjtlqkf =150, anjTLqkf1=0, anjTLqkf2=0, anjTLqkf3=0;
uint16_t A_switch_count = 0, prev_A_switch=0;
uint16_t measure_speed=0;
uint32_t tim_speed_start = 0;
uint32_t tim_speed_finish = 0;
uint32_t delta_tick = 0;
float gamma_lpf =0.8;
uint16_t feature_high= 2200, shitthefucking=3;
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
  InitLUT();
  SensorlessLUT();
  generate_L_sin();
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
  HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
  //HAL_ADC_Start_DMA(&hadc1, &adc_en_val[0], 3);

  //HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, &converted_L_a_filtered_average, 1, DAC_ALIGN_12B_R);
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
   motor_start = 1;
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
  hadc3.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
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
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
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
  htim1.Init.Period = 5-1;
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
  htim2.Init.Period = 4-1;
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
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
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



void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC3)
    {
        // 변환 완료된 값을 DAC로 바로 전송

    	if(adc_count >= 10) adc_count =0;
    	//GPIOB->ODR ^= GPIO_PIN_8;
    	adc_a_val[adc_count] = adc_val[1];
    	adc_b_val[adc_count] = adc_val[2];
    	adc_c_val[adc_count] = adc_val[3];

    	adc_a_val2[adc_count] = adc_val[4];
    	adc_b_val2[adc_count] = adc_val[5];
    	adc_c_val2[adc_count] = adc_val[6];
    	//count_using_tim6[adc_count] = TIM6->CNT;
    	adc_count++;
        current_value = adc_val[1]/20;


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
/*void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == GPIO_PIN_14&& p1_LUT[enc_c]) {
     TIM4->CNT = 3708;
     enc_z_phase = TIM4->CNT;
  } else {
     __NOP();
  }
} */
// Timer 1,8 interrupt
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

	if(htim->Instance == htim8.Instance)
	{
        if (count_armed)
        {/*
            for (int i = 1; i < 9; i++) {
                if (adc_a_val[i] > adc_a_val[i-1] && adc_a_val[i] > adc_a_val[i+1]) {
                    peak = i;
                    break;
                }
            }*/
        	if(peak ==0) adc_count = 0;
        	else if(peak ==9) adc_count = 9;
        	else if(peak ==8) adc_count = 8;
            else if(peak ==7) adc_count = 7;
            else if(peak ==6) adc_count = 6;
            else if(peak ==5) adc_count = 5;
            else if(peak ==4) adc_count = 4;
            else if(peak ==3) adc_count = 3;
            else if(peak ==2) adc_count = 2;
            else if(peak ==1) adc_count = 1;
            count_armed = 0;// 최초 1회만
        }


    	//GPIOB->ODR ^= GPIO_PIN_7;
	   tim8_start= TIM6->CNT;
	   tim8_start2= TIM6->CNT;


   	  for(int i=0; i<10;i++)
   	  {
   		  adc_adc_a[i]=adc_a_val[i];
   		  adc_adc_b[i]=adc_b_val[i];
   		  adc_adc_c[i]=adc_c_val[i];
   		  adc_adc_a2[i]=adc_a_val2[i];
   		  adc_adc_b2[i]=adc_b_val2[i];
   		  adc_adc_c2[i]=adc_c_val2[i];
   	  }


   	 fuckingshit =count_using_tim6[8] - count_using_tim6[6];
     if(adc_adc_a[0]-current_offset[1]<4000)
       {			temp_a  = temp_1[0];
       		  rising_didt_a = (adc_adc_a[3] - adc_adc_a[1]);  //80
       		  falling_didt_a = adc_adc_a[6] - adc_adc_a[4];  //40
       		 if(ttsd_L_a==3000) {hfi_a = 3000;GPIOB->ODR ^= GPIO_PIN_8;}
       		 else hfi_a = 0;

       }
       else
       {
   		 ttsd_L_a = 0;
   		//GPIOB->ODR ^= GPIO_PIN_9; // PB7 반복 토글
       	 //ttsd_L_a = 1;
      	 if(!recon_change)
       {
      	 temp_a  = temp_2[0];
       	  //rising_didt_a = (adc_adc_a[4] - adc_a_val_0)/2;
      	 rising_didt_a = (adc_adc_a2[3] - adc_adc_a2[1]);  //80
       	  falling_didt_a = (adc_adc_a2[9] - adc_adc_a2[8])*2;
       }

       }


       if(adc_adc_b[0]-current_offset[2]<4000)
       {		temp_b  = temp_1[1];
  		  rising_didt_b = (adc_adc_b[3] - adc_adc_b[1]);
  		  falling_didt_b = adc_adc_b[6] - adc_adc_b[4];
  		  ttsd_L_b = 0;
       }
       else
       {
      	 //ttsd_L_b= 1;
      	 if(!recon_change)
      {
      	 temp_b  = temp_2[1];
       	  rising_didt_b = (adc_adc_b2[3] - adc_adc_b2[1]);
       	  falling_didt_b = (adc_adc_b2[9] - adc_adc_b2[8])*2;
      }
       }
       if(adc_adc_c[0]-current_offset[3]<4000)
       {		temp_c  = temp_1[2];
  		  rising_didt_c = (adc_adc_c[3] - adc_adc_c[1]);
  		  falling_didt_c = adc_adc_c[6] - adc_adc_c[4];
  		  ttsd_L_c = 0;
       }
       else
       {
      	 //ttsd_L_c = 1;
      	 if(!recon_change)
       {
      	 temp_c  = temp_2[2];
       	  rising_didt_c = (adc_adc_c2[3] - adc_adc_c2[1]);
       	  falling_didt_c = (adc_adc_c2[9] - adc_adc_c2[8])*2;
       }
       }




       //GPIOB->ODR ^= GPIO_PIN_7;
	   //adc_count = 0;
	   //adc_trigger_cnt = 0;
       /*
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
	   */

	   speed_isr_counter++;
	   if( speed_isr_counter==40)
	   {
	   	   	   curr_cnt = TIM4->CNT;
	           delta = curr_cnt - prev_enc_cnt;
	           prev_enc_cnt = curr_cnt;

	           // 2) 래핑 보정
	           if      (delta >  ENC_CNT_HALF_PERIOD) delta -= ENC_CNT_PERIOD;
	           else if (delta < -ENC_CNT_HALF_PERIOD) delta += ENC_CNT_PERIOD;

	           // 3) RPM 계산
	           speed_meas = delta * (60.0 * 125 / 4096);
	           if(speed_meas <=0||speed_meas >=10000) speed_meas = 1;
	           // 4) 속도 PID
	           speed_error = speed_ref - speed_meas;  // speed_ref = 500 으로 세팅 시 500rpm 목표
	           speed_error_sum += speed_error;
	           // 와인드업 방지
	           if (speed_error_sum >  10000.0f) speed_error_sum =  10000.0f;
	           if (speed_error_sum < -10000.0f) speed_error_sum = -10000.0f;

	           current_ref = 14000 + Kp_spd * speed_error
	                       + Ki_spd * speed_error_sum;
	           if (current_ref >  50000) current_ref =50000;
	           if (current_ref < 14000) current_ref = 14000;
	           converted_speed_meas = (uint16_t)speed_meas;
	           speed_isr_counter=0;
	   }



		  if ( rising_didt_a<0||falling_didt_a>0) {L_a = L_a_filtered_average; }
		 	   	   	   else
		 	   	   		   {
	   	   		   L_a = temp_a/(rising_didt_a-falling_didt_a);

	   				if(L_a>=5000) L_a=5000;

	   				L_a_filtered = 0.8*L_a + 0.2 * L_a_filtered;
	   				//if(ttsd_L_a) L_a_filtered = 1300;
	   				L_a_filtered_average = L_a_filtered;


	   				L_a_filtered_values[filtered_index_a] = L_a_filtered;
	   	            if(filtered_index_a>=index_num)
	   	               {
	   					past_L_a=prev_L_a;
	   					prev_L_a = L_a_filtered_average_ttsd;
	   					L_a_filtered_average_ttsd = calculate_average(L_a_filtered_values, index_num);
	   					filtered_index_a =1;
	   					slope_L_a = (L_a_filtered_average_ttsd - prev_L_a)*10+1500;
	   	               }
	   	            else filtered_index_a++;
		 	   	   		   }

		  if (rising_didt_b<0||falling_didt_b>0) {L_b = L_b_filtered_average;  }
				 	   	   	   else
				 	   	   		   {
	   				L_b = temp_b/(rising_didt_b-falling_didt_b);

					if(L_b>=5000) L_b=5000;

					L_b_filtered = 0.8*L_b + 0.2 * L_b_filtered;
	   				if(ttsd_L_b) L_b_filtered = 1300;
	   				L_b_filtered_average = L_b_filtered;


	   				L_b_filtered_values[filtered_index_b] = L_b_filtered;
	   	            if(filtered_index_b>=index_num)
	   	               {
	   					past_L_b=prev_L_b;
	   					prev_L_b = L_b_filtered_average_ttsd;
	   	            	L_b_filtered_average_ttsd = calculate_average(L_b_filtered_values, index_num);
	   					filtered_index_b =1;
	   	               }
	   	            else filtered_index_b++;
		 	   	   		   }

		  if (rising_didt_c<0||falling_didt_c>0) {L_c = L_c_filtered_average; }
				 	   	   	   else
				 	   	   		   {
					L_c = temp_c/(rising_didt_c-falling_didt_c);
					if(L_c>=5000) L_c=5000;

					L_c_filtered = 0.8*L_c + 0.2 * L_c_filtered;
	   				if(ttsd_L_c) L_c_filtered = 1300;
	   				L_c_filtered_average = L_c_filtered;


	   				L_c_filtered_values[filtered_index_c] = L_c_filtered;
	   	            if(filtered_index_c>=index_num)
	   	               {
	   					past_L_c=prev_L_c;
	   					prev_L_c = L_c_filtered_average_ttsd;
	   	            	L_c_filtered_average_ttsd = calculate_average(L_c_filtered_values, index_num);
	   					filtered_index_c =1;
	   	               }
	   	            else filtered_index_c++;
		 	   	   		   }


	         interval_check_al = 0;
	         thrA_high = thrA_sta_high *normalized_lpf_output;
	         thrA_low = thrA_sta_low *normalized_lpf_output;
	         thrB_high = thrB_sta_high *normalized_lpf_output;
	         thrB_low = thrB_sta_low *normalized_lpf_output;
	         thrC_high = thrC_sta_high *normalized_lpf_output;
	         thrC_low = thrC_sta_low *normalized_lpf_output;
/*if(thrA_low <=450) thrA_low = 450;
if(thrB_low <=450) thrB_low = 450;
if(thrC_low <=450) thrC_low = 450; */
	         measure_intervals();
	         if(tlqkf==0)
	         L_dt_tick = (float)dt_tick/200.0f;
	         else L_dt_tick =anjtlqkf;
	         L_sin_tick= speed_ang/L_dt_tick;
	         if(recon_change ==5)
	         {
	         if(A_recon_1)
			 {A_start =0; A_finish =3600; A_val=0; A_tick=0; A_recon_1 =0; }
/*
	         if(A_recon_2)
	         {A_start =1200; A_finish =3600; A_val=0; A_tick=0; A_recon_2 =0;}

	         if(A_recon_3)
	         {A_start =2400; A_finish =3600; A_val=0; A_tick=0; A_recon_3 =0;}
*/
	         if(A_finish > A_val)
	         {	energized_a =0;
	        	 A_tick ++;
	        	A_val = A_tick*(int)L_sin_tick+A_start;
	        	if(A_val>3600) {A_val = 3600;}
	        	correct_L_a_sin = L_sin[A_val]*normalized_lpf_output+anjTLqkf1;
	        	if(A_switch){L_a_filtered_average=correct_L_a_sin; final_a_sin = correct_L_a_sin; en_a=1;}

	         }

	         if (B_recon_1)
	         { B_start =   0; B_finish = 3600; B_val = 0; B_tick = 0; B_recon_1 = 0; }
/*
	         if (B_recon_2)
	         { B_start = 1200; B_finish = 3600; B_val = 0; B_tick = 0; B_recon_2 = 0; }

	         if (B_recon_3)
	         { B_start = 2400; B_finish = 3600; B_val = 0; B_tick = 0; B_recon_3 = 0; }
*/
	         if (B_finish > B_val)
	         {
	             energized_b = 0;
	             B_tick++;
	             B_val = B_tick * (int)L_sin_tick + B_start;
	             if(B_val>3600) {B_val = 3600;}
	             correct_L_b_sin = L_sin[B_val]*normalized_lpf_output+anjTLqkf2;
	             if(B_switch){L_b_filtered_average=correct_L_b_sin; final_b_sin = correct_L_b_sin; en_b=1;}
	             //converted_L_sin = L_sin[B_val];
	         }
	         if (C_recon_1)
	         { C_start =   0; C_finish = 3600; C_val = 0; C_tick = 0; C_recon_1 = 0; }
/*
	         if (C_recon_2)
	         { C_start = 1200; C_finish = 3600; C_val = 0; C_tick = 0; C_recon_2 = 0; }

	         if (C_recon_3)
	         { C_start = 2400; C_finish = 3600; C_val = 0; C_tick = 0; C_recon_3 = 0; }
*/
	         if (C_finish > C_val)
	         {
	             energized_c = 0;
	             C_tick++;
	             C_val = C_tick * (int)L_sin_tick + C_start;
	             if(C_val>3600) {C_val = 3600;}
	             correct_L_c_sin = L_sin[C_val]*normalized_lpf_output+anjTLqkf3;
	             if(C_switch){L_c_filtered_average= correct_L_c_sin; final_c_sin =  correct_L_c_sin; en_c=1;}
	             //converted_L_sin = L_sin[C_val];
	         }

	         }

			   if(en_a==1)
			   {
				 if(correct_L_a_sin-a_switchp>L_a_filtered) {L_a_filtered_average=correct_L_a_sin; lpf_var=3000;}
					 else {en_a=0; lpf_var=1000;}
			   }
			   if(en_b==1)
			   {
				 if(correct_L_b_sin-a_switchp>=L_b_filtered) L_b_filtered_average=correct_L_b_sin;
					 else en_b=0;
			   }
			   if(en_c==1)
			   {
				 if(correct_L_c_sin-a_switchp>=L_c_filtered) L_c_filtered_average= correct_L_c_sin;
					 else en_c=0;
			   }


	      if(L_a_filtered_average>L_c_filtered_average&&L_a_filtered_average>L_b_filtered_average) //a ??????????????????  ? ??  ?
	         {
	            Lma=L_a_filtered_average-((L_b_filtered_average+L_c_filtered_average)/2);
	            Lna=0.866*(L_b_filtered_average-L_c_filtered_average);
	            theta_a=FastArcTan(Lna/Lma)+6.28;
	             angle_a=45*(theta_a/3.14)*15;

	         }

	         if(L_b_filtered_average>L_c_filtered_average&&L_b_filtered_average>L_a_filtered_average) //b ??????????????????  ? ??  ?
	                     {
	            Lmb=L_b_filtered_average-((L_a_filtered_average+L_c_filtered_average)/2);
	            Lnb=0.866*(L_c_filtered_average-L_a_filtered_average);
	            theta_b=FastArcTan(Lnb/Lmb)+2.09;
	            angle_a=45*(theta_b/3.14)*15;
	                     }

	         if(L_c_filtered_average>L_a_filtered_average&&L_c_filtered_average>L_b_filtered_average) //c ??????????????????  ? ??  ?
	                     {
	            Lmc=L_c_filtered_average-((L_b_filtered_average+L_a_filtered_average)/2);
	            Lnc=0.866*(L_a_filtered_average-L_b_filtered_average);
	            theta_c=FastArcTan(Lnc/Lmc)+4.18;
	            angle_a=45*(theta_c/3.14)*15;
	                     }


	         if(measure_minmax)
	         {
	         if(L_a_filtered>max_L_a)  max_L_a=L_a_filtered;
	         if(L_a_filtered<min_L_a&& L_a_filtered>250) min_L_a=L_a_filtered;
	         if(L_b_filtered>max_L_b)  max_L_b=L_b_filtered;
	         if(L_b_filtered<min_L_b&& L_b_filtered>250) min_L_b=L_b_filtered;
	         if(L_c_filtered>max_L_c)  max_L_c=L_c_filtered;
	         if(L_c_filtered<min_L_c&& L_c_filtered>250) min_L_c=L_c_filtered;

	         if(table_index <shitthefucking)
	         {
	         if (renewal_a==1)
	         {
	                table_max_a+= max_L_a;
	                //table_min_a+= min_L_a;

	                // 2. 다음 저장을 위해 인덱스를 1 증가
	                table_index++;

	                // 3. 다음 측정을 위해 max, min 변수를 초기 상태로 리셋
	                max_L_a = 0;         // 다시 가장 작은 값으로 초기화
	                min_L_a = 99999;     // 다시 가장 큰 값으로 초기화

	                // 4. 사용된 트리거 플래그들을 0으로 초기화
	                renewal_a = 0;
	                checking_aaba+=200;
	         }
	         if (renewal_b==1)
	         {
	                table_max_a+= max_L_b;
	                //table_min_a+= min_L_a;

	                // 2. 다음 저장을 위해 인덱스를 1 증가
	                table_index++;

	                // 3. 다음 측정을 위해 max, min 변수를 초기 상태로 리셋
	                max_L_b = 0;         // 다시 가장 작은 값으로 초기화
	                min_L_b = 99999;     // 다시 가장 큰 값으로 초기화

	                // 4. 사용된 트리거 플래그들을 0으로 초기화
	                renewal_b = 0;
	                checking_aaba+=200;
	         }
	         if (renewal_c==1)
	         {
	                table_max_a+= max_L_c;
	                //table_min_a+= min_L_a;

	                // 2. 다음 저장을 위해 인덱스를 1 증가
	                table_index++;

	                // 3. 다음 측정을 위해 max, min 변수를 초기 상태로 리셋
	                max_L_c = 0;         // 다시 가장 작은 값으로 초기화
	                min_L_c = 99999;     // 다시 가장 큰 값으로 초기화

	                // 4. 사용된 트리거 플래그들을 0으로 초기화
	                renewal_c = 0;
	                checking_aaba+=200;
	         }
	         }
	         if(table_index >=shitthefucking)   {
	        	 table_average_max_a = table_max_a/table_index;
	        	 convert_table_average_max_a = (uint16_t)table_average_max_a;
	        	 //table_average_min_a = table_min_a/20;

	        	 current_normalized_value = table_average_max_a / 2000; //(평균값을 기준값에 대한 비율로 normalize 진행)
                 normalized_lpf_output = (gamma_lpf * current_normalized_value) + ((1.0f - gamma_lpf) * normalized_lpf_output); // 공식: 새로운 출력 = α * 현재값 + (1-α) * 이전 출력

	        	 table_max_a =0; table_min_a =0;
	        	 table_index = 0;
	        	 checking_aaba =0;
	         	 }
	//////////////////////////////////////////////////////////////////////////////////////////////

	         }


	         lut_angle = (uint16_t)angle_a;
	         angle_error = (enc_c_count - lut_angle)/error_fitting_1- error_fitting_2;




	               tim8_finish2=TIM6->CNT;
	               tim8_count2=tim8_finish2-tim8_start2;
				   if(ttsd_flag)
				   {
				   if(adc_adc_a[0]-current_offset[1]>4000) {L_a_filtered_average=1000; converted_L_a=1000;}
				   if(adc_adc_b[0]-current_offset[2]>4000) L_b_filtered_average=1000;
				   if(adc_adc_c[0]-current_offset[3]>4000) L_c_filtered_average=1000;
				   }
	                converted_L_a = (uint16_t)L_sin[A_val];
	                converted_L_a_filtered_average = (uint16_t)L_a_filtered_average*80/100;
	                converted_L_b = (uint16_t)L_b;
	                converted_L_b_filtered_average = (uint16_t)L_b_filtered_average*80/100;
	                converted_L_c = (uint16_t)L_c;
	                converted_L_c_filtered_average = (uint16_t)L_c_filtered_average*80/100;




	                tim8_finish=TIM6->CNT;
	                      tim8_count=tim8_finish-tim8_start;

	          		if(stop_timer<=30000)stop_timer++;
	          				if(stop_timer>29999)
	          					{
	          					motor_start      = (encoder == 0) ? 1 : 0;
	          					sicid_start      = (encoder == 1) ? 1 : 0;
	          					sensorless_start = (encoder == 2) ? 1 : 0;
	          					if(armed_armed){count_armed=1; armed_armed = 0;}
	          					}
	    	                TIM5->CCR1 = converted_L_a_filtered_average;
	    	                TIM3->CCR1 = converted_L_b_filtered_average;
	    	                TIM3->CCR2 = converted_L_c_filtered_average;
	    	                HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, enc_c_count);
	}


   if(htim->Instance == htim1.Instance)
   {
	   //GPIOB->ODR ^= GPIO_PIN_9; // PB8 반복 토글
      tim1_start3= TIM6->CNT;

			enc_c = ((TIM4->CNT)+angle_fitting) % 1024  ;
			enc_c_count = 200 + ((uint16_t)enc_c * 1400) / 1024;
			//enc_c_count = ((uint16_t)enc_c * margin_fitting / 1024)+ amp_fitting;

      /*
             if(max_lut_angle<lut_angle)
         	   max_lut_angle = lut_angle;
            if(min_lut_angle>lut_angle)
         	   min_lut_angle=lut_angle;
            */
      if(sensorless_start){
         if(adc_val[1]<current_offset[1]+count5) hfp_1 =duty1;
         else hfp_1 =0;
         if(adc_val[2]<current_offset[2]+count5) hfp_2 =duty1;
         else hfp_2 =0;
         if(adc_val[3]<current_offset[3]+count5) hfp_3 =duty1;
         else hfp_3 =0;


                           lut_angle = (uint16_t)angle_a;
                           if(max_lut_angle<lut_angle)
                        	   max_lut_angle = lut_angle;
                           if(min_lut_angle>lut_angle)
                        	   min_lut_angle=lut_angle;


                           p1 = p1_ssLUT[lut_angle];
                           p2 = p2_ssLUT[lut_angle];
                           p3 = p3_ssLUT[lut_angle];

                           /* ===================================================================
                               *renewal_1 로직: p2, p3가 1이 된 후, p1이 1이 될 때
                               * =================================================================== */
                              // 조건 1단계: p2나 p3가 1이 된 것을 각각의 상태 변수에 기록
                              if (p2 == 1) p2_seen_for_sw1 = 1;
                              if (p3 == 1) p3_seen_for_sw1 = 1;
/*
                              // 조건 2단계: p2와 p3가 모두 기록된 상태에서 p1이 1이 되면 스위치를 켠다
                              if (p1 == 0 && prev_p1_ssLUT == 1) {
                            	  renewal_a = 1;
                              }
                              if (p2 == 0 && prev_p2_ssLUT == 1) {
                            	  renewal_b = 1;

                              }
                              if (p3 == 0 && prev_p3_ssLUT == 1) {
                            	  renewal_c = 1;
                              }
                              */
/*
                           duty_a =p1*duty+hfp_1; if (duty_a > 47) duty_a = 47;
                           duty_b =p2*duty+hfp_2; if (duty_b > 47) duty_b = 47;
                           duty_c =p3*duty+hfp_3; if (duty_c > 47) duty_c = 47;

                           TIM8->CCR1 =duty_a;
						   TIM8->CCR2 =duty_b;
						   TIM8->CCR3 =duty_c;
*/
                           prev_p1_ssLUT = p1_ssLUT[lut_angle];
                           prev_p2_ssLUT = p2_ssLUT[lut_angle];
                           prev_p3_ssLUT = p3_ssLUT[lut_angle];

                           //enc_c=((TIM4->CNT)+682)%1024;
                           //enc_c_count = enc_c*1500/1024;


                  }

      if(sicid_start){
          if(adc_val[1]<current_offset[1]+count5) hfp_1 =duty1;
          else hfp_1 =0;
          if(adc_val[2]<current_offset[2]+count5) hfp_2 =duty1;
          else hfp_2 =0;
          if(adc_val[3]<current_offset[3]+count5) hfp_3 =duty1;
          else hfp_3 =0;

    	  	  enc_c = ((TIM4->CNT)+angle_fitting) % 1024  ;
               tim4_cnt=TIM4->CNT;
               	  duty_a = p1_LUT[enc_c] * duty + hfp_1;
                  if (duty_a > 50) duty_a = 50;

                  duty_b = p2_LUT[enc_c] * duty + hfp_2;
                  if (duty_b > 50) duty_b = 50;

                  duty_c = p3_LUT[enc_c] * duty + hfp_3;
                  if (duty_c > 50) duty_c = 50;


                 TIM8->CCR1 =duty_a;
			     TIM8->CCR2 =duty_b;
			     TIM8->CCR3 =duty_c;

               tim8_ccr[0]=TIM8->CCR1;
               tim8_ccr[1]=TIM8->CCR2;
               tim8_ccr[2]=TIM8->CCR3;


               enc_c_count = (uint16_t)enc_c*1500/1024;

            }


      if (motor_start) {
      				if (adc_val[1] < current_offset[1] + count5) hfp_1 = duty1;
      				else hfp_1 = 0;
      				if (adc_val[2] < current_offset[2] + count5) hfp_2 = duty1;
      				else hfp_2 = 0;
      				if (adc_val[3] < current_offset[3] + count5) hfp_3 = duty1;
      				else hfp_3 = 0;

      				//enc_c = TIM4->CNT % 1024;
      				tim4_cnt = TIM4->CNT;

                    TIM8->CCR1 =duty1;
				    TIM8->CCR2 =duty2;
				    TIM8->CCR3 =duty3;

      				tim8_ccr[0] = TIM8->CCR1;
      				tim8_ccr[1] = TIM8->CCR2;
      				tim8_ccr[2] = TIM8->CCR3;


      				//enc_c_count = (uint16_t)enc_c * 1500 / 1024;

      }
/*
      if(sicid_start){ //?   ? sicid.

                     if(adc_val[1]<current_offset[1]+count5) hfp_1 =duty1;
                     else hfp_1 =0;
                     if(adc_val[2]<current_offset[2]+count5) hfp_2 =duty1;
                     else hfp_2 =0;
                     if(adc_val[3]<current_offset[3]+count5) hfp_3 =duty1;
                     else hfp_3 =0;

                     lut_angle = (uint16_t)angle_a;




                     if (A_switch) {
                           if ((L_b_filtered_average_ttsd >= prev_L_b+sicid_val)&&(prev_L_b>=past_L_b+sicid_val)&&(L_c_filtered_average <1300))
                           {
                               B_switch = 1;
                               A_switch = 0;
                               C_switch = 0;
                               renewal_a = 1;
                           }
                       }

                       // B_switch 상태에서 L_c의 연속 증가 조건 확인
                      if (B_switch) {
                           if ((L_c_filtered_average_ttsd >= prev_L_c+sicid_val)&&(prev_L_c>=past_L_c+sicid_val)&&(L_a_filtered_average <1300))
{
                               B_switch = 0;
                               A_switch = 0;
                               C_switch = 1;
                               renewal_b = 1;
                           }
                       }

                       // C_switch 상태에서 L_a의 연속 증가 조건 확인
                     if (C_switch) {
                           if ((L_a_filtered_average_ttsd>= prev_L_a+sicid_val )&&(prev_L_a>=past_L_a+sicid_val)&&(L_b_filtered_average <1300) )
                           {
                               B_switch = 0;
                               A_switch = 1;
                               C_switch = 0;
                               renewal_c = 1;
                           }
                       }

                     if(first_commutation)
                     {
                         A_switch = p1_ssLUT[lut_angle];
                         B_switch = p2_ssLUT[lut_angle];
                         C_switch = p3_ssLUT[lut_angle];
                         first_commutation =0;
                     }
                         duty_a = A_switch * duty + hfp_1;
                         if (duty_a > 50) duty_a = 50;

                         duty_b = B_switch * duty + hfp_2;
                         if (duty_b > 50) duty_b = 50;

                         duty_c = C_switch * duty + hfp_3;
                         if (duty_c > 50) duty_c = 50;


                     TIM8->CCR1 =duty_a;
 				     TIM8->CCR2 =duty_b;
 				     TIM8->CCR3 =duty_c;
        				tim8_ccr[0] = TIM8->CCR1;
        				tim8_ccr[1] = TIM8->CCR2;
        				tim8_ccr[2] = TIM8->CCR3;

                  }
                  */
      if (prev_A_switch == 0 && A_switch == 1)
      {
   	   A_switch_count++;
      }

      prev_A_switch = A_switch;
      if(A_switch_count >=4) {measure_speed = 1; A_switch_count = 0;}


      current = adc_val[4]+adc_val[5]+adc_val[6]- current_offset[4]- current_offset[5]-current_offset[6];
      	         if(current<=0) current=0;
      	         current_error = current_ref - current;
      	         current_error_sum += current_error/10;
      	         if(current_error_sum>20000) current_error_sum=20000;
      	         if(current_error_sum<-20000) current_error_sum=-20000;
      	         Kp = Kp_par1 * current_error;
      	         Ki = Ki_par1 * current_error_sum;
      	         duty_pre = (15 + Kp + Ki);

      	         if (duty_pre >= 50) duty = 50;
      	         else if (duty_pre<=23) duty = 23;
      	         else duty = duty_pre;

      tim1_finish3=TIM6->CNT;
      tim1_count3=tim1_finish3-tim1_start3;
      //GPIOB->ODR ^= GPIO_PIN_9; // PB8 반복 토글
            }
   }

float LowPassFilter(float x,float x_prev)
{
   float L_a_filtered;
   // Low Pass Filter 계산
   L_a_filtered = 0.6 * x + 0.4 * x_prev;
   return L_a_filtered;
}


void InitLUT(void){

   for(unsigned int i=0;i<1024;i++){
      p1_LUT[i]= (i % 1024)>=angle_on && (i % 1024)<=angle_off;
      p2_LUT[i]=((i-340)%1024)>=angle_on && ((i-340)%1024)<=angle_off;
      p3_LUT[i]=((i+340)%1024)>=angle_on && ((i+340)%1024)<=angle_off;
   }
}
void SensorlessLUT(void)
{
	for (unsigned int i = 0; i < 1600; i++) {
    unsigned int x = i % 1600;
    p1_ssLUT[i] = (x >= 751 && x <= 1216);
    p2_ssLUT[i] = (x >= 1217 && x < 1600) || (x >= 200 && x <= 282);
    p3_ssLUT[i] = (x >= 283 && x <= 750);
	}
}


/*double FastArcTan(double x){
   return 0.7853981633974483 * x - x * (fabs(x) - 1.0) * (0.2447 + 0.0663 * fabs(x));
} */
double FastArcTan(double x)
{
   const double k1 = 0.28125;  // 미리 계산?   ?  ?
   return x / (1.0 + k1 * fabs(x));
}

void generate_L_sin(){
   float angle_increment = (2*3.1416)/7200;
   int max_value = 1900;
   int min_value = 400;

   for (int i=0; i<= 3600; i++)
   {
      float angle = i * angle_increment-3.1416/2;
      float sin_value = sin(angle);
      L_sin[i] = (max_value-min_value)/2*sin_value+(max_value+min_value)/2;

   }
}

float calculate_average(float *values, int count) {
   float sum = 0;
   for (int i = 0; i < count; i++) {
      sum += values[i];
   }
   return sum / count;
}
void measure_intervals(void)
{
    uint16_t t = TIM6->CNT;     /* 현재 시각 스냅샷 ---------------- */


    /* ====================  A 상 700  ==================== */
    if (arm_A_L && (IN_BAND(L_a_filtered, thrA_low, epsA_low)))         /* 상승 엣지? */
    {
        if (last_evt != EVT_NONE && is_expected(last_evt, EVT_A_L))  /* 직전과 다르면 Δt */
        {
            dt_tick  = CALC_DT(t);

        }
        last_time = t;  last_evt = EVT_A_L;  arm_A_L = 0; C_recon_2=1; /* 잠금 */ interval_check_al = 3000;
    }
    if (!arm_A_L && OUT_LOW(L_a_filtered))  arm_A_L = 1; /* 재무장 */

    /* ====================  A 상 1400 ==================== */
    if (arm_A_H && (IN_BAND(L_a_filtered, thrA_high, epsA_high)))
        {
            if (last_evt != EVT_NONE && is_expected(last_evt, EVT_A_H)) {
                dt_tick  = CALC_DT(t);

            }
            last_time = t;  last_evt = EVT_A_H;  arm_A_H = 0;C_recon_1 =1;B_recon_3=1; interval_check_al = 3000;
        }
        if (!arm_A_H && L_a_filtered>feature_high) arm_A_H = 1;

    /* ====================  B 상 700  ==================== */
    if (arm_B_L && (IN_BAND(L_b_filtered, thrB_low, epsB_low)))
    {
        if (last_evt != EVT_NONE && is_expected(last_evt, EVT_B_L)) {
            dt_tick  = CALC_DT(t);

        }
        last_time = t;  last_evt = EVT_B_L;  arm_B_L = 0;A_recon_2=1; interval_check_al = 3000;

    }
    if (!arm_B_L && OUT_LOW(L_b_filtered))  arm_B_L = 1;

    /* ====================  B 상 1400 ==================== */
    if (arm_B_H && (IN_BAND(L_b_filtered, thrB_high, epsB_high)))
    {
        if (last_evt != EVT_NONE && is_expected(last_evt, EVT_B_H)) {
            dt_tick  = CALC_DT(t);
        }
        last_time = t;  last_evt = EVT_B_H;  arm_B_H = 0; A_recon_1 =1;C_recon_3=1;  interval_check_al = 3000;

    }
    if (!arm_B_H && L_b_filtered>feature_high) arm_B_H = 1;

    /* ====================  C 상 700  ==================== */
    if (arm_C_L && (IN_BAND(L_c_filtered, thrC_low, epsC_low)))
    {
        if (last_evt != EVT_NONE && is_expected(last_evt, EVT_C_L)) {
            dt_tick  = CALC_DT(t);

        }
        last_time = t;  last_evt = EVT_C_L;  arm_C_L = 0; B_recon_2=1; interval_check_al = 3000;


    }
    if (!arm_C_L && OUT_LOW(L_c_filtered))  arm_C_L = 1;

    /* ====================  C 상 1400 ==================== */
    if (arm_C_H && (IN_BAND(L_c_filtered, thrC_high, epsC_high)))
    {
        if (last_evt != EVT_NONE && is_expected(last_evt, EVT_C_H)) {
            dt_tick  = CALC_DT(t);

        }
        last_time = t;  last_evt = EVT_C_H;  arm_C_H = 0; B_recon_1=1;A_recon_3 =1; interval_check_al = 3000;

    }
    if (!arm_C_H && L_c_filtered>feature_high) arm_C_H = 1;
    //if (arm_C_H && ((L_c_filtered) <  1250))  arm_C_H = 0;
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
