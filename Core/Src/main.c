/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "map.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define RAD_TO_DEG 180.0f/M_TWOPI;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* ADC Variables */

/*VCU communication*/
int16_t trq_request;

/*PWM Set ARR*/

Errors_t mcuenable_status;

uint32_t time_last_while1, tick_last_while1;

uint32_t time_error_handler, tick_error_handler, total_time_error_handler, total_tick_error_handler;

uint8_t first_time_entered_handler;

uint32_t valuee, valuee2, counterdac;

HAL_StatusTypeDef usbTXstatus;

USBD_StatusTypeDef usb_status;

HAL_StatusTypeDef uart_status;

uint8_t usb_conn;

void HARDCOREDELAY(){
	HAL_Delay(2000);
}

static inline void dwt_init_cycle_counter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

extern CAN_Error can_state;
extern FDCAN_FilterTypeDef sFilterConfig;
extern FDCAN_RxHeaderTypeDef   RxHeader;
extern FDCAN_TxHeaderTypeDef   TxHeader;

extern uint32_t tim_prev;
extern int8_t while1_executed_flag;

uint8_t A,B;

uint32_t tx_time = 10000;

uint32_t temp_time = 1000;

uint16_t log_buf2[16];

HAL_StatusTypeDef sv_st;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

void DAC_Update();
void set_control_loop_timer();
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
  dwt_init_cycle_counter();
  bool st = settings_load_from_flash(&settings);
  if(st == false || sett_control.reset_flash)
  {
	  sett_control.reset_flash = 1;
	  sv_st = handle_settings(&settings);
  }

  logger_init_table();
  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  HARDCOREDELAY();	//Delay gia aneksigitous logous

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_ADC3_Init();
  MX_TIM13_Init();
  MX_TIM24_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_ADC2_Init();
  MX_SPI1_Init();
  MX_TIM15_Init();
  MX_USART6_UART_Init();
  MX_SPI4_Init();
  MX_DAC1_Init();
  MX_FDCAN1_Init();
  MX_TIM8_Init();
  MX_SPI3_Init();
  MX_TIM23_Init();
  MX_UART8_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */

  if (settings.motor_connection == WYE)
  {
	  sett_control.Y_coeff = M_SQRT3;
	  sett_control.D_coeff  = 1.0;
  }
  else
  {
	  sett_control.Y_coeff = 1.0;
	  sett_control.D_coeff  = M_SQRT3;
  }

  /* Inverter Initialization */
  ctrl.foc_out = &foc_out;
  Vref = &supply.vref;
  ctrl.num_max_trq = 21000;
  ctrl.num_min_trq = -21000;
  ctrl.vcu_max_velocity = 1500;
  ctrl.vcu_min_velocity = -1500;

  start.status = INITIALIZATION;

  if(ADC_Init() != HAL_OK){
	  Inverter_Error_Handler(ADC_INIT_ERROR);
  }

  Inverter_FOC_Init(&foc_out);

  CC_Controller_Init(&ctrl, &mot_par);

  FW_Controller_Init(&ctrl);

  dtc_init();

  if(EnDat_Init(&endat, &hspi1) != ENDAT_OK){
	  Inverter_Error_Handler(ENDAT_INIT_ERROR);
  }

  /*Set constants for temp sensing*/
  Temp_Init(&supply, &igbt_temp, &motor_temp);

  Temp_Limiter_Init(&ctrl, &foc_out, &igbt_temp);

  /*Set static variables for various functions in invstatus.c*/
  InverterInit(&invstatus, &foc_out);

  control_mode_command = SPEED_CONTROL;
  control_mode_actual = control_mode_command;

  if(Timers_Init() != HAL_OK){
	  Inverter_Error_Handler(TIMER_INIT_ERROR);
  }

  HAL_TIM_Encoder_Start(&htim23, TIM_CHANNEL_ALL);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	  set_control_loop_timer();

	  GET_TICKS(time_last_while1, tick_last_while1, CLK_CYCLES());

	  /*Initialize variables and hold back error handler before reading adcs correctly*/
	  Startup();

	  tim_prev = TIME_US();

	  /*Enable or Disable the Gate Drivers*/
	  mcuenable_status = GD_Enable(&invstatus, &pwrlim, start.status);
	  Inverter_Error_Handler(mcuenable_status);

	  /*Diagnose functionality*/
	  InverterStatus(&invstatus, &supply, &foc_out, &igbt_temp, &motor_temp, &start, &pwrlim);

	  /*Calculate current and speed limits according to sensing and vcu cap*/
	  ctrl.limit = SetLimiters(&ctrl, &lim, &pwrlim,  &i2t, igbt_temp.temp, motor_temp.temp);

	  /*reset canbus*/
	  can_state = CAN_BusOFF_Reset();

	  usb_status = usb_send_data_batch();
	  capture_local_monitor(temp_time);

	  handle_settings(&settings);

	  handle_resolver_offset();

	  /*Toggles between while(1) and timer 1 interrupt*/
	  while1_executed_flag = 1;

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
  LL_FLASH_SetLatency(LL_FLASH_LATENCY_3);
  while(LL_FLASH_GetLatency()!= LL_FLASH_LATENCY_3)
  {
  }
  LL_PWR_ConfigSupply(LL_PWR_LDO_SUPPLY);
  LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE0);
  while (LL_PWR_IsActiveFlag_VOS() == 0)
  {
  }
  LL_RCC_HSE_Enable();

   /* Wait till HSE is ready */
  while(LL_RCC_HSE_IsReady() != 1)
  {

  }
  LL_RCC_HSI_Enable();

   /* Wait till HSI is ready */
  while(LL_RCC_HSI_IsReady() != 1)
  {

  }
  LL_RCC_HSI_SetCalibTrimming(64);
  LL_RCC_HSI_SetDivider(LL_RCC_HSI_DIV1);
  LL_RCC_HSI48_Enable();

   /* Wait till HSI48 is ready */
  while(LL_RCC_HSI48_IsReady() != 1)
  {

  }
  LL_RCC_PLL_SetSource(LL_RCC_PLLSOURCE_HSE);
  LL_RCC_PLL1P_Enable();
  LL_RCC_PLL1R_Enable();
  LL_RCC_PLL1_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
  LL_RCC_PLL1_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
  LL_RCC_PLL1_SetM(1);
  LL_RCC_PLL1_SetN(68);
  LL_RCC_PLL1_SetP(1);
  LL_RCC_PLL1_SetQ(4);
  LL_RCC_PLL1_SetR(2);
  LL_RCC_PLL1_SetFRACN(6144);
  LL_RCC_PLL1FRACN_Enable();
  LL_RCC_PLL1_Enable();

   /* Wait till PLL is ready */
  while(LL_RCC_PLL1_IsReady() != 1)
  {
  }

   /* Intermediate AHB prescaler 2 when target frequency clock is higher than 80 MHz */
   LL_RCC_SetAHBPrescaler(LL_RCC_AHB_DIV_2);

  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL1);

   /* Wait till System clock is ready */
  while(LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL1)
  {

  }
  LL_RCC_SetSysPrescaler(LL_RCC_SYSCLK_DIV_1);
  LL_RCC_SetAHBPrescaler(LL_RCC_AHB_DIV_2);
  LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_2);
  LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_2);
  LL_RCC_SetAPB3Prescaler(LL_RCC_APB3_DIV_2);
  LL_RCC_SetAPB4Prescaler(LL_RCC_APB4_DIV_2);
  LL_SetSystemCoreClock(550000000);

   /* Update the time base */
  if (HAL_InitTick (TICK_INT_PRIORITY) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  LL_RCC_PLL2Q_Enable();
  LL_RCC_PLL2_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
  LL_RCC_PLL2_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
  LL_RCC_PLL2_SetM(1);
  LL_RCC_PLL2_SetN(30);
  LL_RCC_PLL2_SetP(2);
  LL_RCC_PLL2_SetQ(2);
  LL_RCC_PLL2_SetR(2);
  LL_RCC_PLL2_Enable();

   /* Wait till PLL is ready */
  while(LL_RCC_PLL2_IsReady() != 1)
  {
  }

  LL_RCC_PLL3R_Enable();
  LL_RCC_PLL3_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
  LL_RCC_PLL3_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
  LL_RCC_PLL3_SetM(1);
  LL_RCC_PLL3_SetN(25);
  LL_RCC_PLL3_SetP(2);
  LL_RCC_PLL3_SetQ(2);
  LL_RCC_PLL3_SetR(2);
  LL_RCC_PLL3_Enable();

   /* Wait till PLL is ready */
  while(LL_RCC_PLL3_IsReady() != 1)
  {
  }

  LL_RCC_SetCLKPClockSource(LL_RCC_CLKP_CLKSOURCE_HSI);
}
uint16_t cnt_ctrl,cnt_ctrl2;
/* USER CODE BEGIN 4 */
Errors_t control_run()
{
	Errors_t status = INVERTER_OK;
	cnt_ctrl++;
	status = read_encoder(&foc_out);
	if(status != INVERTER_OK) return status;

	foc_out.motor_rpm_actual = foc_out.wr*60.0f/(2.0f*M_PI*mot_par.np);
	switch(settings.motor_type)
	{
	case PMSM:
		switch(settings.mode)
		{
		case V_F:
			status = v_f_control(&foc_out);
			break;
		case RESOLVER_CALIBRATION:
			cnt_ctrl2++;
			status = resolver_learn(&foc_out);
			break;
		default://FOC
			/* Align the inverter's d-axis to the motor's pm flux d-axis*/
			foc_out.phi = foc_out.flux_position;//foc_out.encoder_offset + foc_out.flux_position;
			foc_out.wr_control = foc_out.wr;
			status = FOC_Run();
			break;
		}

		break;
	case INDUCTION:
		if(settings.sensored_control) foc_out.wr_control = foc_out.wr;
		else foc_out.wr_control = foc_out.wr_est;

		switch(settings.mode)
		{
		case V_F:
			status = v_f_control(&foc_out);
			break;
		case DTC_LUT:
			DTC_LUT_run(&foc_out);
			break;
		case DTC_SVM:
			status = DTC_SVM_run(&foc_out);
			break;
		default://FOC
			if(settings.sensored_control) MCM(&ctrl);
			else MSCVM(&ctrl);
			foc_out.phi = ctrl.theta_est;
			status = FOC_Run();
			break;
		}
		break;
	}

//	if(invstatus.actual_state == INVERTER_ENABLE) measure_Rs();
	foc_out.wm = foc_out.wr_control/mot_par.np;
	foc_out.motor_rpm = foc_out.wm*60.0f/(2.0f*M_PI);

	return status;
}

uint32_t dtout;

volatile uint32_t sp_time;
volatile uint32_t max_slow_loop_ts;
volatile uint32_t cc_time;
uint32_t max_cc_time,max_sp_time;

volatile uint32_t slow_loop_ts, slow_loop_tick;
volatile uint32_t fast_loop_ts, fast_loop_tick;
volatile uint32_t max_fast_loop_ts;

uint8_t timeout_cnt;
uint32_t data_cnt;
uint32_t ts_divider;
uint32_t msg_cnt;
void fast_loop(ctrl_type_t *ctrl)
{
	GET_TICKS(fast_loop_ts, fast_loop_tick, CLK_CYCLES());
	if(fast_loop_ts > max_fast_loop_ts) max_fast_loop_ts = fast_loop_ts;

	Errors_t status = 0;

	/*save injected adc values synchronous to the switching frequency for later use. *
	 * also save current sense values synchronous with encoder angle				 */
	foc_out.adcval = GetInjectedADCvalues();

	foc_out.I1 = ADCVAL_TO_AMPERE(foc_out.adcval.value1);
	foc_out.I2 = ADCVAL_TO_AMPERE(foc_out.adcval.value2);
	foc_out.I3 = ADCVAL_TO_AMPERE(foc_out.adcval.value3);

	foc_out.t_out = CLK_CYCLES();

	dtout = foc_out.t_out - foc_out.t_angle;

	if(start.status == DONE){

		status = OCD(&foc_out);
		if(status != INVERTER_OK) Inverter_Error_Handler(status);

		status = control_run();
		if(status != INVERTER_OK) Inverter_Error_Handler(status);

		if(cc_time > fast_loop_ts)
		{
			timeout_cnt++;
			if(timeout_cnt >= 2) Inverter_Error_Handler(INVERSE_TRANSFORM_TIMEOUT);
		}

		data_cnt++;
		if(data_cnt >= settings.data_logger_ts_div && usb_send_data_batch_flag){
			usb_accumulate_data();
			msg_cnt++;
			data_cnt = 0;
		}
	}
	cc_time = CLK_CYCLES() - fast_loop_tick;
	if(cc_time > max_cc_time) max_cc_time = cc_time;
}

#define RESET_MEAS_INTERVAL 5000
uint32_t last_time_meas;

interval_t intervals;

void slow_loop(ctrl_type_t *ctrl)
{
	GET_TICKS(slow_loop_ts, slow_loop_tick, CLK_CYCLES());
	if(slow_loop_ts > max_slow_loop_ts) max_slow_loop_ts = slow_loop_ts;

	Errors_t status = speed_control(ctrl);
	if(status != INVERTER_OK) Inverter_Error_Handler(status);

	if(invstatus.hw_status_type.critical_hw_status != HW_INVERTER_ENABLED)
	{
		adc_offset_calibration();
	}
	sp_time = CLK_CYCLES() - slow_loop_tick;
	if(sp_time > max_sp_time) max_sp_time = sp_time;

	if(usb_send_data_batch_flag) last_time_meas = TIME_MS(); //dont reset the values if logging is enabled because then the monitor is inactive

	if(TIME_MS() - last_time_meas > RESET_MEAS_INTERVAL) // sample and hold for proper monitor
	{
		intervals.cc_time = max_cc_time/550.0f;
		intervals.cc_ts = max_fast_loop_ts/550.0f;
		intervals.sp_time = max_sp_time/550.0f;
		intervals.sp_ts = max_slow_loop_ts/550.0f;

		max_cc_time = cc_time;
		max_sp_time = sp_time;
		max_fast_loop_ts = fast_loop_ts;
		max_slow_loop_ts = slow_loop_ts;

		last_time_meas = TIME_MS();
	}

}

TIM_HandleTypeDef *pwm_tim_handle;
TIM_HandleTypeDef *fast_loop_tim_handle;
TIM_HandleTypeDef *slow_loop_tim_handle;
TIM_HandleTypeDef *adc1_tim_handle;

uint32_t fast_loop_tim_psc = 1;
uint32_t fast_loop_tim_ticks;
uint32_t slow_loop_tim_psc = 1;
uint32_t slow_loop_tim_ticks;
uint32_t pwm_tim_psc = 1;
uint32_t pwm_tim_ticks;
uint32_t adc1_tim_psc = 1;
uint32_t adc1_tim_ticks;
uint32_t adc1_fsampl = 200;
uint8_t setup_flag;

static void set_psc(uint32_t *arr, uint32_t *psc, uint16_t fs)
{
	uint32_t psc_temp = *psc;
	while(*arr > 65535)
	{
		psc_temp++;
		*arr = TIM_CLK/(fs*psc_temp);
	}
	while(*arr < 20000 && psc_temp > 1)
	{
		psc_temp--;
		*arr = TIM_CLK/(fs*psc_temp);
	}
	*psc = psc_temp;
}

void set_control_loop_timer()
{
	if(!setup_flag){
		if(settings.mode == DTC_LUT)
		{
			settings.sampling_timing = ASYNC;
		}

		slow_loop_tim_handle = &htim2;
		adc1_tim_handle = &htim4;
		if(settings.sampling_timing == SYNC)
		{
			pwm_tim_handle = &htim1;
			fast_loop_tim_handle = &htim1;
		}
		else
		{
			pwm_tim_handle = &htim1;
			fast_loop_tim_handle = &htim5;
		}

		slow_loop_tim_ticks = TIM_CLK/(settings.Fs_speed*1000*slow_loop_tim_psc);
		set_psc(&slow_loop_tim_ticks, &slow_loop_tim_psc, settings.Fs_speed*1000);
		slow_loop_tim_handle->Instance->PSC = slow_loop_tim_psc - 1;
		slow_loop_tim_handle->Instance->ARR = slow_loop_tim_ticks - 1;
		ctrl.Ts_sp = 1.0/(double)(settings.Fs_speed*1000);
		HAL_TIM_Base_Start_IT(slow_loop_tim_handle);

		adc1_tim_handle->Instance->PSC = adc1_tim_psc - 1;
		adc1_tim_ticks = TIM_CLK/(adc1_fsampl*1000*adc1_tim_psc);
		adc1_tim_handle->Instance->ARR = adc1_tim_ticks - 1;

		HAL_TIM_Base_Start(adc1_tim_handle);

		if(settings.sampling_timing == SYNC)
		{
			settings.Fsw = settings.Fs_trq/2;

			fast_loop_tim_ticks = TIM_CLK/(settings.Fs_trq*1000*fast_loop_tim_psc);
			set_psc(&fast_loop_tim_ticks, &fast_loop_tim_psc, settings.Fs_trq*1000);
			fast_loop_tim_handle->Instance->PSC = fast_loop_tim_psc - 1;
			fast_loop_tim_handle->Instance->ARR = fast_loop_tim_ticks;
			ctrl.Ts = 1.0/(double)(settings.Fs_trq*1000);

			HAL_TIM_Base_Start_IT(fast_loop_tim_handle);
		}
		else
		{
			fast_loop_tim_handle->Instance->PSC = fast_loop_tim_psc - 1;
			fast_loop_tim_ticks = TIM_CLK/(settings.Fs_trq*1000*fast_loop_tim_psc);
			fast_loop_tim_handle->Instance->ARR = fast_loop_tim_ticks - 1;

			ctrl.Ts = 1.0/(double)(settings.Fs_trq*1000);

			HAL_TIM_Base_Start_IT(fast_loop_tim_handle);
			if(settings.mode == DTC_LUT)
			{
				pwm_tim_ticks = 2;
				HAL_TIM_Base_Stop_IT(pwm_tim_handle);

//				adc1_tim_handle->Instance->PSC = adc1_tim_psc - 1;
//				adc1_tim_ticks = TIM_CLK/(adc1_fsampl*1000*adc1_tim_psc);
//				adc1_tim_handle->Instance->ARR = adc1_tim_ticks - 1;
//
//				HAL_TIM_Base_Start(adc1_tim_handle);
			}
			else
			{
				HAL_TIM_Base_Start_IT(pwm_tim_handle);
				pwm_tim_ticks = TIM_CLK/(2*settings.Fsw*pwm_tim_psc);
				set_psc(&pwm_tim_ticks, &pwm_tim_psc, 2*settings.Fsw*1000);
			}

			pwm_tim_handle->Instance->PSC = pwm_tim_psc - 1;
			pwm_tim_handle->Instance->ARR = pwm_tim_ticks;
		}
		if(settings.mode == DTC_LUT)
		{
			settings.zero_sequence = NONE;
		}
		else
		{
			if(settings.zero_sequence == NONE)
			{
				settings.zero_sequence = MIN_MAX_INJECTION;
			}
		}

		LL_GPIO_InitTypeDef GPIO_InitStruct = {0};
		if(settings.mode != DTC_LUT)
		{
			GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
					|GPIO_PIN_12|GPIO_PIN_13;
			GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
			GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
			GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
			GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
			LL_GPIO_Init(GPIOE, &GPIO_InitStruct);
		}
		else
		{
			GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
					|GPIO_PIN_12|GPIO_PIN_13;
			GPIO_InitStruct.Mode = LL_GPIO_MODE_OUTPUT;
			GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_LOW;
			GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
			GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
			LL_GPIO_Init(GPIOE, &GPIO_InitStruct);
		}

		setup_flag++;
	}
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{

  /* Disables the MPU */
  LL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER0, 0x87, 0x0, LL_MPU_REGION_SIZE_4GB|LL_MPU_TEX_LEVEL0|LL_MPU_REGION_NO_ACCESS|LL_MPU_INSTRUCTION_ACCESS_DISABLE|LL_MPU_ACCESS_NOT_SHAREABLE|LL_MPU_ACCESS_NOT_CACHEABLE|LL_MPU_ACCESS_NOT_BUFFERABLE);

  /** Initializes and configures the Region and the memory to be protected
  */
  LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER1, 0x0, 0x30000000, LL_MPU_REGION_SIZE_32KB|LL_MPU_TEX_LEVEL1|LL_MPU_REGION_FULL_ACCESS|LL_MPU_INSTRUCTION_ACCESS_ENABLE|LL_MPU_ACCESS_NOT_SHAREABLE|LL_MPU_ACCESS_NOT_CACHEABLE|LL_MPU_ACCESS_NOT_BUFFERABLE);

  /** Initializes and configures the Region and the memory to be protected
  */
  LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER2, 0x0, 0x24040000, LL_MPU_REGION_SIZE_64KB|LL_MPU_TEX_LEVEL1|LL_MPU_REGION_FULL_ACCESS|LL_MPU_INSTRUCTION_ACCESS_ENABLE|LL_MPU_ACCESS_NOT_SHAREABLE|LL_MPU_ACCESS_NOT_CACHEABLE|LL_MPU_ACCESS_NOT_BUFFERABLE);
  /* Enables the MPU */
  LL_MPU_Enable(LL_MPU_CTRL_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
//  __disable_irq();
  while (1)
  {

	  DISABLE_GD();

	  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);

	  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);

	  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);

	  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);

	  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);

	  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);

//	  HAL_TIM_Base_Stop_IT(&htim1);
//	  HAL_TIM_Base_Stop_IT(&htim2);

	  /* Reset all pwm pins*/
	  RESET_PWM_A();
	  RESET_PWM_B();
	  RESET_PWM_C();
	  RESET_PWM_AN();
	  RESET_PWM_BN();
	  RESET_PWM_CN();

	  time_error_handler = TIME_US() - tick_error_handler;
	  if(time_error_handler > 200 * 1e3){
		  /* Transmit all of the data to telemetry */
		  Inv_CAN_Tx();

		  /*Flash repeatedly the mcu error led*/
		  HAL_GPIO_TogglePin(GPIOD, MCU_OK_IND_Pin);
		  usb_reply_monitor();
		  tick_error_handler = TIME_US();
	  }

	  if(!first_time_entered_handler){
		  total_tick_error_handler = TIME_US();
		  first_time_entered_handler++;
	  }

	  total_time_error_handler = TIME_US() - total_tick_error_handler;
	  if(total_time_error_handler > settings.mcu_reset_interval*1e3) NVIC_SystemReset();

	  invstatus.hw_status_type = Hardware_Read_Status();

	  invstatus.status = Supply_sense(&supply, &vref_avg);

	  invstatus.status = MCU_Implausibilty_Check(&invstatus);

	  invstatus.status = Vdc_sense(&supply, &foc_out, &Vdc_average);

	  invstatus.status = IGBT_Temp_sense(&supply, &igbt_temp);

	  invstatus.status = Motor_Temp_sense(&supply, &motor_temp);

//	  invstatus.status = MCU_Temp_sense(&supply);

	  EnclosureFansControl(&supply, &igbt_temp, 1);

	  handle_settings(&settings);
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
