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
#include "stdbool.h"
#include "stdio.h"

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
CAN_HandleTypeDef hcan;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim17;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM17_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int use_data[8];
int unpack_data[8];
int id;
int loop_count = 0;
int     now_time          = 0;
bool    kamakiri_bool     = 0;
bool    vcm_bool          = 0;
bool    Lvcm_bool         = 0;
bool    Rvcm_bool         = 0;
bool    vcm_pressed_last  = false;
bool triangle_pressed_last = false;
int16_t servo_angle_left  = 500;
int16_t servo_angle_right = 500;

typedef struct {
        uint8_t circle;
        uint8_t triangle;
        uint8_t square;
        uint8_t cross;
        uint8_t L1;
        uint8_t R1;
        uint8_t left;
        uint8_t right;
} ButtonStates;

typedef struct {
        int8_t r_x;
        int8_t r_y;
} AnalogSticks;

ButtonStates ps4_buttons = {0};
AnalogSticks ps4_sticks  = {0};

void unpack_button_data(uint8_t packed_data, ButtonStates* buttons) {
    buttons->circle   = (packed_data >> 0) & 1; // bit0
    buttons->triangle = (packed_data >> 1) & 1; // bit1
    buttons->square   = (packed_data >> 2) & 1; // bit2
    buttons->cross    = (packed_data >> 3) & 1; // bit3
    buttons->L1       = (packed_data >> 4) & 1; // bit4
    buttons->R1       = (packed_data >> 5) & 1; // bit5
    buttons->left     = (packed_data >> 6) & 1; // bit6
    buttons->right    = (packed_data >> 7) & 1; // bit7
}
void unpack_analog_data(int8_t* raw_data, AnalogSticks* sticks) {
    sticks->r_x = raw_data[1]; // 右スティックX
    sticks->r_y = raw_data[2]; // 右スティックY
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef RxHeader;  // 受信メッセージの情報が格納されるインスタンス
    uint8_t             RxData[8]; // 受信したデータを一時保存する配列
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) {
        id = RxHeader.StdId; // RxHeaderの中に入っているidを取り出す
        if (id == 0x002) {
            for (int i = 0; i <= 7; i++) {
                use_data[i] = RxData[i];
            }
        }
        unpack_button_data(use_data[0], &ps4_buttons);

        unpack_analog_data(use_data, &ps4_sticks);
//        printf("CAN_dekita");
    }
}

int _write(int file, char* ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
}

int16_t mapping_data(double x, double in_min, double in_max, int16_t out_min, int16_t out_max) {
    // 入力値を0～1の比率に正規化
    double proportion = (x - in_min) / (in_max - in_min);

    // 出力範囲の幅を計算
    double out_base = (double)(out_max - out_min);

    // 正規化された比率を出力範囲にスケーリング
    return out_min + out_base * proportion;
}

void Test_Pwm(){
//    if (ps4_buttons.circle == 1) {
//        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 500); // PWM test
//        HAL_Delay(2000);
//        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 2200);
//        HAL_Delay(2000);
//    }

}

void Pwm_Start(){
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // TIM1_CH1 (PWM5) はさむアーム昇降
                                              //      HAL_GPIO_WritePin(GPIOB, DIR5_Pin, 1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // TIM2_CH2 (PWM test)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // TIM3_CH1 (PWM4)　カマキリサーボ＿右

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);  // TIM3_CH2  PWM1　真空ポンプさーぼ＿左
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);  // TIM3_CH3  PWM2　真空ポンプさーぼ_右
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);  // TIM3_CH4 (PWM3)　カマキリサーボ_左
    HAL_TIM_PWM_Start(&htim17, TIM_CHANNEL_1); // TIM17_CH1 (PWM6)　はさむアーム昇降
                                               //	  HAL_GPIO_WritePin(GPIOB,DIR6_Pin,1);
}

void control_kamakiri() {
    static bool triangle_pressed_last = false;

    if (ps4_buttons.triangle == 1 && !triangle_pressed_last) {
        kamakiri_bool = !kamakiri_bool;

        int pwm_value_R = kamakiri_bool ? 1800 : 500;
        int pwm_value_L = kamakiri_bool ? 500 : 1800;

        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm_value_R);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_value_L);
//        printf("%d\r\n",pwm_value);
    }
    triangle_pressed_last = ps4_buttons.triangle;

}

void VacuumArm_Right_UpDown() {
    // 真空アーム昇降＿右の制御
    if (ps4_buttons.R1 && ps4_buttons.circle) {
        HAL_GPIO_WritePin(GPIOB, DIR5_Pin, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 19990); // PWM5　真空アーム昇降＿右
//        printf("Right+up");

    } else if (ps4_buttons.R1 && ps4_buttons.square) {
        HAL_GPIO_WritePin(GPIOB, DIR5_Pin, 1);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 19990); // PWM5　真空アーム昇降＿右
//        printf("Right+Down");
    }else{
    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0); // PWM5　真空アーム昇降＿右
    }
}

void VacuumArm_Left_UpDown(){
    if (ps4_buttons.L1 && ps4_buttons.circle) {
        HAL_GPIO_WritePin(GPIOB, DIR6_Pin, 1);
        __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, 19990); // PWM6　TIM17_CH1 　真空アーム昇降＿左

    } else if (ps4_buttons.L1 && ps4_buttons.square) {
        HAL_GPIO_WritePin(GPIOB, DIR6_Pin, 0);
        __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, 19990); // PWM6　TIM17_CH1 　真空アーム昇降＿左
    }else{
    	__HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, 0); // PWM5　真空アーム昇降＿左
    }
}
//void VacuumArm_Left_Servo(){
//	         if (ps4_buttons.L1 && ps4_buttons.left) {
//                 if (servo_angle_left > 500) {
//                     servo_angle_left -= 340;
//             }
//
//
//	            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, servo_angle_left); // PWM1　真空ポンプさーぼ＿左
//
//	        } else if (ps4_buttons.L1 && ps4_buttons.right) {
//
//	            if (servo_angle_left < 2200) {
//	                servo_angle_left += 340;
//	            }
//
//	            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, servo_angle_left); // PWM1　真空ポンプさーぼ＿左
//	        }

//	printf("%d\r\n",servo_angle_left);
//    static bool is_vcm_left = false;
//
//    if (ps4_buttons.L1 == 1 &&ps4_buttons.left && !is_vcm_left) {
//        Lvcm_bool = !Lvcm_bool;
//
//        int pwm_value_L = Lvcm_bool ? 500 : 2200;
//
//        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm_value_L); // PWM1　真空ポンプさーぼ＿左
////        printf("%d\r\n",pwm_value);
//    }
//    triangle_pressed_last = (ps4_buttons.L1 == 1 &&ps4_buttons.left);



//}

//void VacuumArm_Right_Servo(){
//    if (ps4_buttons.R1 && ps4_buttons.left) {
//        if (servo_angle_right < 2200) {
//            servo_angle_right += 340;
//        }
//
//        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, servo_angle_right); // PWM2　真空ポンプさーぼ_右
//
//    } else if (ps4_buttons.R1 && ps4_buttons.right) {
//        if (servo_angle_right > 500) {
//            servo_angle_right -= 340;
//        }
//
//        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, servo_angle_right); // PWM2　真空ポンプさーぼ_右
//    }

void VacuumArm_Servo(){
    static bool vcm_pressed_last = false;

    if (ps4_buttons.L1 == 1&&ps4_buttons.left == 1 && !vcm_pressed_last) {
        vcm_bool = !vcm_bool;

        int pwm_value_R = vcm_bool ? 500 : 2200;
        int pwm_value_L = vcm_bool ? 2200 : 500;

        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm_value_R);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm_value_L);
//        printf("%d\r\n",pwm_value);
    }
    vcm_pressed_last = (ps4_buttons.L1 == 1&&ps4_buttons.left == 1);
}
//    printf("%d\r\n",servo_angle_right);

//    static bool is_vcm_right = false;
//
//    if (ps4_buttons.L1 == 1 &&ps4_buttons.right && !is_vcm_right) {
//        Rvcm_bool = !Rvcm_bool;
//
//        int pwm_value_R = Rvcm_bool ? 500 : 2200;
//
//        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm_value_R); // PWM1　真空ポンプさーぼ＿左
////        printf("%d\r\n",pwm_value);
//    }
//    triangle_pressed_last = (ps4_buttons.L1 == 1 &&ps4_buttons.left);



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
  MX_USART2_UART_Init();
  MX_CAN_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM17_Init();
  /* USER CODE BEGIN 2 */
    // CANスタート
    HAL_CAN_Start(&hcan);
    // 割り込み有効
    HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);

    Pwm_Start();



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

        now_time++;
        HAL_Delay(5);

        for (int i = 0; i < 8; i++) {
            unpack_data[i] = (use_data[0] >> i) & 1;
        }
        //	     printf("CAN Status - Loop: %d, Received: %d\r\n", loop_count, can_received);
//        printf("UnpackData: %d %d %d %d %d %d %d %d\r\n", unpack_data[0], unpack_data[1], unpack_data[2], unpack_data[3],
//               unpack_data[4], unpack_data[5], unpack_data[6], unpack_data[7]);
//        if (now_time % 100 == 0) {
//            printf("UnpackData: %d %d %d %d %d %d %d %d\r\n",
//                   unpack_data[0], unpack_data[1], unpack_data[2], unpack_data[3],
//                   unpack_data[4], unpack_data[5], unpack_data[6], unpack_data[7]);
//        }

        // unpack_data Circle Triangle Square Cross L1 R1 Left Right

        //	     カマキリ　サーボDS32182 STM2   triangle 押してる間開く、押してる間とじる
        //	     真空ポンプのサーボ R1+Left,R1+Right ,L1 ``
        //	     真空アーム昇降　385 2 R1+Circle,R1+Square L1+""

//        Test_Pwm();

        //         カマキリ
        control_kamakiri();

        // 　　　　　　　　　　　　　　　真空アーム昇降＿右
        VacuumArm_Right_UpDown();

        //	               真空アーム昇降＿左
        VacuumArm_Left_UpDown();

        //	               真空＿サーボ＿左
//        VacuumArm_Left_Servo();
//
//        //        真空サーボ　右
//        VacuumArm_Right_Servo();
        VacuumArm_Servo();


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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_TIM1;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN;
  hcan.Init.Prescaler = 2;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */
  CAN_FilterTypeDef filter;
  filter.FilterIdHigh         = 0x002 << 5;            // 受信したいID (0x002)
  filter.FilterIdLow          = 0x000;                 // 未使用
  filter.FilterMaskIdHigh     = 0x7FF << 5;            // 全ビットをチェック
  filter.FilterMaskIdLow      = 0x000;                 // 未使用
  filter.FilterScale          = CAN_FILTERSCALE_32BIT; // 32bitモード
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterBank           = 0;
  filter.FilterMode           = CAN_FILTERMODE_IDMASK; // マスクモード
  filter.SlaveStartFilterBank = 14;
  filter.FilterActivation     = ENABLE;

    HAL_CAN_ConfigFilter(&hcan, &filter);

  /* USER CODE END CAN_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 63;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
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
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  htim3.Init.Prescaler = 63;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM17 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 63;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 19999;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim17, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim17, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */

  /* USER CODE END TIM17_Init 2 */
  HAL_TIM_MspPostInit(&htim17);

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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DIR5_Pin|DIR6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DIR5_Pin DIR6_Pin */
  GPIO_InitStruct.Pin = DIR5_Pin|DIR6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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
    while (1) {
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
