/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
   @details
  * Program mierzy predkosc aktualna, przejechany dystans i predkosc srednia
  * na podstawie obrotow kola i wyswietla je na wyswietlaczu OLED SH1106.
  *
  * Plytka: NUCLEO-L476RG, zegar systemowy 80 MHz.
  *
  * MODULY
  *   sh1106.c  - sterownik wyswietlacza OLED 128x64 (SPI3), bufor obrazu, tekst
  *   buttons.c - przyciski: eliminacja drgan styku, krotkie klikniecie
  *               i przytrzymanie (BTN_LONG_MS)
  *   wheel.c   - pomiar obrotow kola: predkosc, dystans, predkosc srednia
  *
  * PODLACZENIE
  *   Wyswietlacz:  CLK - PC10, MOSI - PC12, CS - PC9, DC - PC8, RES - PC6
  *   Przycisk MODE  - PB4, przycisk START - PB5 (do GND, pull-up wewnetrzny)
  *   Impulsy kola:  przycisk B1 na plytce (symulacja, WHEEL_SIM_B1 = 1)
  *                  albo kontaktron na PA0 (WHEEL_SIM_B1 = 0)
  *
  * OBSLUGA
  *   START przytrzymany przez BTN_LONG_MS - start lub stop pomiaru;
  *        w trakcie trzymania widac pasek postepu, po zapelnieniu
  *        komunikat "measure START" albo "measure STOP"
  *   MODE klikniety w czasie pomiaru - zmiana trybu wyswietlania:
  *        predkosc aktualna -> dystans -> predkosc srednia
  *   MODE klikniety bez pomiaru - komunikat "start measure?" przez 2 s
  *        (bez pomiaru dostepna jest tylko predkosc aktualna)
  *
  * DZIALANIE PROGRAMU
  *   Przerwanie od impulsu kola wywoluje tylko Wheel_Pulse(), ktora zapisuje
  *   czas obrotu i zwieksza liczniki. Wszystkie obliczenia i rysowanie
  *   odbywaja sie w petli glownej, ktora w kazdym obiegu:
  *     1. odczytuje przyciski i zmienia stan programu
  *        (measuring, display_mode, komunikaty),
  *     2. wygasza komunikaty, ktorym minal czas,
  *     3. co DRAW_PERIOD_MS rysuje ekran na podstawie aktualnego stanu.
  *   Ekran wybierany jest wedlug priorytetu: komunikat START/STOP,
  *   pasek postepu, komunikat "start measure?", tryb wyswietlania.
  *   Program nie uzywa HAL_Delay w petli - czasy liczone sa przez
  *   HAL_GetTick(), dzieki czemu przyciski i pomiar dzialaja bez przerw.
  *
  * Autorzy: Gabriela Kowalczuk, Oliwier Rowinski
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
#include "sh1106.h"
#include "buttons.h"
#include "wheel.h"
#include <stdio.h>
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

SPI_HandleTypeDef hspi3;

/* USER CODE BEGIN PV */
	uint8_t  measuring = 0;      /* 1 = pomiar trwa */
	uint8_t  display_mode = 0;   /* aktualny tryb wyswietlania (MODE_...) */

	uint8_t  msg_active = 0;     /* 1 = komunikat measure START / STOP */
	uint32_t msg_start = 0;

	uint8_t  hint_active = 0;    /* 1 = komunikat "start measure?" */
	uint32_t hint_start = 0;

	uint32_t last_draw = 0;      /* czas ostatniego odswiezenia ekranu */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
	#define WHEEL_SIM_B1    1      /* 1 = symulacja przyciskiem B1, 0 = kontaktron */

	/* Tryby wyswietlania */
	#define MODE_SPEED      0      /* predkosc aktualna */
	#define MODE_DISTANCE   1      /* dystans */
	#define MODE_AVG        2      /* predkosc srednia */
	#define MODE_COUNT      3      /* liczba trybow */

	#define BAR_SEGMENTS    3      /* segmenty paska START/STOP */
	#define MSG_MIN_MS      300    /* minimalny czas komunikatu START/STOP */
	#define HINT_TIME_MS    1000   /* czas komunikatu "start measure?" */
	#define DRAW_PERIOD_MS  50     /* odswiezanie ekranu */

	/* Ekran z napisem i paskiem; filled = liczba zapelnionych segmentow */
	static void DrawProgressScreen(const char *text, uint8_t filled)
	{
		SH1106_Fill(0);
		SH1106_DrawString((SH1106_WIDTH - SH1106_StringWidth(text, 1)) / 2, 8, text, 1);

		for (uint8_t s = 0; s < BAR_SEGMENTS; s++)
		{
			uint8_t x = 4 + s * (36 + 6);
			SH1106_FillRect(x, 30, 36, 16, 1);
			if (s >= filled)
				SH1106_FillRect(x + 1, 31, 34, 14, 0);
		}

		SH1106_Update();
	}

	/* Ekran z jedna wartoscia: tytul, duza liczba, jednostka */
	static void DrawValueScreen(const char *title, const char *value, const char *unit)
	{
		SH1106_Fill(0);

		SH1106_DrawString(0, 0, title, 1);
		if (measuring)
			SH1106_DrawString(SH1106_WIDTH - SH1106_StringWidth("REC", 1), 0, "REC", 1);

		SH1106_DrawString((SH1106_WIDTH - SH1106_StringWidth(value, 3)) / 2, 20, value, 3);
		SH1106_DrawString(SH1106_WIDTH - SH1106_StringWidth(unit, 1), 56, unit, 1);

		SH1106_Update();
	}

	/* Ekran aktualnego trybu wyswietlania */
	static void DrawModeScreen(void)
	{
		char value[12];

		if (display_mode == MODE_SPEED)
		{
			uint16_t v = Wheel_GetSpeed_x10();
			snprintf(value, sizeof(value), "%u.%u", v / 10, v % 10);
			DrawValueScreen("Predkosc", value, "km/h");
		}
		else if (display_mode == MODE_DISTANCE)
		{
			uint32_t d = Wheel_GetDistance_m();
			snprintf(value, sizeof(value), "%lu.%02lu", d / 1000, (d % 1000) / 10);
			DrawValueScreen("Dystans", value, "km");
		}
		else
		{
			uint16_t v = Wheel_GetAvgSpeed_x10();
			snprintf(value, sizeof(value), "%u.%u", v / 10, v % 10);
			DrawValueScreen("Predkosc srednia", value, "km/h");
		}
	}

	/* Komunikat po nacisnieciu MODE, gdy pomiar nie trwa */
	static void DrawHintScreen(void)
	{
		const char *line1 = "start measure?";
		const char *line2 = "przytrzymaj START";

		SH1106_Fill(0);
		SH1106_DrawString((SH1106_WIDTH - SH1106_StringWidth(line1, 1)) / 2, 20, line1, 1);
		SH1106_DrawString((SH1106_WIDTH - SH1106_StringWidth(line2, 1)) / 2, 36, line2, 1);
		SH1106_Update();
	}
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
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */
  	  SH1106_Init();
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  Button_Update();
	  uint32_t now = HAL_GetTick();

	  /* ---------- 1. Obsluga przyciskow ---------- */

	  /* START przytrzymany: wlacz lub wylacz pomiar */
	  if (Button_GetEvent(BTN_START) == BTN_EVENT_LONG)
	  {
	      measuring = !measuring;

	      if (measuring)
	      {
	          Wheel_TripStart();
	      }
	      else
	      {
	          Wheel_TripStop();
	          display_mode = MODE_SPEED;   /* bez pomiaru tylko predkosc aktualna */
	      }

	      msg_active = 1;
	      msg_start = now;
	      hint_active = 0;
	  }

	  /* MODE klikniety: zmien tryb albo podpowiedz start pomiaru */
	  if (Button_GetEvent(BTN_MODE) == BTN_EVENT_SHORT)
	  {
	      if (measuring)
	      {
	          display_mode = (display_mode + 1) % MODE_COUNT;
	      }
	      else
	      {
	          hint_active = 1;
	          hint_start = now;
	      }
	  }

	  /* ---------- 2. Wygaszanie komunikatow ---------- */

	  if (msg_active && Button_HeldTime(BTN_START) == 0 && (now - msg_start) >= MSG_MIN_MS)
	      msg_active = 0;

	  if (hint_active && (now - hint_start) >= HINT_TIME_MS)
	      hint_active = 0;

	  /* ---------- 3. Rysowanie ekranu ---------- */

	  if (now - last_draw >= DRAW_PERIOD_MS)
	  {
	      last_draw = now;
	      uint32_t held = Button_HeldTime(BTN_START);

	      if (msg_active)
	      {
	          DrawProgressScreen(measuring ? "measure START" : "measure STOP", BAR_SEGMENTS);
	      }
	      else if (held > 0 && held < BTN_LONG_MS)
	      {
	          DrawProgressScreen(measuring ? "measure STOP" : "measure START",
	                             held * BAR_SEGMENTS / BTN_LONG_MS);
	      }
	      else if (hint_active)
	      {
	          DrawHintScreen();
	      }
	      else
	      {
	          DrawModeScreen();
	      }
	  }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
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

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6|GPIO_PIN_9, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pins : USART_TX_Pin USART_RX_Pin */
  GPIO_InitStruct.Pin = USART_TX_Pin|USART_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PC6 PC8 PC9 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
	void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
	{
	#if WHEEL_SIM_B1
		/* Symulacja: kazde nacisniecie B1 to jeden obrot kola */
		if (GPIO_Pin == USER_BUTTON_PIN)
			Wheel_Pulse();
	#else
		/* Kontaktron na PA0 skonfigurowanym w CubeMX jako GPIO_EXTI0 */
		if (GPIO_Pin == GPIO_PIN_0)
			Wheel_Pulse();
	#endif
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
