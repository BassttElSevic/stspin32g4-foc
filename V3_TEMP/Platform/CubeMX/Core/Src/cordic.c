/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    cordic.c
  * @brief   This file provides code for the configuration
  *          of the CORDIC instances.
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
#include "cordic.h"

/* USER CODE BEGIN 0 */
  #define CORDIC_CSR_MODE_R2P     (0x00000000U) // Rotation mode (R2P)
  #define CORDIC_CSR_MODE_P2R     (0x00000001U) // Vectoring mode (P2R)
  #define CORDIC_CSR_NARGS_1      (0x00000000U) // 1 Argument
  #define CORDIC_CSR_NARGS_2      (0x00000002U) // 2 Arguments

  #define CORDIC_CSR_SCALE_3      (0x00000030U) // Scale 3
  #define CORDIC_CSR_SCALE_4      (0x00000040U) // Scale 4
  #define CORDIC_CSR_SCALE_5      (0x00000050U) // Scale 5
  #define CORDIC_CSR_SCALE_6      (0x00000060U) // Scale 6
  #define CORDIC_CSR_SCALE_7      (0x00000070U) // Scale 7
  #define CORDIC_CSR_EN           (0x80000000U) // Enable bit
/* USER CODE END 0 */

CORDIC_HandleTypeDef hcordic;

/* CORDIC init function */
void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */
    CORDIC_ConfigTypeDef sCordicConfig = {0};  // ? ?? = {0}
    sCordicConfig.Function  = CORDIC_FUNCTION_SINE;    // ??SINE??
    sCordicConfig.Precision = CORDIC_PRECISION_6CYCLES;
    sCordicConfig.Scale     = CORDIC_SCALE_0;
    sCordicConfig.NbWrite   = CORDIC_NBWRITE_1;
    sCordicConfig.NbRead    = CORDIC_NBREAD_2;
    sCordicConfig.InSize    = CORDIC_INSIZE_32BITS;
    sCordicConfig.OutSize   = CORDIC_OUTSIZE_32BITS;
    HAL_CORDIC_Configure(&hcordic, &sCordicConfig);
  /* USER CODE END CORDIC_Init 2 */

}

void HAL_CORDIC_MspInit(CORDIC_HandleTypeDef* cordicHandle)
{

  if(cordicHandle->Instance==CORDIC)
  {
  /* USER CODE BEGIN CORDIC_MspInit 0 */

  /* USER CODE END CORDIC_MspInit 0 */
    /* CORDIC clock enable */
    __HAL_RCC_CORDIC_CLK_ENABLE();
  /* USER CODE BEGIN CORDIC_MspInit 1 */

  /* USER CODE END CORDIC_MspInit 1 */
  }
}

void HAL_CORDIC_MspDeInit(CORDIC_HandleTypeDef* cordicHandle)
{

  if(cordicHandle->Instance==CORDIC)
  {
  /* USER CODE BEGIN CORDIC_MspDeInit 0 */

  /* USER CODE END CORDIC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CORDIC_CLK_DISABLE();
  /* USER CODE BEGIN CORDIC_MspDeInit 1 */

  /* USER CODE END CORDIC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
