/**
 ******************************************************************************
 * @file       example.c
 * @date       01/10/2014 12:00:00
 * @brief      Example functions for the X-NUCLEO-IHM02A1
 ******************************************************************************
 *
 * COPYRIGHT(c) 2014 STMicroelectronics
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *   3. Neither the name of STMicroelectronics nor the names of its contributors
 *      may be used to endorse or promote products derived from this software
 *      without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 ******************************************************************************
 */

#include "example.h"
#include "example_usart.h"
#include "params.h"
#include "xnucleoihm02a1.h"

/**
 * @addtogroup MicrosteppingMotor_Example
 * @{
 */

/**
 * @addtogroup Example
 * @{
 */

/**
 * @defgroup   ExamplePrivateFunctions
 * @brief      Example Private Functions.
 * @{
 */

uint16_t BSP_ST1S14_PGOOD(void);
uint32_t usrPow(uint8_t base, uint8_t exponent);

/**
 * @}
 */ /* End of ExamplePrivateFunctions */

/**
 * @addtogroup ExamplePrivateFunctions
 * @brief      Example Private Functions.
 * @{
 */

/**
 * @addtogroup ExampleExportedFunctions
 * @brief      Example Exported Functions.
 * @{
 */

/**
 * @brief  Example no.1 for X-NUCLEO-IHM02A1.
 * @note	Perform a complete motor axis revolution as MPR_1 equal movements,
 *			for each L6470 mounted on all stacked X-NUCLEO-IHM02A1.
 *			At the end of each movement there is a delay of DELAY_1 ms.
 *     	After each motor has performed a complete revolution there is a
 *			delay of DELAY_2 ms.
 *			Now all motors for each X-NUCLEO-IHM02A1 will start at the same
 *			time.
 *			They are going to run at INIT_SPEED for DELAY_3 ms.
 *			After that all motors for each X-NUCLEO-IHM02A1 will get a HardStop
 *			at the same time.
 *			Perform a complete motor axis revolution as MPR_2 equal movements,
 *			for each L6470 mounted on all stacked X-NUCLEO-IHM02A1.
 *			At the end of each movement there is a delay of DELAY_1 ms.
 *			After that all motors for each X-NUCLEO-IHM02A1 will get a HardHiZ
 *			at the same time.
 */
void MicrosteppingMotor_Example_01(void)
{
#define MPR_1     4			  //!< Motor Movements Per Revolution 1st option
#define MPR_2     8			  //!< Motor Movements Per Revolution 2nd option
#define DELAY_1   100		//!< Delay time 1st option
#define DELAY_2   250		//!< Delay time 2nd option
#define DELAY_3   60000   //!< Delay time 3rd option

	uint32_t Step;
	uint32_t Speed;
	uint8_t MovementPerRevolution;
	uint8_t i;
	uint8_t board, device;

	uint8_t id;

	StepperMotorBoardHandle_t *StepperMotorBoardHandle;
	MotorParameterData_t *MotorParameterDataGlobal, *MotorParameterDataSingle;

#ifdef NUCLEO_USE_USART
	USART_Transmit(&huart2, (uint8_t *)"Initial values for registers:\r\n");
	USART_PrintAllRegisterValues();
#endif

	/* Setup each X-NUCLEO-IHM02A1 Expansion Board ******************************/

	/* Get the parameters for the motor connected with the 1st stepper motor driver of the 1st stepper motor expansion board */
	MotorParameterDataGlobal = GetMotorParameterInitData();

	for (id = 0; id < EXPBRD_MOUNTED_NR; id++)
	{
		StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(EXPBRD_ID(id));
		MotorParameterDataSingle = MotorParameterDataGlobal+(id*L6470DAISYCHAINSIZE);
		StepperMotorBoardHandle->Config(MotorParameterDataSingle);
	}

#ifdef NUCLEO_USE_USART
	USART_Transmit(&huart2, (uint8_t *)"Custom values for registers:\r\n");
	USART_PrintAllRegisterValues();
#endif

	/****************************************************************************/

	MovementPerRevolution = MPR_1;
	for (board = EXPBRD_ID(0); board <= EXPBRD_ID(EXPBRD_MOUNTED_NR-1); board++)
	{
		StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(board);

		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Get the parameters for the motor connected with the actual stepper motor driver of the actual stepper motor expansion board */
			MotorParameterDataSingle = MotorParameterDataGlobal+((board*L6470DAISYCHAINSIZE)+device);
			Step = ((uint32_t)MotorParameterDataSingle->fullstepsperrevolution * usrPow(2, MotorParameterDataSingle->step_sel)) / MovementPerRevolution;

			for (i=0; i<MovementPerRevolution; i++)
			{
				StepperMotorBoardHandle->Command->Move(board, device, L6470_DIR_FWD_ID, Step);
				while(StepperMotorBoardHandle->Command->CheckStatusRegisterFlag(board, device, BUSY_ID) == 0);
				HAL_Delay(DELAY_1);
			}
		}
	}

	HAL_Delay(DELAY_2);

	for (board = EXPBRD_ID(0); board <= EXPBRD_ID(EXPBRD_MOUNTED_NR-1); board++)
	{

		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Get the parameters for the motor connected with the actual stepper motor driver of the actual stepper motor expansion board */
			MotorParameterDataSingle = MotorParameterDataGlobal+((board*L6470DAISYCHAINSIZE)+device);

			/* Set Speed */
			Speed = Step_s_2_Speed(MotorParameterDataSingle->speed);
			Speed = 6000;

			/* Prepare the stepper driver to be ready to perform a command */
			StepperMotorBoardHandle->StepperMotorDriverHandle[device]->Command->PrepareRun(device, L6470_DIR_FWD_ID, Speed);
		}

		StepperMotorBoardHandle->Command->PerformPreparedApplicationCommand();
	}

	HAL_Delay(DELAY_3);

	for (board = EXPBRD_ID(0); board <= EXPBRD_ID(EXPBRD_MOUNTED_NR-1); board++)
	{

		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Prepare the stepper driver to be ready to perform a command */
			StepperMotorBoardHandle->StepperMotorDriverHandle[device]->Command->PrepareHardStop(device);
		}

		StepperMotorBoardHandle->Command->PerformPreparedApplicationCommand();
	}

	MovementPerRevolution = MPR_2;
	for (board = EXPBRD_ID(0); board <= EXPBRD_ID(EXPBRD_MOUNTED_NR-1); board++)
	{
		StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(board);

		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Get the parameters for the motor connected with the actual stepper motor driver of the actual stepper motor expansion board */
			MotorParameterDataSingle = MotorParameterDataGlobal+((board*L6470DAISYCHAINSIZE)+device);
			Step = ((uint32_t)MotorParameterDataSingle->fullstepsperrevolution * usrPow(2, MotorParameterDataSingle->step_sel)) / MovementPerRevolution;

			for (i=0; i<MovementPerRevolution; i++)
			{
				StepperMotorBoardHandle->Command->Move(board, device, L6470_DIR_FWD_ID, Step);
				while(StepperMotorBoardHandle->Command->CheckStatusRegisterFlag(board, device, BUSY_ID) == 0);
				HAL_Delay(DELAY_1);
			}
		}
	}

	for (board = EXPBRD_ID(0); board <= EXPBRD_ID(EXPBRD_MOUNTED_NR-1); board++)
	{

		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Prepare the stepper driver to be ready to perform a command */
			StepperMotorBoardHandle->StepperMotorDriverHandle[device]->Command->PrepareHardHiZ(device);
		}

		StepperMotorBoardHandle->Command->PerformPreparedApplicationCommand();
	}

	/* Switch on the user LED */
	// BSP_LED_On(LED2);
}

void MicrosteppingMotor_Example_02(void)
{
#define MPR_1     4			  //!< Motor Movements Per Revolution 1st option
#define MPR_2     8			  //!< Motor Movements Per Revolution 2nd option
#define DELAY_1   100		//!< Delay time 1st option
#define DELAY_2   250		//!< Delay time 2nd option
#define DELAY_3   60000   //!< Delay time 3rd option

	uint32_t Step;
	uint32_t Speed, SpeedMax;
	uint8_t MovementPerRevolution;
	uint8_t i;
	uint8_t board, device;

	uint8_t id;

	StepperMotorBoardHandle_t *StepperMotorBoardHandle;
	MotorParameterData_t *MotorParameterDataGlobal, *MotorParameterDataSingle;

#ifdef NUCLEO_USE_USART
	USART_Transmit(&huart2, (uint8_t *)"Initial values for registers:\r\n");
	USART_PrintAllRegisterValues();
#endif

	/* Setup each X-NUCLEO-IHM02A1 Expansion Board ******************************/

	/* Get the parameters for the motor connected with the 1st stepper motor driver of the 1st stepper motor expansion board */
	MotorParameterDataGlobal = GetMotorParameterInitData();

	for (id = 0; id < EXPBRD_MOUNTED_NR; id++)
	{
		StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(EXPBRD_ID(id));
		MotorParameterDataSingle = MotorParameterDataGlobal+(id*L6470DAISYCHAINSIZE);
		StepperMotorBoardHandle->Config(MotorParameterDataSingle);
	}

#ifdef NUCLEO_USE_USART
	USART_Transmit(&huart2, (uint8_t *)"Custom values for registers:\r\n");
	USART_PrintAllRegisterValues();
#endif

	/****************************************************************************/
	for(Speed = 100; Speed<250000; Speed *= 1.1)
	{
		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Get the parameters for the motor connected with the actual stepper motor driver of the actual stepper motor expansion board */
			MotorParameterDataSingle = MotorParameterDataGlobal+((board*L6470DAISYCHAINSIZE)+device);

			/* Prepare the stepper driver to be ready to perform a command */
			StepperMotorBoardHandle->StepperMotorDriverHandle[device]->Command->PrepareRun(device, L6470_DIR_FWD_ID, Speed);
		}

		StepperMotorBoardHandle->Command->PerformPreparedApplicationCommand();

		HAL_Delay(500);

	}

	HAL_Delay(5000);
	SpeedMax = Speed;

	for(Speed = SpeedMax; Speed>100; Speed *= 0.9)
	{
		for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
		{
			/* Get the parameters for the motor connected with the actual stepper motor driver of the actual stepper motor expansion board */
			MotorParameterDataSingle = MotorParameterDataGlobal+((board*L6470DAISYCHAINSIZE)+device);

			/* Prepare the stepper driver to be ready to perform a command */
			StepperMotorBoardHandle->StepperMotorDriverHandle[device]->Command->PrepareRun(device, L6470_DIR_FWD_ID, Speed);
		}

		StepperMotorBoardHandle->Command->PerformPreparedApplicationCommand();

		HAL_Delay(500);

	}
	HAL_Delay(5000);
#if 0
	for (device = L6470_ID(0); device <= L6470_ID(L6470DAISYCHAINSIZE-1); device++)
	{
		/* Prepare the stepper driver to be ready to perform a command */
		StepperMotorBoardHandle->StepperMotorDriverHandle[device]->Command->PrepareHardStop(device);
	}

	StepperMotorBoardHandle->Command->PerformPreparedApplicationCommand();
#endif

	/* Switch on the user LED */
	// BSP_LED_On(LED2);
}
void MicrosteppingMotor_Example_03(void)
{
#define MPR_1     4			  //!< Motor Movements Per Revolution 1st option
#define MPR_2     8			  //!< Motor Movements Per Revolution 2nd option
#define DELAY_1   100		//!< Delay time 1st option
#define DELAY_2   250		//!< Delay time 2nd option
#define DELAY_3   60000   //!< Delay time 3rd option

	uint32_t Step;
	uint32_t Speed, SpeedMax;
	//uint8_t MovementPerRevolution;
	uint8_t i;
	//uint8_t board, device;

	uint8_t id;

	uint8_t bool = 0;

	StepperMotorBoardHandle_t *StepperMotorBoardHandle;
	MotorParameterData_t *MotorParameterDataGlobal, *MotorParameterDataSingle;

	MotorParameterDataGlobal = GetMotorParameterInitData();

	for (id = 0; id < EXPBRD_MOUNTED_NR; id++)
	{
		StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(EXPBRD_ID(id));
		MotorParameterDataSingle = MotorParameterDataGlobal+(id*L6470DAISYCHAINSIZE);
		StepperMotorBoardHandle->Config(MotorParameterDataSingle);
	}

	StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(0);
 // /6 et 25000  /192 et 50000
	Step = 200 * 128 /6;
	Speed = 50000;

	StepperMotorBoardHandle->Command->SetParam(0,0,L6470_SPEED_ID ,Speed);
	StepperMotorBoardHandle->Command->SetParam(0,0,L6470_STEP_MODE_ID ,MICROSTEP_1_128);
	StepperMotorBoardHandle->Command->SetParam(0,0,L6470_ACC_ID,800);
	StepperMotorBoardHandle->Command->SetParam(0,0,L6470_DEC_ID,800);
	StepperMotorBoardHandle->Command->SetParam(0,0,L6470_MAX_SPEED_ID,3200);


	StepperMotorBoardHandle->Command->SetParam(0,1,L6470_SPEED_ID ,Speed);
	StepperMotorBoardHandle->Command->SetParam(0,1,L6470_STEP_MODE_ID ,MICROSTEP_1_128);
	StepperMotorBoardHandle->Command->SetParam(0,1,L6470_ACC_ID,800);
	StepperMotorBoardHandle->Command->SetParam(0,1,L6470_DEC_ID,800);
	StepperMotorBoardHandle->Command->SetParam(0,1,L6470_MAX_SPEED_ID,3200);

	while(1)
	{
		if((bool =! bool)) {
			StepperMotorBoardHandle->Command->Move(0,0,L6470_DIR_FWD_ID, Step);
			StepperMotorBoardHandle->Command->Move(0,1,L6470_DIR_FWD_ID, Step);
		}
		else
		{
			StepperMotorBoardHandle->Command->Move(0,0,L6470_DIR_REV_ID, Step);
			StepperMotorBoardHandle->Command->Move(0,1,L6470_DIR_REV_ID, Step);
		}
		while(
				StepperMotorBoardHandle->Command->CheckStatusRegisterFlag(0, 0, BUSY_ID) == 0 ||
				StepperMotorBoardHandle->Command->CheckStatusRegisterFlag(0, 1, BUSY_ID) == 0
		);
	}
}

/**
  * @brief  DÃ©mo : Vitesse Maximale avec passage automatique en Full Step
  * Compatible avec les cartes X-NUCLEO-IHM02A1
  */
void Demo_MaxSpeed_FullStep(void)
{
  // 1. CIBLE : 200 000 est proche de la limite absolue du chip L6470 (~250k)
  // Si le moteur dÃ©croche (sifflement aigu), c'est que ton 12V ne suffit pas.
  // Baisse alors Ã  150 000.
  uint32_t MyTargetSpeed = 250000;

  uint32_t MyAcc = 2000; // AccÃ©lÃ©ration trÃ¨s vive
  uint32_t MyDec = 2000;

  StepperMotorBoardHandle_t *StepperMotorBoardHandle;
  MotorParameterData_t *MotorParameterDataGlobal, *MotorParameterDataSingle;
  uint8_t deviceId = 0;

  StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(EXPBRD_ID(0));
  MotorParameterDataGlobal = GetMotorParameterInitData();
  MotorParameterDataSingle = MotorParameterDataGlobal + (0 * L6470DAISYCHAINSIZE);

  // --- CONFIGURATION ---
  MotorParameterDataSingle->motorvoltage = 12.0;
  MotorParameterDataSingle->fullstepsperrevolution = 200;
  MotorParameterDataSingle->phasecurrent = 1.0;
  MotorParameterDataSingle->phasevoltage = 2.5;

  MotorParameterDataSingle->speed = 0.0;
  MotorParameterDataSingle->acc = MyAcc;
  MotorParameterDataSingle->dec = MyDec;
  MotorParameterDataSingle->minspeed = 0.0;

  // On met une valeur haute ici pour la structure...
  MotorParameterDataSingle->maxspeed = 1000000.0;

  // TURBO : Passage en Full Step trÃ¨s tÃ´t (dÃ¨s 3 tours/sec)
  MotorParameterDataSingle->fsspd = 15000.0;

  // PATATE : Tensions au max (Vital pour compenser le 12V)
  MotorParameterDataSingle->kvalhold = 15.0;
  MotorParameterDataSingle->kvalrun = 128.0; // On demande >100% pour saturer
  MotorParameterDataSingle->kvalacc = 128.0;
  MotorParameterDataSingle->kvaldec = 128.0;

  MotorParameterDataSingle->step_sel = 4;

  MotorParameterDataSingle->alarmen = L6470_OVERCURRENT | L6470_THERMAL_SHUTDOWN;

  StepperMotorBoardHandle->Config(MotorParameterDataSingle);

  // --- FORCE BRUTE : On Ã©crase le registre MAX_SPEED manuellement ---
  // 0x1AF est l'adresse du registre MAX_SPEED sur le L6470 (parfois 0x07 selon doc)
  // L'ID utilisÃ© par la lib est L6470_MAX_SPEED_ID
  // La valeur 0x3FF (1023) est le maximum possible sur 10 bits.
  StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_MAX_SPEED_ID, 0x3FF);

  while(1)
  {
    // Run
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->Run(deviceId, L6470_DIR_FWD_ID, MyTargetSpeed);

    // Attente (temps d'accÃ©lÃ©ration + temps de rotation)
    HAL_Delay(25000);

    // Stop
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SoftStop(deviceId);

    // Attente arrÃªt (Lecture registre STATUS, bit BUSY)
    uint16_t status;
    do
    {
        status = StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->GetStatus(deviceId);
        HAL_Delay(1);
    }
    while ((status & 0x0002) == 0);

    HAL_Delay(1000);
  }
}

void Demo_Smooth_To_Fast(void)
{
  /* --- REGLAGES --- */
  // On dÃ©marre trÃ¨s fin (1/128 de pas !)
  // C'est le maximum de prÃ©cision du L6470.
  // Code registre pour 1/128 = 7 (STEP_SEL_1_128)
  uint8_t  MicroStepMode = 7;

  // Vitesse cible (Haute vitesse)
  uint32_t TargetSpeed = 100000;

  // Seuil de transition :
  // En dessous de 10 000 pas/s : on est en 1/128 (Hyper fluide)
  // Au dessus : on passe en Full Step (Mode "Brut" pour la vitesse)
  float SwitchThreshold = 10000.0;

  /* --- INIT --- */
  StepperMotorBoardHandle_t *StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(EXPBRD_ID(0));
  MotorParameterData_t *MotorParameterDataGlobal = GetMotorParameterInitData();
  MotorParameterData_t *MotorParameterDataSingle = MotorParameterDataGlobal + (0 * L6470DAISYCHAINSIZE);
  uint8_t deviceId = 0;

  // Reset Hardware
  StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->ResetDevice(deviceId);
  HAL_Delay(100);

  /* --- CONFIGURATION --- */
  MotorParameterDataSingle->motorvoltage = 12.0;
  MotorParameterDataSingle->fullstepsperrevolution = 200;
  MotorParameterDataSingle->phasecurrent = 1.0;
  MotorParameterDataSingle->phasevoltage = 2.5;

  MotorParameterDataSingle->speed = 0.0;
  // AccÃ©lÃ©ration douce pour profiter du microstepping
  MotorParameterDataSingle->acc = 1000;
  MotorParameterDataSingle->dec = 1000;
  MotorParameterDataSingle->minspeed = 0.0;
  MotorParameterDataSingle->maxspeed = 100000.0;

  // LE SECRET EST ICI :
  MotorParameterDataSingle->fsspd = SwitchThreshold;
  MotorParameterDataSingle->step_sel = MicroStepMode; // 1/128e de pas

  // On compense la perte de couple du 1/128 par plus de tension
  MotorParameterDataSingle->kvalhold = 10.0;
  MotorParameterDataSingle->kvalrun = 120.0;
  MotorParameterDataSingle->kvalacc = 120.0;
  MotorParameterDataSingle->kvaldec = 120.0;

  MotorParameterDataSingle->ocdth = 15; // Max courant
  MotorParameterDataSingle->alarmen = L6470_OVERCURRENT | L6470_THERMAL_SHUTDOWN;

  StepperMotorBoardHandle->Config(MotorParameterDataSingle);

  while(1)
  {
    // On lance le mouvement
    // Le driver va gÃ©rer tout seul :
    // 0 -> 10000 (en 1/128e de pas, ultra doux)
    // 10000 -> 80000 (en Full Step, puissant)
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->Run(deviceId, L6470_DIR_FWD_ID, TargetSpeed);

    HAL_Delay(8000);

    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SoftStop(deviceId);

    // Attente arrÃªt
    uint16_t status;
    do {
        status = StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->GetStatus(deviceId);
        HAL_Delay(1);
    } while ((status & 0x0002) == 0);

    HAL_Delay(2000);
  }
}


void Demo_GearBox_Acceleration(void)
{
  /* --- CONFIGURATION DES RAPPORTS --- */
  uint32_t Speed_Gear1 = 10000;
  uint8_t  Kval_Gear1  = 70;

  uint32_t Speed_Gear2 = 40000;
  uint8_t  Kval_Gear2  = 120;

  uint32_t Speed_Gear3 = 250000;
  uint8_t  Kval_Gear3  = 255;

  /* --- INIT --- */
  StepperMotorBoardHandle_t *StepperMotorBoardHandle;
  MotorParameterData_t *MotorParameterDataGlobal, *MotorParameterDataSingle;
  uint8_t deviceId = 0;

  StepperMotorBoardHandle = BSP_GetExpansionBoardHandle(EXPBRD_ID(0));
  MotorParameterDataGlobal = GetMotorParameterInitData();
  MotorParameterDataSingle = MotorParameterDataGlobal + (0 * L6470DAISYCHAINSIZE);

  // Reset
  StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->ResetDevice(deviceId);
  HAL_Delay(100);

  /* --- CONFIGURATION --- */
  MotorParameterDataSingle->motorvoltage = 12.0;
  MotorParameterDataSingle->fullstepsperrevolution = 200;
  MotorParameterDataSingle->phasecurrent = 1.0;
  MotorParameterDataSingle->phasevoltage = 2.5;

  MotorParameterDataSingle->speed = 0.0;
  MotorParameterDataSingle->acc = 1500;
  MotorParameterDataSingle->dec = 1500;
  MotorParameterDataSingle->minspeed = 0.0;
  MotorParameterDataSingle->maxspeed = 1000000.0;

  MotorParameterDataSingle->fsspd = 45000.0; // Pas de Turbo auto

  MotorParameterDataSingle->kvalhold = 10.0;
  MotorParameterDataSingle->kvalrun = Kval_Gear1;
  MotorParameterDataSingle->kvalacc = Kval_Gear1;
  MotorParameterDataSingle->kvaldec = Kval_Gear1;

  MotorParameterDataSingle->step_sel = 4; // 1/16 step

  // CORRECTION 1 & 2 : Syntaxe OCD (Over Current)
  // On utilise 'ocdth' (sans underscore)
  // On utilise la valeur brute 8 (qui vaut 3375mA) ou 10 (4125mA) pour Ãªtre tranquille
  MotorParameterDataSingle->ocdth = 8;

  MotorParameterDataSingle->alarmen = L6470_OVERCURRENT | L6470_THERMAL_SHUTDOWN;

  StepperMotorBoardHandle->Config(MotorParameterDataSingle);

  while(1)
  {
    /* === VITESSE 1 === */
    // Utilisation des IDs standard L6470_KVAL_...
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_KVAL_RUN_ID, Kval_Gear1);
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_KVAL_ACC_ID, Kval_Gear1);

    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->Run(deviceId, L6470_DIR_FWD_ID, Speed_Gear1);
    HAL_Delay(3000);

    /* === VITESSE 2 === */
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_KVAL_RUN_ID, Kval_Gear2);
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_KVAL_ACC_ID, Kval_Gear2);

    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->Run(deviceId, L6470_DIR_FWD_ID, Speed_Gear2);
    HAL_Delay(3000);

    /* === VITESSE 3 === */
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_KVAL_RUN_ID, Kval_Gear3);
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SetParam(deviceId, L6470_KVAL_ACC_ID, Kval_Gear3);

    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->Run(deviceId, L6470_DIR_FWD_ID, Speed_Gear3);
    HAL_Delay(5000);

    /* === ARRET === */
    StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->SoftStop(deviceId);

    uint16_t status;
    do
    {
        status = StepperMotorBoardHandle->StepperMotorDriverHandle[deviceId]->Command->GetStatus(deviceId);
        HAL_Delay(1);
    }
    while ((status & 0x0002) == 0);

    HAL_Delay(2000);
  }
}

uint16_t BSP_ST1S14_PGOOD(void)
{
#ifdef USE_ST1S14_PGOOD
	HAL_ADC_Start(&HADC);
	HAL_ADC_PollForConversion(&HADC, 100);

	return HAL_ADC_GetValue(&HADC);
#else
	return 0;
#endif
}

/**
 * @brief  Calculates the power of a number.
 * @param  base      the base
 * @param  exponent  the exponent
 * @retval power     the result as (base^exponent)
 * @note   There is not OVF control.
 */
uint32_t usrPow(uint8_t base, uint8_t exponent)
{
	uint8_t i;
	uint32_t power = 1;

	for (i=0; i<exponent; i++)
		power *= base;

	return power;
}

/**
 * @brief  EXTI line detection callbacks.
 * @param  GPIO_Pin: Specifies the port pin connected to corresponding EXTI line.
 * @retval None
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	switch (GPIO_Pin)
	{
	case GPIO_PIN_13:
		BSP_EmergencyStop();
		break;
	case L6470_nBUSY_SYNC_GPIO_PIN:
		BSP_L6470_BusySynchEventManager();
		break;
	case L6470_nFLAG_GPIO_PIN:
		BSP_L6470_FlagEventManager();
		break;
	}
}

/**
 * @}
 */ /* End of ExamplePrivateFunctions */

/**
 * @}
 */ /* End of Example */

/**
 * @}
 */ /* End of MicrosteppingMotor_Example */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
