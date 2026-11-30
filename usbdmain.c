/*----------------------------------------------------------------------------
 * Name:    usbmain.c
 * Purpose: USB Audio Class Demo
 * Version: V1.20
 *----------------------------------------------------------------------------
 *      This software is supplied "AS IS" without any warranties, express,
 *      implied or statutory, including but not limited to the implied
 *      warranties of fitness for purpose, satisfactory quality and
 *      noninfringement. Keil extends you a royalty-free right to reproduce
 *      and distribute executable files created using this software for use
 *      on NXP Semiconductors LPC microcontroller devices only. Nothing else 
 *      gives you the right to use this software.
 *
 * Copyright (c) 2009 Keil - An ARM Company. All rights reserved.
 *---------------------------------------------------------------------------*/

#include "LPC17xx.h"                        /* LPC17xx definitions */
#include "type.h"

#include "usb.h"
#include "usbcfg.h"
#include "usbhw.h"
#include "usbcore.h"
#include "usbaudio.h"

#include "GLCD.h"
#include "Gallery.h"
#include "Ekans.h"

/* First-iteration joystick controls (active-low inputs on P1.24/P1.20).
 * RIGHT = connect/reconnect; CENTER = disconnect.
 * This version starts connected to preserve the original demo behavior.
 */
#define JOY_CENTER (1UL << 20)
#define JOY_UP     (1UL << 23)
#define JOY_RIGHT  (1UL << 24)
#define JOY_DOWN   (1UL << 25)
#define JOY_LEFT   (1UL << 26)

#define JOY_MASK (JOY_CENTER | JOY_UP | JOY_RIGHT | JOY_DOWN | JOY_LEFT)

/* Observable in the Keil Watch window.
 * audio_connected is the REQUESTED software state, not proof of host enumeration.
 */
volatile uint32_t audio_connected = 0U;
volatile uint32_t audio_enter_count = 0U;
volatile uint32_t audio_exit_count = 0U;

static void Joystick_Init(void)
{
    /* Configure P1.20, P1.23, P1.24, P1.25, P1.26 as GPIO */
    LPC_PINCON->PINSEL3 &= ~(
        (3UL << 8)  |  /* P1.20 */
        (3UL << 14) |  /* P1.23 */
        (3UL << 16) |  /* P1.24 */
        (3UL << 18) |  /* P1.25 */
        (3UL << 20)    /* P1.26 */
    );

    /* Enable internal pull-up resistors */
    LPC_PINCON->PINMODE3 &= ~(
        (3UL << 8)  |
        (3UL << 14) |
        (3UL << 16) |
        (3UL << 18) |
        (3UL << 20)
    );

    LPC_GPIO1->FIODIR &= ~JOY_MASK;
}
/* Return exactly one key event after release.
 * Simple blocking debounce, adequate for this standalone experiment.
 */
static uint32_t Joystick_Read(void)
{
  uint32_t key;
  volatile uint32_t i;

  key = (~LPC_GPIO1->FIOPIN) & JOY_MASK;
  if (key == 0U) return 0U;

  for (i = 0U; i < 100000U; i++) { }
  key &= (~LPC_GPIO1->FIOPIN) & JOY_MASK;
  if (key == 0U) return 0U;

  while ((LPC_GPIO1->FIOPIN & JOY_MASK) != JOY_MASK) { }
  return key;
}


extern  void SystemClockUpdate(void);
extern uint32_t SystemFrequency;  
uint8_t  Mute;                                 /* Mute State */
uint32_t Volume;                               /* Volume Level */

#if USB_DMA
uint32_t *InfoBuf = (uint32_t *)(DMA_BUF_ADR);
short *DataBuf = (short *)(DMA_BUF_ADR + 4*P_C);
#else
uint32_t InfoBuf[P_C];
short DataBuf[B_S];                         /* Data Buffer */
#endif

uint16_t  DataOut;                              /* Data Out Index */
uint16_t  DataIn;                               /* Data In Index */

uint8_t   DataRun;                              /* Data Stream Run State */
uint16_t  PotVal;                               /* Potenciometer Value */
uint32_t  VUM;                                  /* VU Meter */
volatile uint32_t  Tick;                                 /* Time Tick */


/*
 * Get Potenciometer Value
 */

void get_potval (void) {
  uint32_t val;

  LPC_ADC->CR |= 0x01000000;              /* Start A/D Conversion */
  do {
    val = LPC_ADC->GDR;                   /* Read A/D Data Register */
  } while ((val & 0x80000000) == 0);      /* Wait for end of A/D Conversion */
  LPC_ADC->CR &= ~0x01000000;             /* Stop A/D Conversion */
  PotVal = ((val >> 8) & 0xF8) +          /* Extract Potenciometer Value */
           ((val >> 7) & 0x08);
}


/*
 * Timer Counter 0 Interrupt Service Routine
 *   executed each 31.25us (32kHz frequency)
 */

void TIMER0_IRQHandler(void) 
{
  long  val;
  uint32_t cnt;

  if (DataRun) {                            /* Data Stream is running */
    val = DataBuf[DataOut];                 /* Get Audio Sample */
    cnt = (DataIn - DataOut) & (B_S - 1);   /* Buffer Data Count */
    if (cnt == (B_S - P_C*P_S)) {           /* Too much Data in Buffer */
      DataOut++;                            /* Skip one Sample */
    }
    if (cnt > (P_C*P_S)) {                  /* Still enough Data in Buffer */
      DataOut++;                            /* Update Data Out Index */
    }
    DataOut &= B_S - 1;                     /* Adjust Buffer Out Index */
    if (val < 0) VUM -= val;                /* Accumulate Neg Value */
    else         VUM += val;                /* Accumulate Pos Value */
    val  *= Volume;                         /* Apply Volume Level */
    val >>= 16;                             /* Adjust Value */
    val  += 0x8000;                         /* Add Bias */
    val  &= 0xFFFF;                         /* Mask Value */
  } else {
    val = 0x8000;                           /* DAC Middle Point */
  }

  if (Mute) {
    val = 0x8000;                           /* DAC Middle Point */
  }

  LPC_DAC->CR = val & 0xFFC0;             /* Set Speaker Output */

  if ((Tick++ & 0x03FF) == 0) {             /* On every 1024th Tick */
    get_potval();                           /* Get Potenciometer Value */
    if (VolCur == 0x8000) {                 /* Check for Minimum Level */
      Volume = 0;                           /* No Sound */
    } else {
      Volume = VolCur * PotVal;             /* Chained Volume Level */
    }
    val = VUM >> 20;                        /* Scale Accumulated Value */
    VUM = 0;                                /* Clear VUM */
    if (val > 7) val = 7;                   /* Limit Value */
  }

  LPC_TIM0->IR = 1;                         /* Clear Interrupt Flag */
}
//LCD intializer function 
static void AudioScreen_Init(void)
{
    GLCD_Init();
    GLCD_Clear(Black);

    GLCD_SetBackColor(Black);
    GLCD_SetTextColor(White);

    GLCD_DisplayString(
        0, 0, 1, (unsigned char *)"USB AUDIO PLAYER"
    );

    GLCD_DisplayString(
        7, 0, 1, (unsigned char *)"CENTER: Disconnect"
    );

    GLCD_DisplayString(
        8, 0, 1, (unsigned char *)"RIGHT: Reconnect"
    );

    GLCD_DisplayString(
        9, 0, 1, (unsigned char *)"LEFT: Menu"
    );
}

static void AudioScreen_Update(void)
{
    unsigned int bar_value;

    GLCD_SetBackColor(Black);

    /* Report USB host configuration */
    if (!audio_connected) {
        GLCD_SetTextColor(Red);
        GLCD_DisplayString(
            2, 0, 1,
            (unsigned char *)"USB: DISCONNECTED"
        );
    }
    else if (USB_Configuration == 0U) {
        GLCD_SetTextColor(Yellow);
        GLCD_DisplayString(
            2, 0, 1,
            (unsigned char *)"USB: CONNECTING  "
        );
    }
    else {
        GLCD_SetTextColor(Green);
        GLCD_DisplayString(
            2, 0, 1,
            (unsigned char *)"USB: CONNECTED   "
        );
    }

    /* Report audio stream activity */
    if (audio_connected &&
        USB_Configuration &&
        DataRun &&
        !Mute) {

        GLCD_SetTextColor(Green);
        GLCD_DisplayString(
            3, 0, 1,
            (unsigned char *)"AUDIO: STREAMING "
        );
    }
    else {
        GLCD_SetTextColor(White);
        GLCD_DisplayString(
            3, 0, 1,
            (unsigned char *)"AUDIO: INACTIVE  "
        );
    }

    /* Volume bar, scaled to GLCD_Bargraph's 0-1024 range */
    bar_value = (unsigned int)PotVal * 4U;

    GLCD_SetTextColor(White);
    GLCD_DisplayString(
        5, 0, 1,
        (unsigned char *)"POT VOLUME"
    );

    GLCD_SetTextColor(Cyan);
    GLCD_Bargraph(
        10, 150, 280, 16, bar_value
    );
}
#define MENU_ITEMS 3

static unsigned int menu_selection = 0U;

static void Menu_Draw(void)
{
    GLCD_Clear(Black);

    GLCD_SetBackColor(Black);
    GLCD_SetTextColor(Cyan);

    GLCD_DisplayString(
        0, 0, 1,
        (unsigned char *)"MEDIA CENTER"
    );

    GLCD_SetTextColor(White);

    GLCD_DisplayString(
        2, 0, 1,
        (unsigned char *)"  Photo Gallery"
    );

    GLCD_DisplayString(
        4, 0, 1,
        (unsigned char *)"  USB Audio Player"
    );

    GLCD_DisplayString(
        6, 0, 1,
        (unsigned char *)"  Ekans"
    );

    /* Highlight currently selected item */
    GLCD_SetTextColor(Yellow);

    if (menu_selection == 0U)
    {
        GLCD_DisplayString(
            2, 0, 1,
            (unsigned char *)"> Photo Gallery"
        );
    }
    else if (menu_selection == 1U)
    {
        GLCD_DisplayString(
            4, 0, 1,
            (unsigned char *)"> USB Audio Player"
        );
    }
    else
    {
        GLCD_DisplayString(
            6, 0, 1,
            (unsigned char *)"> Ekans"
        );
    }

    GLCD_SetTextColor(White);

    GLCD_DisplayString(
        9, 0, 1,
        (unsigned char *)"UP/DOWN: Navigate"
    );
}
static void Placeholder_Run(
    const unsigned char *title
)
{
    uint32_t key;

    GLCD_Clear(Black);
    GLCD_SetBackColor(Black);

    GLCD_SetTextColor(Cyan);
    GLCD_DisplayString(
        1, 0, 1, (unsigned char *)title
    );

    GLCD_SetTextColor(White);
    GLCD_DisplayString(
        4, 0, 1,
        (unsigned char *)"Coming Soon"
    );

    GLCD_DisplayString(
        8, 0, 1,
        (unsigned char *)"CENTER: Exit"
    );

    while (1)
    {
        key = Joystick_Read();

        if (key & JOY_CENTER)
        {
            return;
        }
    }
}
static void Audio_Run(void)
{
    uint32_t key;
    uint32_t last_lcd_update;

    /* Enter audio mode */
    DataRun = 0U;
    Mute = 0U;

    AudioScreen_Init();

    USB_Connect(TRUE);
    audio_connected = 1U;
    audio_enter_count++;

    AudioScreen_Update();
    last_lcd_update = Tick;

    while (1)
    {
        key = Joystick_Read();

        /* CENTER: Disconnect, but remain in Audio mode */
        if ((key & JOY_CENTER) && audio_connected)
        {
            Mute = 1U;
            DataRun = 0U;
            LPC_DAC->CR = 0x00008000;

            USB_Connect(FALSE);
            audio_connected = 0U;
            audio_exit_count++;

            AudioScreen_Update();
        }

        /* RIGHT: Reconnect */
        else if ((key & JOY_RIGHT) && !audio_connected)
        {
            DataRun = 0U;
            Mute = 0U;

            USB_Connect(TRUE);
            audio_connected = 1U;
            audio_enter_count++;

            AudioScreen_Update();
        }

        /* LEFT: Disconnect and return to menu */
        else if (key & JOY_LEFT)
        {
            Mute = 1U;
            DataRun = 0U;
            LPC_DAC->CR = 0x00008000;

            if (audio_connected)
            {
                USB_Connect(FALSE);
                audio_connected = 0U;
                audio_exit_count++;
            }

            return;
        }

        /* Periodic LCD status update */
        if ((uint32_t)(Tick - last_lcd_update) >= 8000U)
        {
            last_lcd_update = Tick;
            AudioScreen_Update();
        }
    }
}
/*****************************************************************************
**   Main Function  main()
******************************************************************************/
int main (void)
{
  volatile uint32_t pclkdiv, pclk;
	uint32_t last_lcd_update = 0U;

  /* SystemClockUpdate() updates the SystemFrequency variable */
  SystemClockUpdate();

  LPC_PINCON->PINSEL1 &=~((0x03<<18)|(0x03<<20));  
  /* P0.25, A0.0, function 01, P0.26 AOUT, function 10 */
  LPC_PINCON->PINSEL1 |= ((0x01<<18)|(0x02<<20));

  /* Enable CLOCK into ADC controller */
  LPC_SC->PCONP |= (1 << 12);

  LPC_ADC->CR = 0x00200E04;		/* ADC: 10-bit AIN2 @ 4MHz */
  LPC_DAC->CR = 0x00008000;		/* DAC Output set to Middle Point */

  /* By default, the PCLKSELx value is zero, thus, the PCLK for
  all the peripherals is 1/4 of the SystemFrequency. */
  /* Bit 2~3 is for TIMER0 */
  pclkdiv = (LPC_SC->PCLKSEL0 >> 2) & 0x03;
  switch ( pclkdiv )
  {
	case 0x00:
	default:
	  pclk = SystemFrequency/4;
	break;
	case 0x01:
	  pclk = SystemFrequency;
	break; 
	case 0x02:
	  pclk = SystemFrequency/2;
	break; 
	case 0x03:
	  pclk = SystemFrequency/8;
	break;
  }

  LPC_TIM0->MR0 = pclk/DATA_FREQ - 1;	/* TC0 Match Value 0 */
  LPC_TIM0->MCR = 3;					/* TCO Interrupt and Reset on MR0 */
  LPC_TIM0->TCR = 1;					/* TC0 Enable */
  NVIC_EnableIRQ(TIMER0_IRQn);

Joystick_Init();

    /* Initialize LCD once */
    GLCD_Init();

    /* Initialize USB once, but remain disconnected */
    USB_Init();
    USB_Connect(FALSE);

    Mute = 1U;
    DataRun = 0U;
    audio_connected = 0U;

    /* Show main menu on startup */
    Menu_Draw();

    while (1)
    {
        uint32_t key = Joystick_Read();

        /* UP: Previous menu item */
        if (key & JOY_UP)
        {
            menu_selection =
                (menu_selection + MENU_ITEMS - 1U)
                % MENU_ITEMS;

            Menu_Draw();
        }

        /* DOWN: Next menu item */
        else if (key & JOY_DOWN)
        {
            menu_selection =
                (menu_selection + 1U) % MENU_ITEMS;

            Menu_Draw();
        }

        /* CENTER: Select menu item */
        else if (key & JOY_CENTER)
        {
            if (menu_selection == 0U)
            {
                Gallery_Run(Joystick_Read);
            }
            else if (menu_selection == 1U)
            {
                Audio_Run();
            }
            else
            {
                Ekans_Run();
            }

            /* Redraw menu after subsystem exits */
            Menu_Draw();
        }
    }
}
/******************************************************************************
**                            End Of File
******************************************************************************/