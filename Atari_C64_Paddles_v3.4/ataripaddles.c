/* "Atari" paddles to USB (Timer polling version)
 * Copyright (C) 2011-2026 Francis-Olivier Gradel, B.Eng., Retronic Design
 *
 * Using V-USB code from OBJECTIVE DEVELOPMENT Software GmbH. http://www.obdev.at/products/vusb/
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 *
 * The author may be contacted at info@retronicdesign.com
 * Note: If you have quirky responses, try contact cleaner in your pot! ;o)
 */
#include <avr/io.h>
#include <util/delay.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>
#include <string.h>
#include "usbconfig.h"
#include "ataripaddles.h"

#define SETUPDELAY 50	// Time to reset the capacitor back to GND
#ifdef Atari
	#define DIVIDER 6		// Divider of the read value to match with 0-255 (Atari Paddles 1Mohm)
#else //Commodore
	#define DIVIDER 3		// Divider of the read value to match with 0-255 (C64 Paddles 470Kohm)
#endif

static char atariPaddlesInit(void);
static void atariPaddlesUpdate(void);
static char atariPaddlesChanged(char id);
static char atariPaddlesBuildReport(unsigned char *reportBuffer, char id);
static void atariPaddlesTick(void);

static unsigned char button_state;
static unsigned char button_reported_state;

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 */
#define INPUT_MASK		0x0C
#define NUM_INPUTS		4
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned char lock_mask = 0;
static unsigned char lock_cnt[NUM_INPUTS];

/* ---- Mesure RC en arriere-plan (v3.4) --------------------------------------
 * Avant, Update() attendait la charge de chaque condensateur, l'un apres
 * l'autre: rien d'autre (boutons, usbPoll) ne se faisait pendant ce temps.
 * Maintenant chaque axe est independant:
 *  - Tick() decharge le condensateur, le relache et note TCNT1;
 *  - l'interruption de changement de broche note l'instant ou la broche
 *    remonte (t=RC, R etant la position du potentiometre);
 *  - Tick() convertit la duree en 0-255 et relance la mesure.
 * Le timer 1 tourne librement: un axe debranche ne ralentit pas l'autre.
 */
#define POT_TIMEOUT_TICKS	2300		/* ~1.37 s, juste avant que le timer 1 ne fasse un tour (1.4 s) */

static volatile unsigned char pot_pending = 0;	/* bit n = axe n en mesure */
static volatile unsigned int pot_start[2];
static volatile unsigned int pot_width[2];
static unsigned int pot_ticks[2];
static unsigned char pot_value[2] = {127, 127};		/* derniere valeur, 0-255 */
static unsigned char pot_reported[2] = {0, 0};		/* different: force un premier rapport */
static unsigned char pot_valid[2] = {0, 0};		/* 0 = aucune position precedente */

/* ---- Filtre des potentiometres (v3.4.1) ------------------------------------
 * La mesure d'un paddle n'est jamais parfaitement stable: piste usee, parasites
 * du secteur captes par la haute impedance, interruption USB au moment ou la
 * broche remonte. La position sautillait donc meme sans toucher au bouton.
 *  - un grand saut (JUMP) doit etre confirme par la mesure suivante: une mesure
 *    isolee aberrante est ignoree;
 *  - pot_trend est la moyenne SIGNEE des ecarts recents. Un tremblement va et
 *    vient: il s'annule et n'est presque pas suivi. Un vrai mouvement va
 *    toujours du meme cote: il s'accumule et est suivi completement a partir
 *    de FOLLOW;
 *  - la position envoyee ne change qu'apres avoir depasse sa limite de HOLD.
 * Encore trop nerveux: augmenter FOLLOW (4 -> 6). Trop mou: le diminuer.
 */
#define POT_UNIT	(DIVIDER*16U)		/* un pas (1/256) en 1/16 de tick de timer */
#define POT_FULL	(256U*DIVIDER-1)
#define POT_FOLLOW	(4*POT_UNIT)
#define POT_JUMP	(14*POT_UNIT)
#define POT_HOLD	(POT_UNIT+POT_UNIT/2)

static unsigned int pot_filt[2];		/* position filtree, 1/16 de tick */
static int pot_trend[2];				/* moyenne signee des ecarts, 1/16 de tick */
static unsigned char pot_pos[2];		/* 0-255, avant inversion */
static signed char pot_far[2];		/* sens du dernier grand saut */

static unsigned char potFilter(unsigned char axis, unsigned int v)
{
	unsigned int f = pot_filt[axis], mag, trend, low;
	unsigned char pos = pot_pos[axis];
	signed char side;

	if (v > POT_FULL)
		v = POT_FULL;
	v *= 16;

	if (!pot_valid[axis])		/* premiere mesure */
	{
		pot_valid[axis] = 1;
		pot_far[axis] = 0;
		pot_trend[axis] = 0;
		pot_filt[axis] = v;
		return pot_pos[axis] = v/POT_UNIT;
	}

	if (v > f) { side = 1; mag = v-f; }
	else { side = -1; mag = f-v; }

	if (mag >= POT_JUMP)
	{
		if (pot_far[axis] != side)
		{
			pot_far[axis] = side;		/* a confirmer */
			return pos;
		}
		pot_trend[axis] = 0;
		f = v;
	}
	else
	{
		pot_far[axis] = 0;
		pot_trend[axis] += (((side > 0) ? (int)mag : -(int)mag) - pot_trend[axis])/8;
		trend = (pot_trend[axis] < 0) ? -pot_trend[axis] : pot_trend[axis];

		low = mag/16;			/* suivi minimal */
		if (trend < POT_FOLLOW)
			mag = (unsigned long)mag*trend/POT_FOLLOW;
		if (mag < low)
			mag = low;
		f = (side > 0) ? f+mag : f-mag;
	}
	pot_filt[axis] = f;

	low = pos*POT_UNIT;
	if (f < POT_UNIT)
		pos = 0;
	else if (f >= 255U*POT_UNIT)
		pos = 255;
	else if (f + POT_HOLD < low || f >= low + POT_UNIT + POT_HOLD)
		pos = f/POT_UNIT;

	return pot_pos[axis] = pos;
}

/* A appeler interruptions masquees */
static inline void potEdge(unsigned char axis, unsigned int now)
{
	if (pot_pending & (1<<axis))
	{
		pot_width[axis] = now - pot_start[axis];
		pot_pending &= ~(1<<axis);
	}
}

static void atariPaddlesStartPot(unsigned char axis)
{
	unsigned char sreg;

	/* indivisible: le pilote USB modifie aussi DDRD dans son interruption */
	sreg = SREG;
	cli();
	if (axis == 0)
		DDRC |= (1<<PC0);	// Force port to ground (discharge capacitor)
	else
		DDRC |= (1<<PC1);
	SREG = sreg;

	_delay_us(SETUPDELAY);

	pot_ticks[axis] = 0;

	/* indivisible: quelques cycles seulement */
	sreg = SREG;
	cli();
	if (axis == 0)
		DDRC &= ~(1<<PC0);	// Put back port in read mode
	else
		DDRC &= ~(1<<PC1);
	pot_start[axis] = TCNT1;
	pot_pending |= (1<<axis);
	SREG = sreg;
}

static char atariPaddlesInit(void)
{
	/* PIN1 = PB0 = nc
	 * PIN2 = PB1 = nc
	 * PIN3 = PB2 = BUT0 (I,1)
	 * PIN4 = PB3 = BUT1 (I,1)
	 * PIN5 = PC1 = POT1 (I,0) PC3 = (I,0)
	 * PIN6 = PB4 = nc
	 * PIN7 = PB5 = VCC  (O,1)
	 * PIN8 = PD7 = GND  (O,0)
	 * PIN9 = PC0 = POT0 (I,0) PC2 = (I,0)
	 */
	
	DDRB &= ~((1<<PB2)|(1<<PB3));
	DDRB |= (1<<PB5);
	PORTB |= ((1<<PB2)|(1<<PB3)|(1<<PB5));

	DDRD |= ((1<<PD7));
	PORTD &= ~(1<<PD7);

	DDRC &= ~((1<<PC2)|(1<<PC3));
	PORTC &= ~((1<<PC2)|(1<<PC3));

	DDRC &= ~((1<<PC0)|(1<<PC1));
	PORTC &= ~((1<<PC0)|(1<<PC1));

	TCCR1B |= ((1<<CS12));// CPU/256 @ 12MHz = 46.875khz

	button_state=button_reported_state=0;
	memset(lock_cnt, 0, sizeof(lock_cnt));
	lock_mask = 0;

	/* Interruptions de changement de broche pour les deux axes */
	PCMSK1 |= ((1<<PCINT8)|(1<<PCINT9));	// PC0, PC1
	PCICR |= (1<<PCIE1);

	atariPaddlesStartPot(0);
	atariPaddlesStartPot(1);

	return 0;
}

/* Appelee a chaque tour de la boucle principale (quelques us) */
static void atariPaddlesUpdate(void)
{
	unsigned char diff, bit;
	unsigned char i;

	diff = ((PINB&((1<<PB2)|(1<<PB3))) ^ button_state) & INPUT_MASK & ~lock_mask;
	if (diff)
	{
		button_state ^= diff;		/* accepte le front tout de suite */
		lock_mask |= diff;
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
			if (diff & bit)
				lock_cnt[i] = DEBOUNCE_TICKS;
	}
}

/* Appelee a chaque tick du timer 2 */
static void atariPaddlesTick(void)
{
	unsigned char i, bit, sreg;

	/* Anti-rebond des boutons */
	if (lock_mask)
	{
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
		{
			if ((lock_mask & bit) && --lock_cnt[i] == 0)
				lock_mask &= ~bit;
		}
	}

	/* Potentiometres */
	for (i=0; i<2; i++)
	{
		if (pot_pending & (1<<i))
		{
			if (++pot_ticks[i] < POT_TIMEOUT_TICKS)
				continue;		/* mesure en cours */
			sreg = SREG;
			cli();		/* l'interruption de l'autre axe modifie aussi pot_pending */
			pot_pending &= ~(1<<i);
			SREG = sreg;
			pot_value[i] = 255-127;	// If disconnected, center paddle
			pot_valid[i] = 0;
		}
		else
		{
			// Calculate the channel value relative to a char (0-255)
			pot_value[i] = 255-potFilter(i, pot_width[i]);	// Invert value
		}
		atariPaddlesStartPot(i);
	}
}

static char atariPaddlesChanged(char id)
{
	return ((button_state != button_reported_state)||(pot_value[0] != pot_reported[0])||(pot_value[1] != pot_reported[1]));
}

#define REPORT_SIZE 3

static char atariPaddlesBuildReport(unsigned char *reportBuffer, char id)
{
	unsigned char tmp;

	if (reportBuffer)
	{
		tmp=~button_state;

		reportBuffer[0]=pot_value[0];
		reportBuffer[1]=pot_value[1];

		reportBuffer[2] = 0;
		if (tmp&(1<<PB2)) reportBuffer[2] |= 0x01;	
		if (tmp&(1<<PB3)) reportBuffer[2] |= 0x02;
	}

	button_reported_state=button_state;
	pot_reported[0]=pot_value[0];
	pot_reported[1]=pot_value[1];

	return REPORT_SIZE;
}

const char atariPaddles_usbHidReportDescriptor[] PROGMEM = {

	0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x05,                    // USAGE (Game Pad)
    0xa1, 0x01,                    // COLLECTION (Application)
    0xa1, 0x00,                    //   COLLECTION (Physical)
    0x05, 0x01,                    //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                    //     USAGE (X)
    0x09, 0x31,                    //     USAGE (Y)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,              //     LOGICAL_MAXIMUM (255)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x02,                    //     REPORT_COUNT (2)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
    0x05, 0x09,                    //     USAGE_PAGE (Button)
    0x19, 0x01,                    //     USAGE_MINIMUM (Button 1)
    0x29, 0x02,                    //     USAGE_MAXIMUM (Button 2)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x25, 0x01,                    //     LOGICAL_MAXIMUM (1)
    0x95, 0x08,                    //     REPORT_COUNT (8)
    0x75, 0x01,                    //     REPORT_SIZE (1)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
	0x09, 0x00,                    //     USAGE (Undefined) // Used to trig bootloader when SET FEATURE
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,              //     LOGICAL_MAXIMUM (255)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x01,                    //     REPORT_COUNT (1)
    0xb2, 0x02, 0x01,              //     FEATURE (Data,Var,Abs,Buf)
    0xc0,                          //   END_COLLECTION
    0xc0                           // END_COLLECTION

};

#define USBDESCR_DEVICE         1

// This is the same descriptor as in devdesc.c, but the product id is 0x0a99 

const char atariPaddles_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
    18,         /* sizeof(usbDescrDevice): length of descriptor in bytes */
    USBDESCR_DEVICE,    /* descriptor type */
    0x01, 0x01, /* USB version supported */
    USB_CFG_DEVICE_CLASS,
    USB_CFG_DEVICE_SUBCLASS,
    0,          /* protocol */
    8,          /* max packet size */
    USB_CFG_VENDOR_ID,  /* 2 bytes */
    USB_CFG_DEVICE_ID,  /* 2 bytes */
    USB_CFG_DEVICE_VERSION, /* 2 bytes */
    USB_CFG_VENDOR_NAME_LEN != 0 ? 1 : 0,         /* manufacturer string index */
    USB_CFG_DEVICE_NAME_LEN != 0 ? 2 : 0,        /* product string index */
    USB_CFG_SERIAL_NUMBER_LEN != 0 ? 3 : 0,  /* serial number string index */
    1,          /* number of configurations */
};

Gamepad atariPaddlesJoy = {
	.num_reports			=	1,
	.reportDescriptorSize	=	sizeof(atariPaddles_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(atariPaddles_usbDescrDevice),
	.init					=	atariPaddlesInit,
	.update					=	atariPaddlesUpdate,
	.changed				=	atariPaddlesChanged,
	.buildReport			=	atariPaddlesBuildReport,
	.tick					=	atariPaddlesTick,
};

Gamepad *atariPaddlesGetGamepad(void)
{
	atariPaddlesJoy.reportDescriptor = (void*)atariPaddles_usbHidReportDescriptor;
	atariPaddlesJoy.deviceDescriptor = (void*)atariPaddles_usbDescrDevice;

	return &atariPaddlesJoy;
}

/* ISR_NOBLOCK: l'interruption USB (INT0) reste prioritaire, comme le demande
 * V-USB; seules les quelques instructions ci-dessous sont protegees. */
ISR(PCINT1_vect, ISR_NOBLOCK)
{
	unsigned int now;

	cli();
	now = TCNT1;
	if (PINC & (1<<PC0))
		potEdge(0, now);
	if (PINC & (1<<PC1))
		potEdge(1, now);
	sei();
}
