/* TI99 4/4a dual joystick to USB (2 controllers)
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
 *
 */
#include <avr/io.h>
#include <util/delay.h>
#include <avr/pgmspace.h>
#include <string.h>
#include "usbconfig.h"
#include "TI99.h"

static char TI99StyleInit(void);
static void TI99StyleUpdate(void);
static char TI99StyleChanged(char id);
static char TI99StyleBuildReport(unsigned char *reportBuffer, char id);
static void TI99StyleTick(void);

/* v3.4.1: les deux joysticks du TI-99 partagent les 5 lignes de direction et de
 * tir. Une broche de selection par joystick (7 = joystick 1, 2 = joystick 2) les
 * met a la masse a tour de role. La broche non choisie reste en l'air, et non a
 * +5V: sans diodes dans les joysticks, deux boutons enfonces en meme temps
 * mettraient sinon +5V et la masse en court-circuit. */
#define NUM_JOYSTICKS	2

static unsigned char last_update_state[NUM_JOYSTICKS];
static unsigned char last_reported_state[NUM_JOYSTICKS];
static unsigned char selected;				/* joystick en lecture, 0 ou 1 */

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 */
#define INPUT_MASK		0xBC
#define NUM_INPUTS		8
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned char lock_mask[NUM_JOYSTICKS];
static unsigned char lock_cnt[NUM_JOYSTICKS][NUM_INPUTS];

/* last_update_state format:
 *
 * 7     6 5    4    3    2  1 0
 * RIGHT x DOWN LEFT FIRE UP x x
 */
static inline unsigned char readInputs(void)
{
	return ((PINB&((1<<PB2)|(1<<PB3))) | ((PINC&(1<<PC3))<<1) | ((PIND&(1<<PD7))>>2) | ((PINC&(1<<PC2))<<5));
}

/* Choisit le joystick a lire au prochain passage */
static void selectJoystick(unsigned char joy)
{
	/* plus aucun joystick choisi */
	DDRB &= ~((1<<PB1)|(1<<PB5));

	/* les lignes encore basses remontent tout de suite, sans attendre les pull-ups */
	DDRB |= ((1<<PB2)|(1<<PB3));
	DDRC |= ((1<<PC2)|(1<<PC3));
	DDRD |= (1<<PD7);
	_delay_us(1);
	DDRB &= ~((1<<PB2)|(1<<PB3));
	DDRC &= ~((1<<PC2)|(1<<PC3));
	DDRD &= ~(1<<PD7);

	if (joy == 0)
		DDRB |= (1<<PB5);		/* broche 7 a la masse */
	else
		DDRB |= (1<<PB1);		/* broche 2 a la masse */

	selected = joy;
}

static char TI99StyleInit(void)
{
	/* PIN1 = PB0       = (I,0) nc
	 * PIN2 = PB1       = Joy2 select: (O,0) selected, (I,0) not selected
	 * PIN3 = PB2       = (I,1) UP
	 * PIN4 = PB3 (PD5) = (I,1) FIRE
	 * PIN5 = PC3, PC1  = (I,1) LEFT
	 * PIN6 = PB4       = (I,0) nc
	 * PIN7 = PB5       = Joy1 select: (O,0) selected, (I,0) not selected
	 * PIN8 = PD7, PD6  = (I,1) DOWN
	 * PIN9 = PC2, PC0  = (I,1) RIGHT
	 *
	 * PC0, PC1, PD5 and PD6 reach the pins through 1.8k, with 68 nF to GND.
	 * They are driven high (O,1): otherwise the capacitors would hold the
	 * lines low for milliseconds after each joystick is read.
	 */

	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4)|(1<<PB5));
	PORTB &= ~((1<<PB0)|(1<<PB1)|(1<<PB4)|(1<<PB5));
	PORTB |= ((1<<PB2)|(1<<PB3));

	DDRC &= ~((1<<PC2)|(1<<PC3));
	PORTC |= ((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));
	DDRC |= ((1<<PC0)|(1<<PC1));

	DDRD &= ~(1<<PD7);
	PORTD |= ((1<<PD5)|(1<<PD6)|(1<<PD7));
	DDRD |= ((1<<PD5)|(1<<PD6));

	memset(last_update_state, INPUT_MASK, sizeof(last_update_state));	/* relaches */
	memset(last_reported_state, 0, sizeof(last_reported_state));		/* force un premier rapport */
	memset(lock_cnt, 0, sizeof(lock_cnt));
	memset(lock_mask, 0, sizeof(lock_mask));

	selectJoystick(0);

	return 0;
}

/* Appelee a chaque tour de la boucle principale: un joystick a la fois */
static void TI99StyleUpdate(void)
{
	unsigned char diff, bit;
	unsigned char i, joy = selected;

	_delay_us(10);	/* laisser les lignes se stabiliser */
	diff = (readInputs() ^ last_update_state[joy]) & INPUT_MASK & ~lock_mask[joy];
	if (diff)
	{
		last_update_state[joy] ^= diff;		/* accepte le front tout de suite */
		lock_mask[joy] |= diff;
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
			if (diff & bit)
				lock_cnt[joy][i] = DEBOUNCE_TICKS;
	}

	selectJoystick(joy ^ 1);
}

/* Appelee a chaque tick du timer 2 */
static void TI99StyleTick(void)
{
	unsigned char i, joy;
	unsigned char bit;

	for (joy=0; joy<NUM_JOYSTICKS; joy++)
	{
		if (!lock_mask[joy])
			continue;
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
		{
			if ((lock_mask[joy] & bit) && --lock_cnt[joy][i] == 0)
				lock_mask[joy] &= ~bit;
		}
	}
}

/* id: 1 = joystick 1, 2 = joystick 2 */
static char TI99StyleChanged(char id)
{
	if (id < 1 || id > NUM_JOYSTICKS)
		return 0;
	return (last_update_state[id-1] != last_reported_state[id-1]);
}

#define REPORT_SIZE 3

static char TI99StyleBuildReport(unsigned char *reportBuffer, char id)
{
	int x,y;
	unsigned char tmp;

	if (id < 1 || id > NUM_JOYSTICKS)
		return 0;

	if (reportBuffer)
	{
		y = x = 0x80;

		tmp = last_update_state[id-1] ^ 0xff;
		
		if (tmp&(1<<PB2)) { y = 0x00; } // UP
		if (tmp&(1<<PB5)) { y = 0xff; } // DOWN
		if (tmp&(1<<PB4)) { x = 0x00; } // LEFT
		if (tmp&(1<<PD7)) { x = 0xff; } // RIGHT

		reportBuffer[0] = x;
		reportBuffer[1] = y;
		reportBuffer[2] = 0;
		if (tmp&(1<<PB3)) reportBuffer[2] |= 0x01; // Fire

	}
	last_reported_state[id-1] = last_update_state[id-1];

	return REPORT_SIZE;
}

/* Le meme descripteur sert aux deux joysticks: chacun a sa propre interface USB */
const char TI99Style_usbHidReportDescriptor[] PROGMEM = {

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
    0x29, 0x01,                    //     USAGE_MAXIMUM (Button 1)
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

const char TI99Style_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad TI99StyleJoy = {
	.num_reports			=	NUM_JOYSTICKS,
	.reportDescriptorSize	=	sizeof(TI99Style_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(TI99Style_usbDescrDevice),
	.init					=	TI99StyleInit,
	.update					=	TI99StyleUpdate,
	.changed				=	TI99StyleChanged,
	.buildReport			=	TI99StyleBuildReport,
	.tick					=	TI99StyleTick,
};

Gamepad *TI99StyleGetGamepad(void)
{
	TI99StyleJoy.reportDescriptor = (void*)TI99Style_usbHidReportDescriptor;
	TI99StyleJoy.deviceDescriptor = (void*)TI99Style_usbDescrDevice;

	return &TI99StyleJoy;
}


