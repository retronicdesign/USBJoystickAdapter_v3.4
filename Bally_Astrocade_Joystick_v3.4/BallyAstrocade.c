/* Bally/Astrocade joystick to USB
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
 */
#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <string.h>
#include "usbconfig.h"
#include "BallyAstrocade.h"

#define SETUPDELAY	7//5
#define DIVIDER 4 // 50K pot
#define POT_TIMEOUT_TICKS	120	/* 120 x 0.6 ms ~= 72 ms */

static char BallyAstrocadeInit(void);
static void BallyAstrocadeUpdate(void);
static char BallyAstrocadeChanged(char id);
static char BallyAstrocadeBuildReport(unsigned char *reportBuffer, char id);
static void BallyAstrocadeTick(void);
static void BallyAstrocadeReadPot(void);

volatile unsigned int pot;
volatile char flag;

static unsigned char last_update_state=0;
static unsigned char last_reported_state=0;

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 */
#define INPUT_MASK		0x1F
#define NUM_INPUTS		5
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned char lock_mask = 0;
static unsigned char lock_cnt[NUM_INPUTS];

/* v3.4: la conversion du potentiometre se fait en arriere-plan. Avant, Update()
 * attendait la fin de la charge du condensateur, ce qui retardait aussi la
 * manette et le bouton. */
static unsigned char pot_value = 0x80;		/* derniere valeur, 0-255 */
static unsigned char pot_reported = 0x80;
static unsigned char pot_timer = 0;

static inline unsigned char readInputs(void)
{
	return ((PINB&((1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4))) | ((PINC&(1<<PC3))>>3));
}

static char BallyAstrocadeInit(void)
{

	/* PIN1-PB0 = (I,0) nc
	 * PIN2-PB1 = (I,1) DOWN
	 * PIN3-PB2 = (I,1) LEFT
	 * PIN4-PB3 = (I,1) RIGHT
	 * PIN5-PC1 = (I,0) nc, PC3 = (I,1) TRIGGER
	 * PIN6-PB4 = (I,1) UP
	 * PIN7-PB5 = (O,1) POT END (+5V)
	 * PIN8-PD7 = (O,0) GND
	 * PIN9-PC0 = (I,0) POT, PC2 = (I,0) nc
	 */
	
	DDRB |= ((1<<PB5));
	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4));
	PORTB |= ((1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4)|(1<<PB5));
	PORTB &= ~((1<<PB0));

	DDRD |= (1<<PD7);
	PORTD &= ~(1<<PD7);

	DDRC &= ~((1<<PC0)|(1<<PC2)|(1<<PC1)|(1<<PC3));
	PORTC &= ~((1<<PC0)|(1<<PC2)|(1<<PC1));
	PORTC |= (1<<PC3);

	pot=0;

	ADCSRB |= (1<<ACME);	// Comparator negative input on ADC MUX.
	ADCSRA &= ~(1<<ADEN);	// ADC off, Comparator on.
	ACSR |= ((1<<ACBG)|(1<<ACIE)|(1<<ACIC)|(1<<ACIS1)); // Comparator positive input on BANDGAP. Interrupt enable on caparator
	ADMUX=0; // Channel 0 selected (PC0)

	TCCR1B |= ((1<<WGM12)|(1<<CS11));	// Timer1: CTC,XTAL/8

	_delay_us(10);	/* laisser les pull-ups stabiliser les lignes */
	last_update_state = 0;
	memset(lock_cnt, 0, sizeof(lock_cnt));
	lock_mask = 0;

	pot_timer = 0;
	BallyAstrocadeReadPot();	/* premiere conversion */

	return 0;
}

/* Appelee a chaque tour de la boucle principale (quelques us) */
static void BallyAstrocadeUpdate(void)
{
	unsigned char diff, bit;
	unsigned char i;

	diff = (readInputs() ^ last_update_state) & INPUT_MASK & ~lock_mask;
	if (diff)
	{
		last_update_state ^= diff;		/* accepte le front tout de suite */
		lock_mask |= diff;
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
			if (diff & bit)
				lock_cnt[i] = DEBOUNCE_TICKS;
	}
}

/* Appelee a chaque tick du timer 2 */
static void BallyAstrocadeTick(void)
{
	unsigned char i, bit, sreg;
	unsigned int z;

	/* Anti-rebond */
	if (lock_mask)
	{
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
		{
			if ((lock_mask & bit) && --lock_cnt[i] == 0)
				lock_mask &= ~bit;
		}
	}

	/* Potentiometre: conversion en cours ? */
	if (flag)
	{
		if (++pot_timer < POT_TIMEOUT_TICKS)
			return;
		/* Pas de potentiometre: garder la derniere valeur et recommencer */
	}
	else
	{
		sreg = SREG;
		cli();
		z = pot;	/* 16 bits, ecrit par l'interruption */
		SREG = sreg;

		// Re-rangeing the pot values between 0-255
		z = z/DIVIDER;

		// Clip maximum value to 255
		if (z>255)
			z = 255;

		// Inverting pot values (cw to ccw)
		pot_value = 255-z;
	}

	pot_timer = 0;
	BallyAstrocadeReadPot();
}

static char BallyAstrocadeChanged(char id)
{
	return ((last_update_state != last_reported_state) || (pot_value != pot_reported) );
}

#define REPORT_SIZE 4

static char BallyAstrocadeBuildReport(unsigned char *reportBuffer, char id)
{
	int x,y;
	unsigned char tmp;
	
	if (reportBuffer)
	{
		y = x = 0x80;

		tmp = last_update_state ^ 0xff;

		if (tmp&(1<<PB4)) { y = 0x00; } // UP	
		if (tmp&(1<<PB1)) { y = 0xff; } // DOWN	
		if (tmp&(1<<PB2)) { x = 0x00; } // LEFT
		if (tmp&(1<<PB3)) { x = 0xff; } // RIGHT

		reportBuffer[0] = x;
		reportBuffer[1] = y;
		reportBuffer[2] = pot_value;
		reportBuffer[3] = 0;
		if (tmp&(1<<PB0)) reportBuffer[3] |= 0b00000001; // FIRE

	}
	last_reported_state = last_update_state;
	pot_reported = pot_value;

	return REPORT_SIZE;
}

const char BallyAstrocade_usbHidReportDescriptor[] PROGMEM = {

	0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x05,                    // USAGE (Game Pad)
    0xa1, 0x01,                    // COLLECTION (Application)
    0xa1, 0x00,                    //   COLLECTION (Physical)
    0x05, 0x01,                    //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                    //     USAGE (X)
    0x09, 0x31,                    //     USAGE (Y)
    0x09, 0x32,                    //     USAGE (Z)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,              //     LOGICAL_MAXIMUM (255)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x03,                    //     REPORT_COUNT (3)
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

const char BallyAstrocade_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad BallyAstrocadeJoy = {
	.num_reports			=	1,
	.reportDescriptorSize	=	sizeof(BallyAstrocade_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(BallyAstrocade_usbDescrDevice),
	.init					=	BallyAstrocadeInit,
	.update					=	BallyAstrocadeUpdate,
	.changed				=	BallyAstrocadeChanged,
	.buildReport			=	BallyAstrocadeBuildReport,
	.tick					=	BallyAstrocadeTick,
};

Gamepad *BallyAstrocadeGetGamepad(void)
{
	BallyAstrocadeJoy.reportDescriptor = (void*)BallyAstrocade_usbHidReportDescriptor;
	BallyAstrocadeJoy.deviceDescriptor = (void*)BallyAstrocade_usbDescrDevice;

	return &BallyAstrocadeJoy;
}

ISR(ANALOG_COMP_vect)
{
	pot=ICR1;		// Store triggered timer value 
	flag=0;			// Lower reading in process flag.
}

void BallyAstrocadeReadPot(void)
{
	unsigned char sreg;

	flag=1;	// Read in process flag
	DDRC |= (1<<PC0);	// Force port to ground
	_delay_us(SETUPDELAY);	// Wait for capacitor to be discharged
	/* v3.4: indivisible (quelques cycles), sinon une interruption USB tombant
	 * entre les deux fausserait la mesure */
	sreg = SREG;
	cli();
	DDRC &= ~(1<<PC0);	// Put back port in read mode (floating);
	TCNT1=0;// Clear counter value
	SREG = sreg;
}

