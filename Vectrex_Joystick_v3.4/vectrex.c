/* Vectrex controller to USB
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
#include <avr/pgmspace.h>
#include <string.h>
#include "usbconfig.h"
#include "vectrex.h"

#define AXIS_X	0
#define AXIS_Y	1

static char VectrexInit(void);
static void VectrexUpdate(void);
static char VectrexChanged(char id);
static char VectrexBuildReport(unsigned char *reportBuffer, char id);
static void VectrexTick(void);
static void VectrexSelectAxis(unsigned char axis);
static void VectrexReadAxis(void);

static unsigned char channel[2];
static unsigned char old_channel[2];
static unsigned char currentchannel;

static unsigned char button_state;
static unsigned char button_reported_state;

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 */
#define INPUT_MASK		0x0F
#define NUM_INPUTS		4
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned char lock_mask = 0;
static unsigned char lock_cnt[NUM_INPUTS];

static char VectrexInit(void)
{
	/* PB0       = PIN1 = BUT1(I,1)
	 * PB1       = PIN2 = BUT2(I,1)
	 * PB2       = PIN3 = BUT3(I,1)
	 * PB3&PD5   = PIN4 = BUT4(I,1)
	 * PC1&PC3   = PIN5 = PC1 = nc(I,0) PC3 = PotWiper(Y)(I,0)
	 * PB4&PC4   = PIN6 = PB4 = nc(I,0) PC4 = PotWiper(X)(I,0)
	 * PB5       = PIN7 = VCC	(O,1) O1
	 * PD7&PD6   = PIN8 = PD7 = GND(O,0), PD6 = GND(PotEnd)(O,0)
	 * PC0&PC2   = PIN9 = GND (O,0) PC2 = GND (O,0)
	 */
	
	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4));
	PORTB |= ((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3));
	PORTB &= ~((1<<PB4));
	DDRB |= (1<<PB5);
	PORTB |= (1<<PB5);

	DDRC &= ~((1<<PC1)|(1<<PC3)|(1<<PC4));
	DDRC |= ((1<<PC0)|(1<<PC2));
	PORTC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3)|(1<<PC4));

	DDRD |= ((1<<PD6)|(1<<PD7));
	PORTD &= ~((1<<PD6)|(1<<PD7));

	old_channel[AXIS_X]=old_channel[AXIS_Y]=0;		/* different: force un premier rapport */
	channel[AXIS_X]=channel[AXIS_Y]=127;	/* centre, en attendant la premiere mesure */

	button_state=button_reported_state=0;
	memset(lock_cnt, 0, sizeof(lock_cnt));
	lock_mask = 0;

	ADMUX |= ((1<<REFS0)|(1<<ADLAR));	// AREF=VCC ADLAR=1
	ADCSRA |= (1<<ADEN);	// ADC enable
	ADCSRA |= (1<<ADIF);	// Initialize for the first conversion
	VectrexSelectAxis(AXIS_X);

	return 0;
}

/* Appelee a chaque tour de la boucle principale (quelques us) */
static void VectrexUpdate(void)
{
	//Read all 4 buttons (1 = pressed). v3.4: bits 4-7 masked, they were always sent as 1
	unsigned char diff, bit;
	unsigned char i;

	diff = ((~PINB & 0x0F) ^ button_state) & INPUT_MASK & ~lock_mask;
	if (diff)
	{
		button_state ^= diff;		/* accepte le front tout de suite */
		lock_mask |= diff;
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
			if (diff & bit)
				lock_cnt[i] = DEBOUNCE_TICKS;
	}
}

/* Appelee a chaque tick du timer 2. v3.4: un axe par tick. Le multiplexeur de
 * l'axe suivant est choisi tout de suite apres la conversion: il a donc ~0.6 ms
 * pour se stabiliser, au lieu d'une attente bloquante de 100 us par axe. */
static void VectrexTick(void)
{
	unsigned char i, bit;

	/* Anti-rebond des boutons */
	if (lock_mask)
	{
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
		{
			if ((lock_mask & bit) && --lock_cnt[i] == 0)
				lock_mask &= ~bit;
		}
	}

	VectrexReadAxis();
	VectrexSelectAxis(currentchannel==AXIS_X ? AXIS_Y : AXIS_X);
}

static char VectrexChanged(char id)
{
	return ((button_state != button_reported_state)||(old_channel[AXIS_X] != channel[AXIS_X])||(old_channel[AXIS_Y] != channel[AXIS_Y]));		
}

#define REPORT_SIZE 3
#define GAIN 1.40

static char VectrexBuildReport(unsigned char *reportBuffer, char id)
{
	int x,y;
	
	x=((channel[AXIS_X]-127)*GAIN)+127;
	y=(((255-channel[AXIS_Y])-127)*GAIN)+127;
	
	// Clipping
	if(x>255) x=255;
	else if(x<0) x=0;
	if(y>255) y=255;
	else if(y<0) y=0;	
	
	if (reportBuffer)
	{
		reportBuffer[0]=(char)x;
		reportBuffer[1]=(char)y;
		reportBuffer[2]=button_state;
	}

	button_reported_state=button_state;
	old_channel[AXIS_X]=channel[AXIS_X];
	old_channel[AXIS_Y]=channel[AXIS_Y];

	return REPORT_SIZE;
}

const char Vectrex_usbHidReportDescriptor[] PROGMEM = {

0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x05,                    // USAGE (Game Pad)
    0xa1, 0x01,                    // COLLECTION (Application)
    0xa1, 0x00,                    //   COLLECTION (Physical)
    0x05, 0x01,                    //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                    //     USAGE (X)
    0x09, 0x31,                    //     USAGE (Y)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,              //     LOGICAL_MAXIMUM (255)
    0x95, 0x02,                    //     REPORT_COUNT (2)
	0x75, 0x08,                    //     REPORT_SIZE (8)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
    0x05, 0x09,                    //     USAGE_PAGE (Button)
    0x19, 0x01,                    //     USAGE_MINIMUM (Button 1)
    0x29, 0x04,                    //     USAGE_MAXIMUM (Button 4)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x25, 0x01,                    //     LOGICAL_MAXIMUM (1)
    0x95, 0x08,                    //     REPORT_COUNT (8)
    0x75, 0x01,                    //     REPORT_SIZE (1)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
	0x09, 0x00,					   //     USAGE (Undefined) // Used to trig bootloader when SET FEATURE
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

const char Vectrex_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad VectrexJoy = {
	.num_reports			=	1,
	.reportDescriptorSize	=	sizeof(Vectrex_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(Vectrex_usbDescrDevice),
	.init					=	VectrexInit,
	.update					=	VectrexUpdate,
	.changed				=	VectrexChanged,
	.buildReport			=	VectrexBuildReport,
	.tick					=	VectrexTick,
};

Gamepad *VectrexGetGamepad(void)
{
	VectrexJoy.reportDescriptor = (void*)Vectrex_usbHidReportDescriptor;
	VectrexJoy.deviceDescriptor = (void*)Vectrex_usbDescrDevice;

	return &VectrexJoy;
}

static void VectrexSelectAxis(unsigned char axis)
{
	currentchannel=axis; // Set current channel to be read

	if(axis==AXIS_X)
		ADMUX=3 | ((1<<REFS0)|(1<<ADLAR));
	else
		ADMUX=4 | ((1<<REFS0)|(1<<ADLAR));
}

static void VectrexReadAxis(void)
{
	ADCSRA |= (1<<ADSC);	// Initialize the conversion
	while(!(ADCSRA&(1<<ADIF)));	// Wait for conversion to complete
	ADCSRA |= (1<<ADIF); // Initialize for the next conversion
	channel[currentchannel]=ADCH; // Read analog value
}
