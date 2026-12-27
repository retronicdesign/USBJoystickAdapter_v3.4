/* 3DO joypad to USB
 * Copyright (C) 2011-2026 Francis-Olivier Gradel, B.Eng., Retronic Design
 *
 * Using V-USB code from OBJECTIVE DEVELOPMENT Software GmbH. http://www.obdev.at/products/vusb/
 * Special thanks to Steve Allsopp: http://stiggyblog.wordpress.com/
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
#include "3DO.h"

static char ThreeDOInit(void);
static void ThreeDOUpdate(void);
static char ThreeDOChanged(char id);
static char ThreeDOBuildReport(unsigned char *reportBuffer, char id);
static void ThreeDOTick(void);

static unsigned int last_update_state=0;
static unsigned int last_reported_state=0;

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 * Bits 2 a 12 : les seuls utilises par le rapport.
 */
#define INPUT_MASK		0x1FFC
#define NUM_INPUTS		13
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned int lock_mask = 0;
static unsigned char lock_cnt[NUM_INPUTS];

static void acceptState(unsigned int raw)
{
	unsigned int diff, bit;
	unsigned char i;

	diff = (raw ^ last_update_state) & INPUT_MASK & ~lock_mask;
	if (diff)
	{
		last_update_state ^= diff;		/* accepte le front tout de suite */
		lock_mask |= diff;
		for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
			if (diff & bit)
				lock_cnt[i] = DEBOUNCE_TICKS;
	}
}

static char ThreeDOInit(void)
{
	/* PB0   = PIN1 = GND (OUT, 0)
	 * PB1   = PIN2 = VCC (OUT, 1)
	 * PB2   = PIN3 = AUDIO1 (IN, 0)
	 * PB3   = PIN4 = AUDIO2 (IN, 0)
	 * PC1&3 = PIN5 = VCC (OUT, 1)
	 * PB4   = PIN6 = P/S (OUT, 1)
	 * PB5   = PIN7 = CLK (OUT, 0)
	 * PD7   = PIN8 = GND (OUT, 0)
	 * PC0&2 = PIN9 = DATA  (IN, 0)
	 */
	
	DDRB |= ((1<<PB0)|(1<<PB1)|(1<<PB4)|(1<<PB5));
	DDRB &= ~((1<<PB2)|(1<<PB3));
	PORTB |= ((1<<PB1)|(1<<PB4));
	PORTB &= ~((1<<PB0)|(1<<PB2)|(1<<PB3)|(1<<PB4)|(1<<PB5));

	DDRC |= ((1<<PC1)|(1<<PC3));
	PORTC |= ((1<<PC1)|(1<<PC3));
	DDRC &= ~((1<<PC0)|(1<<PC2));
	PORTC &= ~((1<<PC0)|(1<<PC2));

	DDRD |= (1<<PD7);
	PORTD &= ~(1<<PD7); 

	return 0;
}

static void ThreeDOUpdate(void)
{
	unsigned int state = 0;	/* v3.4: lecture brute, puis acceptState() */
	unsigned char button;

	/* Reset clock 50us Up 50us Down */
	PORTB |= (1<<PB5); //CLK=1
	_delay_us(50);
	PORTB &= ~(1<<PB5); //CLK=0
	_delay_us(50);
	
	state = 0x0000;
	/* last_update_state format:
	 * 
	 * 15 14 13 12 11 10 9 8 7 6 5    4     3  2    1 0
	 * 1  0  0  L  R  X  P C B A LEFT RIGHT UP DOWN 0 0
	 */

	PORTB |= (1<<PB5); //CLK=1
	_delay_us(10);	
	PORTB &= ~(1<<PB4); //P/S=0

	for(button=0;button<15;button++)
	{
		PORTB &= ~(1<<PB5); //CLK=0
		_delay_us(10);
		state |= (((PINC&(1<<PC2))?1:0)<<(button));
		PORTB |= (1<<PB5); //CLK=1
		_delay_us(10);
	}

	PORTB |= (1<<PB4); //P/S=1

	acceptState(state);
}

/* Appelee a chaque tick du timer 2 */
static void ThreeDOTick(void)
{
	unsigned char i;
	unsigned int bit;

	if (!lock_mask)
		return;
	for (i=0, bit=1; i<NUM_INPUTS; i++, bit<<=1)
	{
		if ((lock_mask & bit) && --lock_cnt[i] == 0)
			lock_mask &= ~bit;
	}
}

static char ThreeDOChanged(char id)
{
	return (last_update_state != last_reported_state);
}

#define REPORT_SIZE 3

static char ThreeDOBuildReport(unsigned char *reportBuffer, char id)
{
	int x,y;
	unsigned int tmp;
	
	if (reportBuffer)
	{
		y = x = 0x80;

		tmp = last_update_state;

	/* last_update_state format:
	 * 
	 * 15 14 13 12 11 10 9 8 7 6 5    4     3  2    1 0
	 * 1  0  0  L  R  X  P C B A LEFT RIGHT UP DOWN 0 0
	 */
		
		if (tmp&(1<<4)) { x = 0xff; }
		if (tmp&(1<<5)) { x = 0x00; }
		if (tmp&(1<<2)) { y = 0xff; }
		if (tmp&(1<<3)) { y = 0x00; }

		reportBuffer[0] = x;
		reportBuffer[1] = y;
		reportBuffer[2] = 0;
		if (tmp&(1<<6)) reportBuffer[2] |= (1<<0);
		if (tmp&(1<<7)) reportBuffer[2] |= (1<<1);
		if (tmp&(1<<8)) reportBuffer[2] |= (1<<2);
		if (tmp&(1<<9)) reportBuffer[2] |= (1<<3);
		if (tmp&(1<<10)) reportBuffer[2] |= (1<<4);
		if (tmp&(1<<11)) reportBuffer[2] |= (1<<5);
		if (tmp&(1<<12)) reportBuffer[2] |= (1<<6);
	}
	last_reported_state = last_update_state;

	return REPORT_SIZE;
}

const char ThreeDO_usbHidReportDescriptor[] PROGMEM = {
	0x05, 0x01,			// USAGE_PAGE (Generic Desktop)
    0x09, 0x04,			// USAGE (Joystick)
    0xa1, 0x01,			//	COLLECTION (Application)
    0x09, 0x01,			//		USAGE (Pointer)
    0xa1, 0x00,			//		COLLECTION (Physical)
	0x09, 0x30,			//			USAGE (X)
    0x09, 0x31,			//			USAGE (Y)
    0x15, 0x00,			//			LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,	//			LOGICAL_MAXIMUM (255)
    0x75, 0x08,			//			REPORT_SIZE (8)
    0x95, 0x02,			//			REPORT_COUNT (2)
    0x81, 0x02,			//			INPUT (Data,Var,Abs)
    0x05, 0x09,			//			USAGE_PAGE (Button)
    0x19, 1,			//   		USAGE_MINIMUM (Button 1)
    0x29, 7,			//   		USAGE_MAXIMUM (Button 7)
    0x15, 0x00,			//   		LOGICAL_MINIMUM (0)
    0x25, 0x01,			//   		LOGICAL_MAXIMUM (1)
    0x75, 1,			// 			REPORT_SIZE (1)
    0x95, 8,			//			REPORT_COUNT (8)
    0x81, 0x02,			//			INPUT (Data,Var,Abs)
	0x09, 0x00,         //          USAGE (Undefined) // Used to trig bootloader when SET FEATURE
    0x15, 0x00,         //          LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,   //          LOGICAL_MAXIMUM (255)
    0x75, 0x08,         //          REPORT_SIZE (8)
    0x95, 0x01,         //          REPORT_COUNT (1)
    0xb2, 0x02, 0x01,   //          FEATURE (Data,Var,Abs,Buf)	
	0xc0,				//		END_COLLECTION
    0xc0,				// END_COLLECTION
};

#define USBDESCR_DEVICE         1

// This is the same descriptor as in devdesc.c, but the product id is 0x0a99 

const char ThreeDO_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad ThreeDOJoy = {
	.num_reports			=	1,
	.reportDescriptorSize	=	sizeof(ThreeDO_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(ThreeDO_usbDescrDevice),
	.init					=	ThreeDOInit,
	.update					=	ThreeDOUpdate,
	.changed				=	ThreeDOChanged,
	.buildReport			=	ThreeDOBuildReport,
	.tick					=	ThreeDOTick,
};

Gamepad *ThreeDOGetGamepad(void)
{
	ThreeDOJoy.reportDescriptor = (void*)ThreeDO_usbHidReportDescriptor;
	ThreeDOJoy.deviceDescriptor = (void*)ThreeDO_usbDescrDevice;

	return &ThreeDOJoy;
}


