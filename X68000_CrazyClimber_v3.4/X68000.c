/* X68000 Crazy Climber DPAD to USB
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
#include "X68000.h"

static char X68000StyleInit(void);
static void X68000StyleUpdate(void);
static char X68000StyleChanged(char id);
static char X68000StyleBuildReport(unsigned char *reportBuffer, char id);
static void X68000StyleTick(void);

static unsigned int last_update_state=0;
static unsigned int last_reported_state=0;

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 */
#define INPUT_MASK		0x03FF
#define NUM_INPUTS		10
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

static char X68000StyleInit(void)
{
	/* PIN1-PB0 = (I,1) UP 1 / (Mux=1) UP 2
	 * PIN2-PB1 = (I,1) DOWN 1 / (Mux=1) DOWN 2
	 * PIN3-PB2 = (I,1) LEFT 1 / (Mux=1) LEFT 2
	 * PIN4-PB3 = (I,1) RIGHT 1 / (Mux=1) RIGHT 2
	 * PIN5-PC1 = (O,1) nc, PC3 = (O,1) VCC +5V
	 * PIN6-PB4 = (I,1) Button A
	 * PIN7-PB5 = (I,1) Button B
	 * PIN8-PD7 = (O,0) Mux pin
	 * PIN9-PC0 = (O,0) nc, PC2 = (O,0) GND
	 */
	
	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4)|(1<<PB5));
	PORTB |= ((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4)|(1<<PB5));

	DDRD |= (1<<PD7);
	PORTD &= ~(1<<PD7);

	DDRC |= ((1<<PC0)|(1<<PC2)|(1<<PC1)|(1<<PC3));
	PORTC &= ~((1<<PC0)|(1<<PC2));
	PORTC |= ((1<<PC1)|(1<<PC3));

	return 0;
}

static void X68000StyleUpdate(void)
{
	unsigned int state = 0;	/* v3.4: lecture brute, puis acceptState() */
	//MUX = 0
	PORTD &= ~(1<<PD7);	
	_delay_us(100);
	state = (PINB&0x3F);
	//MUX = 1
	PORTD |= (1<<PD7);
	_delay_us(100);
	state |= ((PINB&0x0F)<<6);

	acceptState(state);
}

/* Appelee a chaque tick du timer 2 */
static void X68000StyleTick(void)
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

static char X68000StyleChanged(char id)
{
	return (last_update_state != last_reported_state);
}

#define REPORT_SIZE 4

// last_update_state format
// Bit 15 14 13 12 11 10 09 08 07 06 05 04 03 02 01 00
//     -  -  -  -  -  -  R2 L2 D2 U2 B  A  R1 L1 D1 U1
static char X68000StyleBuildReport(unsigned char *reportBuffer, char id)
{
	int x1,y1;
	unsigned char hatsw;
	unsigned int tmp;
	
	if (reportBuffer)
	{
		y1 = x1 = 0x80;
		reportBuffer[3] = 0;

		tmp = last_update_state ^ 0xffff;

		// Report UP/DOWN 1
		{
			if (tmp&(1<<0)) { y1 = 0x00; } // UP
			if (tmp&(1<<1)) { y1 = 0xff; } // DOWN
		}
		// Report LEFT/RIGHT 1
		{
			if (tmp&(1<<2)) { x1 = 0x00; } // LEFT
			if (tmp&(1<<3)) { x1 = 0xff; } // RIGHT	
		}
		reportBuffer[0] = x1;
		reportBuffer[1] = y1;
		
		// HAT Switch
		hatsw=(tmp>>6)&0x0F;	// v3.4: bits 10-15 of tmp are always 1, they must be masked
		switch(hatsw)
		{
			case 0b0001:	//UP
				hatsw=0;
				break;
			case 0b1001:	//UP-RIGHT
				hatsw=1;
				break;
			case 0b1000:	//RIGHT
				hatsw=2;
				break;
			case 0b1010:	//DOWN-RIGHT
				hatsw=3;
				break;
			case 0b0010:	//DOWN
				hatsw=4;
				break;
			case 0b0110:	//DOWN-LEFT
				hatsw=5;
				break;
			case 0b0100:	//LEFT
				hatsw=6;
				break;
			case 0b0101:	//UP-LEFT
				hatsw=7;
				break;
			default:
				hatsw=8;
		}	 
		reportBuffer[2] = hatsw;

		if (tmp&(1<<4)) reportBuffer[3] |= 0b00000001; // Button A (1)
		if (tmp&(1<<5)) reportBuffer[3] |= 0b00000010; // Button B (2)

	}
	last_reported_state = last_update_state;

	return REPORT_SIZE;
}

const char X68000Style_usbHidReportDescriptor[] PROGMEM = {

	0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x05,                    // USAGE (Game Pad)
    0xa1, 0x01,                    // COLLECTION (Application)
    0xa1, 0x00,                    //   COLLECTION (Physical)
    0x05, 0x01,                    //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                    //     Usage (X)
    0x09, 0x31,                    //     Usage (Y)
    0x15, 0x00,                    //     Logical Minimum (0)
    0x26, 0xFF, 0x00,              //     Logical Maximum (255)
    0x75, 0x08,                    //     Report Size (8 bits)
    0x95, 0x02,                    //     Report Count (2 axes)
    0x81, 0x02,                    //     Input (Data, Variable, Absolute)
    0x05, 0x01,			           //     Usage Page (Generic Desktop)
    0x09, 0x39,                    //     Usage (Hat switch)
    0x15, 0x00,                    //     Logical Minimum (0)
    0x25, 0x07,                    //     Logical Maximum (7)
    0x35, 0x00,                    //     Physical Minimum (0°)
    0x46, 0x3B, 0x01,              //     Physical Maximum (315°)
    0x65, 0x14,                    //     Unit (Eng Rot: Degrees)
    0x75, 0x04,                    //     Report Size (4 bits)
    0x95, 0x01,                    //     Report Count (1)
    0x81, 0x02,                    //     Input (Data, Variable, Absolute)
                                   //     Padding
    0x75, 0x04,                    //     Report Size (4 bits)
    0x95, 0x01,                    //     Report Count (1)
    0x81, 0x03,                    //     Input (Constant, Variable, Absolute)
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

const char X68000Style_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad X68000StyleJoy = {
	.num_reports			=	1,
	.reportDescriptorSize	=	sizeof(X68000Style_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(X68000Style_usbDescrDevice),
	.init					=	X68000StyleInit,
	.update					=	X68000StyleUpdate,
	.changed				=	X68000StyleChanged,
	.buildReport			=	X68000StyleBuildReport,
	.tick					=	X68000StyleTick,
};

Gamepad *X68000StyleGetGamepad(void)
{
	X68000StyleJoy.reportDescriptor = (void*)X68000Style_usbHidReportDescriptor;
	X68000StyleJoy.deviceDescriptor = (void*)X68000Style_usbDescrDevice;

	return &X68000StyleJoy;
}


