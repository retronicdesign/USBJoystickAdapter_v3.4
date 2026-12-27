/* ColecoVision Flashback Controller to USB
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
#include <avr/interrupt.h>
#include <string.h>
#include "usbconfig.h"
#include "colecovision.h"

static char colecovisionInit(void);
static void colecovisionUpdate(void);
static char colecovisionChanged(char id);
static char colecovisionBuildReport(unsigned char *reportBuffer, char id);
static void colecovisionTick(void);

static unsigned char last_update_state[2]={0,0};
static unsigned char last_reported_state[2]={0,0};

/* ---- Anti-rebond (v3.4) ---------------------------------------------------
 * Une lecture complete dure ~4 ms (deux sous-controleurs, 2 ms chacun): il y a
 * un tick par lecture.
 *  - directions et boutons de tir: "eager" comme ataristyle.c, pris en compte
 *    tout de suite puis verrouilles DEBOUNCE_TICKS lectures;
 *  - clavier (4 bits codes): accepte apres deux lectures identiques, sinon un
 *    code intermediaire serait vu comme une autre touche.
 */
#define DEBOUNCE_TICKS	2		/* 2 x 4 ms ~= 8 ms */

static const unsigned char eager_mask[2] = {0x1F, 0x10};
static unsigned char lock_mask[2] = {0,0};
static unsigned char lock_cnt[2][5];
static unsigned char last_keypad = 0;

static void acceptState(unsigned char n, unsigned char raw)
{
	unsigned char diff, bit, i;

	diff = (raw ^ last_update_state[n]) & eager_mask[n] & ~lock_mask[n];
	last_update_state[n] ^= diff;
	lock_mask[n] |= diff;
	for (i=0, bit=1; i<5; i++, bit<<=1)
		if (diff & bit)
			lock_cnt[n][i] = DEBOUNCE_TICKS;
}

static char colecovisionInit(void)
{
	/* Original Coleco Controller
	 * PB0   = PIN1 = up / keypad column 1 (IN,w/Pull-up)
	 * PB1   = PIN2 = down / keypad column 2 (IN,w/Pull-up)
	 * PB2   = PIN3 = left / keypad column 3 (IN,w/Pull-up)
	 * PB3   = PIN4 = right / keypad column 4 (IN,w/Pull-up)
	 * PC1&3 = PIN5 = GND (keypad & arm button) select sub controller 2 (OUT)
	 * PB4   = PIN6 = fire button / arm button (IN, w/Pull-up)
	 * PB5   = PIN7 = roller/spinner/steering quadrature input A (IN, w/Pull-up)
	 * PD7   = PIN8 = GND (joystick & fire button) select sub controller 1 (OUT)
	 * PC0&2 = PIN9 = roller/spinner/steering quadrature input B (IN, w/Pull-up)
	 */

	/* Flashback Coleco Controller
	 * PB0   = PIN1 = GND (keypad & arm button) (OUT)
	 * PB1   = PIN2 = up / keypad column 1 (IN,w/Pull-up) 
	 * PB2   = PIN3 = GND (joystick & fire button) (OUT)
	 * PB3   = PIN4 = nc (IN) 
	 * PC1&3 = PIN5 = down / keypad column 2 (IN,w/Pull-up)
	 * PB4   = PIN6 = left / keypad column 3 (IN,w/Pull-up) 
	 * PB5   = PIN7 = right / keypad column 4 (IN,w/Pull-up)
	 * PD7   = PIN8 = fire button / arm button (IN, w/Pull-up) 
	 * PC0&2 = PIN9 = nc (IN)
	 */

	 // Sub controller 1 selected by default
	
	DDRB &= ~((1<<PB1)|(1<<PB3)|(1<<PB4)|(1<<PB5));
	DDRB |= ((1<<PB0)|(1<<PB2));
	PORTB |= ((1<<PB1)|(1<<PB3)|(1<<PB4)|(1<<PB5));
	PORTB &= ~((1<<PB0)|(1<<PB2));

	DDRC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));
	PORTC |= ((1<<PC3)); 
	
	DDRD &= ~(1<<PD7);
	PORTD |= ((1<<PD7));

	return 0;
}

// 7   6   5   4   3   2   1   0
// x   x   x   f   r   l   d   u
//             PD7 PB5 PB4 PC3 PB1

static void colecovisionUpdate(void)
{
	unsigned char raw;

	PORTB |= (1<<PB0); // v3.4: etait (PB0), donc sans effet. Sub controller 1 selected
	PORTB &= ~((1<<PB2));

	_delay_ms(2);

	// Complex reading arrangement only to fit original controller decoding //
	acceptState(0, ((PINB&0x02)>>1)|((PINB&0x30)>>2)|((PINC&(1<<PC3))>>2)|((PIND&(1<<PD7))>>3));

	PORTB &= ~(1<<PB0); // Sub controller 2 selected
	PORTB |= ((1<<PB2));

	_delay_ms(2);

	// Complex reading arrangement only to fit original controller decoding //
	raw = ((PINB&0x02)>>1)|((PINB&0x30)>>2)|((PINC&(1<<PC3))>>2)|((PIND&(1<<PD7))>>3);
	acceptState(1, raw);
	raw &= 0x0F;
	if (raw == last_keypad)
		last_update_state[1] = (last_update_state[1] & 0xF0) | raw;
	last_keypad = raw;

}

/* Appelee avant chaque lecture */
static void colecovisionTick(void)
{
	unsigned char n, i, bit;

	for (n=0; n<2; n++)
		for (i=0, bit=1; i<5; i++, bit<<=1)
			if ((lock_mask[n] & bit) && --lock_cnt[n][i] == 0)
				lock_mask[n] &= ~bit;
}

static char colecovisionChanged(char id)
{
	return (last_update_state[0] != last_reported_state[0] || last_update_state[1] != last_reported_state[1]);
}

#define REPORT_SIZE 4

static char colecovisionBuildReport(unsigned char *reportBuffer, char id)
{
	int x,y;
	unsigned char tmp,but;
	
	if (reportBuffer)
	{
		tmp = (last_update_state[0] ^ 0xff);
		but = (last_update_state[1] ^ 0xff);
		
		y = x = 0x80;
		
		if (tmp&(1<<PB3)) { x = 0xff; }
		if (tmp&(1<<PB2)) { x = 0x00; }
		if (tmp&(1<<PB1)) { y = 0xff; }
		if (tmp&(1<<PB0)) { y = 0x00; }

	   /*
 		* [0] X
 		* [1] Y
 		* [3] Fire,Arm
		* [4] 
 		*/
		
		reportBuffer[0] = x;
		reportBuffer[1] = y;

		reportBuffer[2] = 0;
		reportBuffer[3] = 0;

		if (tmp&(1<<PB4)) reportBuffer[2] |= 0b00000001;	//Left fire
		if (but&(1<<PB4)) reportBuffer[2] |= 0b00000010;	//Right fire


		switch(but&0x0f)
		{
			case 0b1000: reportBuffer[2] |= 0b00000100; break; //Button 1
			case 0b0100: reportBuffer[2] |= 0b00001000; break; //Button 2
			case 0b1001: reportBuffer[2] |= 0b00010000; break; //Button 3

			case 0b0111: reportBuffer[2] |= 0b00100000; break; //Button 4
			case 0b0110: reportBuffer[2] |= 0b01000000; break; //Button 5
			case 0b0001: reportBuffer[2] |= 0b10000000; break; //Button 6

			case 0b1100: reportBuffer[3] |= 0b00000001; break; //Button 7
			case 0b1110: reportBuffer[3] |= 0b00000010; break; //Button 8
			case 0b0010: reportBuffer[3] |= 0b00000100; break; //Button 9

			case 0b1010: reportBuffer[3] |= 0b00001000; break; //Button *
			case 0b0011: reportBuffer[3] |= 0b00010000; break; //Button 0
			case 0b0101: reportBuffer[3] |= 0b00100000; break; //Button #

		}

	}

	last_reported_state[0] = last_update_state[0];
	last_reported_state[1] = last_update_state[1];

	return REPORT_SIZE;
}

const char colecovision_usbHidReportDescriptor[] PROGMEM = {

    0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x05,                    // USAGE (Game Pad)
    0xa1, 0x01,                    // COLLECTION (Application)
    0x09, 0x01,                    //   USAGE (Pointer)
    0xa1, 0x00,                    //   COLLECTION (Physical)
    0x09, 0x30,                    //     USAGE (X)
    0x09, 0x31,                    //     USAGE (Y)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,              //     LOGICAL_MAXIMUM (255)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x02,                    //     REPORT_COUNT (2)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
    0x05, 0x09,                    //     USAGE_PAGE (Button)
    0x19, 0x01,                    //     USAGE_MINIMUM (Button 1)
    0x29, 16,               	   //     USAGE_MAXIMUM (Button 16)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x25, 0x01,                    //     LOGICAL_MAXIMUM (1)
    0x75, 0x01,                    //     REPORT_SIZE (1)
    0x95, 16,                      //     REPORT_COUNT (16)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
	0x09, 0x00,					   //     USAGE (Undefined) // Used to trig bootloader when SET FEATURE
    0x15, 0x00,					   //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,			   //     LOGICAL_MAXIMUM (255)
    0x75, 0x08,					   //     REPORT_SIZE (8)
    0x95, 0x01,					   //     REPORT_COUNT (1)
    0xb2, 0x02, 0x01,			   //     FEATURE (Data,Var,Abs,Buf)
    0xc0,                          //   END_COLLECTION
    0xc0                           // END_COLLECTION
};

#define USBDESCR_DEVICE         1

// This is the same descriptor as in devdesc.c, but the product id is 0x0a99 

const char colecovision_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad colecovisionJoy = {
	.num_reports			=	1,
	.reportDescriptorSize	=	sizeof(colecovision_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(colecovision_usbDescrDevice),
	.init					=	colecovisionInit,
	.update					=	colecovisionUpdate,
	.changed				=	colecovisionChanged,
	.buildReport			=	colecovisionBuildReport,
	.tick					=	colecovisionTick,
};

Gamepad *colecovisionGetGamepad(void)
{
	colecovisionJoy.reportDescriptor = (void*)colecovision_usbHidReportDescriptor;
	colecovisionJoy.deviceDescriptor = (void*)colecovision_usbDescrDevice;

	return &colecovisionJoy;
}


