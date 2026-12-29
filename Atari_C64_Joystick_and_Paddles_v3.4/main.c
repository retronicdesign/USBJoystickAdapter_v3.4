/* "Atari" style joystick and paddles to USB (3 controllers)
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

/**** USE BATCH BUILD ***/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <string.h>

#include "../usbdrv/usbdrv.h"
#include "gamepad.h"

#include "atarijoypad.h"

#include "devdesc.h"

#include "../bootloader/fuses.h"
#include "../bootloader/bootloader.h"

static uchar *rt_usbHidReportDescriptor=NULL;
static uchar rt_usbHidReportDescriptorSize=0;
static uchar *rt_usbDeviceDescriptor=NULL;
static uchar rt_usbDeviceDescriptorSize=0;

#define MAX_REPORTS	8

char usbDescriptorConfiguration[] = { 0 }; // dummy

/* v3.4.1: deux interfaces HID.
 *   interface 0 (point d'acces 1) = joystick, sans "report ID": Mr.Switcher peut
 *                                   lancer le bootloader
 *   interface 1 (point d'acces 3) = les deux paddles, "report ID" 2 et 3 */
#define NUM_INTERFACES		2
#define INTERFACE_LENGTH	(9+9+7)

#define HID_INTERFACE(number, endpoint) \
    9,          /* sizeof(usbDescrInterface) */ \
    USBDESCR_INTERFACE, \
    number,     /* index of this interface */ \
    0,          /* alternate setting for this interface */ \
    1,          /* number of endpoint descriptors to follow */ \
    USB_CFG_INTERFACE_CLASS, \
    USB_CFG_INTERFACE_SUBCLASS, \
    USB_CFG_INTERFACE_PROTOCOL, \
    0,          /* string index for interface */ \
    9,          /* sizeof(usbDescrHID) */ \
    USBDESCR_HID, \
    0x10, 0x01, /* BCD representation of HID version */ \
    0x21,       /* target country code */ \
    0x01,       /* number of HID Report Descriptor infos to follow */ \
    0x22,       /* descriptor type: report */ \
    0, 0,       /* total length of report descriptor, patched in main() */ \
    7,          /* sizeof(usbDescrEndpoint) */ \
    USBDESCR_ENDPOINT, \
    0x80 | (endpoint),  /* IN endpoint */ \
    0x03,       /* attrib: Interrupt endpoint */ \
    8, 0,       /* maximum packet size */ \
    USB_CFG_INTR_POLL_INTERVAL  /* in ms */

uchar my_usbDescriptorConfiguration[] = {    /* USB configuration descriptor */
    9,          /* sizeof(usbDescriptorConfiguration): length of descriptor in bytes */
    USBDESCR_CONFIG,    /* descriptor type */
    9 + NUM_INTERFACES*INTERFACE_LENGTH, 0,
                /* total length of data returned (including inlined descriptors) */
    NUM_INTERFACES,     /* number of interfaces in this configuration */
    1,          /* index of this configuration */
    0,          /* configuration name string index */
#if USB_CFG_IS_SELF_POWERED
    USBATTR_SELFPOWER,  /* attributes */
#else
    USBATTR_BUSPOWER,   /* attributes */
#endif
    USB_CFG_MAX_BUS_POWER/2,            /* max USB current in 2mA units */
    HID_INTERFACE(0, 1),                /* joystick */
    HID_INTERFACE(1, USB_CFG_EP3_NUMBER)    /* paddles */
};

static Gamepad *curGamepad;

/* ----------------------- hardware I/O abstraction ------------------------ */

static void hardwareInit(void)
{
	/* PB0   = PIN1 = UP 	(I,1)
	 * PB1   = PIN2 = DOWN	(I,1)
	 * PB2   = PIN3 = LEFT  + PADDLE BUT0 (I,1)
	 * PB3   = PIN4 = RIGHT + PADDLE BUT1 (I,1)
	 * PC1&3 = PIN5 = BUT3 (I,1) / POT1 (I,0)
	 * PB4   = PIN6 = BUT1  (I,1)
	 * PB5   = PIN7 = VCC 	(O,1)
	 * PD7   = PIN8 = GND	(O,0)
	 * PC0&2 = PIN9 = BUT2 (I,1) / POT0 (I,0)
	 */
	
	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4));
	DDRB |= (1<<PB5);
	DDRD |= (1<<PD7);

	PORTB |= ((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4)|(1<<PB5));
	PORTD &= ~(1<<PD7);

	DDRC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));
	PORTC |= ((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));

	/* Usb pin are init as outputs */  
	DDRD |= ((1<<PD0)|(1<<PD2));   

	_delay_ms(10);	// 10ms is enough to see the USB disconnection and reconnection

	/* remove USB reset condition */
	DDRD &= ~((1<<PD0)|(1<<PD2));

	/* configure timer 0 for a rate of 12M/(1024 * 256) = 45.78 Hz (~22ms) */
	/* This is use for USB HID reports */ 
	TCCR0A = 0; // normal
	TCCR0B = (1<<CS02)|(1<<CS00);

	/* configure timer 2 (CTC) for a rate of 12M/(1024 * (6+1)) = 1.674kHz (~0.6ms) */
	/* v3.4: used only as the debounce time base (inputs are read every loop) */ 
	TCCR2A = (1<<WGM21);
	TCCR2B =(1<<CS22)|(1<<CS21)|(1<<CS20);
	OCR2A = 6;  // for 2kHz
}

static uchar    reportBuffer[6];    /* buffer for HID reports */

#define mustPollController()   (TIFR2 & (1<<OCF2A))
#define clrPollController()    do { TIFR2 = (1<<OCF2A); } while(0)
#define mustRunLoop()		(TIFR0 & (1<<TOV0))
#define clrRunLoop()		do { TIFR0 = 1<<TOV0; } while(0)

/* v3.4: Place a new report in the interrupt-IN buffer, REPLACING a report
 * that is still waiting for the host's IN token. The host therefore always
 * receives the most recent joystick state, never a stale one.
 *
 * usbSetInterrupt() already supports overwriting a pending buffer, but it
 * has a small race: if the USB ISR sends the pending packet between its
 * "buffer empty?" test and its write of NAK, the DATA0/1 toggle is not
 * advanced and the host drops the next report as a duplicate. Here the
 * buffer is invalidated atomically (a few cycles with interrupts off, well
 * within V-USB's tolerance), pre-toggling the token so that
 * usbSetInterrupt()'s own toggle restores the token of the unsent packet.
 */
static void usbSetInterruptLatest(uchar *data, uchar len)
{
	uchar sreg = SREG;
	cli();
	if (!usbInterruptIsReady()) {				/* a packet is still pending */
		usbTxBuf1[0] ^= USBPID_DATA0 ^ USBPID_DATA1;
		usbTxLen1 = USBPID_NAK;					/* invalidate it */
	}
	SREG = sreg;
	usbSetInterrupt(data, len);				/* sees an empty buffer -> toggles */
}

/* ------------------------------------------------------------------------- */
/* ----------------------------- USB interface ----------------------------- */
/* ------------------------------------------------------------------------- */

static uchar    idleRates[MAX_REPORTS];           /* in 4 ms units */

uchar	usbFunctionDescriptor(struct usbRequest *rq)
{
	if ((rq->bmRequestType & USBRQ_TYPE_MASK) != USBRQ_TYPE_STANDARD)
		return 0;

	if (rq->bRequest == USBRQ_GET_DESCRIPTOR)
	{
		// USB spec 9.4.3, high byte is descriptor type
		switch (rq->wValue.bytes[1])
		{
			case USBDESCR_DEVICE:
				usbMsgPtr = rt_usbDeviceDescriptor;		
				return rt_usbDeviceDescriptorSize;
			case USBDESCR_HID_REPORT:
				if (rq->wIndex.bytes[0] != 0) {		/* interface 1: paddles */
					usbMsgPtr = (void*)paddles_usbHidReportDescriptor;
					return paddles_usbHidReportDescriptorSize;
				}
				usbMsgPtr = rt_usbHidReportDescriptor;
				return rt_usbHidReportDescriptorSize;
			case USBDESCR_CONFIG:
				usbMsgPtr = my_usbDescriptorConfiguration;
				return sizeof(my_usbDescriptorConfiguration);
		}
	}

	return 0;
}

static uchar setupBuffer[sizeof(reportBuffer)];

uchar	usbFunctionSetup(uchar data[8])
{
	usbRequest_t    *rq = (void *)data;
	int i;

	usbMsgPtr = setupBuffer;
	
	if((rq->bmRequestType & USBRQ_TYPE_MASK) == USBRQ_TYPE_CLASS){    /* class request type */
		switch (rq->bRequest)
		{
			case USBRQ_HID_GET_REPORT:
				/* wValue: ReportType (highbyte), ReportID (lowbyte) */
				/* the joystick (interface 0) has no report ID */
				return curGamepad->buildReport(setupBuffer, (rq->wIndex.bytes[0]==0) ? 1 : rq->wValue.bytes[0]);

			case USBRQ_HID_SET_REPORT:
				return USB_NO_MSG;  /* use usbFunctionWrite() to receive data from host */

			case USBRQ_HID_GET_IDLE:
				i = (rq->wIndex.bytes[0]==0) ? 1 : rq->wValue.bytes[0];
				if (i > 0 && i <= MAX_REPORTS) {
					usbMsgPtr = idleRates + (i - 1);
					return 1;
				}
				break;

			case USBRQ_HID_SET_IDLE:
				if (rq->wIndex.bytes[0]==0)				/* joystick */
					idleRates[0] = rq->wValue.bytes[1];
				else if (rq->wValue.bytes[0]==0) {		/* both paddles */
					for (i=1; i<MAX_REPORTS; i++)
						idleRates[i] = rq->wValue.bytes[1];
				}
				else if (rq->wValue.bytes[0] <= MAX_REPORTS)
					idleRates[rq->wValue.bytes[0]-1] = rq->wValue.bytes[1];
				break;
		}
	}
	return 0;
}

/* usbFunctionWrite() is called when the host sends a chunk of data to the
 * device. For more information see the documentation in usbdrv/usbdrv.h.
 */
uchar   usbFunctionWrite(uchar *data, uchar len)
{
	/* The joystick has no report ID; the paddles do, so there the host may
	 * send the ID before the 0x5A */
	if(data[0]==0x5A || (len>1 && data[1]==0x5A))
		jumptobootloader=1;
    return len;
}

__attribute__ ((OS_main)) int main(void)
{
	uchar must_report = 0;
	uchar idleCounters[MAX_REPORTS];
	int i;

	jumptobootloader=0;

	memset(idleCounters, 0, MAX_REPORTS);
	memset(idleRates, 0, MAX_REPORTS); // infinity

	curGamepad = atariJoyPadGetGamepad();

	// configure report descriptor according to
	// the current gamepad
	rt_usbHidReportDescriptor = curGamepad->reportDescriptor;
	rt_usbHidReportDescriptorSize = curGamepad->reportDescriptorSize;

	if (curGamepad->deviceDescriptor != 0)
	{
		rt_usbDeviceDescriptor = (void*)curGamepad->deviceDescriptor;
		rt_usbDeviceDescriptorSize = curGamepad->deviceDescriptorSize;
	}
	else
	{
		// use descriptor from devdesc.c
		//
		rt_usbDeviceDescriptor = (void*)usbDescrDevice;
		rt_usbDeviceDescriptorSize = getUsbDescrDevice_size();
	}

	// patch the config descriptor with the HID report descriptor size
	my_usbDescriptorConfiguration[25] = rt_usbHidReportDescriptorSize;
	my_usbDescriptorConfiguration[25 + INTERFACE_LENGTH] = paddles_usbHidReportDescriptorSize;

	wdt_enable(WDTO_2S);
	hardwareInit();
	set_sleep_mode(SLEEP_MODE_IDLE);

	curGamepad->init();
	
	usbInit();
	sei();
	
	for(;;){	/* main event loop */
		wdt_reset();
		if(jumptobootloader)
		{
			cli(); // Clear interrupts
			/* magic boot key in memory to invoke reflashing 0x013B-0x013C = BEEF */
			unsigned int *BootKey=(unsigned int*)0x013b;
			*BootKey=0xBEEF;

			/* USB disconnect */  
			DDRD |= ((1<<PD0)|(1<<PD2));
			for(;;); // Let wdt reset the CPU
		}

		// this must be called at each 50 ms or less
		usbPoll();

		/* v3.4: debounce time base (~0.6 ms) */
		if (mustPollController())
		{
			clrPollController();
			if (curGamepad->tick)
				curGamepad->tick();
		}

		/* v3.4: read the joystick on EVERY loop iteration (a few us) instead
		 * of every 0.5 ms: a change is detected almost immediately. */
		curGamepad->update();
		for (i=0; i<curGamepad->num_reports; i++) {
			if (curGamepad->changed(i+1))
				must_report |= (1<<i);
		}

		/* Try to report at the granularity requested by
		 * the host (SET_IDLE) */
		if(mustRunLoop())  /* 22 ms timer */
		{
			clrRunLoop();
			for (i=0; i<curGamepad->num_reports; i++) 
			{
				if(idleRates[i] != 0)
				{
					if(idleCounters[i] > 4){
						idleCounters[i] -= 5;   /* 22 ms in units of 4 ms */
					}else{
						// reset the counter and schedule a report for this
						idleCounters[i] = idleRates[i];
						must_report |= (1<<i);
					}
				}
			}
		}

		/* v3.4: no more blocking wait for the host to fetch the report.
		 * The joystick has its own endpoint: its pending report is simply
		 * replaced by the newest one. The two paddles share the other endpoint
		 * and must not overwrite each other, so they wait for an empty buffer
		 * while the loop keeps running. */
		for (i=0; i<curGamepad->num_reports; i++)
		{
			char len;

			if ((must_report & (1<<i)) == 0)
				continue;

			if (i == 0) {
				len = curGamepad->buildReport(reportBuffer, i+1);
				usbSetInterruptLatest(reportBuffer, len);
			} else if (usbInterruptIsReady3()) {
				len = curGamepad->buildReport(reportBuffer, i+1);
				usbSetInterrupt3(reportBuffer, len);
			} else {
				break;	/* retry on next loop iteration */
			}
			must_report &= ~(1<<i);
		}
	}
}
