/* Atari CX22 Trackball to USB (interrupt version)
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
#include <avr/wdt.h>
#include <avr/interrupt.h>  /* for sei() */
#include <util/delay.h>     /* for _delay_ms() */
#include <avr/pgmspace.h>   /* required by usbdrv.h */
#include "../usbdrv/usbdrv.h"

#include "../bootloader/fuses.h"
#include "../bootloader/bootloader.h"

unsigned char jumptobootloader;

static void AtariC22TrackballInit(void);
static void UpdateReport(void);
static void ButtonTick(void);

static unsigned char mouse;
static unsigned char old_mouse;
static volatile char mouse_dx;	/* v3.4: volatile, ecrit par l'interruption */
static volatile char mouse_dy;

/* ---- Anti-rebond "eager" des boutons (v3.4) -------------------------------
 * Un changement est pris en compte IMMEDIATEMENT, puis le bouton est verrouille
 * pendant DEBOUNCE_TICKS ticks du timer 2 (~0.6 ms chacun a 12 MHz). Les
 * signaux de deplacement ne sont pas filtres: ils restent sur interruption.
 */
#define NUM_BUTTONS		1
#define BUTTON_MASK		((1<<NUM_BUTTONS)-1)
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned char buttons = 0;	/* etat filtre, 1 = appuye */
static unsigned char lock_mask = 0;
static unsigned char lock_cnt[NUM_BUTTONS];

#define mustTick()	(TIFR2 & (1<<OCF2A))
#define clrTick()	do { TIFR2 = (1<<OCF2A); } while(0)

/* ------------------------------------------------------------------------- */
/* ----------------------------- USB interface ----------------------------- */
/* ------------------------------------------------------------------------- */

PROGMEM const char usbHidReportDescriptor[66] = { /* USB report descriptor, size must match usbconfig.h */
    0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x02,                    // USAGE (Mouse)
    0xa1, 0x01,                    // COLLECTION (Application)
    0x09, 0x01,                    //   USAGE (Pointer)
    0xA1, 0x00,                    //   COLLECTION (Physical)
    0x05, 0x09,                    //     USAGE_PAGE (Button)
    0x19, 0x01,                    //     USAGE_MINIMUM
    0x29, 0x03,                    //     USAGE_MAXIMUM
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x25, 0x01,                    //     LOGICAL_MAXIMUM (1)
    0x95, 0x03,                    //     REPORT_COUNT (3)
    0x75, 0x01,                    //     REPORT_SIZE (1)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
    0x95, 0x01,                    //     REPORT_COUNT (1)
    0x75, 0x05,                    //     REPORT_SIZE (5)
    0x81, 0x03,                    //     INPUT (Const,Var,Abs)
    0x05, 0x01,                    //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                    //     USAGE (X)
    0x09, 0x31,                    //     USAGE (Y)
    0x09, 0x38,                    //     USAGE (Wheel)
    0x15, 0x81,                    //     LOGICAL_MINIMUM (-127)
    0x25, 0x7F,                    //     LOGICAL_MAXIMUM (127)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x03,                    //     REPORT_COUNT (3)
    0x81, 0x06,                    //     INPUT (Data,Var,Rel)
	0x09, 0x00,                    //     USAGE (Undefined) // Used to trig bootloader when SET FEATURE
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x26, 0xff, 0x00,              //     LOGICAL_MAXIMUM (255)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x01,                    //     REPORT_COUNT (1)
    0xb2, 0x02, 0x01,              //     FEATURE (Data,Var,Abs,Buf)	
    0xC0,                          //   END_COLLECTION
    0xC0,                          // END COLLECTION
};
/* This is the same report descriptor as seen in a Logitech mouse. The data
 * described by this descriptor consists of 4 bytes:
 *      .  .  .  .  . B2 B1 B0 .... one byte with mouse button states
 *     X7 X6 X5 X4 X3 X2 X1 X0 .... 8 bit signed relative coordinate x
 *     Y7 Y6 Y5 Y4 Y3 Y2 Y1 Y0 .... 8 bit signed relative coordinate y
 *     W7 W6 W5 W4 W3 W2 W1 W0 .... 8 bit signed relative coordinate wheel
 */
typedef struct{
    uchar   buttonMask;
    char    dx;
    char    dy;
    char    dWheel;
}report_t;

static report_t reportBuffer;
static uchar    idleRate;   /* repeat rate for keyboards, never used for mice */

/* ------------------------------------------------------------------------- */

usbMsgLen_t usbFunctionSetup(uchar data[8])
{
usbRequest_t    *rq = (void *)data;

    /* The following requests are never used. But since they are required by
     * the specification, we implement them in this example.
     */
    if((rq->bmRequestType & USBRQ_TYPE_MASK) == USBRQ_TYPE_CLASS){    /* class request type */
        if(rq->bRequest == USBRQ_HID_GET_REPORT){  /* wValue: ReportType (highbyte), ReportID (lowbyte) */
            /* we only have one report type, so don't look at wValue */
            usbMsgPtr = (usbMsgPtr_t)&reportBuffer;
            return sizeof(reportBuffer);
		}else if(rq->bRequest == USBRQ_HID_SET_REPORT){  
			return USB_NO_MSG;  /* use usbFunctionWrite() to receive data from host */
        }else if(rq->bRequest == USBRQ_HID_GET_IDLE){
            usbMsgPtr = (usbMsgPtr_t)&idleRate;
            return 1;
        }else if(rq->bRequest == USBRQ_HID_SET_IDLE){
            idleRate = rq->wValue.bytes[1];
        }
    }
	
    return 0;   /* default for not implemented requests: return no data back to host */
}

uchar   usbFunctionWrite(uchar *data, uchar len)
{
	if(data[0]==0x5A)
		jumptobootloader=1;
	return len;
}

/* ------------------------------------------------------------------------- */

__attribute__ ((OS_main)) int main(void)
{
	uchar refresh = 0;

    wdt_enable(WDTO_2S);
    /* Even if you don't use the watchdog, turn it off here. On newer devices,
     * the status of the watchdog (on/off, period) is PRESERVED OVER RESET!
     */
    /* RESET status: all port bits are inputs without pull-up.
     * That's the way we need D+ and D-. Therefore we don't need any
     * additional hardware initialization.
     */
	jumptobootloader=0;
	AtariC22TrackballInit();

	/* v3.4: timer 2 (CTC), 12M/(1024 * (6+1)) = 1.674kHz (~0.6ms) */
	TCCR2A = (1<<WGM21);
	TCCR2B = (1<<CS22)|(1<<CS21)|(1<<CS20);
	OCR2A = 6;

    usbInit();
    usbDeviceDisconnect();  /* enforce re-enumeration, do this while interrupts are disabled! */
    _delay_ms(10);	// 10ms is enough to see the USB disconnection and reconnection
    usbDeviceConnect();
    sei();
    for(;;){                /* main event loop */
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
        usbPoll();

		if(mustTick())
		{
			clrTick();
			ButtonTick();
			refresh = 1;
		}

		/* v3.4: a change is sent as soon as the endpoint is free. If a report is
		 * still waiting for the host, it is refreshed (at most every ~0.6 ms)
		 * so that the host always receives the latest position. */
		if(refresh || usbInterruptIsReady())
		{
			refresh = 0;
			UpdateReport();
		}
    }
}

/* ------------------------------------------------------------------------- */

static void AtariC22TrackballInit(void)
{

#define MOUSE_Xdir	PB0
#define MOUSE_Xmov 	PB1
#define MOUSE_Ydir	PB2
#define MOUSE_Ymov	PB3
#define MOUSE_BUT1	PB4

	/* PIN1 = PB0 = Xdir
	 * PIN2 = PB1 = Xmov
	 * PIN3 = PB2 = Ydir
	 * PIN4 = PB3 = Ymox
	 * PIN5 = PC3 = na
	 * PIN6 = PB4 = BUT1
	 * PIN7 = PB5 = VCC
	 * PIN8 = PB7 = GND
	 * PIN9 = PC2 = na
	 */
	
	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4));
	PORTB |= ((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4));

	DDRC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));
	PORTC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));

	DDRB |= (1<<PB5);
	PORTB |= (1<<PB5);

	DDRD |= (1<<PD7);
	PORTD &= ~(1<<PD7);
	
	PCICR |= (1<<PCIE0); // Enable interrupts on PCINT0:7 (PB0-PB7)
	PCMSK0 |= ((1<<PCINT1)|(1<<PCINT3)|(1<<PCINT4)); // Enable interrupts on PB1,PB3,PB4, Xmov,Ymov and button change

	mouse_dx = mouse_dy = 0;	// Not moving
	
	old_mouse = mouse = ~PINB;	// Initial read
}

/* v3.4.1: ISR_NOBLOCK. V-USB must never wait more than 25 cycles (see usbdrv.h),
 * much less than this routine takes: each movement could make the host lose a
 * request. The USB interrupt can now cut in. Only the pin change interrupt is
 * turned off meanwhile, so that it can't cut itself; an edge arriving in between
 * stays pending (PCIFx) and is processed right after. */
ISR(PCINT0_vect, ISR_NOBLOCK) // Trigged whenever a bit change on trackball displacement
{
	PCICR &= ~(1<<PCIE0);

	mouse = ~PINB;	// Read port

	/* v3.4.1: the STATE of the direction pins is tested (it was their number, a
	 * constant: the pointer always went the same way). "mouse" is inverted:
	 * direction pin high = right / down, low = left / up. */

	// Falling edge of state changing Xmov pin, update mouse movement accordingly
	if((mouse & (1<<MOUSE_Xmov))!=(old_mouse & (1<<MOUSE_Xmov))&&(!(mouse & (1<<MOUSE_Xmov))))
		mouse_dx+=((mouse & (1<<MOUSE_Xdir))?-1:1);
	
	// Falling edge of state changing Ymov pin, update mouse movement accordingly
	if((mouse & (1<<MOUSE_Ymov))!=(old_mouse & (1<<MOUSE_Ymov))&&(!(mouse & (1<<MOUSE_Ymov))))
		mouse_dy+=((mouse & (1<<MOUSE_Ydir))?-1:1);

	old_mouse = mouse;	// Keep previous value of the port for quadrature calculation.

	PCICR |= (1<<PCIE0);
}

/* Appelee a chaque tick du timer 2 */
static void ButtonTick(void)
{
	unsigned char i, bit;

	for (i=0, bit=1; i<NUM_BUTTONS; i++, bit<<=1)
	{
		if ((lock_mask & bit) && --lock_cnt[i] == 0)
			lock_mask &= ~bit;
	}
}

static void UpdateButtons(void)
{
	unsigned char diff, bit, i;

	// Button Format: MSB BUT1 LSB
	diff = ((((~PINB)&(1<<MOUSE_BUT1))>>4) ^ buttons) & BUTTON_MASK & ~lock_mask;
	if (diff)
	{
		buttons ^= diff;		/* accepte le front tout de suite */
		lock_mask |= diff;
		for (i=0, bit=1; i<NUM_BUTTONS; i++, bit<<=1)
			if (diff & bit)
				lock_cnt[i] = DEBOUNCE_TICKS;
	}
}

/* Addition bornee a -127..127 (limites du descripteur HID) */
static char addDelta(char current, int delta)
{
	delta += (signed char)current;
	if (delta > 127)
		delta = 127;
	if (delta < -127)
		delta = -127;
	return (char)delta;
}

/* v3.4: send the displacement accumulated since the last call.
 *
 * Displacements are RELATIVE: unlike the joysticks, a report still waiting for
 * the host cannot simply be replaced, its displacement would be lost. It is
 * withdrawn atomically (see usbSetInterruptLatest() in the joystick firmwares
 * for the DATA0/1 toggle) and the new displacement is ADDED to it.
 */
static void UpdateReport(void)
{
	uchar sreg, pending;
	signed char dx, dy;

	UpdateButtons();

	/* read and clear must not be split by the mouse interrupt */
	sreg = SREG;
	cli();
	dx = (signed char)mouse_dx;
	mouse_dx = 0;
	dy = (signed char)mouse_dy;
	mouse_dy = 0;
	SREG = sreg;

	if (dx == 0 && dy == 0 && buttons == reportBuffer.buttonMask)
		return;		/* nothing new: the host gets a NAK */

	sreg = SREG;
	cli();
	pending = !usbInterruptIsReady();
	if (pending)
	{
		usbTxBuf1[0] ^= USBPID_DATA0 ^ USBPID_DATA1;
		usbTxLen1 = USBPID_NAK;		/* invalidate it */
	}
	SREG = sreg;

	if (!pending)		/* previous displacement was delivered */
	{
		reportBuffer.dx = 0;
		reportBuffer.dy = 0;
	}
	reportBuffer.dx = addDelta(reportBuffer.dx, dx);
	reportBuffer.dy = addDelta(reportBuffer.dy, dy);
	reportBuffer.buttonMask = buttons;

	usbSetInterrupt((void *)&reportBuffer, sizeof(reportBuffer));
}
