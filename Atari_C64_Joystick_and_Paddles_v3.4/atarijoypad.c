/* "Atari" joystick and paddles to USB
 * Copyright (C) 2011-2026 Francis-Olivier Gradel, B.Eng., Retronic Design
 *
 * Automatically detects if a joystick or paddles are connected to the adapter.
 * If paddles are connected, X axis is paddle 1, Y axis is paddle 2.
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
#include <avr/interrupt.h>
#include <string.h>
#include "usbconfig.h"
#include "atarijoypad.h"

/* Trois controleurs distincts sur un seul port DB9:
 *   1 = joystick (Atari, C64, Amiga)	interface USB 0, sans "report ID"
 *   2 = paddle 0						interface USB 1, "report ID" 2
 *   3 = paddle 1						interface USB 1, "report ID" 3
 *
 * v3.4.1: le joystick a sa propre interface. Sans "report ID", il recoit la
 * commande de bootloader de Mr.Switcher comme tous les autres adaptateurs.
 * Les paddles partagent la 2e interface: V-USB n'a que deux points d'acces.
 *
 * Les boutons des paddles partagent les broches GAUCHE et DROITE du joystick:
 * les deux controleurs les rapportent, sans filtrage (voulu).
 */
#define ID_JOYSTICK	1
#define ID_PADDLE0	2
#define ID_PADDLE1	3

#define SETUPDELAY 50	// Time to reset the capacitor back to GND
#ifdef Atari
	#define DIVIDER 6		// Divider of the read value to match with 0-255 (Atari Paddles 1Mohm)
#else //Commodore
	#define DIVIDER 3		// Divider of the read value to match with 0-255 (C64 Paddles 470Kohm)
#endif

static char atariJoyPadInit(void);
static void atariJoyPadUpdate(void);
static char atariJoyPadChanged(char id);
static char atariJoyPadBuildReport(unsigned char *reportBuffer, char id);
static void atariJoyPadTick(void);

/* last_update_state format (0 = pressed):
 *
 * 7 6    5    4    3              2              1    0
 * x BUT3 BUT2 BUT1 RIGHT/PAD1 BUT LEFT/PAD0 BUT  DOWN UP
 */
static unsigned char last_update_state=0;
static unsigned char last_reported_state[3]={0,0,0};	/* un par controleur */

/* ---- Anti-rebond "eager" (v3.4) ------------------------------------------
 * Meme principe que ataristyle.c : un changement est pris en compte
 * IMMEDIATEMENT, puis le bit est verrouille pendant DEBOUNCE_TICKS ticks
 * (timer 2, ~0.6 ms chacun a 12 MHz) pour ignorer les rebonds mecaniques.
 */
#define INPUT_MASK		0x7F
#define NUM_INPUTS		7
#define DEBOUNCE_TICKS	8		/* 8 x 0.6 ms ~= 4.8 ms */

static unsigned char lock_mask = 0;
static unsigned char lock_cnt[NUM_INPUTS];

/* ---- Broches 9 et 5: paddle ou bouton ? -----------------------------------
 * Ces broches portent les potentiometres des paddles (POT0, POT1), mais aussi
 * les boutons 2 et 3 du joystick (contact vers GND, pull-up necessaire). Un
 * pull-up fausserait la mesure, donc chaque broche a deux modes:
 *
 *  AXIS_POT  mesure RC, sans pull-up (meme methode que ataripaddles.c). Si le
 *            condensateur ne se charge pas, il n'y a pas de paddle: AXIS_BUTTON.
 *  AXIS_BUTTON  pull-up actif, le bouton est lu a chaque tour de boucle, comme
 *            dans ataristyle.c. De temps en temps, si le bouton est relache, une
 *            mesure verifie si un paddle a ete branche.
 */
#define AXIS_POT		0
#define AXIS_BUTTON		1

/* 1 tick du timer 2 = 28 pas du timer 1. Deux fois la pleine echelle d'un
 * paddle de 1 Mohm, pour les deux versions. */
#define POT_TIMEOUT_TICKS	((unsigned int)((2UL*255*6)/28)+1)
#define SETTLE_TICKS		5		/* ~3 ms: le pull-up recharge le condensateur */
#define PROBE_TICKS			3350	/* ~2 s entre deux recherches de paddle */
#define PROBE_HOLD_TICKS	16750	/* ~10 s apres un appui: c'est un joystick */

static unsigned char axis_mode[2];
static unsigned int axis_ticks[2];		/* duree de la mesure, ou attente avant la prochaine recherche */
static unsigned char axis_settle[2];

static volatile unsigned char pot_pending = 0;	/* bit n = axe n en mesure */
static volatile unsigned int pot_start[2];
static volatile unsigned int pot_width[2];
static unsigned char pot_valid[2] = {0, 0};		/* 0 = aucune position precedente */
static unsigned char pot_value[2] = {128, 128};		/* derniere valeur, 0-255 */
static unsigned char pot_reported[2] = {0, 0};		/* different: force un premier rapport */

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

static void startPot(unsigned char axis)
{
	unsigned char sreg;

	/* PC0 et PC2 sont reliees a la broche 9, PC1 et PC3 a la broche 5 */
	if (axis == 0)
	{
		PORTC &= ~((1<<PC0)|(1<<PC2));	// Pull-up off
		DDRC |= (1<<PC0);				// Force port to ground (discharge capacitor)
	}
	else
	{
		PORTC &= ~((1<<PC1)|(1<<PC3));
		DDRC |= (1<<PC1);
	}

	_delay_us(SETUPDELAY);

	axis_mode[axis] = AXIS_POT;
	axis_ticks[axis] = 0;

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

static void startButton(unsigned char axis)
{
	unsigned char sreg;

	sreg = SREG;
	cli();
	pot_pending &= ~(1<<axis);
	SREG = sreg;

	if (axis == 0)
		PORTC |= ((1<<PC0)|(1<<PC2));	// Pull-up on
	else
		PORTC |= ((1<<PC1)|(1<<PC3));

	axis_mode[axis] = AXIS_BUTTON;
	axis_settle[axis] = SETTLE_TICKS;
	axis_ticks[axis] = PROBE_TICKS;
	pot_valid[axis] = 0;
	pot_value[axis] = 128;	// If disconnected, center paddle
}

static inline unsigned char readInputs(void)
{
	unsigned char raw = (PINB&0x1F) | (1<<5) | (1<<6);

	if (axis_mode[0]==AXIS_BUTTON && !axis_settle[0] && !(PINC&(1<<PC2)))
		raw &= ~(1<<5);
	if (axis_mode[1]==AXIS_BUTTON && !axis_settle[1] && !(PINC&(1<<PC3)))
		raw &= ~(1<<6);

	return raw;
}

static char atariJoyPadInit(void)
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
	PORTC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));

	TCCR1B |= ((1<<CS12));// CPU/256 @ 12MHz = 46.875khz

	_delay_us(10);	/* laisser les pull-ups stabiliser les lignes */
	last_update_state = 0;
	memset(lock_cnt, 0, sizeof(lock_cnt));
	lock_mask = 0;

	/* Interruptions de changement de broche pour les deux potentiometres */
	PCMSK1 |= ((1<<PCINT8)|(1<<PCINT9));	// PC0, PC1
	PCICR |= (1<<PCIE1);

	startPot(0);
	startPot(1);

	return 0;
}

/* Appelee a chaque tour de la boucle principale (quelques us) */
static void atariJoyPadUpdate(void)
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
static void atariJoyPadTick(void)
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

	for (i=0; i<2; i++)
	{
		if (axis_mode[i] == AXIS_BUTTON)
		{
			if (axis_settle[i])
				axis_settle[i]--;
			else if (!(last_update_state & (1<<(5+i))))
				axis_ticks[i] = PROBE_HOLD_TICKS;	/* un paddle ne tire jamais la broche a GND */
			else if (--axis_ticks[i] == 0)
				startPot(i);						/* un paddle a-t-il ete branche ? */
		}
		else if (pot_pending & (1<<i))
		{
			if (++axis_ticks[i] >= POT_TIMEOUT_TICKS)
				startButton(i);						/* pas de paddle */
		}
		else
		{
			// Calculate the channel value relative to a char (0-255)
			pot_value[i] = 255-potFilter(i, pot_width[i]);	// Invert value
			startPot(i);
		}
	}
}

static char atariJoyPadChanged(char id)
{
	unsigned char diff;

	if (id < ID_JOYSTICK || id > ID_PADDLE1)
		return 0;

	diff = last_update_state ^ last_reported_state[id-1];

	if (id == ID_JOYSTICK)
		return (diff != 0);

	id -= ID_PADDLE0;
	return ((diff & (1<<(PB2+id))) || (pot_value[(unsigned char)id] != pot_reported[(unsigned char)id]));
}

#define JOYSTICK_REPORT_SIZE	3		/* X, Y, boutons */
#define PADDLE_REPORT_SIZE		4		/* report ID, X, Y, bouton */

static char atariJoyPadBuildReport(unsigned char *reportBuffer, char id)
{
	unsigned char x,y,but;
	unsigned char tmp;

	if (id < ID_JOYSTICK || id > ID_PADDLE1)
		return 0;

	tmp = last_update_state ^ 0xff;
	y = x = 0x80;
	but = 0;

	if (id == ID_JOYSTICK)
	{
		if (tmp&(1<<PB3)) { x = 0xff; }
		if (tmp&(1<<PB2)) { x = 0x00; }
		if (tmp&(1<<PB1)) { y = 0xff; }
		if (tmp&(1<<PB0)) { y = 0x00; }

		if (tmp&(1<<PB4)) but |= 0x01;
		if (tmp&(1<<5)) but |= 0x02;
		if (tmp&(1<<6)) but |= 0x04;
	}
	else
	{
		unsigned char axis = id-ID_PADDLE0;

		x = pot_value[axis];
		if (tmp&(1<<(PB2+axis))) but |= 0x01;
		pot_reported[axis] = x;
	}

	if (reportBuffer)
	{
		if (id != ID_JOYSTICK)
			*reportBuffer++ = id;
		reportBuffer[0] = x;
		reportBuffer[1] = y;
		reportBuffer[2] = but;
	}

	last_reported_state[id-1] = last_update_state;

	return (id == ID_JOYSTICK) ? JOYSTICK_REPORT_SIZE : PADDLE_REPORT_SIZE;
}

/* Un controleur complet: X, Y, boutons, et le rapport "Feature" qui lance le
 * bootloader (0x5A).
 *
 * L'usage doit etre DIFFERENT pour chaque controleur: Linux (hid-generic)
 * regroupe dans un meme peripherique les collections de meme usage. L'usage de
 * la collection physique, lui, fait reconnaitre des boutons de manette. */
#define REPORT_ID(id)	0x85, id,
#define NO_REPORT_ID

#define CONTROLLER(usage, report_id, buttons) \
	0x05, 0x01,                    /* USAGE_PAGE (Generic Desktop)        */ \
	0x09, usage,                   /* USAGE (Joystick/Game Pad/Multi-axis)*/ \
	0xa1, 0x01,                    /* COLLECTION (Application)            */ \
	report_id                      /*   REPORT_ID (paddles seulement)     */ \
	0x09, 0x05,                    /*   USAGE (Game Pad)                  */ \
	0xa1, 0x00,                    /*   COLLECTION (Physical)             */ \
	0x09, 0x30,                    /*     USAGE (X)                       */ \
	0x09, 0x31,                    /*     USAGE (Y) (centre fixe: paddle) */ \
	0x15, 0x00,                    /*     LOGICAL_MINIMUM (0)             */ \
	0x26, 0xff, 0x00,              /*     LOGICAL_MAXIMUM (255)           */ \
	0x75, 0x08,                    /*     REPORT_SIZE (8)                 */ \
	0x95, 0x02,                    /*     REPORT_COUNT (2)                */ \
	0x81, 0x02,                    /*     INPUT (Data,Var,Abs)            */ \
	0x05, 0x09,                    /*     USAGE_PAGE (Button)             */ \
	0x19, 0x01,                    /*     USAGE_MINIMUM (Button 1)        */ \
	0x29, buttons,                 /*     USAGE_MAXIMUM                   */ \
	0x25, 0x01,                    /*     LOGICAL_MAXIMUM (1)             */ \
	0x75, 0x01,                    /*     REPORT_SIZE (1)                 */ \
	0x95, buttons,                 /*     REPORT_COUNT                    */ \
	0x81, 0x02,                    /*     INPUT (Data,Var,Abs)            */ \
	0x95, 8-(buttons),             /*     REPORT_COUNT (remplissage)      */ \
	0x81, 0x03,                    /*     INPUT (Const,Var,Abs)           */ \
	0x09, 0x00,                    /*     USAGE (Undefined) bootloader    */ \
	0x26, 0xff, 0x00,              /*     LOGICAL_MAXIMUM (255)           */ \
	0x75, 0x08,                    /*     REPORT_SIZE (8)                 */ \
	0x95, 0x01,                    /*     REPORT_COUNT (1)                */ \
	0xb2, 0x02, 0x01,              /*     FEATURE (Data,Var,Abs,Buf)      */ \
	0xc0,                          /*   END_COLLECTION                    */ \
	0xc0                           /* END_COLLECTION                      */

const char atariJoyPad_usbHidReportDescriptor[] PROGMEM = {
	CONTROLLER(0x04, NO_REPORT_ID, 3)				/* Joystick */
};

const char paddles_usbHidReportDescriptor[] PROGMEM = {
	CONTROLLER(0x05, REPORT_ID(ID_PADDLE0), 1),		/* Game Pad */
	CONTROLLER(0x08, REPORT_ID(ID_PADDLE1), 1)		/* Multi-axis Controller */
};
const unsigned char paddles_usbHidReportDescriptorSize = sizeof(paddles_usbHidReportDescriptor);

#define USBDESCR_DEVICE         1

// This is the same descriptor as in devdesc.c, but the product id is 0x0a99 

const char atariJoyPad_usbDescrDevice[] PROGMEM = {    /* USB device descriptor */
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

Gamepad atariJoyPadJoy = {
	.num_reports			=	3,
	.reportDescriptorSize	=	sizeof(atariJoyPad_usbHidReportDescriptor),
	.deviceDescriptorSize	=	sizeof(atariJoyPad_usbDescrDevice),
	.init					=	atariJoyPadInit,
	.update					=	atariJoyPadUpdate,
	.changed				=	atariJoyPadChanged,
	.buildReport			=	atariJoyPadBuildReport,
	.tick					=	atariJoyPadTick,
};

Gamepad *atariJoyPadGetGamepad(void)
{
	atariJoyPadJoy.reportDescriptor = (void*)atariJoyPad_usbHidReportDescriptor;
	atariJoyPadJoy.deviceDescriptor = (void*)atariJoyPad_usbDescrDevice;

	return &atariJoyPadJoy;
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
