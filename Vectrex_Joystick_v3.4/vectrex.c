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
static void VectrexPhase(unsigned char p);
static void VectrexAdcTick(void);
static unsigned char VectrexFilter(unsigned char axis, unsigned int v);
static void VectrexResetRange(void);

static unsigned char channel[2];
static unsigned char old_channel[2];

/* ---- Lecture des potentiometres (v3.4.1) -----------------------------------
 * Chaque axe est un diviseur de tension entre la broche 7 (+5V) et la broche 9
 * (-5V sur la console, masse ici). Curseurs: X = broche 5, Y = broche 6.
 *
 * X: PC3 (ADC3) est sur la broche 5, lecture directe.
 *
 * Y: sur les cartes v3.2, la broche 6 va aussi a PC4 (ADC4), lecture directe.
 *    Sur les cartes v3.3.2 elle ne va qu'a PB4, qui n'a pas d'ADC. On retourne
 *    alors le montage: PB4 alimente le curseur Y, et l'ADC mesure ce qui arrive
 *    aux deux bouts du potentiometre. La chaine X (resistance totale RX, fixe)
 *    sert de resistance de reference. RB et RH = parties basse et haute de Y.
 *
 *    phase   broche 7   broche 9   broche 6    mesure
 *    PH_X    +5V        masse      libre       a (br. 5) = x
 *    PH_HIGH libre      masse      +5V (PB4)   c (br. 5) = x.RX/(RX+RH)
 *    PH_LOW  masse      libre      +5V (PB4)   b (br. 9) = RX/(RX+RB)
 *
 *    d'ou  RB/RX = (1-b)/b,  RH/RX = (a-c)/c  et  y = RB/(RB+RH):
 *    exactement ce que lirait un ADC sur la broche 6, sans connaitre la valeur
 *    des resistances.
 *
 * La carte est reconnue toute seule (VectrexProbe).
 */
#define ADC_X		3		/* PC3 = broche 5 */
#define ADC_Y		4		/* PC4 = broche 6, cartes v3.2 */
#define ADC_PIN9	2		/* PC2 = broche 9 */

#define PH_X		0
#define PH_HIGH		1
#define PH_LOW		2
#define PH_Y		3		/* lecture directe, cartes v3.2 */

/* Apres un changement de phase, les condensateurs de 68 nF (R4/C4, R5/C5) doivent
 * se stabiliser. La duree depend des potentiometres: on attend que deux lectures
 * de suite soient egales, a 1 pres. */
#define SETTLE_MIN		3		/* ticks de 0.6 ms */
#define SETTLE_MAX		50

/* Course de chaque cote du centre (1023 = toute l'echelle). Les resistances aux
 * bouts des potentiometres la limitent. On part de RANGE_MIN et on l'agrandit
 * quand le manche va plus loin: les bouts sont toujours atteints. */
#define RANGE_MIN		440

/* Centre: position du manche au branchement, si elle est plausible */
#define CENTER_TOL		300

static unsigned int range[2][2];		/* [axe][cote] */
static unsigned int range_prev[2][2];
static unsigned int adc_prev;
static unsigned int center[2];			/* 0 = a lire */
static unsigned char phase;
static unsigned char phase_ticks;
static unsigned char has_pc4;			/* 1 = broche 6 reliee a PC4 */
static unsigned int adc_x, adc_high;	/* resultats des phases, 0-2046 */

#define DIVIDER 4	/* conversion 10 bits -> position 0-255 */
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
	/* PB0       = PIN1 = BUT1 (I,1)
	 * PB1       = PIN2 = BUT2 (I,1)
	 * PB2       = PIN3 = BUT3 (I,1)
	 * PB3       = PIN4 = BUT4 (I,1)
	 * PC3&PC1   = PIN5 = curseur X (I,0), PC1 = nc (I,0)
	 * PB4(&PC4) = PIN6 = curseur Y (I,0), PC4 sur cartes v3.2 seulement
	 * PB5       = PIN7 = +5V (O,1)
	 * PD7&PD6   = PIN8 = GND (O,0)
	 * PC2&PC0   = PIN9 = -5V sur la console, GND ici (O,0), PC0 = nc (I,0)
	 */
	
	DDRB &= ~((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3)|(1<<PB4));
	PORTB |= ((1<<PB0)|(1<<PB1)|(1<<PB2)|(1<<PB3));
	PORTB &= ~((1<<PB4));
	DDRB |= (1<<PB5);
	PORTB |= (1<<PB5);

	DDRC &= ~((1<<PC0)|(1<<PC1)|(1<<PC3)|(1<<PC4));
	DDRC |= (1<<PC2);
	PORTC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3)|(1<<PC4));

	DDRD |= ((1<<PD6)|(1<<PD7));
	PORTD &= ~((1<<PD6)|(1<<PD7));

	old_channel[AXIS_X]=old_channel[AXIS_Y]=0;		/* different: force un premier rapport */
	channel[AXIS_X]=channel[AXIS_Y]=127;	/* centre, en attendant la premiere mesure */

	button_state=button_reported_state=0;
	memset(lock_cnt, 0, sizeof(lock_cnt));
	lock_mask = 0;

	/* Horloge de l'ADC: 12 MHz/64 = 187.5 kHz (maximum 200 kHz pour 10 bits).
	 * Avant, le diviseur restait a 2, soit 6 MHz: beaucoup trop vite. */
	ADCSRA = (1<<ADEN)|(1<<ADPS2)|(1<<ADPS1);
	pot_valid[AXIS_X]=pot_valid[AXIS_Y]=0;
	has_pc4 = 0;
	VectrexResetRange();
	VectrexPhase(PH_X);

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

/* Appelee a chaque tick du timer 2 */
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

	VectrexAdcTick();
}

static char VectrexChanged(char id)
{
	return ((button_state != button_reported_state)||(old_channel[AXIS_X] != channel[AXIS_X])||(old_channel[AXIS_Y] != channel[AXIS_Y]));		
}

#define REPORT_SIZE 3

static char VectrexBuildReport(unsigned char *reportBuffer, char id)
{
	if (reportBuffer)
	{
		reportBuffer[0]=channel[AXIS_X];
		reportBuffer[1]=255-channel[AXIS_Y];	/* haut = 0 */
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

/* La broche 6 est-elle reliee a PC4 ? Tout le reste est mis a la masse: si PC4
 * est relie, son pull-up ne peut pas le garder a 1. */
static void VectrexProbe(void)
{
	PORTB &= ~((1<<PB4)|(1<<PB5));
	DDRB |= ((1<<PB4)|(1<<PB5));
	DDRC |= (1<<PC2);
	PORTC |= (1<<PC4);
	_delay_us(10);
	if (!(PINC & (1<<PC4)))
		has_pc4 = 1;
	PORTC &= ~(1<<PC4);
}

/* Met les broches en place pour une phase */
static void VectrexPhase(unsigned char p)
{
	unsigned char mux;

	phase = p;
	phase_ticks = 0;

	/* D'abord tout liberer, puis alimenter */
	DDRB &= ~((1<<PB4)|(1<<PB5));
	PORTB &= ~((1<<PB4)|(1<<PB5));

	if (p == PH_LOW)
	{
		DDRC &= ~(1<<PC2);		/* broche 9 libre, mesuree */
		DDRB |= (1<<PB5);		/* broche 7 a la masse */
		mux = ADC_PIN9;
	}
	else
	{
		DDRC |= (1<<PC2);		/* broche 9 a la masse */
		mux = (p == PH_Y) ? ADC_Y : ADC_X;
	}

	if (p == PH_LOW || p == PH_HIGH)
	{
		PORTB |= (1<<PB4);		/* broche 6 a +5V */
		DDRB |= (1<<PB4);
	}
	else
	{
		PORTB |= (1<<PB5);		/* broche 7 a +5V */
		DDRB |= (1<<PB5);
	}

	/* reference = VCC; une conversion en cours garde l'ancienne entree */
	ADMUX = (1<<REFS0) | mux;
}

static void VectrexResetRange(void)
{
	range[0][0] = range[0][1] = range[1][0] = range[1][1] = RANGE_MIN;
	memset(range_prev, 0, sizeof(range_prev));
	center[0] = center[1] = 0;
}

/* v = 0-2046. Etire la course a toute l'echelle, puis filtre. */
static unsigned char VectrexFilter(unsigned char axis, unsigned int v)
{
	unsigned int mag, m;
	unsigned char side;

	if (!center[axis])
		center[axis] = (v > 1023-CENTER_TOL && v < 1023+CENTER_TOL) ? v : 1023;
	m = center[axis];
	side = (v >= m);
	mag = side ? v-m : m-v;

	/* deux mesures de suite, pour ne pas apprendre un parasite */
	m = (mag < range_prev[axis][side]) ? mag : range_prev[axis][side];
	if (m > range[axis][side])
		range[axis][side] = m;
	range_prev[axis][side] = mag;
	range_prev[axis][side^1] = 0;

	m = range[axis][side];
	m -= m/32;					/* le bout est atteint un peu avant la fin */
	mag = (unsigned long)mag*512/m;
	if (mag > 511)
		mag = 511;
	return potFilter(axis, side ? 512+mag : 512-mag);
}

/* Appelee a chaque tick (0.6 ms). La conversion lancee au tick precedent est
 * finie depuis longtemps (70 us): il n'y a jamais d'attente active. */
static void VectrexAdcTick(void)
{
	unsigned int v;
	int diff;
	unsigned long low, high;

	/* La conversion precedente (la premiere apres un changement ne compte pas) */
	v = ADCW;
	ADCSRA |= (1<<ADSC);		/* conversion suivante */
	diff = v - adc_prev;
	adc_prev = v;
	if (++phase_ticks < (has_pc4 ? 2 : SETTLE_MIN))
		return;
	if (!has_pc4 && phase_ticks < SETTLE_MAX && (diff > 1 || diff < -1))
		return;
	v *= 2;						/* 0-2046 */

	switch (phase)
	{
	case PH_X:
		adc_x = v;
		if (has_pc4)
		{
			channel[AXIS_X] = VectrexFilter(AXIS_X, adc_x);
			VectrexPhase(PH_Y);
		}
		else
			VectrexPhase(PH_HIGH);
		break;

	case PH_Y:
		channel[AXIS_Y] = VectrexFilter(AXIS_Y, v);
		VectrexPhase(PH_X);
		break;

	case PH_HIGH:
		adc_high = v;
		VectrexPhase(PH_LOW);
		break;

	default:	/* PH_LOW */
		if (v < 200 || adc_high < 16)
		{
			/* Rien n'arrive au bout du potentiometre: manette debranchee */
			channel[AXIS_X] = channel[AXIS_Y] = 127;
			pot_valid[AXIS_X] = pot_valid[AXIS_Y] = 0;
			VectrexResetRange();
		}
		else
		{
			channel[AXIS_X] = VectrexFilter(AXIS_X, adc_x);
			if (adc_x < adc_high)
				adc_x = adc_high;
			low = (unsigned long)(2046-v)*adc_high/64;
			high = (unsigned long)(adc_x-adc_high)*v/64;
			if (low+high)
				channel[AXIS_Y] = VectrexFilter(AXIS_Y, low*2046/(low+high));
			VectrexProbe();
		}
		VectrexPhase(PH_X);
		break;
	}
}
