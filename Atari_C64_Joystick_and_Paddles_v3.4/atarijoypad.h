#include "gamepad.h"
unsigned char jumptobootloader;
Gamepad *atariJoyPadGetGamepad(void);

/* Descripteur HID de la 2e interface USB (les deux paddles) */
extern const char paddles_usbHidReportDescriptor[];
extern const unsigned char paddles_usbHidReportDescriptorSize;

