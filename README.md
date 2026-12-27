![Joyv3 2](https://user-images.githubusercontent.com/18539931/209214874-d44410cd-c410-4dcb-a8c0-da0bec944849.jpg)
# USB Joystick Adapter v3.4
This repository contains all firmware sources for the Retronic Design's USB Joystick Adapter for all supported devices. This code is provided under a GPLv3 licence and does not offer any warranty whatsoever. This is for development and testing purposes.

# What's new in v3.4
- **Lower latency**: joysticks and mice are polled every 1 ms (10 ms for the Sega Genesis joypads), and a report that is still waiting to be sent is replaced by the latest state.
- **New debounce**: a button press or release is accepted immediately, then contact bounces are ignored for a few milliseconds.
- **USB device names**: each type of joystick or mouse now has its own name, except the CD32 gamepad for A500 mini, which keeps the name the console expects.
- **Sega Genesis**: timing fixes for the 6-button joypads, based on the work of [onebitboy](https://github.com/retronicdesign/USBJoystickAdapter_v3.3/pull/2). Thank you!
- **New devices**: Atari C64 Amiga joystick and paddles combined (seen as 3 separate controllers), PC98 mouse and X68000 Crazy Climber controller.
- **ColecoVision Flashback controller**: brought over from v3.2.
- **Single copy of V-USB**: all devices now share the same `usbdrv` folder.

# Latency Test Results on [GAMEPADLA](https://gamepadla.com/)

- **Minimal latency:** 0.85 ms
- **Average latency:** 5.1 ms
- **Maximum Latency:** 9.88 ms
- **Jitter:** 2.3 ms

<img width="2462" height="1406" alt="latency_results_comparison_1798396672405" src="https://github.com/user-attachments/assets/99ac54b2-96a0-4f28-8517-262d0d4e7ee2" />
- Tested on Windows 10.0.19041
- Test Type: Button
- Connexion: Cable

# Schematic of the USB Joystick Adapter v3.3.2
The v3.4 firmware uses the same hardware.

<img width="3300" height="2550" alt="image" src="https://github.com/user-attachments/assets/71ca956a-f3fe-4dfa-907f-7d6b2b8ba664" />

# Supported devices
Compiled code (.HEX) to flash your adapters will be published in the [releases section](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/releases).
- [3DO joypad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/3DO-joypad)
- [Amiga mouse](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Amiga-Atari-Mac-and-PC98-mouse#amiga-mouse)
- [Amstrad CPC joysticks](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#amstrad-cpc)
- [Apple2 joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Analog-joysticks#apple-ii) *with gender changer
- [Atari 7800 joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Atari-7800-joystick)
- [Atari C64 Amiga joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#atari-commodore-64-and-amiga)
- [Atari C64 Amiga joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#button-numbers) *for A500 mini
- [Atari C64 Amiga joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#button-numbers) *for TheC64 mini and maxi
- [Atari C64 Amiga joystick and paddles](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Atari-and-Commodore-64-paddles#joystick-and-paddles-combined) *combined, 3 controllers **(new)**
- [Atari C64 paddles](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Atari-and-Commodore-64-paddles)
- [Atari CX22 trackball](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Atari-driving-controller-and-trackball#atari-cx22-trackball)
- [Atari driving controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Atari-driving-controller-and-trackball#atari-driving-controller)
- [Atari driving controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Atari-driving-controller-and-trackball#atari-driving-controller) *as mouse
- [Atari Flashback joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Famiclone-and-Atari-Flashback-joypads#atari-flashback-joystick)
- [Atari ST mouse](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Amiga-Atari-Mac-and-PC98-mouse#atari-st-mouse)
- [Bally Astrocade joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Analog-joysticks#bally-astrocade)
- [CD32 gamepad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Commodore-CD32-gamepad)
- [CD32 gamepad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Commodore-CD32-gamepad#usb-report) *for A500 mini
- [Coleco Gemini controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Analog-joysticks#coleco-gemini)
- [ColecoVision / ADAM controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/ColecoVision-and-ADAM-controllers)
- [ColecoVision Flashback controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/ColecoVision-and-ADAM-controllers#pinout-of-the-colecovision-flashback-controller)
- [Fairchild Channel F controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#fairchild-channel-f)
- [Famiclone joypad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Famiclone-and-Atari-Flashback-joypads#famiclone-joypad)
- [FM Towns Marty joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#fm-towns-marty)
- [Intellivision controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Intellivision-controllers)
- [Intellivision Flashback controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Intellivision-controllers#pinout-of-the-intellivision-flashback-controller) *ATGames and Dollar General versions
- [Mac mouse (128K, 512K, Plus)](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Amiga-Atari-Mac-and-PC98-mouse#early-macintosh-mouse) *with gender changer
- [MSX joypad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#msx)
- [Odyssey2 controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#odyssey)
- [PC98 mouse](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Amiga-Atari-Mac-and-PC98-mouse#pc-98-mouse) *with gender changer **(new)**
- [RedOctane DDR dance pad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#redoctane-ddr-dance-pad)
- [Sega Genesis joypad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Sega-Genesis-gamepads) *3 or 6 buttons
- [Sega Genesis joypad](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Sega-Genesis-gamepads#usb-report) *3 or 6 buttons *TheC64 compatible
- [TI99-4-4a joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#ti-994a) *one joystick only
- [Vectrex joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Analog-joysticks#vectrex)
- [X68000 Crazy Climber controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#x68000-crazy-climber) **(new)**
- [ZX Spectrum Interface 2 joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/wiki/Digital-joysticks#zx-spectrum-interface-2)

# Known issues
- Most devices have been checked in simulation only and still need testing on real hardware. Please open an issue if something does not work.
- Joystick and paddles combined: on Windows, the current version of Mr.Switcher may not be able to switch this firmware back to the bootloader. Use alternative method to force bootloader.

# Compiling
Open the `.cproj` file of the device in Atmel Studio 7. Keep the `usbdrv` and `bootloader` folders beside the device folders, since all projects use them. The paddle projects have two configurations, `Atari` and `C64`.

With GCC 10 or newer, add `-fcommon` to the compiler flags if the linker reports `multiple definition of jumptobootloader`.

# Flashing software
Mr.Switcher see [Mr.Switcher section](https://github.com/retronicdesign/Mr.Switcher)

![Mr Switcher](https://user-images.githubusercontent.com/18539931/209214649-65bd6397-d0e9-4c7b-8d2b-489b6db2d548.jpg)
