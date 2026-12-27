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

# Schematic of the USB Joystick Adapter v3.2
The v3.4 firmware uses the same hardware.

![USBJoystickAdapterSchematic_v3 2](https://user-images.githubusercontent.com/18539931/209212455-df1dc9a4-5eb0-40f1-a42c-67fb9a5d5afb.png)
[USBJoystickAdapter_v3.2.pdf](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/files/10289845/USBJoystickAdapter_v3.0.pdf)

# Supported devices
Compiled code (.HEX) to flash your adapters will be published in the [releases section](https://github.com/retronicdesign/USBJoystickAdapter_v3.4/releases).
- 3DO joypad
- [Amiga mouse](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Amiga,-Atari-and-Mac-Classic-Mouse)
- Amstrad CPC joysticks
- Apple2 joystick *with gender changer
- [Atari 7800 joystick](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Atari-7800-joystick)
- Atari C64 Amiga joystick
- Atari C64 Amiga joystick *for A500 mini
- Atari C64 Amiga joystick *for TheC64 mini and maxi
- Atari C64 Amiga joystick and paddles *combined, 3 controllers **(new)**
- [Atari C64 paddles](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Atari-and-Commodore-64-paddles)
- Atari CX22 trackball
- Atari driving controller
- Atari driving controller *as mouse
- Atari Flashback joystick
- [Atari ST mouse](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Amiga,-Atari-and-Mac-Classic-Mouse)
- Bally Astrocade joystick
- [CD32 gamepad](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Commodore-CD32-gamepad)
- CD32 gamepad *for A500 mini
- Coleco Gemini controller
- [ColecoVision / ADAM controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/ColecoVision-and-ADAM-controllers)
- [ColecoVision Flashback controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/ColecoVision-and-ADAM-controllers)
- Fairchild channel F controller
- Famiclone joypad
- FM Towns Marty joystick
- [Intellivision controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Intellivision-controllers)
- [Intellivision Flashback controller](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Intellivision-controllers) *ATGames and Dollar General versions
- [Mac Classic mouse](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Amiga,-Atari-and-Mac-Classic-Mouse) *with gender changer
- MSX joypad
- Odyssey2 controller
- PC98 mouse **(new)**
- Redoctane DDR dance pad
- [Sega Genesis joypad *3 or 6 buttons](https://github.com/retronicdesign/USBJoystickAdapter_v3.2/wiki/Sega-Genesis-gamepads)
- Sega Genesis joypad *3 or 6 buttons *TheC64 compatible
- TI99-4-4a joystick
- Vectrex joystick
- X68000 Crazy Climber controller **(new)**
- ZX Spectrum interface2 joystick

# Known issues
- Most devices have been checked in simulation only and still need testing on real hardware. Please open an issue if something does not work.
- Atari CX22 trackball: the pointer may move in only one direction on each axis.
- Joystick and paddles combined: on Windows, the current version of Mr.Switcher may not be able to switch this firmware back to the bootloader.

# Compiling
Open the `.cproj` file of the device in Atmel Studio 7. Keep the `usbdrv` and `bootloader` folders beside the device folders, since all projects use them. The paddle projects have two configurations, `Atari` and `C64`.

With GCC 10 or newer, add `-fcommon` to the compiler flags if the linker reports `multiple definition of jumptobootloader`.

# Flashing software
Mr.Switcher see [Mr.Switcher section](https://github.com/retronicdesign/Mr.Switcher)

![Mr Switcher](https://user-images.githubusercontent.com/18539931/209214649-65bd6397-d0e9-4c7b-8d2b-489b6db2d548.jpg)
