# Worked example: an idle-entry counter (IC-7300)

`idle_counter.c` is a tiny firmware modification for the IC-7300: it increments
its own RAM word each time the stock idle function is entered. It touches no
peripherals, EEPROM, or transmit code. Its initial value is part of the linked
image, and the generated `build.json` records the RAM address of its counter.

This is an example of the kind of small C modification the firmware-customisation
wizard (`desktop/fwmod`) can build and apply. **Bring your own firmware:** you
supply an IC-7300 firmware image you are entitled to use — nothing is bundled
here. The wizard compiles `idle_counter.c`, hooks it into the stock idle loop,
and writes out a patch against your image. On a host without Clang, a
cross-`gcc` (for example `arm-none-eabi-gcc`) can be used instead.

The counter is an entry count, not a timer or a key-press count; it may already
be non-zero after an ordinary boot.
