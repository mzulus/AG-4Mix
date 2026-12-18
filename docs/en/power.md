# Power and grounding

A single **12 V DC switching PSU** feeds three independent **12→5 V DC/DC** converters: A (ADAU1452/CS42448 audio section), B (two ESP32-WROOM boards plus DAC), C (Arduino DUE, shield, 9″ TFT and joystick). All ground returns meet at one main PSU ground point (star ground). Ferrite bead, 47 µF and 100 nF capacitors are fitted at module power inputs. The design has no Raspberry Pi and no cartridge fuses in the documented prototype.

Always verify the rated 5 V input of each board before connection. Additional ground paths may exist through shielded signal cables.

![Power diagram](../../hardware/diagrams/01_ZASILANIE_OBRAZKOWE.png)
