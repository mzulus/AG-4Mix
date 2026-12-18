# Rights and licenses / Prawa do materiałów

**Public access is not the same as an open-source license.** Until the author explicitly chooses a license, no permission to reuse, modify or redistribute original AG 4Mix materials is granted merely by their publication. Existing third-party licenses and notices remain in force.

## Firmware source

- Original code authored for the project is displayed for educational and documentation purposes; no repository-wide MIT/GPL license has been assigned by the author.
- Dependencies such as BuyDisplay `LCD.h`, Arduino core, ESP32 core and Arduino/ESP32 Bluetooth libraries are not copied into the repository; obtain them from official sources under their respective licenses.

## SigmaStudio exports

The six original exported headers supplied with ESP32 #1 include an Analog Devices copyright notice stating that the material may not be redistributed to third parties. They have therefore been **excluded** from the public package. A public comment by an ADI engineer about sharing exports is not a formal replacement for the explicit notice in the supplied files. The privately retained source backup is **not for GitHub**.

ADI references:

- [SigmaStudio product](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html)
- [Analog Devices EngineerZone discussion on exported headers](https://ez.analog.com/dsp/sigmadsp/f/q-a/550480/dspproj-file-eula/435925)
- [SigmaStudio license statement and generated code](https://ez.analog.com/dsp/sigmadsp/a/documents/do26344/can-adi-provide-or-support-the-usb-interface-firmware-code-for-my-self-assembled-pcb-or-end-product)

**Consequence:** public ESP32 #1 firmware cannot be compiled unchanged from the public repository. Users must obtain legal, version-matched SigmaStudio exports. The generated address map must match the source code exactly.

## Hardware photos

The included construction photos were supplied by the AG 4Mix builder and processed solely to remove embedded metadata and reduce size. They are illustrative; no blanket reuse license is asserted.

---

**PL — skrót:** repozytorium jest publicznie dostępne, lecz autor nie wybrał jeszcze licencji open source. Sześć eksportów `.h` z SigmaStudio usunięto z wydania publicznego ze względu na ich zastrzeżenia licencyjne. Firmware ESP32 #1 wymaga tych zgodnych plików do kompilacji.
