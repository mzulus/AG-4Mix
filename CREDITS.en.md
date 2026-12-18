# Authors, contributions and acknowledgments

## AG 4Mix creator and hardware builder

- Original mixer concept and functional requirements.
- Hardware selection, purchasing, wiring and physical assembly.
- Electrical power system and mechanical prototype.
- On-hardware verification, listening tests and iterative development.
- Supplying firmware source, photographs and actual module information.
- Final engineering decisions and responsibility for the physical device.

## ChatGPT (OpenAI) — AI-assisted development

ChatGPT provided technical and creative assistance with:

- examining existing ESP32 / Arduino DUE source code;
- drafting and revising firmware changes, including Bluetooth A2DP / I²S buffering;
- debugging compile errors and identifying integration issues;
- analysing wiring and power-supply architecture from source and builder reports;
- producing functional diagrams, documentation, instructions and bilingual presentation;
- organizing the public repository and recording test status and limitations.

**Responsibility:** ChatGPT did not build or physically measure the device. Hardware operation and safety have only been tested by the human builder. Mentioning ChatGPT credits the AI tool; it does **not** imply official OpenAI sponsorship, endorsement or direct participation by its developers in this specific hardware project.

## Vendors and platforms

- [BuyDisplay / EastRising — 9″ LT7683 TFT and Arduino library](https://www.buydisplay.com/low-cost-ips-9-inch-lcd-dislay-1024x600-capacitive-touch-lt7683-w-arduino-library): the builder reports permission to reference/publish supplied code with attribution. Vendor library code is **not** mirrored here.
- [Analog Devices — SigmaStudio](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html).
- [Arduino IDE](https://www.arduino.cc/en/software) and [Arduino Due](https://docs.arduino.cc/hardware/due/).
- [Espressif ESP32 Arduino core](https://github.com/espressif/arduino-esp32).
- [Phil Schatzmann ESP32-A2DP](https://github.com/pschatzmann/ESP32-A2DP) — `BluetoothA2DPSink` library used by the Bluetooth firmware.
- [Cirrus Logic CS42448](https://www.cirrus.com/products/cs42448).
- [Texas Instruments PCM5102A](https://www.ti.com/product/PCM5102A).

Company names and trademarks belong to their respective owners; no manufacturer sponsorship or endorsement is implied.
