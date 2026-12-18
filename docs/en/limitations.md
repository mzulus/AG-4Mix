# Status and limitations

**Confirmed:** 12 V PSU with three independent 5 V rails and star ground (builder), code-derived GPIO mappings (not all cables measured), Bluetooth v2.04 compilation and playback on builder hardware.

**Not included:** six SigmaStudio export headers whose own copyright notices prohibit redistribution; BuyDisplay vendor LCD library; confirmed CS42448-to-ADAU1452 TDM pinout and TFT shield internal netlist; independent full-system compile and electrical test results.

**Bluetooth security note:** the tested firmware automatically approves pairing confirmation requests and uses legacy PIN `0000` where required. It is not a strong access-control mechanism; hardening would need additional on-device tests.

This is complete as **public prototype documentation** with honest limits, not yet a turnkey reproduction bundle.

## Update: 18 December 2026

All five original VU BMP assets from the SD card are now included and checked for format compatibility. Author-specific AutoEQ session logs, presets and backups remain private. The six SigmaStudio export headers and third-party library dependencies are still excluded.
