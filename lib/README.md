# Third-party source revisions

The following public GitHub repositories were fetched as shallow checkouts and
are compiled by this project:

| Repository | Revision | Use |
| --- | --- | --- |
| [sparkfun/SparkFun_ICM-20948_ArduinoLibrary](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary) | `32cf0614bccf0d8cff32fbc4260097ac10e5b714` | `src/util/ICM_20948_C.c` portable C API |
| [pololu/vl53l1x-st-api-arduino](https://github.com/pololu/vl53l1x-st-api-arduino) | `efe4fafae8aed7b880b21ddec5fdfd51ae62ae6e` | ST VL53L1X C API and type definitions |

Review each repository's license file before redistributing the firmware or
modified library sources. SparkFun's u-blox GNSS v3 Arduino library is linked
from the project README for reference; it is not compiled because this bare
metal project consumes the module's standard NMEA stream directly.
