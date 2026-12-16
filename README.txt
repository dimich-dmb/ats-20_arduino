Naive attempt to improve ATS-20 firmware example for SI4735 library. Just for fun.

Original sources taken from https://github.com/pu2clr/SI4735/tree/77b19393ff1cc54093667c217a3fa80641ff7420/examples/SI47XX_KITS/AliExpress/SI473X_ALL_IN_ONE_OLED_RDS_CHINESE_V3

The goal is to fix obvious bugs and optimize performance with minimal UI changes.

Known current issues:
- Tiny4kOLED SSD1306PrintDevice::print() emits separate I2C transaction for every character
- ATS-20 has 128x64 SSD1306 but Tiny4kOLED initializes it as 128x32
- Wire initialized three times: in Tiny4kOLED::begin(), in SI4735::getDeviceI2CAddress(), in SI4735::setup()
- Bulky and unreliable buttons handling code
- Unclear purpose of some intentional delays. Probably suprefluous
- Configuration saving to EEPROM is unreliable and hard to predict
- Firmware binary includes entire frequency digits font with many unused glyphs
- String literals loaded into RAM
