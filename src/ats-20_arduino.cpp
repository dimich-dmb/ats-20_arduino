/*
  This sketch SHOULD work with the Chinese KIT sold on AliExpress, eBay and Amazon
  ATTENTION:
  IT IS NOT TESTED ENOUGH. SO, DO NOT TRY IT IF YOU DON'T KNOW WHAT ARE YOU DOING.
  YOU MUST BE ABLE TO GO BACK TO THE PREVIOUS VERSION IF THIS SKETCH DOES NOT WORK FOR YOU.

  New features:

   1) The final code (HEX file) is about 2.5K smaller than the previous one (now  you have more memory to add new features);
   2) All the previous status of the receiver can be rescued when you turn it on (including SSB mode, bandwidth, volume, frequency, BFO etc);
   3) The bandwidth now is a property of the band (you can use different bandwidth for different bands);
   4) Bandwidth control on FM mode (Auto, 110, 84, 60 and 40 kHz);
   5) FM/RDS presentation improved;
   6) The seek function was improved (it is more precise on FM mode). The seek direction is controlled by the encoder (clockwise or counter-clockwise . Press encoder push button for seeking;
   7) Steps: 1, 5, 9, 10 and 50 kHz;
   8) Now you can configure MW band space to 9 or 10 kHz;
   9) New FM band from 64 to 84 MHz;
  10) Added a MW band for Europe, Africa and Asia
  11) The frequency on Display is bigger than the previous version;
  12) Now the bandwidth sequence is ordered by bandwidth values.

  ATTENTION: Turn your receiver on with the encoder push button pressed at first time to RESET the eeprom content.

  ARDUINO LIBRARIES:
  1) This sketch uses the Rotary Encoder Class implementation from Ben Buxton (the source code is included together with this sketch). You do not need to install it;
  2) Tiny4kOLED Library and TinyOLED-Fonts (on your Arduino IDE, look for this library on Tools->Manage Libraries).
  3) PU2CLR SI4735 Arduino Library (on your Arduino IDE look for this library on Tools->Manage Libraries).


  ABOUT THE EEPROM:

  ATMEL says the lifetime of an EEPROM memory position is about 100,000 writes.
  For this reason, this sketch tries to avoid save unnecessary writes into the eeprom.
  So, the condition to store any status of the receiver is changing the frequency,  bandwidth, volume, band or step  and 10 seconds of inactivity.
  For example, if you switch the band and turn the receiver off immediately, no news information will be written into the eeprom.
  But you wait 10 seconds after changing anything, all new information will be written.


  ABOUT SSB PATCH:

  First of all, it is important to say that the SSB patch content is not part of this library. The paches used here were made available by Mr.
  Vadim Afonkin on his Dropbox repository. It is important to note that the author of this library does not encourage anyone to use the SSB patches
  content for commercial purposes. In other words, this library only supports SSB patches, the patches themselves are not part of this library.

  In this context, a patch is a piece of software used to change the behavior of the SI4735 device.
  There is little information available about patching the SI4735 or Si4732 devices. The following information is the understanding of the author of
  this project and it is not necessarily correct. A patch is executed internally (run by internal MCU) of the device.
  Usually, patches are used to fixes bugs or add improvements and new features of the firmware installed in the internal ROM of the device.
  Patches to the SI4735 are distributed in binary form and have to be transferred to the internal RAM of the device by
  the host MCU (in this case Arduino). Since the RAM is volatile memory, the patch stored into the device gets lost when you turn off the system.
  Consequently, the content of the patch has to be transferred again to the device each time after turn on the system or reset the device.

  ATTENTION: The author of this project does not guarantee that procedures shown here will work in your development environment.
  Given this, it is at your own risk to continue with the procedures suggested here.
  This library works with the I2C communication protocol and it is designed to apply a SSB extension PATCH to CI SI4735-D60.
  Once again, the author disclaims any liability for any damage this procedure may cause to your SI4735 or other devices that you are using.

  Features of this sketch:

  Prototype documentation: https://pu2clr.github.io/SI4735/
  PU2CLR Si47XX API documentation: https://pu2clr.github.io/SI4735/extras/apidoc/html/

  By Ricardo Lima Caratti, April  2021.
*/

#include <Arduino.h>

#include <SI4735.h>
#include <EEPROM.h>
#include "ssd1306.h"
#include <font8x16atari.h> // Please, install the TinyOLED-Fonts library
#include "Rotary.h"

#include "patch_ssb_compressed.h"    // Compressed SSB patch version (saving almost 1KB)

const size_t size_content = sizeof ssb_patch_content; // See ssb_patch_content.h
const size_t cmd_0x15_size = sizeof cmd_0x15;         // Array of lines where the 0x15 command occurs in the patch content.

#define FM_BAND_TYPE 0
#define MW_BAND_TYPE 1
#define SW_BAND_TYPE 2
#define LW_BAND_TYPE 3

// OLED Diaplay constants
#define RST_PIN -1        // Define proper RST_PIN if required.

#define RESET_PIN 12       // PB4

// Enconder PINs
#define ENCODER_PIN_A 2    // PD2
#define ENCODER_PIN_B 3    // PD3

// Buttons controllers
#define MODE_SWITCH 4      // PD4 Switch MODE (Am/LSB/USB)
#define BANDWIDTH_BUTTON 5 // PD5 Used to select the banddwith. Values: 1.2, 2.2, 3.0, 4.0, 0.5, 1.0 kHz
#define VOL_UP 6           // PD6 Volume Up
#define VOL_DOWN 7         // PD7 Volume Down
#define BAND_BUTTON_UP 8   // PB0 Next band
#define BAND_BUTTON_DOWN 9 // PB1 Previous band
#define STEP_SWITCH 10     // PB2 Used to select the increment or decrement frequency step (1, 5 or 10 kHz)
#define AGC_SWITCH 11      // PB3 Switch AGC ON/OF
#define BFO_SWITCH 14      // PC0 Used to select the enconder control (BFO or VFO)

#define BAT_VOLTAGE_PIN PIN_A2

#define MIN_ELAPSED_TIME 100
#define MIN_ELAPSED_RSSI_TIME 150

#define DEFAULT_VOLUME 20 // change it for your favorite sound volume

#define FM 0
#define LSB 1
#define USB 2
#define AM 3
#define LW 4

#define SSB 1

#define STORE_TIME 10000 // Time of inactivity to make the current receiver status writable (10s / 10000 milliseconds).

#define ARRAY_SIZE(x)   (sizeof(x)/sizeof(*(x)))

const uint8_t app_id =  39; // Useful to check the EEPROM content before processing useful data
const int eeprom_address = 0;
unsigned long storeTime = 0;

const char *bandModeDesc[] = {"FM ", "LSB", "USB", "AM "};
uint8_t currentMode = FM;
uint8_t seekDirection = 1;

bool bfoOn = false;

bool ssbLoaded = false;
bool fmStereo = true;

int currentBFO = 0;

unsigned long elapsedRSSI = 0;
unsigned long elapsedButton = 0;

// Encoder control variables
volatile int8_t encoderCount = 0;

// Some variables to check the SI4735 status
uint16_t currentFrequency;
uint16_t previousFrequency;
uint16_t minFreq;
uint16_t maxFreq;
uint16_t bandWidth;
uint8_t currentStep = 1;
uint8_t currentBFOStep = 25;

// Datatype to deal with bandwidth on AM, SSB and FM in numerical order.
// Ordering by bandwidth values.
typedef struct
{
    uint8_t idx;      // SI473X device bandwidth index value
    const char *desc; // bandwidth description
} Bandwidth;

Bandwidth bandwidthSSB[] = {
    {4, "0.5"},  // 0
    {5, "1.0"},  // 1
    {0, "1.2"},  // 2
    {1, "2.2"},  // 3
    {2, "3.0"},  // 4  - default
    {3, "4.0"}   // 5
}; // 3 = 4kHz
#define bwIdxSSB_default 4
#define bwIdxSSB_last (ARRAY_SIZE(bandwidthSSB) - 1)
uint8_t bwIdxSSB = bwIdxSSB_default;

const int maxFilterAM = 15;
Bandwidth bandwidthAM[] = {
    {4, "1.0"},   // 0
    {5, "1.8"},   // 1
    {3, "2.0"},   // 2
    {6, "2.5"},   // 3
    {2, "3.0"},   // 4 - default
    {1, "4.0"},   // 5
    {0, "6.0"}    // 6
};
#define bwIdxAM_default 4
#define bwIdxAM_last (ARRAY_SIZE(bandwidthAM) - 1)
uint8_t bwIdxAM = bwIdxAM_default;

Bandwidth bandwidthFM[] = {
    {0, "AUT"}, // Automatic - default
    {1, "110"}, // Force wide (110 kHz) channel filter.
    {2, "84 "},
    {3, "60 "},
    {4, "40 "}
};
#define bwIdxFM_default 0
#define bwIdxFM_last (ARRAY_SIZE(bandwidthFM) - 1)
uint8_t bwIdxFM = bwIdxFM_default;

// Atenuação and AGC
uint8_t agcIdx = 0;
uint8_t agcNdx = 0;

/*
   Band data structure
*/
typedef struct
{
    uint8_t bandType;     // Band type (FM, MW or SW)
    uint16_t minimumFreq; // Minimum frequency of the band
    uint16_t maximumFreq; // maximum frequency of the band
    uint16_t currentFreq; // Default frequency or current frequency
    uint16_t currentStep; // Defeult step (increment and decrement)
    uint8_t  bandwidth;  // Bandwidth local table index.
} Band;

/*
   Band table
   To add a new band, all you have to do is insert a new line in the table below. No extra code will be needed.
   Remove or comment a line if you do not want a given band
   You have to RESET the eeprom after modiging this table.
   Turn your receiver on with the encoder push button pressed at first time to RESET the eeprom content.
*/
Band band[] = {
    {FM_BAND_TYPE, 6400,  8400,  7000, 10, 0},  // FM from 64 to 84 MHz
    {FM_BAND_TYPE, 8400, 10800, 10570, 10, 0},
    {LW_BAND_TYPE,   149,   530,   300, 1, 4},
    {MW_BAND_TYPE,   531,  1701,   783, 9, 4},  // MW for Europe, Africa and Asia
    {SW_BAND_TYPE,  1800,  3500,  1900, 5, 4},  // 160 meters
    {SW_BAND_TYPE,  3500,  3800,  3650, 1, 4},  // 80 meters amateur
    {SW_BAND_TYPE,  3800,  4500,  3700, 5, 4},  // 80 meters broadcast
    {SW_BAND_TYPE,  4500,  7000,  6000, 5, 4},
    {SW_BAND_TYPE,  7000,  7200,  7100, 1, 4},  // 40 meters amateur
    {SW_BAND_TYPE,  7200,  7800,  7200, 5, 4},  // 40 meters
    {SW_BAND_TYPE,  7800, 14000,  9600, 5, 4},
    {SW_BAND_TYPE, 14000, 14500, 14200, 5, 4},  // 20 meters
    {SW_BAND_TYPE, 14500, 26200, 15000, 5, 4},
    {SW_BAND_TYPE, 26200, 27900, 27500, 1, 4},  // CB band (11 meters)
    {SW_BAND_TYPE, 27900, 30000, 28400, 5, 4}   // 10 meters
};
#define band_default 1
#define band_last (ARRAY_SIZE(band) - 1)
uint8_t bandIdx = band_default;

uint8_t rssi = 0;
uint8_t stereo = 1;
uint8_t volume = DEFAULT_VOLUME;

// Devices class declarations
Rotary encoder = Rotary(ENCODER_PIN_A, ENCODER_PIN_B);
SI4735 si4735;

static const DCfont& mainFont { TinyOLED4kfont6x8 };

ssd1306::display<SSD1306, ssd1306::OLED_128x64> oled(&mainFont);

// Use Rotary.h and  Rotary.cpp implementation to process encoder via interrupt
void rotaryEncoder()
{
    uint8_t encoderStatus = encoder.process();
    int8_t ecnt = encoderCount;

    switch (encoderStatus) {
    case DIR_CW:
      if (ecnt < 127)
        ecnt++;
      break;

    case DIR_CCW:
      if (ecnt > -127)
        ecnt--;
      break;

    default:
      return;
    }

    encoderCount = ecnt;
}

/*
 * Clean the content of the third line (line 2 - remember the first line is 0)
 */
void cleanBfoRdsInfo()
{
    oled.setCursor(0, 2);
    oled.fillLength(0, 128);
}

/*
   This function loads the contents of the ssb_patch_content array into the CI (Si4735) and starts the radio on
   SSB mode.
*/
void loadSSB()
{
    oled.setCursor(0, 2);
    oled.print(F("  Switching to SSB  "));
    // si4735.setI2CFastModeCustom(850000); // It is working. Faster, but I'm not sure if it is safe.
    si4735.setI2CFastModeCustom(500000);
    si4735.queryLibraryId(); // Is it really necessary here? I will check it.
    si4735.patchPowerUp();
    delay(50); // why ?
    si4735.downloadCompressedPatch(ssb_patch_content, size_content, cmd_0x15, cmd_0x15_size);
    si4735.setSSBConfig(bandwidthSSB[bwIdxSSB].idx, 1, 0, 1, 0, 1);
    si4735.setI2CFastModeCustom(TWI_FREQ);
    ssbLoaded = true;
    // oled.clear();
    cleanBfoRdsInfo();
}

class UIntStrRight
{
    char digits[7];  // max digits (5) + dot (1) + nul (1)
public:
    // size must not be 0
    UIntStrRight(uint16_t value, uint8_t size, uint8_t fract, uint8_t pad)
    {
        if (size > 6) {
            size = 6;
        }

        char *p = digits + size;
        *p-- = '\0';

        while (pad--) {
            if (size-- == 0)
                return;
            *p-- = ' ';
        }

        if (fract) {
            do {
                if (size-- == 0)
                    return;
                *p-- = value % 10 + '0';
                value /= 10;
            } while (--fract);
            if (size-- == 0)
                return;
            *p-- = '.';
        }

        do {
            if (size-- == 0)
                return;
            *p-- = value % 10 + '0';
        } while (value /= 10);

        while (size--) {
            *p-- = ' ';
        }
    }

    const char *string() const
    {
        return digits;
    }
};

class SIntStrLeft
{
    char digits[7]; // max digits (5) + sign (1) + nul (1)
    uint8_t offset;
public:
    SIntStrLeft(int16_t value)
    {
        uint16_t vabs;
        bool neg = value < 0;
        if (neg) {
            vabs = -value;
        } else {
            vabs = value;
        }

        offset = 6;
        char *p = digits + offset;
        *p-- = '\0';

        do {
            *p-- = vabs % 10 + '0';
        } while (--offset && (vabs /= 10));

        if (neg && offset) {
            offset--;
            *p-- = '-';
        }
    }

    const char *string() const
    {
        return digits + offset;
    }
};


// left aligned signed int with optional padding

// Show current frequency
void showFrequency()
{
    const char *unit;
    uint8_t fract;
    uint8_t pad = 0;

    switch (band[bandIdx].bandType) {
    case FM_BAND_TYPE:
        unit = "MHz";
        fract = 2;
        break;
    case SW_BAND_TYPE:
        unit = "MHz";
        fract = 3;
        break;
    default:
        unit = "kHz";
        fract = 0;
        pad = 1;
    }

    UIntStrRight freqDisplay {currentFrequency, 6, fract, pad };

    oled.invertOutput(bfoOn);

    oled.setFont(&TinyOLED4kfont8x16atari);
    oled.setCursor(34, 0);
    oled.print(freqDisplay.string());
    oled.setFont(&mainFont);

    oled.invertOutput(false);

    const char *bandMode = bandModeDesc[currentMode];

    if (currentMode == AM && currentFrequency < 520) {
        bandMode = "LW ";
    }

    oled.setCursor(0, 0);
    oled.print(bandMode);

    oled.setCursor(95, 0);
    oled.print(unit);
}

// TODO: averaging
void show_battery_voltage()
{
    static int vbat_raw_cached = 0;
    auto vbat_raw = analogRead(BAT_VOLTAGE_PIN);
    if (vbat_raw == vbat_raw_cached) {
        return;
    }
    vbat_raw_cached = vbat_raw;

    // Inaccurate but simple
    unsigned int vbat_cv = vbat_raw * 123ul / 256;  // Vref * 1.5 / 1023

    UIntStrRight str { vbat_cv, 4, 2, 0 };

    oled.setCursor(10*mainFont.width, 3);
    oled.print(str.string());
    oled.print('V');
}

/* *******************************
   Shows RSSI status
*/
void showRSSI()
{
    uint8_t bars = rssi / 2;
    if (bars > 31) {
        bars = 31;
    }
    oled.setCursor(128 - 33, 3);
    oled.startData();
    oled.sendData(0xF8);
    oled.repeatData(0xF0, bars);
    oled.repeatData(0x80, 31 - bars);
    oled.sendData(0xFC);
    oled.end();

    if (currentMode == FM) {
        oled.setCursor(18, 0);
        if (si4735.getCurrentPilot()) {
            oled.invertOutput(true);
            oled.print('s');
            oled.invertOutput(false);
        } else {
            oled.print(' ');
        }
    }
}

/*
   Shows the volume level on LCD
*/
// cols 7..8, length: always 2
void showVolume()
{
    uint8_t volume = si4735.getCurrentVolume();
    UIntStrRight str { volume, 2, 0, 0 };
    oled.setCursor(7*mainFont.width, 3);
    oled.print(str.string());
}

/*
   Shows the BFO current status.
   Must be called only on SSB mode (LSB or USB)
*/
void showBFO()
{
    SIntStrLeft str(currentBFO);

    oled.setCursor(0, 2);
    oled.startData();
    oled.print_naked(F("BFO: "));
    oled.print_naked(str.string());
    oled.print_naked(F(" Hz"));
    oled.repeatData(0, (6 - strlen(str.string()))*mainFont.width); // ! Unsafe and suboptimal
    oled.end();

    str = SIntStrLeft(currentBFOStep);
    oled.setCursor(93, 2);
    oled.print(F("S:"));
    oled.print(str.string());
    // for now currentBFOStep is always 2 digits, no need to clear
    // oled.fillLength(0, 93+(2+3)*6 - oled.getCursorX());
}

char *stationName;
char bufferStatioName[20];
unsigned long rdsElapsed = 0;

char oldBuffer[15];

/*
 * Show the Station Name.
 */
void showRDSStation()
{
    char *po, *pc;
    int col = 0;

    po = oldBuffer;
    pc = stationName;
    while (*pc) {
        if ( *po != *pc ) {
            oled.setCursor(col, 2);
            oled.print(*pc);
        }
        *po = *pc;
        po++;
        pc++;
        //col+=10; // why 10 ?
        col += 6; // font width
    }
    // strcpy(oldBuffer, stationName);
    delay(120); // why?
}

/**
   SHow bandwidth on AM,SSB and FM mode
*/
void showBandwidth()
{
    // TODO: print directly
    char bw[10];

    strcpy(bw, "BW:");
    // .desc is 3 characters

    if (currentMode == LSB || currentMode == USB) {
        strcat(bw, bandwidthSSB[bwIdxSSB].desc);
        showBFO();
    } else if (currentMode == AM) {
        strcat(bw, bandwidthAM[bwIdxAM].desc);
    } else {
        strcat(bw, bandwidthFM[bwIdxFM].desc);
    }
    oled.setCursor(0, 3);
    oled.print(bw);
    // for now bandwidth length is always 6 characters, no need to clear
    // oled.fillLength(0, 0+(3+3)*6 - oled.getCursorX());
}

/*
    Show some basic information on display
*/
void showStatus()
{
    // temporary workaround to clear "s" stereo indicator
    oled.setCursor(3*mainFont.width, 0);
    oled.fillLength(0, mainFont.width);

    showFrequency();

    SIntStrLeft str(currentStep);

    oled.setCursor(93, 1);
    oled.startData();
    oled.print_naked(F("S:"));
    oled.print_naked(str.string());
    // for now currentStep is 2 digits max
    oled.repeatData(0, (2 - strlen(str.string()))*mainFont.width); // ! Unsafe and suboptimal
    oled.end();

    showBandwidth();

    // Show AGC Information
    // si4735.getAutomaticGainControl();
    oled.setCursor(0, 1);
    oled.startData();
    if (agcIdx == 0) {
        oled.print_naked(F("AGC"));
    } else {
        oled.print_naked('-');
        SIntStrLeft str(agcNdx);
        oled.print_naked(str.string());
        // for now both "AGC" and -agcNdx are 3 digits max
        oled.repeatData(0, (2 - strlen(str.string()))*mainFont.width);  // ! Unsafe and suboptimal
    }
    oled.end();

    showRSSI();
    showVolume();
}

/*
 * To store any change into the EEPROM, it is needed at least STORE_TIME  milliseconds of inactivity.
 */
void resetEepromDelay()
{
    storeTime = millis();
    previousFrequency = 0;
}

/*
   Switch the radio to current band.
   The bandIdx variable points to the current band.
   This function change to the band referenced by bandIdx (see table band).
*/
void useBand()
{
    cleanBfoRdsInfo();

    minFreq = band[bandIdx].minimumFreq;
    maxFreq = band[bandIdx].maximumFreq;
    bandWidth = maxFreq - minFreq + 1;

    currentFrequency = band[bandIdx].currentFreq;
    currentStep = band[bandIdx].currentStep;

    if (band[bandIdx].bandType == FM_BAND_TYPE) {
        currentMode = FM;
        si4735.setTuneFrequencyAntennaCapacitor(0);
        si4735.setFM(minFreq, maxFreq, currentFrequency, currentStep);
        si4735.setSeekFmLimits(minFreq, maxFreq);
        si4735.setSeekFmSpacing(currentStep);
        bfoOn = ssbLoaded = false;
        si4735.setRdsConfig(1, 2, 2, 2, 2);
        bwIdxFM = band[bandIdx].bandwidth;
        si4735.setFmBandwidth(bandwidthFM[bwIdxFM].idx);
    } else {
        if (band[bandIdx].bandType == MW_BAND_TYPE || band[bandIdx].bandType == LW_BAND_TYPE) {
            si4735.setTuneFrequencyAntennaCapacitor(0);
        } else {
            si4735.setTuneFrequencyAntennaCapacitor(1);
        }

        if (ssbLoaded) {
            si4735.setSSB(minFreq, maxFreq, currentFrequency, currentStep, currentMode);
            si4735.setSSBAutomaticVolumeControl(1);
            si4735.setSsbSoftMuteMaxAttenuation(0); // Disable Soft Mute for SSB
            bwIdxSSB = band[bandIdx].bandwidth;
            si4735.setSSBAudioBandwidth(bandwidthSSB[bwIdxSSB].idx);
            si4735.setSSBBfo(currentBFO);
        } else {
            currentMode = AM;
            si4735.setAM(minFreq, maxFreq, currentFrequency, currentStep);
            si4735.setAutomaticGainControl(agcIdx != 0, agcNdx);
            si4735.setAmSoftMuteMaxAttenuation(6); // // Disable Soft Mute for AM
            bwIdxAM = band[bandIdx].bandwidth;
            si4735.setBandwidth(bandwidthAM[bwIdxAM].idx, 1);
            bfoOn = false;
        }
        si4735.setSeekAmLimits(minFreq, maxFreq);           // Consider the range all defined current band
        si4735.setSeekAmSpacing(currentStep > 10 ? 10 : currentStep); // Max 10kHz for spacing
    }

    delay(100); // why ?
    showStatus();
    resetEepromDelay();
}

/*
   EEPROM receiver status
*/

// TODO: refactor config storage

void saveAllReceiverInformation()
{
    int addr = eeprom_address;
    EEPROM.update(addr++, app_id); // stores the app id;
    EEPROM.update(addr++, si4735.getVolume()); // stores the current Volume
    EEPROM.update(addr++, bandIdx); // Stores the current band
    EEPROM.update(addr++, currentMode); // Stores the current Mode (FM / AM / SSB)
    EEPROM.update(addr++, currentBFO >> 8);
    EEPROM.update(addr++, currentBFO &  0XFF);

    band[bandIdx].currentFreq = currentFrequency;

    for (size_t i = 0; i <= band_last; i++) {
        EEPROM.update(addr++, (band[i].currentFreq >> 8) );   // stores the current Frequency HIGH byte for the band
        EEPROM.update(addr++, (band[i].currentFreq & 0xFF));  // stores the current Frequency LOW byte for the band
        EEPROM.update(addr++, band[i].currentStep);          // Stores current step of the band
        EEPROM.update(addr++, band[i].bandwidth);           // table index (direct position) of bandwidth
    }
}


void readAllReceiverInformation()
{
    int addr = eeprom_address;
    // Checking the EEPROM content
    if (EEPROM.read(addr++) != app_id) {
        return;
    }

    volume = EEPROM.read(addr++); // Gets the stored volume;
    bandIdx = EEPROM.read(addr++);
    currentMode = EEPROM.read(addr++);
    currentBFO = EEPROM.read(addr++) << 8;
    currentBFO |= EEPROM.read(addr++);

    for (size_t i = 0; i <= band_last; i++) {
        band[i].currentFreq = EEPROM.read(addr++) << 8;
        band[i].currentFreq |= EEPROM.read(addr++);
        band[i].currentStep = EEPROM.read(addr++);
        band[i].bandwidth = EEPROM.read(addr++);
    }

    if (bandIdx > band_last) {
        bandIdx = band_default;
    }

    previousFrequency = currentFrequency = band[bandIdx].currentFreq;
    currentStep = band[bandIdx].currentStep;
    uint8_t bwIdx = band[bandIdx].bandwidth;

    if (currentMode == LSB || currentMode == USB) {
        loadSSB();
        bwIdxSSB = (bwIdx > bwIdxSSB_last) ? bwIdxSSB_default : bwIdx;
        si4735.setSSBAudioBandwidth(bandwidthSSB[bwIdxSSB].idx);
        // If audio bandwidth selected is about 2 kHz or below, it is recommended to set Sideband Cutoff Filter to 0.
        si4735.setSSBSidebandCutoffFilter(bwIdxSSB > 2);
   } else if (currentMode == AM) {
        bwIdxAM = (bwIdx > bwIdxAM_last) ? bwIdxAM_default : bwIdx;
        si4735.setBandwidth(bandwidthAM[bwIdxAM].idx, 1);
   } else {
        bwIdxFM = (bwIdx > bwIdxFM_last) ? bwIdxFM_default : bwIdx;
        si4735.setFmBandwidth(bandwidthFM[bwIdxFM].idx);
   }
}

/**
    This function is called by the seek function process.
*/
void showFrequencySeek(uint16_t freq)
{
    currentFrequency = freq;
    showFrequency();
}

/**
   Checks the stop seeking criterias.
   Returns true if the user press the touch or rotates the encoder.
*/
bool checkStopSeeking()
{
    // TODO: omit event that stoped the seek

    if (encoderCount) { // read-only, no need to synchronize
        return true;
    }

    static const uint8_t PROGMEM pins[] = {
        MODE_SWITCH, BANDWIDTH_BUTTON, VOL_UP, VOL_DOWN,
        BAND_BUTTON_UP, BAND_BUTTON_DOWN, AGC_SWITCH, STEP_SWITCH,
        BFO_SWITCH
    };

    for (const uint8_t *p = pins; p < pins + ARRAY_SIZE(pins); p++) {
        if (digitalRead(pgm_read_byte(p)) == LOW) {
            return true;
        }
    }

    return false;
}

/*
 * Checks the station name is available
 */
void checkRDS()
{
    si4735.getRdsStatus();
    if (si4735.getRdsReceived() && si4735.getRdsSync() && si4735.getRdsSyncFound()) {
        stationName = si4735.getRdsText0A();
        // BUG: RDS update may be lost once due millis() wrap
        // TODO: use separate flag for RDS update
        if (stationName != NULL && (millis() - rdsElapsed) > 10 ) {
            showRDSStation();
            rdsElapsed = millis();
        }
    }
}

/*
   Goes to the next band (see Band table)
*/
void bandUp()
{
    // save the current frequency for the band
    band[bandIdx].currentFreq = currentFrequency;
    band[bandIdx].currentStep = currentStep;

    if (++bandIdx > band_last) {
        bandIdx = 0;
    }
    useBand();
}

/*
   Goes to the previous band (see Band table)
*/
void bandDown()
{
    // save the current frequency for the band
    band[bandIdx].currentFreq = currentFrequency;
    band[bandIdx].currentStep = currentStep;

    if (--bandIdx > band_last) {
        bandIdx = band_last;
    }
    useBand();
}

static void init_battery_voltage()
{
    // TODO: check voltage divider presense
    // TODO: disable digital input in DIDR0
    // Assuming reference is AVCC
    pinMode(BAT_VOLTAGE_PIN, INPUT);
    analogRead(BAT_VOLTAGE_PIN); // discard first read
}

void show_library_info(uint8_t page)
{
    static const uint8_t bitmap[] PROGMEM = {
        // "SI4735 V3.0.4 by PU2CLR"
        0x46, 0x49, 0x49, 0x49, 0x31, 0x00, 0x41, 0x7F, 0x41, 0x00,
        0x18, 0x14, 0x12, 0x7F, 0x10, 0x00, 0x01, 0x71, 0x09, 0x05,
        0x03, 0x00, 0x21, 0x41, 0x45, 0x4B, 0x31, 0x00, 0x27, 0x45,
        0x45, 0x45, 0x39, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0x20,
        0x40, 0x20, 0x1F, 0x00, 0x21, 0x41, 0x45, 0x4B, 0x31, 0x00,
        0x60, 0x60, 0x00, 0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00, 0x60,
        0x60, 0x00, 0x18, 0x14, 0x12, 0x7F, 0x10, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x7F, 0x48, 0x44, 0x44, 0x38, 0x00, 0x1C, 0xA0,
        0xA0, 0xA0, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x09,
        0x09, 0x09, 0x06, 0x00, 0x3F, 0x40, 0x40, 0x40, 0x3F, 0x00,
        0x42, 0x61, 0x51, 0x49, 0x46, 0x00, 0x3E, 0x41, 0x41, 0x41,
        0x22, 0x00, 0x7F, 0x40, 0x40, 0x40, 0x40, 0x00, 0x7F, 0x09,
        0x19, 0x29, 0x46
    };

    oled.setCursor((128-sizeof(bitmap))/2, page);
    oled.startData();
#if 0
    oled.sendDataPgm(bitmap, sizeof(bitmap));
#else
    for (auto *p = bitmap; p < bitmap + sizeof(bitmap); p++) {
        uint8_t data = pgm_read_byte(p);
        oled.sendData(data);
    }
#endif
    oled.end();
}

void show_build_info(uint8_t page)
{
    oled.setCursor(0, page);
    oled.print(F("Build " SOURCE_VERSION));
}

#if 0
void show_firmware_info(uint8_t page)
{
    oled.setCursor(0, page);
    // Chip info. Raw fields for now
    // TODO: come up with human readable format
    // TODO: get rid of Arduino's Print::print() formatter
    oled.print(F("CI:"));
    oled.print(si4735.getFirmwarePN(), HEX);
    oled.print(' ');
    oled.print(static_cast<char>(si4735.getFirmwareFWMAJOR()));
    oled.print('.');
    oled.print(static_cast<char>(si4735.getFirmwareFWMINOR()));
    oled.print(' ');
    oled.print(si4735.getFirmwarePATCHH(), HEX);
    oled.print('.');
    oled.print(si4735.getFirmwarePATCHL(), HEX);
    oled.print(' ');
    oled.print(static_cast<char>(si4735.getFirmwareCMPMAJOR()));
    oled.print('.');
    oled.print(static_cast<char>(si4735.getFirmwareCMPMINOR()));
    oled.print(' ');
    oled.print(static_cast<char>(si4735.getFirmwareCHIPREV()));
}
#endif

void setup()
{
    // Encoder pins
    pinMode(ENCODER_PIN_A, INPUT_PULLUP);
    pinMode(ENCODER_PIN_B, INPUT_PULLUP);

    pinMode(BANDWIDTH_BUTTON, INPUT_PULLUP);
    pinMode(BAND_BUTTON_UP, INPUT_PULLUP);
    pinMode(BAND_BUTTON_DOWN, INPUT_PULLUP);
    pinMode(VOL_UP, INPUT_PULLUP);
    pinMode(VOL_DOWN, INPUT_PULLUP);
    pinMode(BFO_SWITCH, INPUT_PULLUP);
    pinMode(AGC_SWITCH, INPUT_PULLUP);
    pinMode(STEP_SWITCH, INPUT_PULLUP);
    pinMode(MODE_SWITCH, INPUT_PULLUP);

    Wire.begin(); // For now oled requires Wire already initialized

    oled.begin();
    oled.clear();
    oled.on();

    // Splash
    // TODO: consider to create dedicated "about" screen
    show_library_info(0);
    show_build_info(1);

    // If you want to reset the eeprom, keep the ENCODER_PUSH_BUTTON (BFO_SWITCH) button pressed during statup
    if (digitalRead(BFO_SWITCH) == LOW) {
        EEPROM.write(eeprom_address, 0);
        oled.setCursor((128-14*mainFont.width)/2, 3);
        oled.print(F("EEPROM RESET"));
        delay(1000);
    }

    init_battery_voltage();

    si4735.setDeviceI2CAddress(LOW);
    si4735.setup(RESET_PIN, 0, MW_BAND_TYPE, SI473X_ANALOG_AUDIO, XOSCEN_CRYSTAL, 0);

    #if 0
    show_firmware_info(2); // can show firmware info after setup
    #endif

    delay(1000);

    // TODO: debounce if released
    while (digitalRead(BAND_BUTTON_DOWN) == LOW); // Hold BAND- to extend splash)
    // end Splash

    readAllReceiverInformation();

    oled.clear();
    // TODO: draw static layer only once
    // Set up the radio for the current band (see index table variable bandIdx )
    useBand();

    currentFrequency = previousFrequency = si4735.getFrequency(); // why? useBand() already initializes currentFrequency. TODO: set previousFrequency only
    // TODO: set previousFrequency only

    si4735.setVolume(volume);
    showStatus(); // why? useBand() already invokes showStatus()

    // Encoder interrupt
    attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), rotaryEncoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_B), rotaryEncoder, CHANGE);
}

struct intGuard {
    intGuard()  { noInterrupts(); }
    ~intGuard() { interrupts();   }
};

static inline void process_encoder()
{
    int8_t ecnt;

    {
        intGuard guard;
        ecnt = encoderCount;

        if (ecnt == 0) {
            return;
        }

        encoderCount = 0;
    }

    resetEepromDelay();

    if (bfoOn) {
        int newBFO = currentBFO + currentBFOStep * ecnt;
        if (newBFO <= 16383 && newBFO >= -16383) {
            if (currentBFO && ((newBFO < 0) != (currentBFO < 0))) {
                newBFO = 0;
            }
            currentBFO = newBFO;
            si4735.setSSBBfo(currentBFO);
            previousFrequency = 0;  // Forces eeprom update
            showBFO();
        }
        return;
    }

    // TODO: come up with nice wrap-around
    // TODO: avoid dividions and overcomplicated arithmetics:
    //       separate positive / negative ecnt branches
    // TODO: consider snap to grid
    unsigned int position = currentFrequency - minFreq;
    unsigned int channel = position / currentStep;
    unsigned int offset = position % currentStep;
    unsigned int nchannels = (bandWidth + currentStep - offset - 1) / currentStep;

    channel = ((static_cast<int>(channel) + ecnt) % static_cast<int>(nchannels)
                + nchannels) % nchannels;

    currentFrequency = minFreq + (channel * currentStep + offset) % bandWidth;

    si4735.setFrequency(currentFrequency);

    seekDirection = (ecnt > 0) ? 1 : 0;

    // Show the current frequency only if it has changed
    currentFrequency = si4735.getFrequency();
    showFrequency();
}

static inline void process_keys()
{
    // Check button commands
    if (millis() - elapsedButton <= MIN_ELAPSED_TIME) {
        return;
    }

    // check if some button is pressed
    if (digitalRead(BANDWIDTH_BUTTON) == LOW) {
        if (currentMode == LSB || currentMode == USB)
        {
            if (++bwIdxSSB > bwIdxSSB_last) {
                bwIdxSSB = 0;
            }
            band[bandIdx].bandwidth = bwIdxSSB;
            si4735.setSSBAudioBandwidth(bandwidthSSB[bwIdxSSB].idx);
            // If audio bandwidth selected is about 2 kHz or below, it is recommended to set Sideband Cutoff Filter to 0.
            si4735.setSSBSidebandCutoffFilter(bwIdxSSB > 2);
        } else if (currentMode == AM) {
            if (++bwIdxAM > bwIdxAM_last) {
                bwIdxAM = 0;
            }
            band[bandIdx].bandwidth = bwIdxAM;
            si4735.setBandwidth(bandwidthAM[bwIdxAM].idx, 1);
        } else {
            if (++bwIdxFM > bwIdxFM_last) {
                bwIdxFM = 0;
            }
            band[bandIdx].bandwidth = bwIdxFM;
            si4735.setFmBandwidth(bandwidthFM[bwIdxFM].idx);
        }
        showStatus();
        resetEepromDelay();
        delay(MIN_ELAPSED_TIME); // waits a little more for releasing the button.
    } else if (digitalRead(BAND_BUTTON_UP) == LOW) {
        bandUp();
        delay(MIN_ELAPSED_TIME);
    } else if (digitalRead(BAND_BUTTON_DOWN) == LOW) {
        bandDown();
        delay(MIN_ELAPSED_TIME);
    } else if (digitalRead(VOL_UP) == LOW) {
        si4735.volumeUp();
        volume = si4735.getVolume();
        showVolume();
        delay(MIN_ELAPSED_TIME); // waits a little more for releasing the button.
    } else if (digitalRead(VOL_DOWN) == LOW) {
        si4735.volumeDown();
        volume = si4735.getVolume();
        showVolume();
        delay(MIN_ELAPSED_TIME); // waits a little more for releasing the button.
    } else if (digitalRead(BFO_SWITCH) == LOW) {
        if (currentMode == LSB || currentMode == USB) {
            bfoOn = !bfoOn;
            if (bfoOn) {
                showBFO();
            }
            showStatus();
        } else if (currentMode == FM || currentMode == AM) {
            // Jumps up or down one space -- why ?
            if (seekDirection) {
                si4735.frequencyUp();
            } else {
                si4735.frequencyDown();
            }
            // Consider to move seek logic out of library or implement buttons handling with PCINT
            // Need BFO_SWITCH debouncing here?
            si4735.seekStationProgress(showFrequencySeek, checkStopSeeking, seekDirection);
            delay(30); // why? seekStationProgress() already delays for maxDelaySetFrequency twice
            currentFrequency = si4735.getFrequency();
            showFrequency();
        }
        delay(MIN_ELAPSED_TIME); // waits a little more for releasing the button.
    } else if (digitalRead(AGC_SWITCH) == LOW) {
        // In FM mode max attenuation is 26. Value 36 is invalid.
        // IM AM mode max attenuation is 37+ATTN_BACKUP. Value 36 is not max.
        // TODO: refactor attenuation settings
        switch (agcIdx) {
        case 0:
            agcNdx = 0;     // Sets minimum attenuation
            agcIdx = 1;
            break;
        case 1:
            agcNdx = 10;    // Increases the attenuation AM/SSB AGC Index  = 10
            agcIdx = 2;
            break;
        case 2:
            agcNdx = 20;    // Increases the attenuation AM/SSB AGC Index  = 20
            agcIdx = 3;
            break;
        case 3:
            agcNdx = 36;    // Sets maximum attenuation
            agcIdx = 4;
            break;
        case 4:
            agcNdx = 0;
            agcIdx = 0;     // Turns AGC ON
            break;
        }
        // Sets AGC on/off an gain
        si4735.setAutomaticGainControl(agcIdx != 0, agcNdx);
        showStatus();
        resetEepromDelay();
        delay(MIN_ELAPSED_TIME);
    } else if (digitalRead(STEP_SWITCH) == LOW) {
        // This command should work only for SSB mode
        if (bfoOn && (currentMode == LSB || currentMode == USB)) {
            currentBFOStep = (currentBFOStep == 25) ? 10 : 25;
            showBFO();
        } else {
            if (currentMode == FM) {

                if (currentStep == 1)
                    currentStep = 10;
                else
                    currentStep = 1;

                si4735.setSeekFmSpacing(currentStep);

                /* TODO: remove this since it is not working
                fmStereo = !fmStereo;
                if (fmStereo) {
                    si4735.setFmStereoOn();
                } else {
                    si4735.setFmStereoOff(); // It is not working so far.
                } */
            } else {

                if (currentStep == 1)
                    currentStep = 5;
                else if (currentStep == 5)
                    currentStep = 9;
                else if (currentStep == 9)
                    currentStep = 10;
                else if (currentStep == 10)
                    currentStep = 50;
                else
                    currentStep = 1;

                si4735.setSeekAmSpacing(currentStep > 10 ? 10 : currentStep); // Max 10kHz for spacing
            }
            si4735.setFrequencyStep(currentStep);
            band[bandIdx].currentStep = currentStep;
        }

        showStatus();
        resetEepromDelay();
        delay(MIN_ELAPSED_TIME); // waits a little more for releasing the button.
    } else if (digitalRead(MODE_SWITCH) == LOW) {
        if (currentMode != FM) {
            if (currentMode == AM) {
                // If you were in AM mode, it is necessary to load SSB patch (avery time)
                loadSSB();
                currentMode = LSB;
            } else if (currentMode == LSB) {
                currentMode = USB;
            } else if (currentMode == USB) {
                currentMode = AM;
                ssbLoaded = false;
                bfoOn = false;
            }
            // Nothing to do if you are in FM mode
            band[bandIdx].currentFreq = currentFrequency;
            band[bandIdx].currentStep = currentStep;
            useBand();
        }
    }
    elapsedButton = millis();
}

void loop()
{
    process_encoder();

    process_keys();

    // Show RSSI status only if this condition has changed
    if ((millis() - elapsedRSSI) > MIN_ELAPSED_RSSI_TIME * 9) {
        si4735.getCurrentReceivedSignalQuality();
        int aux = si4735.getCurrentRSSI();
        if (rssi != aux) {
            rssi = aux;
            showRSSI();
        }
        // Read and show battery voltage together with RSSI (for now)
        show_battery_voltage();
        elapsedRSSI = millis();
    }

    if (currentMode == FM) {
        if (currentFrequency != previousFrequency) {
            cleanBfoRdsInfo();
        }
        checkRDS();
    }

    // Show the current frequency only if it has changed
    if (currentFrequency != previousFrequency) {
        if (millis() - storeTime > STORE_TIME) {
            saveAllReceiverInformation();
            storeTime = millis();
            previousFrequency = currentFrequency;
        }
    }
    delay(10); // why ?
}
