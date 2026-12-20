#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include "modules/rf/rf_utils.h"
#include <ELECHOUSE_CC1101_SRC_DRV.h>
#include <interface.h>

#ifndef CC1101_IOCFG1
#define CC1101_IOCFG1 0x01
#endif
#ifndef CC1101_PARTNUM
#define CC1101_PARTNUM 0x30
#endif
#ifndef CC1101_VERSION
#define CC1101_VERSION 0x31
#endif

#define SEL_BTN 37

#define DW_BTN 39
#define UP_BTN 35

static DeviceButtons buttonsCfg() {
    DeviceButtons cfg{UP_BTN, DW_BTN, SEL_BTN};
    cfg.pullup = false; // no internal/external pull-ups on these pins
    return cfg;
}

/***************************************************************************************
** Function name: _setup_gpio()
** Location: main.cpp
** Description:   initial setup for the device
***************************************************************************************/
void _setup_gpio() {
    bruceConfigPins.mic_bus = {(gpio_num_t)0, (gpio_num_t)34, GPIO_NUM_NC, MIC_TYPE_PDM}; // clk,data,ws,type
    bruceConfigPins.buzzer = 2;
    bruceConfigPins.i2c_bus = {(gpio_num_t)32, (gpio_num_t)33}; // sda, scl (Grove)
    bruceConfigPins.sys_i2c = {(gpio_num_t)21, (gpio_num_t)22}; // sda, scl
    bruceConfigPins.rfTx = 32;
    bruceConfigPins.rfRx = 33;
    bruceConfigPins.irTx = 19;
    bruceConfigPins.irRx = 33;
    bruceConfigPins.rotation = 3;
    bruceConfigPins.badusb_bus = {(gpio_num_t)33, (gpio_num_t)32}; // rx, tx (Grove)
    // Board's default/generic SPI bus (used by drivers without their own bus, e.g. RC522-SPI)
    bruceConfigPins.outer_bus = {(gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26};
    // No dedicated PN532 pins on this board; reuse the shared/outer SPI slot (same convention
    // used for RC522-SPI on other boards).
    bruceConfigPins.PN532_bus = {(gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26};
    // CC1101/NRF24/W5500/SDCARD share the same physical SPI bus (sck=0, miso=33, mosi=32),
    // switching between SD/RF via shared CS logic below.
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,gdo0,gdo2
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25
    }; // sck,miso,mosi,cs(ss),ce
    bruceConfigPins.SDCARD_bus = {
        (gpio_num_t)0, (gpio_num_t)25, (gpio_num_t)26, (gpio_num_t)14
    }; // sck,miso,mosi,cs
    // Alt wiring: CC1101/NRF24 dongle sharing the SD card's SPI bus instead of the Grove module,
    // plus PINGEQUA Stick RF 424 top/Grove module (locks 433.92 MHz + 387-464 MHz narrowband scan).
    {
        BruceConfigPins::SPIPinPreset stickRfCc;
        stickRfCc.label = "PINGEQUA Stick RF";
        stickRfCc.legacyLabel = "PINGEQUA Stick RF 424";
        stickRfCc.pins = bruceConfigPins.CC1101_bus;
        stickRfCc.wiringQrUrl = "https://wiki.pingequa.com/stick-rf";
        stickRfCc.hasCompanionPins = true;
        stickRfCc.companionPins = bruceConfigPins.NRF24_bus;
        stickRfCc.shortLabel = "PINGEQUA Stick 424";
        stickRfCc.defaultFreq = 433.92f;
        stickRfCc.defaultScanRange = 1;

        BruceConfigPins::SPIPinPreset stickRfNrf = stickRfCc;
        stickRfNrf.pins = bruceConfigPins.NRF24_bus;
        stickRfNrf.companionPins = bruceConfigPins.CC1101_bus;

        bruceConfigPins.CC1101_presets = {
            {"Shared SPI",
             {bruceConfigPins.SDCARD_bus.sck,
              bruceConfigPins.SDCARD_bus.miso,
              bruceConfigPins.SDCARD_bus.mosi,
              GPIO_NUM_33,
              GPIO_NUM_32,
              GPIO_NUM_NC},
             "https://github.com/pr3y/Bruce/blob/main/media/connections/cc1101_stick_SDCard.jpg"},
            stickRfCc,
        };
        bruceConfigPins.NRF24_presets = {
            {"Shared SPI",
             {bruceConfigPins.SDCARD_bus.sck,
              bruceConfigPins.SDCARD_bus.miso,
              bruceConfigPins.SDCARD_bus.mosi,
              GPIO_NUM_33,
              GPIO_NUM_32,
              GPIO_NUM_NC}},
            stickRfNrf,
        };
    }
#if !defined(LITE_VERSION)
    bruceConfigPins.W5500_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,int,rst
    bruceConfigPins.LoRa_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)-1, (gpio_num_t)25
    }; // sck,miso,mosi,cs,rst,dio0
#endif

    setSysI2CBus(&Wire1); // BM8563 RTC lives on Wire1
#if defined(HAS_RTC)
    _rtc.setWire(getSysI2CBus());
#endif
    hal_buttons_init(buttonsCfg(), 3);
    pinMode(4, OUTPUT);    // Keeps the Stick alive after take off the USB cable
    digitalWrite(4, HIGH); // Keeps the Stick alive after take off the USB cable
    gpio_pulldown_dis(GPIO_NUM_36);
    gpio_pullup_dis(GPIO_NUM_36);
    pinMode(32, OUTPUT);
    pinMode(33, OUTPUT);
    digitalWrite(32, LOW);
    digitalWrite(33, HIGH);
    //=========================================================================
    // Issue: During startup, the SD card might keep the MISO line at a high level continuously, causing RF
    // initialization to fail. Solution：Forcing switch to SD card and sending dummy clocks
    //=========================================================================
    int pin_shared_ctrl = 33; // Controls CS: HIGH=SD_Select, LOW=RF_Select
    int pin_sck = 0;          // SCK Pin for M5StickC Plus 2
    pinMode(pin_shared_ctrl, OUTPUT);
    pinMode(pin_sck, OUTPUT);
    digitalWrite(pin_shared_ctrl, HIGH); // Force Select SD Card
    delay(10);
    for (int i = 0; i < 80; i++) {
        digitalWrite(pin_sck, HIGH);
        delayMicroseconds(10);
        digitalWrite(pin_sck, LOW);
        delayMicroseconds(10);
    } // send dummy clocks
    digitalWrite(pin_shared_ctrl, HIGH); // Keep the SD card selected.
}
/***************************************************************************************
** Function name: _post_setup_gpio()
** Description:   second stage gpio setup after TFT is initialized
***************************************************************************************/
void stickCPlus2AutoDetectStickRf() {
    if (sdcardMounted || bruceConfigPins.hasCustomNonPresetRfWiring()) return;
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE && bruceConfigPins.CC1101_bus.cs == (gpio_num_t)33) return;
    const int prevMod = bruceConfigPins.rfModule, prevRange = bruceConfigPins.rfScanRange;
    const String prevLbl = bruceConfigPins.rfPresetLabel;
    const float prevFreq = bruceConfigPins.rfFreq;
    SPIClass *ccSpi = acquireSPIBus((gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32);
    ELECHOUSE_cc1101.setBeginEndLogic(ccSpi == nullptr);
    ELECHOUSE_cc1101.setSPIinstance(ccSpi);
    ELECHOUSE_cc1101.setSpiPin(0, 33, 32, 26);
    ELECHOUSE_cc1101.setGDO0(25);
    ELECHOUSE_cc1101.Init();
    const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM), v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool ok = (p1 == 0x00 && ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM) == 0x00 &&
                     v1 == ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION) && v1 > 0x00 && v1 < 0xFF);
    if (ok && bruceConfigPins.CC1101_presets.size() > 1) {
        ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
        ELECHOUSE_cc1101.setSidle();
        pinMode(26, OUTPUT);
        digitalWrite(26, HIGH);
        bruceConfigPins.applySpiPreset(
            bruceConfigPins.CC1101_presets[1], false, false, prevMod == CC1101_SPI_MODULE
        );
    } else {
        pinMode(26, INPUT);
        pinMode(25, INPUT);
        pinMode(32, OUTPUT);
        digitalWrite(32, LOW);
        pinMode(33, OUTPUT);
        digitalWrite(33, HIGH);
        if (bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
            (prevLbl == "PINGEQUA Stick RF" || prevLbl == "PINGEQUA Stick RF 424")) {
            bruceConfigPins.deselectActiveRfPreset(false);
            bruceConfigPins.rfModule = M5_RF_MODULE;
        }
    }
    if (bruceConfigPins.rfModule != prevMod || bruceConfigPins.rfPresetLabel != prevLbl ||
        fabsf(bruceConfigPins.rfFreq - prevFreq) > 0.001f || bruceConfigPins.rfScanRange != prevRange) {
        bruceConfigPins.saveFile();
    }
}

void _post_setup_gpio() {
    // Backlight control via PWM (must be after TFT init)
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100); // Full brightness initially
    stickCPlus2AutoDetectStickRf();
}
/*********************************************************************
** Function: setBrightness
** location: settings.cpp
** set brightness value
**********************************************************************/
void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

/*********************************************************************
** Function: InputHandler
** Handles the variables PrevPress, NextPress, SelPress, AnyKeyPress and EscPress
**********************************************************************/
void InputHandler(void) { hal_buttons_poll_3(buttonsCfg()); }

/*********************************************************************
** Function: powerOff
** location: mykeyboard.cpp
** Turns off the device (or try to)
**********************************************************************/
void powerOff() {
    digitalWrite(4, LOW);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)UP_BTN, LOW);
    esp_deep_sleep_start();
}

/*********************************************************************
** Function: checkReboot
** location: mykeyboard.cpp
** Btn logic to turn off the device (name is odd btw)
**********************************************************************/
void checkReboot() {
    int countDown = 0;
    /* Long press power off */
    if (digitalRead(UP_BTN) == LOW) {
        uint32_t time_count = millis();
        while (digitalRead(UP_BTN) == LOW) {
            // Display poweroff bar only if holding button
            if (millis() - time_count > 500) {
                if (countDown == 0) {
                    int textWidth = tft.textWidth("PWR OFF IN 3/3", 1);
                    tft.fillRect(60, 7, textWidth, 18, bruceConfig.bgColor);
                }
                tft.setCursor(60, 12);
                tft.setTextSize(1);
                tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
                countDown = (millis() - time_count) / 1000 + 1;
                tft.printf(" PWR OFF IN %d/3\n", countDown);
                vTaskDelay(10 / portTICK_RATE_MS);
            }
        }

        // Clear text after releasing the button
        if (millis() - time_count > 500) {
            tft.fillRect(60, 12, 16 * LW, tft.fontHeight(1), bruceConfig.bgColor);
            drawStatusBar();
        }
        PrevPress = true;
    }
}
