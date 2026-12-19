#include "pingequa_hydra_rf.h"
#include "core/bus_HAL.h"
#include "core/display.h"
#include "modules/rf/rf_utils.h"
#include <ELECHOUSE_CC1101_SRC_DRV.h>
#include <Wire.h>
#include <globals.h>

#ifndef CC1101_IOCFG2
#define CC1101_IOCFG2 0x00
#endif
#ifndef CC1101_IOCFG1
#define CC1101_IOCFG1 0x01
#endif
#ifndef CC1101_PARTNUM
#define CC1101_PARTNUM 0x30
#endif
#ifndef CC1101_VERSION
#define CC1101_VERSION 0x31
#endif

#define PINGEQUA_ADV_TCA8418_ADDR 0x34
#define PINGEQUA_ADV_TCA8418_SDA 8
#define PINGEQUA_ADV_TCA8418_SCL 9

extern bool UseTCA8418;

static void deassertSdCardCs() {
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0)
                         ? (int)bruceConfigPins.SDCARD_bus.cs
                         : PINGEQUA_HYDRA_SD_CS_PIN;
    pinMode(sdCs, OUTPUT);
    digitalWrite(sdCs, HIGH);
}

bool pingequaHydraProbeAdvTca8418() {
    Wire1.begin(PINGEQUA_ADV_TCA8418_SDA, PINGEQUA_ADV_TCA8418_SCL);
    bool found = false;
    for (int attempt = 0; attempt < 3; attempt++) {
        Wire1.beginTransmission(PINGEQUA_ADV_TCA8418_ADDR);
        if (Wire1.endTransmission() == 0) {
            found = true;
            break;
        }
        if (attempt < 2) delay(10);
    }
    Wire1.end();
    return found;
}

bool pingequaHydraIsActive() {
    if (!UseTCA8418) return false;
    return bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
           bruceConfigPins.CC1101_bus.sck == (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN &&
           bruceConfigPins.CC1101_bus.miso == (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN &&
           bruceConfigPins.CC1101_bus.mosi == (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN &&
           bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN &&
           bruceConfigPins.CC1101_bus.io0 == (gpio_num_t)PINGEQUA_HYDRA_CC1101_GDO0_PIN;
}

void pingequaHydraPreStorageSetup() {
    if (!UseTCA8418) return;
    // Safe pre-SD state across Hydra RF, official M5 Cap, and Scout Cap v1.0 (zero G4 drive, zero G5 contention).
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT_PULLUP);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
    deassertSdCardCs();
}

void pingequaHydraOnSelect() {
    if (!UseTCA8418) return;
#if !defined(LITE_VERSION)
    if (bruceConfigPins.ST25R_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN) {
        if (bruceConfigPins.rfidModule == ST25R3916_SPI_MODULE) {
            bruceConfigPins.rfidModule = M5_RFID2_MODULE;
        }
        bruceConfigPins.ST25R_bus.cs = GPIO_NUM_NC;
    }
#endif
    // Detach G13/G15 from GPS UART matrix before driving SPI CS / RF band switch.
    gpio_reset_pin((gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN);
    gpio_reset_pin((gpio_num_t)PINGEQUA_HYDRA_SW_PIN);

    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, OUTPUT);
    digitalWrite(PINGEQUA_HYDRA_CC1101_CS_PIN, HIGH);
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, OUTPUT);
    digitalWrite(PINGEQUA_HYDRA_NRF24_CS_PIN, HIGH);

    // G4 rule (C-01): never hold high; park low then release to INPUT when NRF24 is idle.
    digitalWrite(PINGEQUA_HYDRA_NRF24_CE_PIN, LOW);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);

    pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
    deassertSdCardCs();
}

void pingequaHydraOnDeselect() {
    if (!UseTCA8418) return;
    if (bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN) {
        bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
    }

    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    digitalWrite(PINGEQUA_HYDRA_NRF24_CE_PIN, LOW);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);
    if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    }
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
}

void pingequaHydraOnNrf24Enter() {
    if (!UseTCA8418) return;
    if (pingequaHydraIsActive()) {
        pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, OUTPUT);
        digitalWrite(PINGEQUA_HYDRA_CC1101_CS_PIN, HIGH);
    }
    deassertSdCardCs();
}

void pingequaHydraOnNrf24Exit() {
    if (!UseTCA8418) return;
    if (pingequaHydraIsActive()) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, OUTPUT);
        digitalWrite(PINGEQUA_HYDRA_NRF24_CS_PIN, HIGH);
    } else {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    }
    digitalWrite(PINGEQUA_HYDRA_NRF24_CE_PIN, LOW);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
}

void pingequaM5CapOnDeselect() {
    if (!UseTCA8418) return;
    if (bruceConfigPins.CC1101_bus.cs == (gpio_num_t)5) {
        bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
    }
    digitalWrite(3, LOW);
    pinMode(3, INPUT);
    pinMode(5, INPUT);
    if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    }
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
}

static bool silentProbeHydraCc1101OnCs13() {
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    deassertSdCardCs();
    gpio_reset_pin((gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN);
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, OUTPUT);
    digitalWrite(PINGEQUA_HYDRA_CC1101_CS_PIN, HIGH);
    pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);

    SPIClass *ccSpi = acquireSPIBus(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN
    );
    if (ccSpi == nullptr) {
        // Avoid calling setSres() with a null cc_spi pointer (SmartRC driver only binds &_cc_spi in Init()).
        pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
        return false;
    }
    ELECHOUSE_cc1101.setBeginEndLogic(false);
    ELECHOUSE_cc1101.setSPIinstance(ccSpi);
    ELECHOUSE_cc1101.setSpiPin(
        PINGEQUA_HYDRA_SPI_SCK_PIN,
        PINGEQUA_HYDRA_SPI_MISO_PIN,
        PINGEQUA_HYDRA_SPI_MOSI_PIN,
        PINGEQUA_HYDRA_CC1101_CS_PIN
    );
    ELECHOUSE_cc1101.setGDO0(PINGEQUA_HYDRA_CC1101_GDO0_PIN);
    ELECHOUSE_cc1101.setSres();
    delay(2);

    const uint8_t partnum = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t version = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool valid = (partnum == 0x00 && version > 0x00 && version < 0xFF);
    if (valid) {
        ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
        ELECHOUSE_cc1101.setSidle();
    }
    digitalWrite(PINGEQUA_HYDRA_CC1101_CS_PIN, HIGH);
    return valid;
}

bool pingequaM5CapProbeFailRescue() {
    if (!UseTCA8418) return false;
    // Immediately release G3 (M5 Cap POWER_EN), G5 (M5 Cap CS / Hydra GDO0), and G6 (if ST25R unused).
    digitalWrite(3, LOW);
    pinMode(3, INPUT);
    pinMode(5, INPUT);
    if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE && !pingequaHydraIsActive()) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    }

    auto restoreRolledBackPins = []() {
        if (pingequaHydraIsActive()) {
            pingequaHydraOnSelect();
        } else {
            pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
            if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
                if (bruceConfigPins.NRF24_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN) {
                    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
                } else {
                    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
                }
            }
        }
        if (bruceConfigPins.rfModule == CC1101_SPI_MODULE && bruceConfigPins.CC1101_bus.cs >= 0) {
            initCC1101once(acquireSPIBus(
                bruceConfigPins.CC1101_bus.sck,
                bruceConfigPins.CC1101_bus.miso,
                bruceConfigPins.CC1101_bus.mosi
            ));
        }
    };

    if (!silentProbeHydraCc1101OnCs13()) {
        restoreRolledBackPins();
        return false;
    }

    drawMainBorder(true);
    int8_t choice = displayMessage(
        "PINGEQUA Hydra RF\ndetected on CS=13.\nSwitch preset now?",
        "No",
        nullptr,
        "Yes",
        bruceConfig.priColor
    );
    if (choice == 1) {
        static const char *kHydraLabels[3] = {
            "PINGEQUA Hydra RF 424",
            "PINGEQUA Hydra RF 824",
            "PINGEQUA Hydra RF 924",
        };
        int defaultModel = 0;
        if (bruceConfigPins.rfFreq > 890.0f) defaultModel = 2;
        else if (bruceConfigPins.rfFreq >= 779.0f) defaultModel = 1;

        int chosenModel = -1;
        options = {
            {"Hydra RF 424 (433M)", [&]() { chosenModel = 0; }},
            {"Hydra RF 824 (868M)", [&]() { chosenModel = 1; }},
            {"Hydra RF 924 (915M)", [&]() { chosenModel = 2; }},
            {"Cancel",              [&]() { chosenModel = -1; }},
        };
        loopOptions(options, defaultModel);
        options.clear();

        if (chosenModel < 0 || chosenModel > 2) {
            restoreRolledBackPins();
            return true;
        }

        const BruceConfigPins beforeRescue = bruceConfigPins;
        for (const auto &p : bruceConfigPins.CC1101_presets) {
            if (p.label && strcmp(p.label, kHydraLabels[chosenModel]) == 0) {
                bruceConfigPins.applySpiPreset(p, false, false);
                if (initRfModule("probe")) {
                    bruceConfigPins.saveFile();
                    deinitRfModule();
                    const char *badge = p.shortLabel ? p.shortLabel : p.label;
                    displaySuccess(String(badge) + " Ready");
                    delay(500);
                    return true;
                }
                pingequaHydraOnDeselect();
                bruceConfigPins = beforeRescue;
                break;
            }
        }
        restoreRolledBackPins();
        return false;
    }

    restoreRolledBackPins();
    return true;
}

void pingequaHydraRegisterPresets() {
    if (!UseTCA8418) return;
    for (const auto &p : bruceConfigPins.CC1101_presets) {
        if (p.label && strcmp(p.label, "PINGEQUA Hydra RF 424") == 0) return;
    }

    for (auto &p : bruceConfigPins.CC1101_presets) {
        if (p.label && strcmp(p.label, "M5 Cap") == 0) {
            p.onDeselect = &pingequaM5CapOnDeselect;
            p.onProbeFail = &pingequaM5CapProbeFailRescue;
        }
    }

    const BruceConfigPins::SPIPins ccPins(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_CC1101_GDO0_PIN,
        GPIO_NUM_NC
    );
    const BruceConfigPins::SPIPins nrfPins(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_NRF24_CE_PIN,
        GPIO_NUM_NC
    );

    auto makeHydraPreset = [&](const char *label,
                               const char *shortLabel,
                               float freq,
                               int scanRange,
                               bool forNrfMenu) {
        BruceConfigPins::SPIPinPreset p;
        p.label = label;
        p.pins = forNrfMenu ? nrfPins : ccPins;
        p.wiringQrUrl = PINGEQUA_HYDRA_WIKI_URL;
        p.hasCompanionPins = true;
        p.companionPins = forNrfMenu ? ccPins : nrfPins;
        p.shortLabel = shortLabel;
        p.defaultFreq = freq;
        p.defaultScanRange = scanRange;
        p.bandSwitchPolicy = BruceConfigPins::BandSwitchPolicy::GPIO_AND_GDO2_3BAND;
        p.bandSwitchPin = PINGEQUA_HYDRA_SW_PIN;
        p.onSelect = &pingequaHydraOnSelect;
        p.onDeselect = &pingequaHydraOnDeselect;
        p.onNrf24Enter = &pingequaHydraOnNrf24Enter;
        p.onNrf24Exit = &pingequaHydraOnNrf24Exit;
        return p;
    };

    bruceConfigPins.CC1101_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 424", "PINGEQUA Hydra 424", 433.92f, 1, false)
    );
    bruceConfigPins.CC1101_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 824", "PINGEQUA Hydra 824", 868.35f, 2, false)
    );
    bruceConfigPins.CC1101_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 924", "PINGEQUA Hydra 924", 915.00f, 2, false)
    );

    bruceConfigPins.NRF24_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 424", "PINGEQUA Hydra 424", 433.92f, 1, true)
    );
    bruceConfigPins.NRF24_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 824", "PINGEQUA Hydra 824", 868.35f, 2, true)
    );
    bruceConfigPins.NRF24_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 924", "PINGEQUA Hydra 924", 915.00f, 2, true)
    );
}

void pingequaHydraPostSetup() {
    if (!UseTCA8418) return;
    pingequaHydraRegisterPresets();
    if (pingequaHydraIsActive()) {
        pingequaHydraOnSelect();
        return;
    }

    if (bruceConfigPins.CC1101_bus.cs != (gpio_num_t)PINGEQUA_HYDRA_CC1101_GDO0_PIN) {
        pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);
    }
    if (bruceConfigPins.NRF24_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    } else if (bruceConfigPins.NRF24_bus.cs >= 0 &&
               bruceConfigPins.NRF24_bus.cs != (gpio_num_t)PINGEQUA_HYDRA_CC1101_GDO0_PIN) {
        pinMode(bruceConfigPins.NRF24_bus.cs, OUTPUT);
        digitalWrite(bruceConfigPins.NRF24_bus.cs, HIGH);
    }
}
