#pragma once

#include <Arduino.h>

#define PINGEQUA_HYDRA_SPI_SCK_PIN 40
#define PINGEQUA_HYDRA_SPI_MISO_PIN 39
#define PINGEQUA_HYDRA_SPI_MOSI_PIN 14
#define PINGEQUA_HYDRA_SD_CS_PIN 12

#define PINGEQUA_HYDRA_CC1101_CS_PIN 13
#define PINGEQUA_HYDRA_CC1101_GDO0_PIN 5
#define PINGEQUA_HYDRA_SW_PIN 15

#define PINGEQUA_HYDRA_NRF24_CS_PIN 6
#define PINGEQUA_HYDRA_NRF24_CE_PIN 4

// Official M5 Cap POWER_EN pin (kept INPUT / released to avoid contention; Hydra RF has no IR RX on G3)
#define PINGEQUA_M5CAP_POWER_EN_PIN 3

#define PINGEQUA_HYDRA_WIKI_URL "https://wiki.pingequa.com/hydra-rf"

bool pingequaHydraProbeAdvTca8418();
void pingequaHydraPreStorageSetup();
void pingequaHydraRegisterPresets();
void pingequaHydraPostSetup();
bool pingequaHydraIsActive();

void pingequaHydraOnSelect();
void pingequaHydraOnDeselect();
void pingequaHydraOnNrf24Enter();
void pingequaHydraOnNrf24Exit();

void pingequaM5CapOnDeselect();
bool pingequaM5CapProbeFailRescue();
