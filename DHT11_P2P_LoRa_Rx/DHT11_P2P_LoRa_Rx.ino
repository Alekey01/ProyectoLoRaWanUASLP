// Receptor

#include "LoRaWan_APP.h"
#include "Arduino.h"

#define RF_FREQUENCY 915000000 // Frecuencia para México
#define LORA_BANDWIDTH 0        // 125 kHz
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 8
#define LORA_SYMBOL_TIMEOUT 0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

static RadioEvents_t RadioEvents;
bool lora_idle = true;
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);

void setup() {
  Serial.begin(115200);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  /*Iniciando el dispositivo como receptor*/
  RadioEvents.RxDone = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH, LORA_SYMBOL_TIMEOUT,
                    LORA_FIX_LENGTH_PAYLOAD_ON, 0, true, 0, 0,
                    LORA_IQ_INVERSION_ON, true);
}

void loop() {
  if (lora_idle) {
    lora_idle = false;
    Serial.println("Esperando datos...");
    Radio.Rx(0); // Modo de escucha continuo
  }
  Radio.IrqProcess();
}
/*Función que se ejecuta al recibir datos para recuperarlos*/
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  float temp = 0.0;

  if (size == sizeof(float)) {
    memcpy(&temp, payload, sizeof(float));
    Serial.printf("\nTemperatura recibida: %.2f °C | RSSI: %d dBm | SNR: %d dB\n", temp, rssi, snr);
  } else {
    Serial.println("\nError: Tamaño de paquete inesperado");
  }

  Radio.Sleep();
  lora_idle = true;
}
