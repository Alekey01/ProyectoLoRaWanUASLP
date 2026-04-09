#include "LoRaWan_APP.h"

// ============= CONFIGURACIÓN LORA =============
#define RF_FREQUENCY          915000000  // Hz — ajusta a tu región
#define TX_OUTPUT_POWER       14         // dBm
#define LORA_BANDWIDTH        0          // 0=125kHz
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE       1
#define LORA_PREAMBLE_LENGTH  8
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON  false
#define TX_INTERVAL_MS        30000      // cada 30 segundos

// ============= PAYLOAD =============
struct __attribute__((packed)) NodePayload {
  uint8_t source;      // 0x02 = nodo lejano
  float   latitude;
  float   longitude;
  float   altitude;
  float   customValue; // agrega lo que necesites medir
};

static RadioEvents_t RadioEvents;
bool txDone = false;

void OnTxDone(void) {
  Serial.println("TX completado");
  txDone = true;
  Radio.Sleep();
}

void OnTxTimeout(void) {
  Serial.println("TX timeout");
  txDone = true;
  Radio.Sleep();
}

void setup() {
  Serial.begin(115200);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  RadioEvents.TxDone    = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(
    MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
    true, 0, 0, LORA_IQ_INVERSION_ON, 3000
  );

  Serial.println("Nodo lejano listo");
}

void loop() {
  // Armar payload
  NodePayload pkt;
  pkt.source      = 0x02;
  pkt.latitude    = 22.123456;  // reemplaza con tu fuente real
  pkt.longitude   = -101.123456;
  pkt.altitude    = 1800.0;
  pkt.customValue = 42.0;

  Serial.println("Enviando...");
  txDone = false;
  Radio.Send((uint8_t *)&pkt, sizeof(pkt));

  // Esperar confirmación de TX
  unsigned long t = millis();
  while (!txDone && millis() - t < 5000) {
    Radio.IrqProcess();
  }

  // Dormir hasta el siguiente envío
  Serial.printf("Durmiendo %d ms\n", TX_INTERVAL_MS);
  delay(TX_INTERVAL_MS);
}