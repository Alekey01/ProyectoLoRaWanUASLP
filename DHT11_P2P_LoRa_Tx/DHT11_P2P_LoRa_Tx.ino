// d = 2 * R * arcsin(√(sin²((lat2 - lat1)/2) + cos(lat1) * cos(lat2) * sin²((lon2 - lon1)/2))) 
//Transmisor
#include <DHT.h>
#include "LoRaWan_APP.h"
#include "Arduino.h"

#define DHTPIN 6      // Pin del sensor DHT11
#define DHTTYPE DHT11  // Tipo de sensor
DHT dht(DHTPIN, DHTTYPE);

#define RF_FREQUENCY 915000000 // Frecuencia para México
#define TX_OUTPUT_POWER 5       // Potencia de transmisión
#define LORA_BANDWIDTH 0        // 125 kHz
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 8
#define LORA_SYMBOL_TIMEOUT 0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

bool lora_idle = true;

static RadioEvents_t RadioEvents;
void OnTxDone(void);
void OnTxTimeout(void);

/*Variables a monitorear*/
float temp = 0.0;

void setup() {
  Serial.begin(115200);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  dht.begin();
  /*Configuración del dispositivo LoRa*/
  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE, LORA_PREAMBLE_LENGTH,
                    LORA_FIX_LENGTH_PAYLOAD_ON, true, 0, 0,
                    LORA_IQ_INVERSION_ON, 3000);
}

void loop() {
  if (lora_idle) {
    temp = dht.readTemperature();

    if (isnan(temp)) {
      Serial.println("Error leyendo el sensor DHT11");
      delay(2000);
      temp = 0.0;
      //return;
    }

    Serial.printf("\nEnviando temperatura: %.2f °C", temp);
    Radio.Send((uint8_t *)&temp, sizeof(temp));
    lora_idle = false;
    delay(5000);  // Espera antes del siguiente envío
  }
  Radio.IrqProcess();
}

void OnTxDone(void) {
  Serial.println("Dato de temperatura enviado");
  lora_idle = true;
}

void OnTxTimeout(void) {
  Serial.println("Timeout (Error en la transmisión)");
  Radio.Sleep();
  lora_idle = true;
}
