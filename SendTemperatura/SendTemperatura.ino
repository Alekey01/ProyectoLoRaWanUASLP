#include "LoRaWan_APP.h"
#include "DHT.h"

//https://10.103.178.14 paginas del router
//https://nam1.cloud.thethings.network/console/applications/heltec-app-01 pagina de the thing network

/* claves para OTAA*/
//Checar region

/* OTAA para*/
uint8_t devEui[] = { 0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x1E, 0x32}; //id dispositivo
uint8_t appEui[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08}; //id app
uint8_t appKey[] = { 0xF2, 0x95, 0xDE, 0xDA, 0x14, 0x08, 0x3D, 0x76, 0xF5, 0x8E, 0xD4, 0xF0, 0xE0, 0x7A, 0x94, 0xB7};

/* Claves para ABP*/
uint8_t nwkSKey[] = {0};
uint8_t appSKey[] = {0};
uint32_t devAddr = (uint32_t)0x0;

/*LoraWan channelsmask, default channels 0-7 (0x00FF)*/
/*Pero yo ocupo FSB2 es decir, canales del 8 al 16 (0xFF00)*/
uint16_t userChannelsMask[6] = {0xFF00, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000};

LoRaMacRegion_t loraWanRegion = ACTIVE_REGION;//Toma la región que asignas en herramiantas
DeviceClass_t loraWanClass = CLASS_A;//Solo envia datos con pequeñas ventanas para escuchar respuesta
uint32_t appTxDutyCycle = 30000;//3 segundos de espera para siguiente mensaje
bool overTheAirActivation = true;//Activando OTAA
bool loraWanAdr = true;
bool isTxConfirmed = true;//Pide confirmación ACK
uint8_t appPort = 2;//Puerto de comunicación
uint8_t confirmedNbTrials = 4;//Se envia 4 veces el paquete

/*Variables para el sensor DHT*/
#define DHTPIN 6
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

/*Preparando el payload*/
static void prepareTxFrame(uint8_t port){
  float temperatura = dht.readTemperature();

  if (isnan(temperatura)) {
    temperatura = 0.0;
  }

  Serial.print("Temperatura: ");
  Serial.println(temperatura);
  memcpy(appData, &temperatura, sizeof(float));
  appDataSize = sizeof(float);
}

void setup() {
  Serial.begin(115200);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  dht.begin();
}

void loop()
{
  switch (deviceState)
  {
    case DEVICE_STATE_INIT:
#if (LORAWAN_DEVEUI_AUTO)
      LoRaWAN.generateDeveuiByChipID();
#endif
      LoRaWAN.init(loraWanClass, loraWanRegion);
      LoRaWAN.setDefaultDR(3);
      break;

    case DEVICE_STATE_JOIN:
      LoRaWAN.join();
      break;

    case DEVICE_STATE_SEND:
      prepareTxFrame(appPort);
      LoRaWAN.send();
      deviceState = DEVICE_STATE_CYCLE;
      break;

    case DEVICE_STATE_CYCLE:
      txDutyCycleTime = appTxDutyCycle + randr(-APP_TX_DUTYCYCLE_RND, APP_TX_DUTYCYCLE_RND);
      LoRaWAN.cycle(txDutyCycleTime);
      deviceState = DEVICE_STATE_SLEEP;
      break;

    case DEVICE_STATE_SLEEP:
      LoRaWAN.sleep(loraWanClass);
      break;

    default:
      deviceState = DEVICE_STATE_INIT;
      break;
  }
}
