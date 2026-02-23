#include "LoRaWan_APP.h"
#include <SoftwareSerial.h>
#include <TinyGPS.h>
#include <Wire.h>  
#include "HT_SSD1306Wire.h"

// ============= CONFIGURACIÓN DE HARDWARE =============
#define GPS_TX_PIN 19
#define GPS_RX_PIN 20
#define GPS_BAUD 9600

// Configuración de pantalla OLED
#ifdef WIRELESS_STICK_V3
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_64_32, RST_OLED);
#else
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
#endif

// ============= CONFIGURACIÓN GPS =============
TinyGPS gps;
SoftwareSerial ss(GPS_TX_PIN, GPS_RX_PIN);

// ============= CONFIGURACIÓN LORAWAN =============
// OTAA Keys
uint8_t devEui[] = {0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x1E, 0x32};
uint8_t appEui[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
uint8_t appKey[] = {0xF2, 0x95, 0xDE, 0xDA, 0x14, 0x08, 0x3D, 0x76, 0xF5, 0x8E, 0xD4, 0xF0, 0xE0, 0x7A, 0x94, 0xB7};

// ABP Keys (no utilizadas con OTAA)
uint8_t nwkSKey[] = {0};
uint8_t appSKey[] = {0};
uint32_t devAddr = (uint32_t)0x0;

// Configuración de canales FSB2 (canales 8-16)
uint16_t userChannelsMask[6] = {0xFF00, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000};

// Parámetros LoRaWAN
LoRaMacRegion_t loraWanRegion = ACTIVE_REGION;
DeviceClass_t loraWanClass = CLASS_A;
uint32_t appTxDutyCycle = 30000; // 30 segundos
bool overTheAirActivation = true;
bool loraWanAdr = true;
bool isTxConfirmed = true;
uint8_t appPort = 2;
uint8_t confirmedNbTrials = 4;

// ============= VARIABLES GLOBALES =============
struct GPSData {
  float latitude;
  float longitude;
  float altitude;
  int year; 
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  bool valid;
};

GPSData currentGPS = {0};
double distanceToRouter = 0.0;
bool gpsFixAcquired = false;
bool lorawanJoined = false;  // Nueva bandera para saber si ya hicimos join

// Ubicación del router LoRa (constantes)
const float ROUTER_LAT = 22.144182;
const float ROUTER_LON = -101.015494;
const double EARTH_RADIUS_M = 6371000.0;

// ============= PROTOTIPOS DE FUNCIONES =============
double calculateDistance(double lat1, double lon1, double lat2, double lon2);
void displayDistance(double dist);
void displayGPSInfo(const GPSData &data);
void processGPSData();
void updateDisplay(const String &message, uint16_t delayMs = 1000);
void VextON();
void VextOFF();

// ============= CONFIGURACIÓN INICIAL =============
void setup() {
  Serial.begin(115200);
  
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  VextON();
  delay(100);

  // Inicializar display
  display.init();
  display.clear();
  display.setContrast(255);
  display.display();

  // Inicializar GPS
  ss.begin(GPS_BAUD);
  
  updateDisplay("Buscando GPS...", 1000);
  
  Serial.println("Sistema iniciado");
  Serial.println("Esperando señal GPS válida...");
}

// ============= BUCLE PRINCIPAL =============
void loop() {
  // Siempre actualizar datos GPS
  processGPSData();
  
  // Si no tenemos GPS válido, no hacer nada más
  if (!gpsFixAcquired) {
    return;
  }
  
  // Máquina de estados LoRaWAN
  switch (deviceState) {
    case DEVICE_STATE_INIT:
      Serial.println("DEVICE_STATE_INIT");
      #if (LORAWAN_DEVEUI_AUTO)
        LoRaWAN.generateDeveuiByChipID();
      #endif
      LoRaWAN.init(loraWanClass, loraWanRegion);
      LoRaWAN.setDefaultDR(3);
      deviceState = DEVICE_STATE_JOIN;  // Avanzar al siguiente estado
      break;

    case DEVICE_STATE_JOIN:
      Serial.println("DEVICE_STATE_JOIN - Intentando unirse a la red...");
      updateDisplay("Uniendo LoRa...", 500);
      LoRaWAN.join();
      break;

    case DEVICE_STATE_SEND:
      Serial.println("DEVICE_STATE_SEND");
      if (!lorawanJoined) {
        lorawanJoined = true;
        Serial.println("¡Unido exitosamente a LoRaWAN!");
        updateDisplay("LoRa unido!", 1000);
      }
      prepareTxFrame(appPort);
      LoRaWAN.send();
      deviceState = DEVICE_STATE_CYCLE;
      break;

    case DEVICE_STATE_CYCLE:
      Serial.println("DEVICE_STATE_CYCLE");
      txDutyCycleTime = appTxDutyCycle + randr(-APP_TX_DUTYCYCLE_RND, APP_TX_DUTYCYCLE_RND);
      LoRaWAN.cycle(txDutyCycleTime);
      deviceState = DEVICE_STATE_SLEEP;
      break;

    case DEVICE_STATE_SLEEP:
      Serial.println("DEVICE_STATE_SLEEP");
      LoRaWAN.sleep(loraWanClass);
      break;

    default:
      Serial.println("Estado desconocido, reiniciando...");
      deviceState = DEVICE_STATE_INIT;
      break;
  }
}

// ============= PROCESAMIENTO GPS =============
void processGPSData() {
  static unsigned long lastGPSUpdate = 0;
  
  while (ss.available() > 0) {
    char c = ss.read();
    
    if (gps.encode(c)) {
      long rawLat, rawLon;
      unsigned long age;
      
      // Obtener posición
      gps.f_get_position(&currentGPS.latitude, &currentGPS.longitude, &age);
      gps.get_position(&rawLat, &rawLon, &age);
      
      currentGPS.valid = (currentGPS.latitude != TinyGPS::GPS_INVALID_F_ANGLE && 
                          currentGPS.longitude != TinyGPS::GPS_INVALID_F_ANGLE);
      
      if (!currentGPS.valid) {
        if (millis() - lastGPSUpdate > 2000) {  // Mostrar cada 2 segundos
          updateDisplay("GPS sin señal...", 0);
          Serial.println("Esperando señal GPS válida...");
          lastGPSUpdate = millis();
        }
        return;
      }
      
      // Si llegamos aquí, tenemos GPS válido
      if (!gpsFixAcquired) {
        gpsFixAcquired = true;
        Serial.println("\n¡GPS válido adquirido!");
        updateDisplay("GPS OK!", 1500);
        updateDisplay("Iniciando LoRaWAN...", 1000);
      }
      
      // Obtener altitud
      currentGPS.altitude = gps.f_altitude();
      
      // Obtener fecha y hora
      byte hundredths;
      gps.crack_datetime(&currentGPS.year, &currentGPS.month, &currentGPS.day,
                         &currentGPS.hour, &currentGPS.minute, &currentGPS.second,
                         &hundredths, &age);
      
      // Calcular distancia
      distanceToRouter = calculateDistance(currentGPS.latitude, currentGPS.longitude, 
                                           ROUTER_LAT, ROUTER_LON);
      
      // Imprimir a Serial solo cada cierto tiempo para no saturar
      if (millis() - lastGPSUpdate > 5000) {  // Cada 5 segundos
        Serial.println("\n=== Datos GPS ===");
        Serial.print("Latitud: "); Serial.println(currentGPS.latitude, 6);
        Serial.print("Longitud: "); Serial.println(currentGPS.longitude, 6);
        Serial.print("Altitud (m): "); Serial.println(currentGPS.altitude, 2);
        Serial.print("Fecha: "); 
        Serial.printf("%02d/%02d/%04d ", currentGPS.day, currentGPS.month, currentGPS.year);
        Serial.printf("Hora: %02d:%02d:%02d\n", currentGPS.hour, currentGPS.minute, currentGPS.second);
        Serial.print("Distancia al router: "); 
        Serial.print(distanceToRouter, 2); 
        Serial.println(" m\n");
        
        lastGPSUpdate = millis();
      }
    }
  }
}

// ============= PREPARAR PAYLOAD LORAWAN =============
static void prepareTxFrame(uint8_t port) {
  // Validar distancia
  if (isnan(distanceToRouter) || distanceToRouter < 0) {
    distanceToRouter = 0.0;
  }

  Serial.println("\n=== ENVIANDO DATOS ===");
  Serial.print("Distancia: ");
  Serial.print(distanceToRouter, 2);
  Serial.println(" m");
  Serial.print("Latitud: "); Serial.println(currentGPS.latitude, 6);
  Serial.print("Longitud: "); Serial.println(currentGPS.longitude, 6);
  
  updateDisplay("Enviando...", 0);
  display.drawString(0, 15, String(distanceToRouter, 2) + " m");
  display.display();

  // Copiar datos al payload
  memcpy(appData, &distanceToRouter, sizeof(double));
  appDataSize = sizeof(double);
  
  Serial.print("Payload size: ");
  Serial.println(appDataSize);
}

// ============= CÁLCULOS GEOGRÁFICOS =============
double calculateDistance(double lat1, double lon1, double lat2, double lon2) {
  // Fórmula de Haversine para calcular distancia entre dos puntos
  
  // Convertir grados a radianes
  lat1 = radians(lat1);
  lon1 = radians(lon1);
  lat2 = radians(lat2);
  lon2 = radians(lon2);

  double dLat = lat2 - lat1;
  double dLon = lon2 - lon1;

  double a = sq(sin(dLat / 2.0)) + cos(lat1) * cos(lat2) * sq(sin(dLon / 2.0));
  double c = 2.0 * asin(sqrt(a));
  
  return EARTH_RADIUS_M * c;
}

// ============= FUNCIONES DE DISPLAY =============
void displayGPSInfo(const GPSData &data) {
  display.clear();
  display.drawString(0, 0, "Lat: " + String(data.latitude, 6));
  display.drawString(0, 10, "Lon: " + String(data.longitude, 6));
  display.drawString(0, 20, String(data.day) + "/" + String(data.month) + "/" + String(data.year));
  display.drawString(0, 30, String(data.hour) + ":" + String(data.minute) + ":" + String(data.second));
  display.display();
  delay(2000);
}

void displayDistance(double dist) {
  display.clear();
  display.drawString(0, 0, "Distancia:");
  display.drawString(0, 15, String(dist, 2) + " m");
  display.display();
  delay(3000);
  display.clear();
}

void updateDisplay(const String &message, uint16_t delayMs) {
  display.clear();
  display.drawString(0, 0, message);
  display.display();
  if (delayMs > 0) {
    delay(delayMs);
  }
}

// ============= CONTROL DE ALIMENTACIÓN =============
void VextON() {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

void VextOFF() {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, HIGH);
}