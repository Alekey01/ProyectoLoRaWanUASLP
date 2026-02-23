#include "LoRaWan_APP.h"
#include <SoftwareSerial.h>
#include <TinyGPS.h>
#include <Wire.h>  
#include "HT_SSD1306Wire.h"

// ============= CONFIGURACIÓN DE HARDWARE =============
#define BTNPIN 5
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
  int year;  // int para compatibilidad con TinyGPS::crack_datetime
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  bool valid;
};

GPSData currentGPS = {0};
double distanceToRouter = 0.0;
bool gpsDataReady = false;  // Flag para indicar que tenemos datos GPS válidos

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
  pinMode(BTNPIN, INPUT);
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
  
  updateDisplay("Obteniendo ubicación...");
  
  Serial.println("Sistema iniciado");
  Serial.println("Esperando datos GPS...");
}

// ============= BUCLE PRINCIPAL =============
void loop() {
  // Procesar datos GPS continuamente (no solo cuando se presiona el botón)
  processGPSData();

  // Máquina de estados LoRaWAN
  switch (deviceState) {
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
      // Solo enviar si tenemos datos GPS válidos
      if (gpsDataReady) {
        prepareTxFrame(appPort);
        LoRaWAN.send();
        deviceState = DEVICE_STATE_CYCLE;
      } else {
        Serial.println("Esperando datos GPS válidos...");
        updateDisplay("Sin GPS, esperando...", 0);
        // Reintentar en el próximo ciclo
        deviceState = DEVICE_STATE_CYCLE;
      }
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

// ============= PROCESAMIENTO GPS =============
void processGPSData() {
  // Leer datos GPS disponibles (sin bloquear)
  bool newData = false;
  
  while (ss.available() > 0) {
    char c = ss.read();
    
    if (gps.encode(c)) {
      newData = true;
    }
  }
  
  // Si recibimos nueva data, procesarla
  if (newData) {
    long rawLat, rawLon;
    unsigned long age;
    
    // Obtener posición
    gps.f_get_position(&currentGPS.latitude, &currentGPS.longitude, &age);
    gps.get_position(&rawLat, &rawLon, &age);
    
    // Validar datos GPS (age < 2000ms significa datos recientes)
    currentGPS.valid = (currentGPS.latitude != TinyGPS::GPS_INVALID_F_ANGLE && 
                        currentGPS.longitude != TinyGPS::GPS_INVALID_F_ANGLE &&
                        age < 2000);
    
    if (!currentGPS.valid) {
      Serial.println("GPS: Esperando señal válida...");
      gpsDataReady = false;
      return;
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
    
    // Marcar que tenemos datos válidos
    gpsDataReady = true;
    
    // Imprimir a Serial
    Serial.println("\n=== Datos GPS Válidos ===");
    Serial.print("Latitud: "); Serial.println(currentGPS.latitude, 6);
    Serial.print("Longitud: "); Serial.println(currentGPS.longitude, 6);
    Serial.print("Altitud (m): "); Serial.println(currentGPS.altitude, 2);
    Serial.print("Fecha: "); 
    Serial.printf("%02d/%02d/%04d ", currentGPS.day, currentGPS.month, currentGPS.year);
    Serial.printf("Hora: %02d:%02d:%02d\n", currentGPS.hour, currentGPS.minute, currentGPS.second);
    Serial.print("Distancia al router: "); 
    Serial.print(distanceToRouter, 2); 
    Serial.println(" m");
    Serial.print("Satélites: ");
    Serial.println(gps.satellites());
    Serial.println("========================\n");
    
    // Mostrar en display
    displayGPSInfo(currentGPS);
    displayDistance(distanceToRouter);
  }
}

// ============= PREPARAR PAYLOAD LORAWAN =============
static void prepareTxFrame(uint8_t port) {
  // Verificar que tengamos datos GPS válidos
  if (!gpsDataReady) {
    Serial.println("ERROR: Intentando enviar sin datos GPS válidos");
    distanceToRouter = 0.0;
  }
  
  // Validar distancia
  if (isnan(distanceToRouter) || distanceToRouter < 0) {
    distanceToRouter = 0.0;
  }

  Serial.println("=== Preparando envío LoRaWAN ===");
  Serial.print("Distancia a enviar: ");
  Serial.print(distanceToRouter, 2);
  Serial.println(" m");
  
  display.clear();
  display.drawString(0, 0, "Enviando...");
  display.drawString(0, 15, String(distanceToRouter, 2) + " m");
  display.display();

  // Copiar datos al payload
  memcpy(appData, &distanceToRouter, sizeof(double));
  appDataSize = sizeof(double);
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
  display.drawString(0, 0, "GPS OK!");
  display.drawString(0, 12, "Lat:" + String(data.latitude, 4));
  display.drawString(0, 24, "Lon:" + String(data.longitude, 4));
  display.drawString(0, 36, "Sats:" + String(gps.satellites()));
  display.display();
  delay(2000);
}

void displayDistance(double dist) {
  display.clear();
  display.drawString(0, 0, "Distancia:");
  display.drawString(0, 20, String(dist, 2) + " m");
  display.display();
  delay(2000);
  display.clear();
}

void updateDisplay(const String &message, uint16_t delayMs) {
  display.clear();
  display.drawString(0, 0, message);
  display.display();
  if (delayMs > 0) {
    delay(delayMs);
    display.clear();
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