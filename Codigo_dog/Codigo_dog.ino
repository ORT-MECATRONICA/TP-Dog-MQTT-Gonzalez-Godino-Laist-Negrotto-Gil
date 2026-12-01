// ============================================================
// PROYECTO INTEGRADO - G1 (sensores + MQTT + Telegram)
// Julia Negrotto, Paloma Gonzalez, Julieta Laist
// Integración: BMP280 + INA219 + LCD I2C + LDR + Gas (pote) + Radar
// + envío de lecturas a broker MQTT + Bot de Telegram
// ============================================================

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <PubSubClient.h>
#include <Wire.h>
#include "time.h"
#include "Arduino.h"
#include <LiquidCrystal_I2C.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_INA219.h>
#include <ld2410.h>

// ──────────────────────────────────────────────
// PINES
// ──────────────────────────────────────────────
// Bus I2C 1 (Wire): INA219 (0x40) + LCD (0x27)
#define I2C_SDA 21
#define I2C_SCL 22

// Bus I2C 2 (Wire1): BMP280 (0x76)
#define I2C_SDA2 16
#define I2C_SCL2 17

// LCD
#define LCD_ADDR 0x27

// Radar UART (pines separados del LCD)
#define RADAR_RX 33
#define RADAR_TX 25
#define RADAR_BAUD 256000 // Nota: cambiar a 115200 si tu módulo usa 115200

// Analógicos
#define LDR_PIN 36
#define GAS_PIN 39 // potenciómetro

// LED INA219
#define LED_INA219 -1

// Botones
#define BOTON_1 5  // Siguiente pantalla
#define BOTON_2 18 // Subir configuracion (pantallas 6 y 7)
#define BOTON_3 32 // Bajar configuracion o alternar Rele (pantallas 1 a 5)
#define BOTON_4 34 // Pantalla anterior
#define BOTON_5 35 // Apagar Rele (y LED 2). NOTA: Evitar mantener pulsado al encender el ESP32 (strapping pin)

// Salidas
#define RELE_PIN 23 // <-- ATENCIÓN: Coincide con RADAR_TX (33), revisar cableado físico
#define LED1 26     // Radar (presencia)
#define LED2 27     // Estado del Rele
#define LED3 14     // Alarma Temperatura (temperatura > umbralTemp)

// Lógica de activación
#define RELE_ACTIVO LOW
#define BOTON_ACTIVO LOW

// Entradas opcionales MQTT (-1 = no conectado)
#define G2_PIN -1
#define OCT_PIN -1

// ──────────────────────────────────────────────
// AJUSTES DE ESCALADO / ALARMA
// ──────────────────────────────────────────────
#define ADC_MAX 4095.0
#define PRES_MIN 950.0
#define PRES_MAX 1050.0
#define UMBRAL_ALARMA_GAS 80.0

// ──────────────────────────────────────────────
// TIEMPOS (millis)
// ──────────────────────────────────────────────
#define INTERVALO_SENSORES 2000
#define INTERVALO_LCD 500
#define INTERVALO_SERIAL 4000

// ──────────────────────────────────────────────
// TELEGRAM
// ──────────────────────────────────────────────
#define BOT_TOKEN "8803673591:AAGAVQES4r-lc2nQWGXztX7kV5ZhWZ4U0_s"
#define CHAT_ID "8516902217"
#define INTERVALO_TELEGRAM 30000UL
#define INTERVALO_BOT 1000UL

// Driver LCD por I2C compartido (Wire)
class LCD_I2C_BusCompartido : public Print {
private:
  TwoWire *bus;
  uint8_t direccion;
  uint8_t luz = 0x08;
  uint8_t rs = 0x01;
  uint8_t enable = 0x04;

  void expandir(uint8_t dato) {
    bus->beginTransmission(direccion);
    bus->write(dato | luz);
    bus->endTransmission();
  }

  void pulso(uint8_t dato) {
    expandir(dato | enable);
    delayMicroseconds(1);
    expandir(dato & ~enable);
    delayMicroseconds(50);
  }

  void enviar(uint8_t dato, uint8_t modo) {
    uint8_t alto = dato & 0xF0;
    uint8_t bajo = (dato << 4) & 0xF0;
    pulso(alto | modo);
    pulso(bajo | modo);
  }

  void comando(uint8_t valor) {
    enviar(valor, 0);
  }

public:
  LCD_I2C_BusCompartido(TwoWire *i2c, uint8_t addr) {
    bus = i2c;
    direccion = addr;
  }

  void begin() {
    delay(50);
    expandir(0);
    delay(1000);
    pulso(0x30);
    delay(5);
    pulso(0x30);
    delayMicroseconds(150);
    pulso(0x30);
    pulso(0x20);
    comando(0x28);
    comando(0x0C);
    comando(0x06);
    clear();
  }

  void backlight() {
    luz = 0x08;
    expandir(0);
  }

  void noBacklight() {
    luz = 0x00;
    expandir(0);
  }

  void clear() {
    comando(0x01);
    delay(2);
  }

  void setCursor(uint8_t columna, uint8_t fila) {
    static const uint8_t offsets[] = {0x00, 0x40, 0x14, 0x54};
    if (fila > 3) fila = 3;
    comando(0x80 | (columna + offsets[fila]));
  }

  size_t write(uint8_t valor) override {
    enviar(valor, rs);
    return 1;
  }
};

LCD_I2C_BusCompartido lcd(&Wire, LCD_ADDR);
Adafruit_BMP280 bmp(&Wire1); // <-- BMP280 asignado al segundo bus I2C (Wire1)
Adafruit_INA219 ina219;
HardwareSerial radarSerial(2);
ld2410 radar;

WiFiClientSecure clientTelegram;
UniversalTelegramBot bot(BOT_TOKEN, clientTelegram);
TaskHandle_t tarea_telegram = NULL;

void tareaTelegram(void *parameter);
void tareaRadar(void *parameter);
String armarMensajeSensores();
void manejarMensajes(int cantidad);
bool hayAlarmaActiva();
void actualizarBotones();
void accionBoton(int boton);
void actualizarSalidas();
void cambiarIntervaloEnvio(bool subir);
void cambiarUmbralTemp(bool subir);
void connectToWifi();
void connectToMqtt();

// ──────────────────────────────────────────────
// FLAGS DE ESTADO
// ──────────────────────────────────────────────
bool bmpOK = false;
bool inaOK = false;
bool radarOK = false;
bool lcdOK = false;

// ──────────────────────────────────────────────
// DATOS DE SENSORES
// ──────────────────────────────────────────────
float temperatura = 0.0;
float presion = 0.0;
float altitud = 0.0;
float tension = 0.0;
float shunt = 0.0;
float corriente = 0.0;
float potencia = 0.0;
int valorLDR = 0;
int valorGas = 0;
int valorG2 = 0;
bool valorOct = false;

volatile bool presencia = false;
volatile bool objEstatico = false;
volatile int distEstatica = 0;
volatile int energiaEstatica = 0;
volatile bool objMovimiento = false;
volatile int distMovimiento = 0;
volatile int energiaMovimiento = 0;

// ──────────────────────────────────────────────
// CONTROL DE TIEMPO Y PANTALLAS
// ──────────────────────────────────────────────
unsigned long tAnteriorSensores = 0;
unsigned long tAnteriorLCD = 0;
unsigned long tAnteriorSerial = 0;
int pantallaActual = 0;
int pantallaAnterior = -1;
const int TOTAL_PANTALLAS = 7;

// Botones
const int botones[5] = {BOTON_1, BOTON_2, BOTON_3, BOTON_4, BOTON_5};
bool estadoBoton[5] = {false, false, false, false, false};
bool lecturaAnterior[5] = {false, false, false, false, false};
unsigned long cambioBoton[5] = {0, 0, 0, 0, 0};
const unsigned long ANTIRREBOTE = 40;

// Estado del Relé (LED 2 sigue directamente a esta variable)
bool releEstado = false;
bool alarmaTelegramAnterior = false;

// Configuración modificable desde LCD
const unsigned long PASO_ENVIO = 30000UL;
const unsigned long MIN_ENVIO = 30000UL;
const unsigned long MAX_ENVIO = 600000UL;
float umbralTemp = 40.0;
const float PASO_UMBRAL = 1.0;
const float UMBRAL_TEMP_MIN = 0.0;
const float UMBRAL_TEMP_MAX = 80.0;

// ============================================================
// PARTE MQTT
// ============================================================
const char* ssid = "MECA-IoT-V2";
const char* password = "IoT$2026";
const int name_device = 121;

unsigned long now = millis();
unsigned long lastMeasure1 = 0;
unsigned long lastMeasure2 = 0;
unsigned long interval_envio = 30000;
unsigned long interval_leeo = 30000;
long unsigned int timestamp;

const char* ntpServer = "south-america.pool.ntp.org";
const long gmtOffset_sec = -10800;
const int daylightOffset_sec = 0;

int indice_entra = 0;
int indice_saca = 0;
bool flag_vacio = 1;

#define MQTT_HOST IPAddress(192, 168, 10, 151)
#define MQTT_PORT 1884
#define MQTT_USERNAME "esp32"
#define MQTT_PASSWORD "mirko15"
char mqtt_payload[150];

#define MQTT_PUB "/esp32/datos_sensores"
WiFiClient mqttNetworkClient;
PubSubClient mqttClient(mqttNetworkClient);
unsigned long ultimoIntentoMQTT = 0;

typedef struct {
  long time;
  float T1;
  float P1;
  float luz;
  float G1;
  float G2;
  bool oct;
  bool Alarma;
} estructura;

const int valor_max_struct = 1000;
estructura datos_struct[valor_max_struct];
estructura aux2;

void setupmqtt() {
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setKeepAlive(30);
  mqttClient.setSocketTimeout(1);
  connectToWifi();
}

void fun_saca() {
  if (indice_saca != indice_entra) {
    aux2 = datos_struct[indice_saca];
    flag_vacio = 0;
    if (indice_saca >= (valor_max_struct - 1)) {
      indice_saca = 0;
    } else {
      indice_saca++;
    }
  } else {
    flag_vacio = 1;
  }
}

void fun_envio_mqtt() {
  if (!mqttClient.connected()) {
    Serial.println("MQTT desconectado: datos quedan en cola");
    return;
  }
  fun_saca();
  if (flag_vacio == 0) {
    snprintf(mqtt_payload, sizeof(mqtt_payload), "%u&%ld&%.2f&%.2f&%.2f&%.2f&%.2f&%u&%u",
             name_device, aux2.time, aux2.T1, aux2.P1, aux2.luz, aux2.G1, aux2.G2, aux2.oct, aux2.Alarma);
    Serial.print("Publish message: ");
    Serial.println(mqtt_payload);
    if (mqttClient.publish(MQTT_PUB, mqtt_payload, true)) {
      memset(&aux2, 0, sizeof(aux2));
      Serial.println("Mensaje MQTT publicado");
    } else {
      indice_saca = (indice_saca == 0) ? (valor_max_struct - 1) : (indice_saca - 1);
      Serial.println("Fallo publish, se reintenta luego");
    }
  }
}

void connectToWifi() {
  Serial.println("Connecting to Wi-Fi...");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
}

void connectToMqtt() {
  if (!WiFi.isConnected()) return;
  if (mqttClient.connected()) return;
  if (millis() - ultimoIntentoMQTT < 5000) return;
  ultimoIntentoMQTT = millis();

  String clientId = "ESP32-" + WiFi.macAddress();
  clientId.replace(":", "");
  Serial.print("Connecting to MQTT como ");
  Serial.println(clientId);
  if (mqttClient.connect(clientId.c_str(), MQTT_USERNAME, MQTT_PASSWORD)) {
    Serial.println("Connected to MQTT.");
  } else {
    Serial.print("Fallo MQTT, estado: ");
    Serial.println(mqttClient.state());
  }
}

float mapearA99(float valor, float minimo, float maximo) {
  float r = (valor - minimo) * 99.0 / (maximo - minimo);
  return constrain(r, 0.0, 99.0);
}

void fun_entra(void) {
  if (indice_entra >= valor_max_struct) {
    indice_entra = 0;
  }

  timestamp = time(NULL);
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) {
    Serial.println("NTP aun no sincronizado, usando timestamp local");
  }

  float g1 = mapearA99(valorGas, 0, ADC_MAX);
  datos_struct[indice_entra].time = timestamp;
  datos_struct[indice_entra].T1 = temperatura;
  datos_struct[indice_entra].P1 = mapearA99(presion, PRES_MIN, PRES_MAX);
  datos_struct[indice_entra].luz = mapearA99(valorLDR, 0, ADC_MAX);
  datos_struct[indice_entra].G1 = g1;
  datos_struct[indice_entra].G2 = mapearA99(valorG2, 0, ADC_MAX);
  datos_struct[indice_entra].oct = valorOct;
  datos_struct[indice_entra].Alarma = (g1 > UMBRAL_ALARMA_GAS) || (temperatura > umbralTemp);

  indice_entra++;
  Serial.print("Dato encolado. ientra: ");
  Serial.println(indice_entra);
}

// ============================================================
// PARTE SENSORES
// ============================================================
void leerSensores() {
  if (bmpOK) {
    temperatura = bmp.readTemperature();
    presion = bmp.readPressure() / 100.0F;
    altitud = bmp.readAltitude(1013.25);
  }
  if (inaOK) {
    tension = ina219.getBusVoltage_V();
    shunt = ina219.getShuntVoltage_mV();
    corriente = ina219.getCurrent_mA();
    potencia = ina219.getPower_mW();
  }
  valorLDR = analogRead(LDR_PIN);
  valorGas = analogRead(GAS_PIN);
  if (G2_PIN >= 0) valorG2 = analogRead(G2_PIN);
  if (OCT_PIN >= 0) valorOct = digitalRead(OCT_PIN);
}

void tareaRadar(void *parameter) {
  unsigned long ultimoAviso = 0;
  while (true) {
    if (radarOK) {
      radar.read();
      if (radar.isConnected()) {
        presencia = radar.presenceDetected();
        objEstatico = radar.stationaryTargetDetected();
        distEstatica = radar.stationaryTargetDistance();
        energiaEstatica = radar.stationaryTargetEnergy();
        objMovimiento = radar.movingTargetDetected();
        if (objMovimiento) {
          distMovimiento = radar.movingTargetDistance();
          energiaMovimiento = radar.movingTargetEnergy();
        } else {
          distMovimiento = 0;
          energiaMovimiento = 0;
        }
      } else if (millis() - ultimoAviso > 3000) {
        ultimoAviso = millis();
        Serial.println("[RADAR] Sin datos nuevos (isConnected = false)");
      }
    }
    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

// ──────────────────────────────────────────────
// TELEGRAM
// ──────────────────────────────────────────────
String armarMensajeSensores() {
  String m = "LECTURA DE SENSORES - G5\n";
  m += "\n-- BMP280 --\n";
  if (bmpOK) {
    m += "Temperatura: " + String(temperatura, 1) + " C\n";
    m += "Presion: " + String(presion, 1) + " hPa\n";
    m += "Altitud: " + String(altitud, 1) + " m\n";
  } else {
    m += "ERROR: sensor no encontrado\n";
  }

  m += "\n-- INA219 --\n";
  if (inaOK) {
    m += "Tension: " + String(tension, 3) + " V\n";
    m += "Corriente: " + String(corriente, 2) + " mA\n";
    m += "Potencia: " + String(potencia, 2) + " mW\n";
  } else {
    m += "ERROR: sensor no encontrado\n";
  }

  m += "\n-- Analogicos --\n";
  m += "LDR: " + String(valorLDR) + "\n";
  m += "Gas: " + String(valorGas) + "\n";

  m += "\n-- Radar --\n";
  if (radarOK) {
    m += "Presencia: " + String(presencia ? "SI" : "NO") + "\n";
    m += "Obj. estatico: " + String(objEstatico ? "SI" : "NO") + " (" + String(distEstatica) + " cm)\n";
    m += "Obj. movimiento: " + String(objMovimiento ? "SI" : "NO") + " (" + String(distMovimiento) + " cm)\n";
  } else {
    m += "ERROR: sensor no encontrado\n";
  }

  m += "\n-- ESTADOS Y CONFIG --\n";
  m += "Rele (LED 2): " + String(releEstado ? "PRENDIDO" : "APAGADO") + "\n";
  m += "Umbral temperatura: " + String(umbralTemp, 0) + " C\n";
  m += "Umbral gas: " + String(UMBRAL_ALARMA_GAS, 0) + " (escala 0-99)\n";
  return m;
}

bool hayAlarmaActiva() {
  float gasEscalado = mapearA99(valorGas, 0, ADC_MAX);
  bool alarmaGas = gasEscalado > UMBRAL_ALARMA_GAS;
  bool alarmaTemperatura = bmpOK && (temperatura > umbralTemp);
  return alarmaGas || alarmaTemperatura;
}

void manejarMensajes(int cantidad) {
  for (int i = 0; i < cantidad; i++) {
    String chatId = bot.messages[i].chat_id;
    String texto = bot.messages[i].text;
    texto.trim();
    texto.toLowerCase();

    if (chatId != String(CHAT_ID)) {
      bot.sendMessage(chatId, "Chat no autorizado. Tu chat_id es: " + chatId, "");
      continue;
    }

    if (texto.indexOf("datos") >= 0 || texto == "/datos") {
      bot.sendMessage(chatId, armarMensajeSensores(), "");
    } else if (texto == "/start" || texto == "/ayuda") {
      bot.sendMessage(chatId, "Sistema G5\nComandos disponibles:\n/datos - Ver las lecturas de todos los sensores\n/ayuda - Mostrar esta ayuda", "");
    } else {
      bot.sendMessage(chatId, "No entendi. Escribi /datos para consultar los sensores.", "");
    }
  }
}

void tareaTelegram(void *parameter) {
  while (WiFi.status() != WL_CONNECTED) {
    vTaskDelay(500 / portTICK_PERIOD_MS);
  }
  Serial.println("[TELEGRAM] WiFi conectado, iniciando bot en Nucleo 0...");

  int pendientes = bot.getUpdates(bot.last_message_received + 1);
  while (pendientes) {
    pendientes = bot.getUpdates(bot.last_message_received + 1);
  }

  bot.sendMessage(CHAT_ID, "Sistema G5 iniciado.\nEscribi /datos para consultar las lecturas.", "");

  unsigned long tUltimoEnvio = millis();
  unsigned long tUltimoBot = millis();

  while (true) {
    if (WiFi.status() == WL_CONNECTED) {
      unsigned long ahoraTelegram = millis();

      if (ahoraTelegram - tUltimoEnvio >= INTERVALO_TELEGRAM) {
        tUltimoEnvio = ahoraTelegram;
        bot.sendMessage(CHAT_ID, armarMensajeSensores(), "");
      }

      bool alarmaActual = hayAlarmaActiva();
      if (alarmaActual && !alarmaTelegramAnterior) {
        String aviso = "ALERTA DEL SISTEMA G5\n";
        if (bmpOK && temperatura > umbralTemp) {
          aviso += "Temperatura: " + String(temperatura, 1) + " C (umbral: " + String(umbralTemp, 0) + " C)\n";
        }
        float gasEscalado = mapearA99(valorGas, 0, ADC_MAX);
        if (gasEscalado > UMBRAL_ALARMA_GAS) {
          aviso += "Nivel de gas: " + String(gasEscalado, 1) + " (umbral: " + String(UMBRAL_ALARMA_GAS, 0) + ")\n";
        }
        bot.sendMessage(CHAT_ID, aviso, "");
      }
      alarmaTelegramAnterior = alarmaActual;

      if (ahoraTelegram - tUltimoBot >= INTERVALO_BOT) {
        tUltimoBot = ahoraTelegram;
        int mensajes = bot.getUpdates(bot.last_message_received + 1);
        while (mensajes) {
          manejarMensajes(mensajes);
          mensajes = bot.getUpdates(bot.last_message_received + 1);
        }
      }
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

// ──────────────────────────────────────────────
// MOSTRAR EN LCD (sin parpadeo)
// ──────────────────────────────────────────────
void mostrarLCD() {
  if (pantallaActual != pantallaAnterior) {
    lcd.clear();
    pantallaAnterior = pantallaActual;
  }

  switch (pantallaActual) {
    case 0: // Pantalla 1: Temperatura y Presión
      lcd.setCursor(0, 0);
      if (bmpOK) {
        lcd.print("Temp: ");
        lcd.print(temperatura, 1);
        lcd.print(" C    ");
      } else {
        lcd.print("ERROR BMP280    ");
      }
      lcd.setCursor(0, 1);
      if (bmpOK) {
        lcd.print("Pres: ");
        lcd.print(presion, 1);
        lcd.print("hPa ");
      } else {
        lcd.print("                ");
      }
      break;

    case 1: // Pantalla 2: Altitud
      lcd.setCursor(0, 0);
      lcd.print("Alt aprox:      ");
      lcd.setCursor(0, 1);
      if (bmpOK) {
        lcd.print(altitud, 1);
        lcd.print(" m          ");
      } else {
        lcd.print("ERROR BMP280    ");
      }
      break;

    case 2: // Pantalla 3: INA219
      lcd.setCursor(0, 0);
      if (inaOK) {
        lcd.print("I:");
        lcd.print(corriente, 1);
        lcd.print("mA ");
        lcd.print(tension, 2);
        lcd.print("V  ");
      } else {
        lcd.print("ERROR INA219    ");
      }
      lcd.setCursor(0, 1);
      if (inaOK) {
        lcd.print("Pot: ");
        lcd.print(potencia, 1);
        lcd.print(" mW    ");
      } else {
        lcd.print("                ");
      }
      break;

    case 3: // Pantalla 4: LDR y Gas
      lcd.setCursor(0, 0);
      lcd.print("LDR: ");
      lcd.print(valorLDR);
      lcd.print("        ");
      lcd.setCursor(0, 1);
      lcd.print("Gas: ");
      lcd.print(valorGas);
      lcd.print("        ");
      break;

    case 4: // Pantalla 5: Radar
      lcd.setCursor(0, 0);
      if (!radarOK) {
        lcd.print("ERROR RADAR     ");
        lcd.setCursor(0, 1);
        lcd.print("                ");
        break;
      }
      lcd.print("Pres:");
      lcd.print(presencia ? "SI" : "NO");
      lcd.print(" Mv:");
      lcd.print(objMovimiento ? "SI " : "NO ");
      lcd.setCursor(0, 1);
      lcd.print("dMv:");
      lcd.print(distMovimiento);
      lcd.print(" St:");
      lcd.print(distEstatica);
      lcd.print("   ");
      break;

    case 5: // Pantalla 6: Intervalo MQTT
      lcd.setCursor(0, 0);
      lcd.print("Envio MQTT:");
      lcd.print(interval_envio / 1000);
      lcd.print("s   ");
      lcd.setCursor(0, 1);
      lcd.print("B2:+30s B3:-30s ");
      break;

    case 6: // Pantalla 7: Umbral de Temperatura
      lcd.setCursor(0, 0);
      lcd.print("Alarma T>");
      lcd.print(umbralTemp, 0);
      lcd.print(" C   ");
      lcd.setCursor(0, 1);
      lcd.print("B2:+1C B3:-1C   ");
      break;
  }
}

// ──────────────────────────────────────────────
// CONFIGURACION Y BOTONES
// ──────────────────────────────────────────────
void cambiarIntervaloEnvio(bool subir) {
  if (subir) {
    if (interval_envio + PASO_ENVIO <= MAX_ENVIO) {
      interval_envio += PASO_ENVIO;
      interval_leeo = interval_envio;
    }
  } else {
    if (interval_envio >= MIN_ENVIO + PASO_ENVIO) {
      interval_envio -= PASO_ENVIO;
      interval_leeo = interval_envio;
    }
  }
  Serial.print("Intervalo MQTT: ");
  Serial.print(interval_envio / 1000);
  Serial.println(" segundos");
  tAnteriorLCD = 0;
}

void cambiarUmbralTemp(bool subir) {
  if (subir) {
    if (umbralTemp + PASO_UMBRAL <= UMBRAL_TEMP_MAX) umbralTemp += PASO_UMBRAL;
  } else {
    if (umbralTemp - PASO_UMBRAL >= UMBRAL_TEMP_MIN) umbralTemp -= PASO_UMBRAL;
  }
  Serial.print("Umbral de temperatura: ");
  Serial.print(umbralTemp, 0);
  Serial.println(" C");
  tAnteriorLCD = 0;
}

void accionBoton(int boton) {
  Serial.print("Boton presionado: B");
  Serial.println(boton + 1);

  switch (boton) {
    case 0: // B1: siguiente pantalla
      pantallaActual = (pantallaActual + 1) % TOTAL_PANTALLAS;
      tAnteriorLCD = 0;
      break;

    case 1: // B2: aumentar configuracion segun la pantalla
      if (pantallaActual == 5) {
        cambiarIntervaloEnvio(true);
      } else if (pantallaActual == 6) {
        cambiarUmbralTemp(true);
      }
      break;

    case 2: // B3: disminuir MQTT y temperatura simultaneamente
      cambiarIntervaloEnvio(false);
      cambiarUmbralTemp(false);
      Serial.println("B3: MQTT -30 segundos y umbral -1 C");
      break;

    case 3: // B4: pantalla anterior
      pantallaActual = (pantallaActual + TOTAL_PANTALLAS - 1) % TOTAL_PANTALLAS;
      tAnteriorLCD = 0;
      break;

    case 4: // B5: alternar rele
      releEstado = !releEstado;
      Serial.print("Rele cambiado a: ");
      Serial.println(releEstado ? "PRENDIDO" : "APAGADO");
      break;
  }

  actualizarSalidas();
}

void actualizarBotones() {
  for (int i = 0; i < 5; i++) {
    bool pulsado = (digitalRead(botones[i]) == BOTON_ACTIVO);
    if (pulsado != lecturaAnterior[i]) {
      cambioBoton[i] = millis();
      lecturaAnterior[i] = pulsado;
    }
    if (millis() - cambioBoton[i] >= ANTIRREBOTE) {
      if (pulsado != estadoBoton[i]) {
        estadoBoton[i] = pulsado;
        if (pulsado) {
          accionBoton(i);
        }
      }
    }
  }
}

// ──────────────────────────────────────────────
// ACTUALIZAR LEDS Y RELE (logica corregida e independiente)
// ──────────────────────────────────────────────
void actualizarSalidas() {
  // LED 1: Presencia del radar
  digitalWrite(LED1, (radarOK && presencia) ? HIGH : LOW);

  // RELE y LED 2: Siguen exactamente el estado de releEstado (controlado por B3/B5)
  digitalWrite(RELE_PIN, releEstado ? RELE_ACTIVO : !RELE_ACTIVO);
  digitalWrite(LED2, releEstado ? HIGH : LOW);

  // LED 3: Alarma cuando la temperatura del sensor es mayor al umbral
  bool alarmaTemp = bmpOK && (temperatura > umbralTemp);
  digitalWrite(LED3, alarmaTemp ? HIGH : LOW);
}

// ──────────────────────────────────────────────
// RESUMEN Y DIAGNOSTICO SERIAL
// ──────────────────────────────────────────────
void imprimirSerial() {
  Serial.println("\n==============================");
  Serial.println("           SENSORES");
  Serial.println("==============================");
  if (bmpOK) {
    Serial.print("Temperatura: "); Serial.print(temperatura, 2); Serial.println(" C");
    Serial.print("Presion:     "); Serial.print(presion, 2); Serial.println(" hPa");
    Serial.print("Altitud:     "); Serial.print(altitud, 2); Serial.println(" m");
  } else {
    Serial.println("BMP280: ERROR");
  }
  Serial.print("LDR:         "); Serial.println(valorLDR);
  Serial.print("Gas:         "); Serial.println(valorGas);

  if (inaOK) {
    Serial.print("Tension:     "); Serial.print(tension, 3); Serial.println(" V");
    Serial.print("Corriente:   "); Serial.print(corriente, 2); Serial.println(" mA");
    Serial.print("Potencia:    "); Serial.print(potencia, 2); Serial.println(" mW");
  } else {
    Serial.println("INA219: ERROR");
  }

  if (radarOK) {
    Serial.print("Presencia:   "); Serial.println(presencia ? "SI" : "NO");
    Serial.print("Obj. est.:   "); Serial.println(objEstatico ? "SI" : "NO");
    Serial.print("Dist. est.:  "); Serial.print(distEstatica); Serial.println(" cm");
    Serial.print("Obj. mov.:   "); Serial.println(objMovimiento ? "SI" : "NO");
    Serial.print("Dist. mov.:  "); Serial.print(distMovimiento); Serial.println(" cm");
  } else {
    Serial.println("RADAR: ERROR");
  }

  bool alarmaTemp = bmpOK && (temperatura > umbralTemp);
  Serial.println("------------------------------");
  Serial.println("     DIAGNOSTICO DE SALIDAS");
  Serial.println("------------------------------");
  Serial.print("LED 1 (GPIO 26 - Radar):   ");
  Serial.println((radarOK && presencia) ? "PRENDIDO" : "APAGADO");
  Serial.print("RELE (GPIO 33) y LED 2 (GPIO 27): ");
  Serial.println(releEstado ? "PRENDIDOS" : "APAGADOS");
  Serial.print("LED 3 (GPIO 14 - Temp > ");
  Serial.print(umbralTemp, 0);
  Serial.print("C): ");
  Serial.println(alarmaTemp ? "PRENDIDO" : "APAGADO");
  Serial.println("==============================\n");
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=============================");
  Serial.println("   INICIANDO SISTEMA G5");
  Serial.println("=============================");

  if (LED_INA219 >= 0) {
    pinMode(LED_INA219, OUTPUT);
    digitalWrite(LED_INA219, LOW);
  }

  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED3, OUTPUT);
  digitalWrite(LED1, LOW);
  digitalWrite(LED2, LOW);
  digitalWrite(LED3, LOW);

  for (int b = 0; b < 5; b++) {
    pinMode(botones[b], INPUT_PULLUP);
    bool pulsado = (digitalRead(botones[b]) == BOTON_ACTIVO);
    lecturaAnterior[b] = pulsado;
    estadoBoton[b] = pulsado;
    cambioBoton[b] = millis();
  }

  pinMode(RELE_PIN, OUTPUT);
  digitalWrite(RELE_PIN, !RELE_ACTIVO);

  if (OCT_PIN >= 0) pinMode(OCT_PIN, INPUT);
  analogReadResolution(12);

  // Bus I2C 1 (pines 21 y 22) para INA219 y LCD
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  // Bus I2C 2 (pines 16 y 17) para BMP280
  Wire1.begin(I2C_SDA2, I2C_SCL2);
  Wire1.setClock(100000);

  if (bmp.begin(0x76)) {
    bmpOK = true;
    Serial.println("[OK] BMP280 en 0x76 (Wire1 - pines 16 y 17)");
  } else if (bmp.begin(0x77)) {
    bmpOK = true;
    Serial.println("[OK] BMP280 en 0x77 (Wire1 - pines 16 y 17)");
  } else {
    Serial.println("[ERROR] BMP280 no encontrado en Wire1");
  }

  if (ina219.begin(&Wire)) {
    inaOK = true;
    if (LED_INA219 >= 0) digitalWrite(LED_INA219, HIGH);
    Serial.println("[OK] INA219 encontrado");
  } else {
    Serial.println("[ERROR] INA219 no encontrado");
    if (LED_INA219 >= 0) {
      for (int i = 0; i < 6; i++) {
        digitalWrite(LED_INA219, HIGH);
        delay(200);
        digitalWrite(LED_INA219, LOW);
        delay(200);
      }
    }
  }

  lcd.begin();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("SISTEMA G5");
  lcd.setCursor(0, 1);
  lcd.print("Iniciando...");
  lcdOK = true;

  radarSerial.setRxBufferSize(1024);
  radarSerial.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX, RADAR_TX);
  delay(500);
  if (radar.begin(radarSerial)) {
    radarOK = true;
    Serial.println("[OK] LD2410C detectado");
  } else {
    Serial.println("[ERROR] LD2410C no encontrado");
  }

  setupmqtt();
  WiFi.setSleep(false);
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

  clientTelegram.setInsecure();
  clientTelegram.setHandshakeTimeout(30);
  xTaskCreatePinnedToCore(
    tareaTelegram,
    "Tarea Telegram",
    32768,
    NULL,
    1,
    &tarea_telegram,
    0
  );

  xTaskCreatePinnedToCore(
    tareaRadar,
    "Tarea Radar",
    4096,
    NULL,
    2,
    NULL,
    1
  );

  lcd.clear();
  Serial.println("SISTEMA LISTO\n");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  now = millis();

  if (WiFi.isConnected()) {
    if (!mqttClient.connected()) {
      connectToMqtt();
    }
    mqttClient.loop();
  }

  actualizarBotones();
  actualizarSalidas();

  if (now - tAnteriorSensores >= INTERVALO_SENSORES) {
    tAnteriorSensores = now;
    leerSensores();
  }

  if (now - tAnteriorLCD >= INTERVALO_LCD) {
    tAnteriorLCD = now;
    mostrarLCD();
  }

  if (now - tAnteriorSerial >= INTERVALO_SERIAL) {
    tAnteriorSerial = now;
    imprimirSerial();
  }

  if (now - lastMeasure2 > interval_leeo) {
    lastMeasure2 = now;
    fun_entra();
  }

  if (now - lastMeasure1 > interval_envio) {
    lastMeasure1 = now;
    fun_envio_mqtt();
  }
}