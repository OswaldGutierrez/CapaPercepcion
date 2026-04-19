// ═══════════════════════════════════════════════════════════════════
// SISTEMA DE MONITOREO AMBIENTAL - ESP32 con FreeRTOS
// Sensores: DHT22 (temperatura + humedad) y LM35 (temperatura ref.)
// Actuadores: 3 relés (semáforo verde, amarillo, rojo)
// ═══════════════════════════════════════════════════════════════════

#include <DHT.h>
#include <ArduinoJson.h>

// ───────────────────────────────────────────────────────────────────
// PINES
// ───────────────────────────────────────────────────────────────────
#define DHTPIN         4
#define DHTTYPE        DHT22
#define LM35_PIN       34
#define RELAY_ROJO     5
#define RELAY_AMARILLO 18
#define RELAY_VERDE    19

// ───────────────────────────────────────────────────────────────────
// IDENTIFICACIÓN DEL DISPOSITIVO
// ───────────────────────────────────────────────────────────────────
#define DEVICE_ID "ESP32-001"

// ───────────────────────────────────────────────────────────────────
// FILTRO DE MEDIA MÓVIL
// ───────────────────────────────────────────────────────────────────
#define N_MUESTRAS 10

// ───────────────────────────────────────────────────────────────────
// ESTRUCTURAS PARA COLAS
// Paquete de datos crudos: de tareaLectura → tareaFiltroYControl
// ───────────────────────────────────────────────────────────────────
struct DatosCrudos {
  float tempDHT;
  float humDHT;
  float tempLM35;
};

// Paquete de datos procesados: de tareaFiltroYControl → tareaSerial
struct DatosProcesados {
  float  tempFiltrada;
  float  humFiltrada;
  float  lm35Filtrado;
  char   estadoTemp[10];
  char   estadoHum[10];
  char   semaforo[25];
};

// ───────────────────────────────────────────────────────────────────
// HANDLES DE COLAS Y MUTEX
// ───────────────────────────────────────────────────────────────────
QueueHandle_t   colaCrudos;       // tareaLectura     → tareaFiltroYControl
QueueHandle_t   colaProcesados;   // tareaFiltroYControl → tareaSerial
SemaphoreHandle_t mutexSerial;    // Protege el acceso al Serial

DHT dht(DHTPIN, DHTTYPE);

// ───────────────────────────────────────────────────────────────────
// FUNCIÓN: leerLM35Valido()
// Reintenta hasta 10 veces descartando lecturas ≤ 0.5 °C
// ───────────────────────────────────────────────────────────────────
float leerLM35Valido() {
  for (int i = 0; i < 10; i++) {
    int   raw     = analogRead(LM35_PIN);
    float voltaje = raw * (3.3 / 4095.0);
    float temp    = voltaje * 100.0;
    if (temp > 0.5) return temp;
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  return -1.0;
}

// ───────────────────────────────────────────────────────────────────
// FUNCIÓN: clasificarTemperatura()
// ───────────────────────────────────────────────────────────────────
String clasificarTemperatura(float t) {
  if (t >= 18.0 && t <= 22.0)                              return "verde";
  if ((t >= 15.0 && t < 18.0) || (t > 22.0 && t <= 25.0)) return "amarillo";
  return "rojo";
}

// ───────────────────────────────────────────────────────────────────
// FUNCIÓN: clasificarHumedad()
// ───────────────────────────────────────────────────────────────────
String clasificarHumedad(float h) {
  if (h <= 70.0)              return "verde";
  if (h > 70.0 && h <= 80.0) return "amarillo";
  return "rojo";
}

// ───────────────────────────────────────────────────────────────────
// FUNCIÓN: aplicarSemaforo()
// ───────────────────────────────────────────────────────────────────
String aplicarSemaforo(String estadoTemp, String estadoHum) {
  digitalWrite(RELAY_ROJO,     HIGH);
  digitalWrite(RELAY_AMARILLO, HIGH);
  digitalWrite(RELAY_VERDE,    HIGH);

  String etiqueta = "";

  if (estadoTemp == "verde" && estadoHum == "verde") {
    digitalWrite(RELAY_VERDE, LOW);
    etiqueta = "VERDE";

  } else if ((estadoTemp == "verde"    && estadoHum == "amarillo") ||
             (estadoTemp == "amarillo" && estadoHum == "verde")) {
    digitalWrite(RELAY_VERDE,    LOW);
    digitalWrite(RELAY_AMARILLO, LOW);
    etiqueta = "VERDE + AMARILLO";

  } else if ((estadoTemp == "verde" && estadoHum == "rojo") ||
             (estadoTemp == "rojo"  && estadoHum == "verde")) {
    digitalWrite(RELAY_VERDE, LOW);
    digitalWrite(RELAY_ROJO,  LOW);
    etiqueta = "VERDE + ROJO";

  } else if (estadoTemp == "amarillo" && estadoHum == "amarillo") {
    digitalWrite(RELAY_AMARILLO, LOW);
    etiqueta = "AMARILLO";

  } else if ((estadoTemp == "amarillo" && estadoHum == "rojo") ||
             (estadoTemp == "rojo"     && estadoHum == "amarillo")) {
    digitalWrite(RELAY_AMARILLO, LOW);
    digitalWrite(RELAY_ROJO,     LOW);
    etiqueta = "AMARILLO + ROJO";

  } else {
    digitalWrite(RELAY_ROJO, LOW);
    etiqueta = "ROJO";
  }

  return etiqueta;
}

// ───────────────────────────────────────────────────────────────────
// FUNCIÓN: calcularPromedio()
// ───────────────────────────────────────────────────────────────────
float calcularPromedio(float arreglo[], int total) {
  if (total == 0) return 0.0;
  float suma = 0.0;
  for (int i = 0; i < total; i++) suma += arreglo[i];
  return suma / total;
}

// ═══════════════════════════════════════════════════════════════════
// TAREA 1: tareaLectura (Core 0, prioridad 1)
// Lee DHT22 y LM35 cada 500 ms y envía datos crudos a colaCrudos
// ═══════════════════════════════════════════════════════════════════
void tareaLectura(void* pvParameters) {
  for (;;) {
    float tempDHT = dht.readTemperature();
    float humDHT  = dht.readHumidity();
    float tempLM35 = leerLM35Valido();

    if (isnan(tempDHT) || isnan(humDHT)) {
      if (xSemaphoreTake(mutexSerial, pdMS_TO_TICKS(100)) == pdTRUE) {
        Serial.println("[Lectura] Error leyendo DHT22, saltando ciclo.");
        xSemaphoreGive(mutexSerial);
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    DatosCrudos paquete = { tempDHT, humDHT, tempLM35 };

    // xQueueSend no bloquea más de 100 ms si la cola está llena
    if (xQueueSend(colaCrudos, &paquete, pdMS_TO_TICKS(100)) != pdTRUE) {
      if (xSemaphoreTake(mutexSerial, pdMS_TO_TICKS(100)) == pdTRUE) {
        Serial.println("[Lectura] Cola llena, dato descartado.");
        xSemaphoreGive(mutexSerial);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

// ═══════════════════════════════════════════════════════════════════
// TAREA 2: tareaFiltroYControl (Core 1, prioridad 2)
// Recibe datos crudos, filtra, clasifica, actúa sobre relés
// y envía datos procesados a colaProcesados
// ═══════════════════════════════════════════════════════════════════
void tareaFiltroYControl(void* pvParameters) {
  float muestrasTemp[N_MUESTRAS] = {0};
  float muestrasHum[N_MUESTRAS]  = {0};
  float muestrasLM35[N_MUESTRAS] = {0};
  int   indice      = 0;
  bool  lleno       = false;
  DatosCrudos entrada;

  for (;;) {
    // Espera indefinidamente hasta recibir un dato
    if (xQueueReceive(colaCrudos, &entrada, portMAX_DELAY) == pdTRUE) {

      // ── Filtro de media móvil ──────────────────────────────────
      muestrasTemp[indice] = entrada.tempDHT;
      muestrasHum[indice]  = entrada.humDHT;

      // Solo agrega LM35 si la lectura es válida
      if (entrada.tempLM35 > 0.5)
        muestrasLM35[indice] = entrada.tempLM35;

      indice++;
      if (indice >= N_MUESTRAS) { indice = 0; lleno = true; }

      int total = lleno ? N_MUESTRAS : indice;

      float tempFiltrada = calcularPromedio(muestrasTemp, total);
      float humFiltrada  = calcularPromedio(muestrasHum,  total);
      float lm35Filtrado = calcularPromedio(muestrasLM35, total);

      // ── Clasificar y actuar ────────────────────────────────────
      String eTemp     = clasificarTemperatura(tempFiltrada);
      String eHum      = clasificarHumedad(humFiltrada);
      String semaforo  = aplicarSemaforo(eTemp, eHum);

      // ── Empaquetar y enviar a tareaSerial ──────────────────────
      DatosProcesados salida;
      salida.tempFiltrada = tempFiltrada;
      salida.humFiltrada  = humFiltrada;
      salida.lm35Filtrado = lm35Filtrado;
      eTemp.toCharArray(salida.estadoTemp, sizeof(salida.estadoTemp));
      eHum.toCharArray(salida.estadoHum,   sizeof(salida.estadoHum));
      semaforo.toCharArray(salida.semaforo, sizeof(salida.semaforo));

      xQueueSend(colaProcesados, &salida, pdMS_TO_TICKS(100));
    }
  }
}

// ═══════════════════════════════════════════════════════════════════
// TAREA 3: tareaSerial (Core 0, prioridad 1)
// Recibe datos procesados y los imprime como JSON por Serial
// ═══════════════════════════════════════════════════════════════════
void tareaSerial(void* pvParameters) {
  DatosProcesados entrada;

  for (;;) {
    if (xQueueReceive(colaProcesados, &entrada, portMAX_DELAY) == pdTRUE) {

      StaticJsonDocument<256> doc;
      doc["device_id"]   = DEVICE_ID;
      doc["temperatura"] = round(entrada.tempFiltrada * 10) / 10.0;
      doc["humedad"]     = round(entrada.humFiltrada  * 10) / 10.0;
      doc["temp_lm35"]   = round(entrada.lm35Filtrado * 10) / 10.0;
      doc["estado_temp"] = entrada.estadoTemp;
      doc["estado_hum"]  = entrada.estadoHum;
      doc["semaforo"]    = entrada.semaforo;
      doc["uptime_ms"]   = millis();

      String json;
      serializeJson(doc, json);

      if (xSemaphoreTake(mutexSerial, pdMS_TO_TICKS(200)) == pdTRUE) {
        Serial.println("════════════════════════════════════════");
        Serial.println(json);
        xSemaphoreGive(mutexSerial);
      }
    }
  }
}

// ───────────────────────────────────────────────────────────────────
// SETUP
// ───────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  dht.begin();

  pinMode(RELAY_ROJO,     OUTPUT);
  pinMode(RELAY_AMARILLO, OUTPUT);
  pinMode(RELAY_VERDE,    OUTPUT);
  digitalWrite(RELAY_ROJO,     HIGH);
  digitalWrite(RELAY_AMARILLO, HIGH);
  digitalWrite(RELAY_VERDE,    HIGH);

  // ── Crear colas ───────────────────────────────────────────────
  colaCrudos     = xQueueCreate(5, sizeof(DatosCrudos));
  colaProcesados = xQueueCreate(5, sizeof(DatosProcesados));
  mutexSerial    = xSemaphoreCreateMutex();

  if (!colaCrudos || !colaProcesados || !mutexSerial) {
    Serial.println("Error creando colas o mutex. Reiniciando...");
    ESP.restart();
  }

  // ── Crear tareas ──────────────────────────────────────────────
  //                    función              nombre         stack   param  prio  handle  core
  xTaskCreatePinnedToCore(tareaLectura,      "Lectura",     4096,   NULL,  1,    NULL,   0);
  xTaskCreatePinnedToCore(tareaFiltroYControl,"FiltroCtrl", 4096,   NULL,  2,    NULL,   1);
  xTaskCreatePinnedToCore(tareaSerial,       "Serial",      4096,   NULL,  1,    NULL,   0);

  Serial.println("Sistema FreeRTOS iniciado.");
}

// loop() queda vacío: FreeRTOS toma el control
void loop() {
  vTaskDelay(portMAX_DELAY);
}