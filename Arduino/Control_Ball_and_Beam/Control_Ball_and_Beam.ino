#include <SoftwareSerial.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ============================================================
// 1. CONEXIONES Y AJUSTES INICIALES
// ============================================================

const byte PIN_DIR  = 5;
const byte PIN_STEP = 6;
const byte PIN_M2   = 7;
const byte PIN_M1   = 8;
const byte PIN_M0   = 9;

SoftwareSerial tfLuna(10, 11);  // TX del TF-Luna -> D10. D11 libre.

const float KP_BASE = -0.3003f;
const float KI_BASE = -0.01406f;
const float KD_BASE = -1.575f;
const float TF = 0.1834f;

float kp = KP_BASE;
float ki = KI_BASE;
float kd = KD_BASE;

float referencia = 37.5f;
float tolerancia = 1.5f;          // T: banda de llegada alrededor del objetivo.
const float RECUPERACION_CM = 5.0f;
const float BANDA_ATASCO_CM = 1.0f;

int medicionesAtasco = 4;         // N: muestras por bloque de atasco.
int medicionesLlegada = 5;        // E: muestras consecutivas para llegar.
int incrementoRefuerzo = 3;       // J: pasos adicionales por bloque.
int limite = 14;                  // L: inclinación máxima desde la horizontal.

float factor = 1.5f;              // F: factor general.
float refuerzoPerturbacion = 1.3f; // A: recuperación cercana.
float inicioFino = 2.0f;          // B: zona fina.
const float INICIO_MEDIO = 5.0f;
float inicioMaximo = 15.0f;       // G: distancia para avance máximo.

const unsigned long CONTROL_MS = 100;
const unsigned long PANTALLA_MS = 500;
const unsigned long PERDIDA_SENSOR_MS = 300;
const unsigned long INTERVALO_PASO_US = 25000UL;  // 40 pasos/s.

// Calibración experimental sensor -> regla [cm].
const float SENSOR[] = {7.21f, 12.00f, 20.70f, 41.65f, 62.05f, 83.30f};
const float REGLA[]  = {0.00f,  5.00f, 15.00f, 35.00f, 55.00f, 75.00f};
const byte PUNTOS = sizeof(SENSOR) / sizeof(SENSOR[0]);

// ============================================================
// 2. ESTADO DEL MOTOR, SENSOR Y CONTROL
// ============================================================

enum Estado { BUSCANDO, VOLVIENDO_A_CERO, ESPERANDO };
Estado estado = BUSCANDO;

int posicionMotor = 0;  // Pulsos contados desde la horizontal.
int objetivoMotor = 0;
unsigned long ultimoPasoUs = 0;

byte trama[9];
byte indiceTrama = 0;
unsigned long sumaDistancias = 0;
unsigned int muestras = 0;
unsigned long ultimaLecturaMs = 0;

bool velocidadDisponible = false;
float posicionAnterior = 0;
float velocidad = 0;
float integral = 0;

unsigned long ultimaActualizacionMs = 0;
unsigned long ultimoControlMs = 0;
unsigned long ultimaPantallaMs = 0;

// Detección de atasco. El ancla permanece fija mientras la bola
// siga en esa zona, incluso si se completan varios bloques.
bool hayAncla = false;
float anclaCm = 0;
int ladoAncla = 0;
int cuentaAtasco = 0;
int pasosExtra = 0;

int cuentaLlegada = 0;

char linea[32];
byte longitud = 0;
bool lineaLarga = false;

// ============================================================
// 3. CALIBRACIÓN Y RECEPCIÓN DEL TF-LUNA
// ============================================================

float interpolar(float x, float x0, float x1, float y0, float y1) {
  return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
}

float calibrarDistancia(float cm) {
  if (cm <= SENSOR[0]) return REGLA[0];

  for (byte i = 1; i < PUNTOS; i++) {
    if (cm <= SENSOR[i]) {
      return interpolar(cm, SENSOR[i - 1], SENSOR[i],
                        REGLA[i - 1], REGLA[i]);
    }
  }

  return REGLA[PUNTOS - 1];
}

void leerSensor() {
  byte presupuesto = 32;

  while (tfLuna.available() > 0 && presupuesto > 0) {
    presupuesto--;
    byte dato = tfLuna.read();

    if (indiceTrama < 2 && dato != 0x59) {
      indiceTrama = 0;
      continue;
    }

    trama[indiceTrama++] = dato;
    if (indiceTrama < sizeof(trama)) continue;
    indiceTrama = 0;

    byte checksum = 0;
    for (byte i = 0; i < 8; i++) checksum += trama[i];
    if (checksum != trama[8]) continue;

    uint16_t distancia = uint16_t(trama[2]) | (uint16_t(trama[3]) << 8);
    uint16_t amplitud  = uint16_t(trama[4]) | (uint16_t(trama[5]) << 8);

    if (amplitud < 100 || amplitud == 65535 ||
        distancia < 6 || distancia > 84) continue;

    sumaDistancias += distancia;
    muestras++;
    ultimaLecturaMs = millis();
  }
}

// ============================================================
// 4. REGLA DE ATASCO
// ============================================================

void limpiarAtasco() {
  hayAncla = false;
  cuentaAtasco = 0;
  pasosExtra = 0;
}

void evaluarAtasco(float bola, float error) {
  if (incrementoRefuerzo == 0) {
    limpiarAtasco();
    return;
  }

  int lado = (error > 0) ? 1 : -1;

  // Si avanzó más de 1 cm desde el ancla, empezar una zona nueva.
  // Un cambio de lado también cancela el empuje anterior.
  if (!hayAncla || fabs(bola - anclaCm) > BANDA_ATASCO_CM ||
      lado != ladoAncla) {
    anclaCm = bola;
    ladoAncla = lado;
    hayAncla = true;
    cuentaAtasco = 0;
    pasosExtra = 0;
  }

  cuentaAtasco++;

  if (cuentaAtasco >= medicionesAtasco) {
    cuentaAtasco = 0;
    int previo = pasosExtra;
    pasosExtra = min(limite, pasosExtra + incrementoRefuerzo);

    if (pasosExtra != previo) {
      Serial.print(F("# ATASCO en "));
      Serial.print(anclaCm, 1);
      Serial.print(F(" cm | Refuerzo acumulado: "));
      Serial.print(pasosExtra);
      Serial.println(F(" pasos"));
    }
  }
}

// ============================================================
// 5. PERFIL DE INCLINACIÓN POR DISTANCIA
// ============================================================

float avancePorDistancia(float distancia) {
  float fino = min(2.0f, float(limite));
  float medio = min(4.0f, float(limite));

  // Dentro de la banda solo queda una corrección pequeña hacia el centro.
  if (distancia <= tolerancia) return distancia / tolerancia;

  if (distancia <= inicioFino) {
    return interpolar(distancia, tolerancia, inicioFino, 1.0f, fino);
  }
  if (distancia <= INICIO_MEDIO) {
    return interpolar(distancia, inicioFino, INICIO_MEDIO, fino, medio);
  }
  if (distancia < inicioMaximo) {
    return interpolar(distancia, INICIO_MEDIO, inicioMaximo,
                      medio, float(limite));
  }
  return float(limite);
}

void iniciarBusqueda(float nuevaReferencia) {
  referencia = nuevaReferencia;
  estado = BUSCANDO;
  cuentaLlegada = 0;
  integral = 0;
  limpiarAtasco();
  objetivoMotor = posicionMotor;
}

// ============================================================
// 6. COMANDOS DEL MONITOR SERIE
// ============================================================

void mostrarAjustes() {
  Serial.print(F("# Ref=")); Serial.print(referencia, 2);
  Serial.print(F(" | T=")); Serial.print(tolerancia, 2);
  Serial.print(F(" | Recuperacion>")); Serial.print(RECUPERACION_CM, 1);
  Serial.print(F(" cm | N=")); Serial.print(medicionesAtasco);
  Serial.print(F(" | E=")); Serial.print(medicionesLlegada);
  Serial.print(F(" | J=")); Serial.print(incrementoRefuerzo);
  Serial.print(F(" | L=")); Serial.print(limite);
  Serial.print(F(" | F=")); Serial.print(factor, 2);
  Serial.print(F(" | A=")); Serial.print(refuerzoPerturbacion, 2);
  Serial.print(F(" | B=")); Serial.print(inicioFino, 2);
  Serial.print(F(" | G=")); Serial.print(inicioMaximo, 2);
  Serial.print(F(" | KP=")); Serial.print(kp, 5);
  Serial.print(F(" | KI=")); Serial.print(ki, 5);
  Serial.print(F(" | KD=")); Serial.println(kd, 5);
}

void procesarComando() {
  linea[longitud] = '\0';

  if (lineaLarga) {
    Serial.println(F("# Comando demasiado largo."));
    return;
  }

  char *p = linea;
  while (*p == ' ' || *p == '\t') p++;
  char *ultimo = p + strlen(p);
  while (ultimo > p && (ultimo[-1] == ' ' || ultimo[-1] == '\t')) {
    *--ultimo = '\0';
  }
  if (*p == '\0') return;

  if (strcmp(p, "?") == 0) {
    mostrarAjustes();
    return;
  }

  if (strcmp(p, "BASE") == 0) {
    kp = KP_BASE; ki = KI_BASE; kd = KD_BASE;
    factor = 1.5f; refuerzoPerturbacion = 1.3f;
    tolerancia = 1.5f; inicioFino = 2.0f; inicioMaximo = 15.0f;
    limite = 14; incrementoRefuerzo = 3;
    medicionesAtasco = 4; medicionesLlegada = 5;
    integral = 0;
    cuentaLlegada = 0;
    limpiarAtasco();
    objetivoMotor = constrain(objetivoMotor, -limite, limite);
    mostrarAjustes();
    return;
  }

  char tipo = 'R';  // Un número solo es una nueva referencia.
  if (*p == 'K') {
    p++;
    if (*p != 'P' && *p != 'I' && *p != 'D') {
      Serial.println(F("# Use KP, KI o KD."));
      return;
    }
    tipo = *p++;
  } else if (strchr("LTJFNEBGWA", *p) != NULL) {
    tipo = *p++;
  }

  char *fin;
  float valor = strtod(p, &fin);
  bool tieneNumero = (fin != p);
  while (*fin == ' ' || *fin == '\t') fin++;

  if (!tieneNumero || *fin != '\0' || !isfinite(valor)) {
    Serial.println(F("# Ejemplos: 40, L14, J3, N4, E5, T1.5, ?"));
    return;
  }

  switch (tipo) {
    case 'R':
      if (valor < 0 || valor > 75) {
        Serial.println(F("# Referencia permitida: 0 a 75 cm.")); return;
      }
      iniciarBusqueda(valor);
      Serial.println(F("# Buscando referencia."));
      break;

    case 'L':
      if (valor < 1 || valor > 25 || valor != floor(valor)) {
        Serial.println(F("# Use L1 a L25, entero.")); return;
      }
      limite = int(valor);
      objetivoMotor = constrain(objetivoMotor, -limite, limite);
      integral = constrain(integral, -float(limite), float(limite));
      break;

    case 'J':
      if (valor < 0 || valor > 10 || valor != floor(valor)) {
        Serial.println(F("# Use J0 a J10, entero.")); return;
      }
      incrementoRefuerzo = int(valor);
      break;

    case 'N':
    case 'E':
      if (valor < 1 || valor > 200 || valor != floor(valor)) {
        Serial.println(F("# N y E deben ser enteros entre 1 y 200.")); return;
      }
      if (tipo == 'N') medicionesAtasco = int(valor);
      else medicionesLlegada = int(valor);
      break;

    case 'W':
      if (valor < 0.1f || valor > 20.0f) {
        Serial.println(F("# W: 0.1 a 20 segundos.")); return;
      }
      medicionesAtasco = int(round(valor * 1000.0f / CONTROL_MS));
      break;

    case 'T':
      if (valor <= 0 || valor >= inicioFino) {
        Serial.println(F("# T debe ser positiva y menor que B.")); return;
      }
      tolerancia = valor;
      break;

    case 'B':
      if (valor <= tolerancia || valor >= INICIO_MEDIO) {
        Serial.println(F("# B debe cumplir T < B < 5 cm.")); return;
      }
      inicioFino = valor;
      break;

    case 'G':
      if (valor <= INICIO_MEDIO || valor > 75) {
        Serial.println(F("# G debe ser mayor que 5 y maximo 75.")); return;
      }
      inicioMaximo = valor;
      break;

    case 'F':
      if (valor < 1 || valor > 5) {
        Serial.println(F("# F permitido: 1 a 5.")); return;
      }
      factor = valor;
      break;

    case 'A':
      if (valor < 1 || valor > 2) {
        Serial.println(F("# A permitido: 1 a 2.")); return;
      }
      refuerzoPerturbacion = valor;
      break;

    case 'P':
    case 'I':
    case 'D':
      if (valor > 0) {
        Serial.println(F("# Use ganancias negativas o cero.")); return;
      }
      if (tipo == 'P') kp = valor;
      if (tipo == 'I') { ki = valor; integral = 0; }
      if (tipo == 'D') kd = valor;
      break;
  }

  cuentaLlegada = 0;
  limpiarAtasco();
  mostrarAjustes();
}

void leerMonitor() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (longitud > 0 || lineaLarga) procesarComando();
      longitud = 0;
      lineaLarga = false;
    } else if (longitud < sizeof(linea) - 1) {
      if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
      linea[longitud++] = (c == ',') ? '.' : c;
    } else {
      lineaLarga = true;
    }
  }
}

// ============================================================
// 7. TELEMETRÍA Y CONTROL
// ============================================================

void mostrar(unsigned long ahora, float sensorCm, float bola, float error,
             const __FlashStringHelper *modo) {
  if (ahora - ultimaPantallaMs < PANTALLA_MS) return;
  ultimaPantallaMs = ahora;

  Serial.print(F("t=")); Serial.print(ahora / 1000.0f, 1);
  Serial.print(F(" | TF-Luna=")); Serial.print(sensorCm, 1);
  Serial.print(F(" | Bola=")); Serial.print(bola, 1);
  Serial.print(F(" | Ref=")); Serial.print(referencia, 1);
  Serial.print(F(" | Error=")); Serial.print(error, 1);
  Serial.print(F(" | "));
  Serial.print(fabs(error) <= tolerancia ? F("DENTRO") : F("FUERA"));
  Serial.print(F(" | ")); Serial.print(modo);
  Serial.print(F(" | Llegada=")); Serial.print(cuentaLlegada);
  Serial.print('/'); Serial.print(medicionesLlegada);
  Serial.print(F(" | Extra=")); Serial.print(pasosExtra);
  Serial.print(F(" | Motor=")); Serial.print(posicionMotor);
  Serial.print(F("->")); Serial.println(objetivoMotor);
}

void actualizarControl() {
  unsigned long ahora = millis();
  if (ahora - ultimoControlMs < CONTROL_MS) return;
  ultimoControlMs = ahora;

  // Una lectura ausente interrumpe cualquier secuencia consecutiva.
  if (muestras == 0) {
    if (estado == BUSCANDO) cuentaLlegada = 0;
    limpiarAtasco();

    if (ahora - ultimaLecturaMs >= PERDIDA_SENSOR_MS) {
      objetivoMotor = 0;
      integral = 0;
      velocidad = 0;
      velocidadDisponible = false;

      if (ahora - ultimaPantallaMs >= PANTALLA_MS) {
        ultimaPantallaMs = ahora;
        Serial.println(F("# TF-Luna sin lectura. Objetivo motor: cero."));
      }
    }
    return;
  }

  float sensorCm = float(sumaDistancias) / muestras;
  sumaDistancias = 0;
  muestras = 0;

  float bola = calibrarDistancia(sensorCm);
  float error = referencia - bola;
  float distancia = fabs(error);
  bool dentro = distancia <= tolerancia;

  float dt = 0;
  if (velocidadDisponible) {
    dt = (ahora - ultimaActualizacionMs) * 0.001f;
    float velocidadMedida = (bola - posicionAnterior) / dt;
    velocidad += dt / (TF + dt) * (velocidadMedida - velocidad);
  }

  posicionAnterior = bola;
  ultimaActualizacionMs = ahora;
  velocidadDisponible = true;

  // Regla 3: mantener la referencia guardada durante la espera.
  // También se vigila durante el regreso a cero, para responder si
  // la bola ya se desplazó más de 5 cm antes de terminar el regreso.
  if (estado != BUSCANDO) {
    if (distancia > RECUPERACION_CM) {
      iniciarBusqueda(referencia);
      Serial.println(F("# PERTURBACION > 5 cm. Recuperando la misma referencia."));
    } else {
      objetivoMotor = 0;
      mostrar(ahora, sensorCm, bola, error,
              estado == ESPERANDO ? F("ESPERA") : F("VOLVIENDO A CERO"));
      return;
    }
  }

  // Regla 2: cinco lecturas válidas consecutivas dentro de la banda.
  if (dentro) {
    limpiarAtasco();
    cuentaLlegada++;

    if (cuentaLlegada >= medicionesLlegada) {
      integral = 0;
      objetivoMotor = 0;
      estado = VOLVIENDO_A_CERO;
      Serial.println(F("# LLEGADA confirmada. Motor hacia cero."));
      return;
    }
  } else {
    cuentaLlegada = 0;
    evaluarAtasco(bola, error);
  }

  // El montaje tiene ganancia negativa: para aumentar la posición de la
  // bola se ordenan pasos negativos desde la horizontal.
  int sentido = (error > 0) ? -1 : 1;
  float escalaP = (factor / 1.5f) * (kp / KP_BASE);
  float avance = sentido * avancePorDistancia(distancia) * escalaP;
  float frenado = -factor * kd * velocidad;

  // Refuerzo ante una perturbación que aleja la bola cerca del objetivo.
  if (!dentro && distancia < INICIO_MEDIO && error * velocidad < 0) {
    float pesoDist = constrain(INICIO_MEDIO - distancia, 0.0f, 1.0f);
    float pesoVel = constrain(fabs(velocidad) - 0.8f, 0.0f, 1.0f);
    float aumento = 1.0f + (refuerzoPerturbacion - 1.0f) * pesoDist * pesoVel;
    avance *= aumento;
    frenado *= aumento;
  }

  float incrementoI = 0;
  if (!dentro && distancia < INICIO_MEDIO && pasosExtra == 0) {
    incrementoI = factor * ki * error * dt;
  }

  float propuesta = avance + frenado + integral + incrementoI;
  bool saturaArriba = propuesta > limite && incrementoI > 0;
  bool saturaAbajo  = propuesta < -limite && incrementoI < 0;

  if (!saturaArriba && !saturaAbajo) {
    integral += incrementoI;
    integral = constrain(integral, -float(limite), float(limite));
  }

  float orden = avance + frenado + integral;

  // Regla 1: durante un atasco, garantizar una orden hacia el objetivo.
  // Si el PID ya pedía avanzar, se le suma el extra. Si pedía frenar,
  // el refuerzo establece la inclinación mínima de salida en ese sentido.
  if (pasosExtra > 0) {
    float avanceEnSentidoCorrecto = max(0.0f, sentido * orden);
    orden = sentido * (avanceEnSentidoCorrecto + pasosExtra);
  }

  orden = constrain(orden, -float(limite), float(limite));
  objetivoMotor = int(round(orden));

  const __FlashStringHelper *modo;
  if (dentro)                         modo = F("CONFIRMANDO LLEGADA");
  else if (pasosExtra > 0)            modo = F("REFUERZO ATASCO");
  else if (distancia <= inicioFino)   modo = F("FINO");
  else if (distancia <= INICIO_MEDIO) modo = F("CERCA");
  else if (distancia < inicioMaximo)  modo = F("MEDIO");
  else                                modo = F("LEJOS");

  mostrar(ahora, sensorCm, bola, error, modo);
}

// ============================================================
// 8. MOTOR Y PROGRAMA PRINCIPAL
// ============================================================

void moverMotor() {
  if (posicionMotor != objetivoMotor) {
    unsigned long ahora = micros();
    if (ahora - ultimoPasoUs < INTERVALO_PASO_US) return;
    ultimoPasoUs = ahora;

    int sentido = (objetivoMotor > posicionMotor) ? 1 : -1;
    digitalWrite(PIN_DIR, sentido > 0 ? HIGH : LOW);
    delayMicroseconds(3);
    digitalWrite(PIN_STEP, HIGH);
    delayMicroseconds(3);
    digitalWrite(PIN_STEP, LOW);

    posicionMotor += sentido;
  }

  if (estado == VOLVIENDO_A_CERO && posicionMotor == 0) {
    estado = ESPERANDO;
    Serial.println(F("# ESPERA: motor en cero. Vigilando perturbaciones > 5 cm."));
  }
}

void setup() {
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_M0, OUTPUT);
  pinMode(PIN_M1, OUTPUT);
  pinMode(PIN_M2, OUTPUT);

  digitalWrite(PIN_DIR, HIGH);
  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_M0, LOW);
  digitalWrite(PIN_M1, LOW);
  digitalWrite(PIN_M2, LOW);

  Serial.begin(115200);
  tfLuna.begin(115200);

  Serial.println(F("# Ball and Beam: atasco, llegada y recuperacion automatica."));
  mostrarAjustes();
}

void loop() {
  leerSensor();
  leerMonitor();
  actualizarControl();
  moverMotor();
}
