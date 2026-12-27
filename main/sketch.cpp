// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 juansebastiam984-glitch
//
// Robot de futbol V2.5 (15x15 cm). Basado en el sketch del V2 (paso 4: rumbo con giroscopio).
//
// DOS MODOS. Se cambian manteniendo el boton 4 segundos con el robot parado; el robot reinicia solo.
//   Mando PS4: LED azul parpadeando lento. Solo obedece al mando con la MAC de config_robot.h.
//   Celular:   LED azul fijo. App BLE Controller. Primero hay que mandar el codigo de secreto.h.
//
// Al encender, deja el robot QUIETO en el suelo 2 s: se calibra el giroscopio.
//   1 pitido corto = calibrado. 2 pitidos = fallo (anda, pero sin correccion de rumbo).
//   Pitido largo = mando conectado, o codigo del celular correcto.
//   Pitidos de 1 s repetidos = modo PS4, buscando el mando.
//
// Mando: R2 adelante, L2 atras, stick izquierdo gira, X = pito.
//   L1 = apaga/enciende la correccion de rumbo. OPTIONS = recalibrar (robot plano y quieto).
// Celular: UP, DOWN, LEFT, RIGHT, C (parar), HORN (pito), Speed_0 a Speed_100.

#include <Arduino.h>
#include <Bluepad32.h>
#include <Preferences.h>
#include <Wire.h>

#include "config_robot.h"
#include "modo_celular.h"
#include "secreto.h"

// ---------- Pines (los de la placa del V2.5: NO son los del V1/V2) ----------

const int pinSTBY = 13;
const int pinAIN1 = 26;
const int pinAIN2 = 25;
const int pinPWMA = 27;
const int pinBIN1 = 33;
const int pinBIN2 = 32;
const int pinPWMB = 14;
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int pinBuzzer = 18;
const int pinBoton = 19;   // a GND
const int pinLed = 2;      // LED azul de la placa

// ---------- Motores ----------

// Motor A = rueda DERECHA, motor B = rueda IZQUIERDA (robot visto desde atras).
// Si al probar las ruedas estan cambiadas de lado, pon INTERCAMBIAR_LADOS en true.
// Si una gira al reves, cambia su INVERTIR a true.
const bool INTERCAMBIAR_LADOS = false;
const bool INVERTIR_A = false;
const bool INVERTIR_B = false;

// Freno fijo (en %) de la rueda mas fuerte. En el V2 se frena B un 15 %, pero eso es de SUS motores:
// aqui empieza en 0 y el giroscopio corrige. Ajustar solo despues de medir en linea recta.
const int REDUCCION_A_PORC = 0;
const int REDUCCION_B_PORC = 0;

// Suavizado del manejo (igual que el V2)
const float RAMPA_ACELERAR = 20;     // PWM maximos que sube la velocidad cada 10 ms
const float RAMPA_FRENAR = 40;       // PWM maximos que baja cada 10 ms
const float FILTRO_STICK = 0.35;     // 0 a 1 cada 10 ms
const float CURVA_GIRO = 1.2;        // mayor que 1: giro mas fino cerca del centro
const int GIRO_MAX = 255;

// ---------- Giroscopio y rumbo ----------

const int SIGNO_GIRO = 1;                       // el Yaw debe subir al girar a la izquierda
const float SENSIBILIDAD_GIRO = 65.5;           // LSB por grado/s (rango +-500)
const float ZONA_MUERTA_GIRO = 0.3;             // grados/s que se ignoran
const unsigned long INTERVALO_LECTURA = 20;     // ms
const int MAX_ERRORES_I2C = 25;

// Hacia donde apunta "arriba" en los ejes del MPU con la placa plana (medido el 2026-12-26: boca abajo).
const float ARRIBA_REF_X = 0.05;
const float ARRIBA_REF_Y = -0.057;
const float ARRIBA_REF_Z = -0.997;
const float MAX_DESVIO_ARRIBA = 20.0;           // grados maximos de inclinacion al calibrar

const bool CORREGIR_RUMBO = true;
const float KP = 2.0;
const float KD = 0.15;
const float KI = 1.0;
const float FILTRO_GIRO = 0.25;
const float CORRECCION_PASO_MAX = 2.0;          // PWM cada 20 ms
const float INTEGRAL_MAX_PWM = 50;
const float LIMITE_ERROR_INTEGRAL = 12.0;      // en el V2 es 5; aqui mas, porque aun no hay freno fijo entre motores
const float MEMORIA_PASO_PWM = 5;               // lo maximo que cambia lo aprendido en cada tramo recto
const float ZONA_MUERTA_RUMBO = 0.5;
const float DESVIO_MAXIMO = 45.0;               // si se desvia mas, acepta el rumbo nuevo
const int CORRECCION_MAXIMA = 70;
const unsigned long RETARDO_RELOCK = 150;       // ms tras dejar de girar antes de fijar el rumbo nuevo
const float KD_FRENO_GIRO = 0.2;

const unsigned long PARADO_MIN_AUTOCERO = 500;
const float UMBRAL_AUTOCERO = 150;
const float FACTOR_AUTOCERO = 0.002;

// ---------- Mando, celular, boton y avisos ----------

const uint8_t MAC_PERMITIDA[6] = MANDO_MAC;
const unsigned long TIEMPO_MAX_SIN_DATOS = 200;     // ms sin datos del mando => frenar
const int ZONA_MUERTA_GATILLO = 15;                 // 0 a 1023
const int ZONA_MUERTA_STICK = 40;                   // -511 a 512

const int GIRO_CELULAR_PORC = 65;                   // giro con LEFT/RIGHT, en % de la velocidad (como el V1)
const unsigned long TIEMPO_PARA_CODIGO = 20000;     // ms para mandar el codigo antes de echar al celular
const int MAX_CODIGOS_MALOS = 5;

const unsigned long BOTON_MS = 4000;
const unsigned long BOTON_REBOTE_MS = 30;

const int BUZZER_FREQ_HZ = 2700;
const int BUZZER_VOLUMEN = 30;                      // 0 a 100
const unsigned long DURACION_BUSCANDO = 1000;
const unsigned long DURACION_CONEXION = 2000;
const unsigned long PARPADEO_PS4 = 1000;            // ms encendido / ms apagado

const bool DEPURAR = false;                         // true = imprime rumbo y motores cada 100 ms

// ---------- Estado ----------

bool modoCelular = false;
Preferences prefs;

ControllerPtr miMando = nullptr;
unsigned long ultimoDato = 0;
bool cortePorFaltaDeDatos = false;
bool l1Anterior = false;

bool celConectado = false, celAutorizado = false;
unsigned long celDesde = 0;
int celCodigosMalos = 0;
int celAvance = 0, celGiro = 0;                     // -1, 0, 1  (giro: 1 = derecha)
int celVelocidad = 200;                             // 0 a 255, la cambia el slider

unsigned long buzzerHasta = 0;

uint8_t mpuAddr = 0x68;
int16_t ax, ay, az, gx, gy, gz;
bool mpuListo = false, giroCalibrado = false, primeraLectura = true;
float gxOffset = 0, gyOffset = 0, gzOffset = 0;
float arribaX = 0, arribaY = 0, arribaZ = 0;
float anguloZ = 0, velAngularFiltrada = 0;
unsigned long ultimaLectura = 0, tiempoAnterior = 0;
int erroresI2CSeguidos = 0;

bool rumboActivo = CORREGIR_RUMBO;
bool corrigiendo = false, esperandoRelock = false;
float rumboObjetivo = 0, integralRumbo = 0, correccion = 0;   // correccion: positivo = a la izquierda
float memoriaIntegral[2] = {0, 0};                            // aprendido: [0] adelante, [1] atras
float memoriaInicio = 0;                                      // lo aprendido al empezar este tramo recto
float memoriaGuardadaPWM[2] = {0, 0};
int direccionActual = 0;
unsigned long finManual = 0;
float velSuave = 0, giroSuave = 0;

bool motoresParados = true;
int ordenA = 0, ordenB = 0;
bool marchaSinGuardar = false;
unsigned long ultimaMarcha = 0, ultimoGuardado = 0;

// ---------- Motores ----------

void motor(int pinIN1, int pinIN2, int pinPWM, int velocidad, bool invertir) {
  if (invertir) velocidad = -velocidad;
  velocidad = constrain(velocidad, -255, 255);
  digitalWrite(pinIN1, velocidad >= 0 ? HIGH : LOW);
  digitalWrite(pinIN2, velocidad >= 0 ? LOW : HIGH);
  ledcWrite(pinPWM, abs(velocidad));   // 0 = freno corto
}

// a = rueda derecha, b = rueda izquierda
void mover(int a, int b) {
  a = constrain(a, -255, 255);
  b = constrain(b, -255, 255);
  motoresParados = (a == 0 && b == 0);
  ordenA = a;
  ordenB = b;
  int salidaA = INTERCAMBIAR_LADOS ? b : a;
  int salidaB = INTERCAMBIAR_LADOS ? a : b;
  motor(pinAIN1, pinAIN2, pinPWMA, salidaA * (100 - REDUCCION_A_PORC) / 100, INVERTIR_A);
  motor(pinBIN1, pinBIN2, pinPWMB, salidaB * (100 - REDUCCION_B_PORC) / 100, INVERTIR_B);
}

void detener() {
  velSuave = 0;
  giroSuave = 0;
  corrigiendo = false;
  esperandoRelock = false;
  correccion = 0;
  mover(0, 0);
}

// giro positivo = a la derecha. Si una rueda se pasa de 255, el exceso se resta a la otra.
void moverConGiro(int velocidad, int giro) {
  int a = velocidad - giro;
  int b = velocidad + giro;
  if (b > 255) { a -= b - 255; b = 255; }
  else if (b < -255) { a += -255 - b; b = -255; }
  if (a > 255) { b -= a - 255; a = 255; }
  else if (a < -255) { b += -255 - a; a = -255; }
  mover(a, b);
}

// c positivo = corregir hacia la izquierda. Sirve igual hacia atras.
void moverConCorreccion(int velocidad, float c) {
  int limite = min(CORRECCION_MAXIMA, abs(velocidad));
  int cc = constrain((int)c, -limite, limite);
  moverConGiro(velocidad, -cc);
}

// ---------- Buzzer y LED ----------

void pitar(unsigned long ms) { buzzerHasta = millis() + ms; }

void buzzerEncender(bool encender) {
  static bool encendido = false;
  if (encendido == encender) return;
  encendido = encender;
  ledcWrite(pinBuzzer, encender ? BUZZER_VOLUMEN : 0);
}

void actualizarBuzzer(unsigned long ahora, bool bocina) {
  bool sonar = (long)(buzzerHasta - ahora) > 0 || bocina;
  if (!sonar && !modoCelular && miMando == nullptr) sonar = (ahora % (2 * DURACION_BUSCANDO)) < DURACION_BUSCANDO;
  buzzerEncender(sonar);
}

// Solo para el arranque y la recalibracion.
void pitidoBloqueante(unsigned long ms) {
  ledcWrite(pinBuzzer, BUZZER_VOLUMEN);
  delay(ms);
  ledcWrite(pinBuzzer, 0);
}

void actualizarLed(unsigned long ahora) {
  digitalWrite(pinLed, modoCelular || (ahora / PARPADEO_PS4) % 2 == 0 ? HIGH : LOW);
}

// ---------- Boton de modo ----------

void cambiarModo() {
  bool nuevo = !modoCelular;
  detener();
  prefs.begin("modo", false);
  bool guardado = prefs.putUChar("celular", nuevo ? 1 : 0) == 1;
  prefs.end();
  if (!guardado) {
    Serial.println("No se pudo guardar el modo: sigo igual.");
    return;
  }
  digitalWrite(pinSTBY, LOW);
  buzzerEncender(false);
  digitalWrite(pinLed, nuevo ? HIGH : LOW);
  Serial.printf("Cambio a modo %s. Reinicio.\n", nuevo ? "CELULAR" : "MANDO PS4");
  delay(300);
  ESP.restart();
}

// 4 s seguidos, con el robot parado. Tras un cambio hay que soltarlo antes de volver a usarlo.
void revisarBoton(unsigned long ahora) {
  static bool seSolto = false;
  static bool contando = false;
  static unsigned long desde = 0, ultimoPulsado = 0;

  if (digitalRead(pinBoton) == HIGH) {
    if (ahora - ultimoPulsado > BOTON_REBOTE_MS) {
      seSolto = true;
      contando = false;
    }
    return;
  }
  ultimoPulsado = ahora;
  if (!seSolto) return;
  if (!motoresParados) {   // un golpe durante el juego no cambia el modo
    contando = false;
    return;
  }
  if (!contando) {
    contando = true;
    desde = ahora;
  } else if (ahora - desde >= BOTON_MS) {
    seSolto = false;
    contando = false;
    cambiarModo();
  }
}

// ---------- Giroscopio MPU6050 ----------

float diferenciaAngular(float actual, float anterior) {
  float d = actual - anterior;
  while (d > 180) d -= 360;
  while (d < -180) d += 360;
  return d;
}

int16_t leer16() {
  uint8_t alto = Wire.read();
  uint8_t bajo = Wire.read();
  return (int16_t)((alto << 8) | bajo);
}

bool escribirRegistro(uint8_t registro, uint8_t valor) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(registro);
  Wire.write(valor);
  return Wire.endTransmission() == 0;
}

bool iniciarMPU() {
  for (uint8_t d = 0x68; d <= 0x69; d++) {
    Wire.beginTransmission(d);
    if (Wire.endTransmission() != 0) continue;
    mpuAddr = d;
    bool bien = escribirRegistro(0x6B, 0x01);   // despierta
    bien &= escribirRegistro(0x1A, 0x03);       // filtro ~42 Hz
    bien &= escribirRegistro(0x1B, 0x08);       // +-500 grados/s
    bien &= escribirRegistro(0x1C, 0x00);       // +-2 g
    return bien;
  }
  return false;
}

bool leerMPU() {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)mpuAddr, (uint8_t)14, true) != 14) return false;
  ax = leer16(); ay = leer16(); az = leer16();
  leer16();   // temperatura
  gx = leer16(); gy = leer16(); gz = leer16();
  return ax || ay || az || gx || gy || gz;   // todo en cero = lectura vacia
}

// Robot quieto en el suelo: mide el offset del giroscopio y hacia donde es "arriba".
bool calibrarGiroscopio() {
  Serial.println("Calibrando giroscopio: deja el robot QUIETO en el suelo (2 segundos)...");
  double sumaA[3] = {0, 0, 0}, sumaG[3] = {0, 0, 0};
  int16_t minimo[3] = {32767, 32767, 32767}, maximo[3] = {-32768, -32768, -32768};
  int validas = 0;
  for (int i = 0; i < 200; i++) {
    if (leerMPU()) {
      int16_t a[3] = {ax, ay, az}, g[3] = {gx, gy, gz};
      for (int k = 0; k < 3; k++) {
        sumaA[k] += a[k];
        sumaG[k] += g[k];
        if (g[k] < minimo[k]) minimo[k] = g[k];
        if (g[k] > maximo[k]) maximo[k] = g[k];
      }
      validas++;
    }
    delay(10);
  }
  if (validas < 150) {
    Serial.println("Calibracion fallida: pocas lecturas buenas del sensor.");
    return false;
  }
  for (int k = 0; k < 3; k++) {
    if (maximo[k] - minimo[k] > 500) {
      Serial.println("Calibracion descartada: el robot se movio.");
      return false;
    }
  }
  float mx = sumaA[0] / validas, my = sumaA[1] / validas, mz = sumaA[2] / validas;
  float modulo = sqrtf(mx * mx + my * my + mz * mz);
  if (modulo < 12000 || modulo > 21000) {
    Serial.println("Calibracion descartada: la aceleracion no es 1 g.");
    return false;
  }
  float nx = mx / modulo, ny = my / modulo, nz = mz / modulo;
  float punto = nx * ARRIBA_REF_X + ny * ARRIBA_REF_Y + nz * ARRIBA_REF_Z;
  float desvio = acosf(constrain(punto, -1.0f, 1.0f)) * 180.0f / PI;
  Serial.printf("arriba=(%.4f, %.4f, %.4f), a %.1f grados de la referencia\n", nx, ny, nz, desvio);
  if (desvio > MAX_DESVIO_ARRIBA) {
    Serial.println("Calibracion descartada: robot inclinado. Si esta plano, copia ese 'arriba' en ARRIBA_REF_*.");
    return false;
  }
  gxOffset = sumaG[0] / validas;
  gyOffset = sumaG[1] / validas;
  gzOffset = sumaG[2] / validas;
  arribaX = nx;
  arribaY = ny;
  arribaZ = nz;
  Serial.println("Calibracion lista.");
  return true;
}

// ---------- Correccion de rumbo ----------

void fijarRumbo() {
  rumboObjetivo = anguloZ;
  memoriaInicio = memoriaIntegral[direccionActual];
  integralRumbo = memoriaInicio;   // arranca con lo aprendido
  velAngularFiltrada = 0;
  corrigiendo = rumboActivo && mpuListo && giroCalibrado && !primeraLectura;
  correccion = corrigiendo ? KI * integralRumbo : 0;
}

void corregirRumbo(float giro, float dt) {
  float error = diferenciaAngular(rumboObjetivo, anguloZ);   // positivo = girar a la izquierda
  if (fabsf(error) > DESVIO_MAXIMO) {                        // golpe fuerte: acepta el rumbo nuevo
    rumboObjetivo = anguloZ;
    error = 0;
  }
  if (error > ZONA_MUERTA_RUMBO) error -= ZONA_MUERTA_RUMBO;
  else if (error < -ZONA_MUERTA_RUMBO) error += ZONA_MUERTA_RUMBO;
  else error = 0;

  // Con error pequeno la integral aprende; con error grande solo puede descargarse.
  bool descarga = (error > 0 && integralRumbo < 0) || (error < 0 && integralRumbo > 0);
  if (fabsf(error) < LIMITE_ERROR_INTEGRAL || descarga) {
    float tope = INTEGRAL_MAX_PWM / KI;
    integralRumbo = constrain(integralRumbo + error * dt, -tope, tope);
    // Un empujon torcido no debe borrar lo aprendido: la memoria cambia poco por tramo.
    float paso = MEMORIA_PASO_PWM / KI;
    memoriaIntegral[direccionActual] = constrain(integralRumbo, memoriaInicio - paso, memoriaInicio + paso);
  }
  float deseada = KP * error + KI * integralRumbo - KD * giro;
  correccion += constrain(deseada - correccion, -CORRECCION_PASO_MAX, CORRECCION_PASO_MAX);
}

void actualizarMPU(unsigned long ahora) {
  if (!mpuListo || ahora - ultimaLectura < INTERVALO_LECTURA) return;
  ultimaLectura = ahora;

  if (!leerMPU()) {
    erroresI2CSeguidos++;
    if (erroresI2CSeguidos == 5) correccion = 0;   // dato viejo: mejor no corregir
    if (erroresI2CSeguidos >= MAX_ERRORES_I2C) {
      mpuListo = false;
      corrigiendo = false;
      correccion = 0;
      Serial.println("MPU6050 sin respuesta: sigo sin correccion de rumbo.");
    }
    return;
  }
  erroresI2CSeguidos = 0;
  if (primeraLectura) {
    tiempoAnterior = ahora;
    primeraLectura = false;
    return;
  }
  float dt = (ahora - tiempoAnterior) / 1000.0f;
  tiempoAnterior = ahora;

  // Reajuste lento del offset con el robot parado y quieto.
  static bool estabaParado = false;
  static unsigned long paradoDesde = 0;
  if (motoresParados && !estabaParado) paradoDesde = ahora;
  estabaParado = motoresParados;
  if (motoresParados && giroCalibrado && ahora - paradoDesde >= PARADO_MIN_AUTOCERO &&
      fabsf(gx - gxOffset) < UMBRAL_AUTOCERO && fabsf(gy - gyOffset) < UMBRAL_AUTOCERO &&
      fabsf(gz - gzOffset) < UMBRAL_AUTOCERO) {
    gxOffset += (gx - gxOffset) * FACTOR_AUTOCERO;
    gyOffset += (gy - gyOffset) * FACTOR_AUTOCERO;
    gzOffset += (gz - gzOffset) * FACTOR_AUTOCERO;
  }

  // Giro alrededor del eje vertical, positivo hacia la izquierda.
  float vel = SIGNO_GIRO * ((gx - gxOffset) * arribaX + (gy - gyOffset) * arribaY + (gz - gzOffset) * arribaZ) /
              SENSIBILIDAD_GIRO;
  if (fabsf(vel) <= ZONA_MUERTA_GIRO) vel = 0;
  anguloZ += vel * dt;
  velAngularFiltrada += FILTRO_GIRO * (vel - velAngularFiltrada);

  if (corrigiendo) {
    corregirRumbo(velAngularFiltrada, dt);
  } else if (esperandoRelock) {   // acaba de dejar de girar: frena suave el giro que quedaba
    float deseada = (giroCalibrado && rumboActivo) ? -KD_FRENO_GIRO * velAngularFiltrada : 0;
    correccion += constrain(deseada - correccion, -CORRECCION_PASO_MAX, CORRECCION_PASO_MAX);
  }

  if (DEPURAR) {
    static int n = 0;
    if (++n % 5 == 0)
      Serial.printf("yaw=%.1f giro=%.1f corr=%.0f der=%d izq=%d\n", anguloZ, vel, correccion, ordenA, ordenB);
  }
}

// Lo aprendido queda en la flash: al encender, el robot arranca ya compensado.
void memoriaCargar() {
  if (prefs.begin("rumbo", true)) {
    float tope = INTEGRAL_MAX_PWM / KI;
    for (int d = 0; d < 2; d++) {
      memoriaGuardadaPWM[d] = prefs.getFloat(d == 0 ? "adelante" : "atras", 0);
      memoriaIntegral[d] = constrain(memoriaGuardadaPWM[d] / KI, -tope, tope);
    }
    prefs.end();
  }
  Serial.printf("MEMORIA RUMBO: adelante=%+.1f atras=%+.1f PWM\n", KI * memoriaIntegral[0], KI * memoriaIntegral[1]);
}

void memoriaGuardarSiCambio() {
  if (fabsf(KI * memoriaIntegral[0] - memoriaGuardadaPWM[0]) < 1.0f &&
      fabsf(KI * memoriaIntegral[1] - memoriaGuardadaPWM[1]) < 1.0f) return;
  prefs.begin("rumbo", false);
  for (int d = 0; d < 2; d++) {
    memoriaGuardadaPWM[d] = KI * memoriaIntegral[d];
    prefs.putFloat(d == 0 ? "adelante" : "atras", memoriaGuardadaPWM[d]);
  }
  prefs.end();
}

void recalibrar() {
  detener();
  buzzerEncender(false);
  if (calibrarGiroscopio()) {
    giroCalibrado = true;
    anguloZ = 0;
    pitidoBloqueante(150);
  } else {   // conserva la calibracion anterior
    pitidoBloqueante(150); delay(150); pitidoBloqueante(150);
  }
  while (miMando && miMando->isConnected() && miMando->miscStart()) { BP32.update(); vTaskDelay(1); }
  primeraLectura = true;
}

// ---------- Manejo (igual para el mando y el celular) ----------

// velocidad: -255 a 255. giro: -255 a 255, positivo = derecha.
void manejar(int velocidadCruda, float giroCrudo) {
  unsigned long ahora = millis();
  bool girando = giroCrudo != 0;

  static unsigned long tSuave = 0;
  if (ahora - tSuave >= 10) {
    tSuave = ahora;
    float paso = (abs(velocidadCruda) >= fabsf(velSuave)) ? RAMPA_ACELERAR : RAMPA_FRENAR;
    velSuave += constrain(velocidadCruda - velSuave, -paso, paso);
    giroSuave += FILTRO_STICK * (giroCrudo - giroSuave);
    if (!girando && fabsf(giroSuave) < 1) giroSuave = 0;
  }
  int velocidad = (int)velSuave;
  int giro = (int)giroSuave;

  int direccion = velocidad < 0 ? 1 : 0;
  if (velocidad != 0 && direccion != direccionActual) {
    direccionActual = direccion;
    corrigiendo = false;   // cambio de sentido: rumbo nuevo, con la memoria de ese sentido
  }

  if (abs(velocidad) >= 15 && !girando) {
    if (esperandoRelock) {   // acaba de dejar de girar: espera a que se asiente y fija el rumbo nuevo
      moverConCorreccion(velocidad, correccion);
      if (ahora - finManual >= RETARDO_RELOCK) {
        esperandoRelock = false;
        fijarRumbo();
      }
      return;
    }
    if (!corrigiendo) fijarRumbo();
    moverConCorreccion(velocidad, correccion);
  } else {   // parado o girando: sin correccion
    corrigiendo = false;
    correccion = 0;
    esperandoRelock = girando;
    if (girando) finManual = ahora;
    if (abs(velocidad) < 15) velocidad = 0;
    moverConGiro(velocidad, giro);
  }
}

// ---------- Modo mando PS4 ----------

void onConnectedController(ControllerPtr ctl) {
  ControllerProperties p = ctl->getProperties();
  Serial.printf("Mando: %s  MAC=%02X:%02X:%02X:%02X:%02X:%02X\n", ctl->getModelName().c_str(), p.btaddr[0],
                p.btaddr[1], p.btaddr[2], p.btaddr[3], p.btaddr[4], p.btaddr[5]);
  if (memcmp(p.btaddr, MAC_PERMITIDA, 6) != 0) {
    Serial.println("MAC no permitida: lo desconecto.");
    ctl->disconnect();
    return;
  }
  if (miMando != nullptr) {
    ctl->disconnect();
    return;
  }
  miMando = ctl;
  ultimoDato = millis();
  cortePorFaltaDeDatos = false;
  pitar(DURACION_CONEXION);
}

void onDisconnectedController(ControllerPtr ctl) {
  if (miMando != ctl) return;
  miMando = nullptr;
  detener();
  Serial.println("Mando desconectado: motores parados. Pulsa PS para reconectar.");
}

void conducirMando() {
  int r2 = miMando->throttle(), l2 = miMando->brake();
  if (r2 < ZONA_MUERTA_GATILLO) r2 = 0;
  if (l2 < ZONA_MUERTA_GATILLO) l2 = 0;
  int velocidad = map(r2, 0, 1023, 0, 255) - map(l2, 0, 1023, 0, 255);

  int ejeX = miMando->axisX();
  float giro = 0;
  if (abs(ejeX) > ZONA_MUERTA_STICK) {
    float x = (abs(ejeX) - ZONA_MUERTA_STICK) / (512.0f - ZONA_MUERTA_STICK);
    x = powf(constrain(x, 0.0f, 1.0f), CURVA_GIRO);
    giro = (ejeX > 0 ? x : -x) * GIRO_MAX;
  }
  manejar(velocidad, giro);
}

// Devuelve true si hay que hacer sonar el pito.
bool loopMando(unsigned long ahora) {
  BP32.update();
  if (!miMando || !miMando->isConnected()) {
    detener();
    return false;
  }
  bool l1 = miMando->l1();
  if (l1 && !l1Anterior) {
    rumboActivo = !rumboActivo;
    if (!rumboActivo) { corrigiendo = false; correccion = 0; }
    pitar(rumboActivo ? 100 : 400);
  }
  l1Anterior = l1;

  if (miMando->hasData()) {
    ultimoDato = ahora;
    cortePorFaltaDeDatos = false;
  }
  if (ahora - ultimoDato > TIEMPO_MAX_SIN_DATOS) {
    if (!cortePorFaltaDeDatos) Serial.println("Sin datos del mando: motores parados.");
    cortePorFaltaDeDatos = true;
    detener();
    return false;
  }
  if (miMando->miscStart() && motoresParados && mpuListo) recalibrar();
  else conducirMando();
  return miMando && miMando->a();
}

// ---------- Modo celular ----------

bool codigoConfigurado() {
  size_t n = strlen(CODIGO_CELULAR);
  return strcmp(CODIGO_CELULAR, "CAMBIAME") != 0 && n >= 4 && n <= 20;
}

void celularParar() {
  celAvance = 0;
  celGiro = 0;
}

void recibirTexto(char* t) {
  // Quita espacios y saltos de linea del final, por si la app los agrega.
  size_t n = strlen(t);
  while (n > 0 && isspace((unsigned char)t[n - 1])) t[--n] = 0;
  if (n == 0) return;

  int avance = 0, giro = 0;
  bool mueve = true;
  if (!strcmp(t, "UP")) avance = 1;
  else if (!strcmp(t, "DOWN")) avance = -1;
  else if (!strcmp(t, "LEFT")) giro = -1;
  else if (!strcmp(t, "RIGHT")) giro = 1;
  else if (strcmp(t, "C") != 0) mueve = false;
  bool bocina = !strcmp(t, "HORN");
  bool slider = !strncmp(t, "Speed_", 6);

  if (!celAutorizado) {
    if (mueve || bocina || slider) return;   // sin codigo no obedece
    if (codigoConfigurado() && !strcmp(t, CODIGO_CELULAR)) {
      celAutorizado = true;
      pitar(DURACION_CONEXION);
      Serial.println("Codigo correcto: celular habilitado.");
    } else {
      Serial.println(codigoConfigurado() ? "Codigo incorrecto." : "Falta poner tu codigo en secreto.h.");
      if (++celCodigosMalos >= MAX_CODIGOS_MALOS) celular_desconectar();
    }
    return;
  }

  if (mueve) {
    celAvance = avance;
    celGiro = giro;
  } else if (bocina) {
    pitar(300);
  } else if (slider) {
    celVelocidad = map(constrain(atoi(t + 6), 0, 100), 0, 100, 0, 255);
  }
}

void loopCelular(unsigned long ahora) {
  cel_evento_t e;
  while (celular_leer(&e)) {
    if (e.tipo == CEL_TEXTO) {
      if (celConectado) recibirTexto(e.texto);
      continue;
    }
    celConectado = e.tipo == CEL_CONECTADO;
    celAutorizado = false;
    celCodigosMalos = 0;
    celDesde = ahora;
    celularParar();
    detener();
    Serial.println(celConectado ? "Celular conectado: esperando el codigo." : "Celular desconectado: motores parados.");
  }
  if (celular_se_perdio_algo()) celularParar();   // pudo perderse un "C": mejor parar

  if (!celConectado || !celAutorizado) {
    detener();
    if (celConectado && ahora - celDesde > TIEMPO_PARA_CODIGO) {
      celDesde = ahora;
      Serial.println("No mando el codigo a tiempo: lo desconecto.");
      celular_desconectar();
    }
    return;
  }
  manejar(celAvance * celVelocidad, celGiro * celVelocidad * GIRO_CELULAR_PORC / 100.0f);
}

// ---------- Arranque ----------

void setup() {
  pinMode(pinSTBY, OUTPUT);
  digitalWrite(pinSTBY, LOW);   // driver dormido hasta tener todo listo
  pinMode(pinAIN1, OUTPUT);
  pinMode(pinAIN2, OUTPUT);
  pinMode(pinBIN1, OUTPUT);
  pinMode(pinBIN2, OUTPUT);
  ledcAttach(pinPWMA, 5000, 8);
  ledcAttach(pinPWMB, 5000, 8);
  detener();
  ledcAttach(pinBuzzer, BUZZER_FREQ_HZ, 8);
  ledcWrite(pinBuzzer, 0);
  pinMode(pinBoton, INPUT_PULLUP);
  pinMode(pinLed, OUTPUT);

  modoCelular = modo_celular_guardado();   // el mismo dato que leyo app_main
  digitalWrite(pinLed, modoCelular ? HIGH : LOW);

  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== Robot V2.5 - modo %s ===\n", modoCelular ? "CELULAR" : "MANDO PS4");
  if (modoCelular && !codigoConfigurado())
    Serial.println("AVISO: pon tu codigo en main/secreto.h (4 a 20 caracteres). Hasta entonces el celular no maneja.");

  if (!modoCelular) BP32.setup(&onConnectedController, &onDisconnectedController);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(10);
  mpuListo = iniciarMPU();
  if (mpuListo) {
    for (int intento = 1; intento <= 5 && !giroCalibrado; intento++) {
      giroCalibrado = calibrarGiroscopio();
      if (!giroCalibrado && intento < 5) delay(1500);
    }
  } else {
    Serial.println("MPU6050 NO encontrado: revisa 3V3, GND, SDA (21) y SCL (22).");
  }
  pitidoBloqueante(150);
  if (!giroCalibrado) { delay(150); pitidoBloqueante(150); }

  memoriaCargar();
  ultimaLectura = tiempoAnterior = millis();
  digitalWrite(pinSTBY, HIGH);
  Serial.println(modoCelular ? "Busca \"" NOMBRE_BLE "\" en la app y manda el codigo." : "Esperando mando: pulsa PS.");
}

void loop() {
  unsigned long ahora = millis();
  bool bocina = false;
  if (modoCelular) loopCelular(ahora);
  else bocina = loopMando(ahora);

  ahora = millis();
  actualizarMPU(ahora);

  if (!motoresParados) {
    ultimaMarcha = ahora;
    marchaSinGuardar = true;
  } else if (marchaSinGuardar && ahora - ultimaMarcha >= 500 && ahora - ultimoGuardado >= 5000) {
    memoriaGuardarSiCambio();   // solo con el robot parado
    marchaSinGuardar = false;
    ultimoGuardado = ahora;
  }

  revisarBoton(ahora);
  actualizarBuzzer(ahora, bocina);
  actualizarLed(ahora);
  vTaskDelay(1);   // cede tiempo al Bluetooth
}
