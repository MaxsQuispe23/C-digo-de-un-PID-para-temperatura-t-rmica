#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>

// ======================================================
// 1. CONFIGURACION DE PINES
// ======================================================

const int PIN_SDA   = 25;
const int PIN_SCL   = 26;
const int PIN_SERVO = 33;

// ======================================================
// 2. CONFIGURACION DEL SERVOMOTOR SG90
// ======================================================

Servo servo;

const int SERVO_MIN = 500;
const int SERVO_MAX = 2400;

// Limites mecanicos del brazo
float ANGULO_CERCA = 0.0;
float ANGULO_LEJOS = 140.0;

// Sentido del control:
// -1 = temperatura baja: angulo menor
// +1 = temperatura baja: angulo mayor
const int SENTIDO_PID = -1;

// Velocidad maxima de movimiento del brazo
float VELOCIDAD_SERVO = 25.0; // grados por segundo

float angulo_actual = 67.5;
float angulo_objetivo = 67.5;

// ======================================================
// 3. PARAMETROS DEL CONTROL PID
// ======================================================

// Temperatura deseada
float SETPOINT = 55.0;

// Limite de seguridad
float TEMP_MAX_SEGURA = 70.0;

// Ganancias del controlador PID
float Kp = 8.0;
float Ki = 0.60;
float Kd = 2.0;

// Tiempo de muestreo
const unsigned long INTERVALO_MS = 100;

// Limite de la integral
float MAX_INTEGRAL = 100.0;

// Filtro digital de temperatura
float alpha = 0.30;

// Variables PID
float error = 0.0;
float integral = 0.0;
float derivada = 0.0;
float temp_anterior = 0.0;

float accion_PID = 0.0;

// ======================================================
// 4. VARIABLES DEL SENSOR BMP280
// ======================================================

#define BMP280_ADDR_1 0x76
#define BMP280_ADDR_2 0x77

#define REG_ID       0xD0
#define REG_CALIB    0x88
#define REG_CTRL     0xF4
#define REG_TEMP     0xFA

uint8_t direccionBMP = 0;

uint16_t bmp_T1;
int16_t bmp_T2;
int16_t bmp_T3;

float temperatura = 0.0;
float temp_filtrada = 0.0;

bool sensorListo = false;

unsigned long tiempoAnterior = 0;

// ======================================================
// 5. FUNCIONES DE COMUNICACION I2C
// ======================================================

bool leerRegistro(uint8_t registro,
                  uint8_t *datos,
                  uint8_t cantidad) {

  Wire.beginTransmission(direccionBMP);
  Wire.write(registro);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t recibidos =
      Wire.requestFrom((uint8_t)direccionBMP,
                       (uint8_t)cantidad);

  if (recibidos != cantidad) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }

  for (uint8_t i = 0; i < cantidad; i++) {
    datos[i] = Wire.read();
  }

  return true;
}

bool escribirRegistro(uint8_t registro, uint8_t valor) {

  Wire.beginTransmission(direccionBMP);
  Wire.write(registro);
  Wire.write(valor);

  return Wire.endTransmission() == 0;
}

// ======================================================
// 6. INICIALIZACION DEL BMP280
// ======================================================

bool iniciarBMP280() {

  uint8_t id = 0;

  // Buscar sensor en direccion 0x76
  direccionBMP = BMP280_ADDR_1;

  if (!leerRegistro(REG_ID, &id, 1)) {

    // Buscar sensor en direccion 0x77
    direccionBMP = BMP280_ADDR_2;

    if (!leerRegistro(REG_ID, &id, 1)) {
      return false;
    }
  }

  // Verificar identificacion del BMP280
  if (id != 0x58) {

    Serial.print("ID incorrecto: 0x");
    Serial.println(id, HEX);

    return false;
  }

  // Leer calibracion de fabrica
  uint8_t datos[6];

  if (!leerRegistro(REG_CALIB, datos, 6)) {
    return false;
  }

  bmp_T1 = (uint16_t)(
      ((uint16_t)datos[1] << 8) | datos[0]
  );

  bmp_T2 = (int16_t)(
      ((uint16_t)datos[3] << 8) | datos[2]
  );

  bmp_T3 = (int16_t)(
      ((uint16_t)datos[5] << 8) | datos[4]
  );

  if (bmp_T1 == 0) {
    return false;
  }

  // Configuracion:
  // Temperatura x1
  // Presion x1
  // Modo normal

  if (!escribirRegistro(REG_CTRL, 0x27)) {
    return false;
  }

  delay(100);

  Serial.println("BMP280 detectado correctamente.");

  Serial.print("Direccion I2C: 0x");
  Serial.println(direccionBMP, HEX);

  return true;
}

// ======================================================
// 7. LECTURA Y CALCULO DE TEMPERATURA
// ======================================================

bool leerTemperatura(float &temp) {

  uint8_t datos[3];

  if (!leerRegistro(REG_TEMP, datos, 3)) {
    return false;
  }

  int32_t adc_T =
      ((int32_t)datos[0] << 12) |
      ((int32_t)datos[1] << 4) |
      ((int32_t)datos[2] >> 4);

  if (adc_T == 0 || adc_T == 0x80000) {
    return false;
  }

  // Compensacion de temperatura Bosch

  float var1 =
      (((float)adc_T / 16384.0f) -
       ((float)bmp_T1 / 1024.0f)) * bmp_T2;

  float diferencia =
      ((float)adc_T / 131072.0f) -
      ((float)bmp_T1 / 8192.0f);

  float var2 =
      (diferencia * diferencia) * bmp_T3;

  float t_fine = var1 + var2;

  temp = t_fine / 5120.0f;

  if (!isfinite(temp)) {
    return false;
  }

  if (temp < -40.0f || temp > 85.0f) {
    return false;
  }

  return true;
}

// ======================================================
// 8. CONTROL DE POSICION DEL SERVO
// ======================================================

void actualizarServo(float objetivo, float dt) {

  objetivo = constrain(
      objetivo,
      ANGULO_CERCA,
      ANGULO_LEJOS
  );

  // Limitar la velocidad angular
  float movimientoMaximo = VELOCIDAD_SERVO * dt;

  float diferencia = objetivo - angulo_actual;

  if (diferencia > movimientoMaximo) {

    angulo_actual += movimientoMaximo;

  } else if (diferencia < -movimientoMaximo) {

    angulo_actual -= movimientoMaximo;

  } else {

    angulo_actual = objetivo;
  }

  servo.write((int)round(angulo_actual));
}

// ======================================================
// 9. POSICION DE SEGURIDAD
// ======================================================

void activarSeguridad() {

  integral = 0.0;
  accion_PID = 0.0;

  angulo_actual = ANGULO_LEJOS;
  angulo_objetivo = ANGULO_LEJOS;

  servo.write((int)round(ANGULO_LEJOS));

}

// ======================================================
// 10. CONFIGURACION INICIAL
// ======================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println(" SISTEMA DE CONTROL PID");
  Serial.println(" ESP32 + BMP280 + SG90");
  Serial.println("================================");

  // Inicializar servomotor
  ESP32PWM::allocateTimer(0);

  servo.setPeriodHertz(50);

  servo.attach(
      PIN_SERVO,
      SERVO_MIN,
      SERVO_MAX
  );

  // Posicion inicial de seguridad
  activarSeguridad();

  delay(500);

  // Inicializar comunicacion I2C
  Wire.begin(PIN_SDA, PIN_SCL);

  Wire.setClock(100000);

  Serial.println("Comunicacion I2C iniciada.");

  // Inicializar sensor
  sensorListo = iniciarBMP280();

  if (!sensorListo) {

    Serial.println("ERROR: BMP280 no detectado.");

    activarSeguridad();

    while (true) {
      delay(1000);
    }
  }

  // Primera lectura
  if (!leerTemperatura(temperatura)) {

    Serial.println("ERROR: Lectura inicial fallida.");

    activarSeguridad();

    while (true) {
      delay(1000);
    }
  }

  temp_filtrada = temperatura;
  temp_anterior = temp_filtrada;

  // Comenzar desde la posicion central
  angulo_actual =
      (ANGULO_CERCA + ANGULO_LEJOS) / 2.0;

  angulo_objetivo = angulo_actual;

  servo.write((int)round(angulo_actual));

  tiempoAnterior = millis();

  Serial.println("Sistema PID iniciado.");
  Serial.println("Lectura de temperatura activa.");

}

// ======================================================
// 11. BUCLE PRINCIPAL
// ======================================================

void loop() {

  unsigned long ahora = millis();

  if (ahora - tiempoAnterior < INTERVALO_MS) {
    return;
  }

  float dt =
      (ahora - tiempoAnterior) / 1000.0f;

  tiempoAnterior = ahora;

  if (dt <= 0.0f || dt > 1.0f) {
    integral = 0.0;
    return;
  }

  // ------------------------------------------
  // LECTURA DEL BMP280
  // ------------------------------------------

  if (!leerTemperatura(temperatura)) {

    Serial.println("ERROR DE LECTURA DEL BMP280");

    activarSeguridad();

    return;
  }

  // ------------------------------------------
  // FILTRO DIGITAL EMA
  // ------------------------------------------

  temp_filtrada =
      alpha * temperatura +
      (1.0f - alpha) * temp_filtrada;

  // ------------------------------------------
  // CONTROL DE SEGURIDAD
  // ------------------------------------------

  if (temp_filtrada >= TEMP_MAX_SEGURA) {

    activarSeguridad();

    temp_anterior = temp_filtrada;

    Serial.print("Tem:");
    Serial.print(temp_filtrada);

    Serial.print(",Ang:");
    Serial.print(angulo_actual);

    Serial.print(",SP:");
    Serial.println(SETPOINT);

    return;
  }

  // ------------------------------------------
  // CALCULO DEL ERROR
  // ------------------------------------------

  error = SETPOINT - temp_filtrada;

  // ------------------------------------------
  // ACCION INTEGRAL
  // ------------------------------------------

  float integralAnterior = integral;

  float integralNueva =
      integral + error * dt;

  integralNueva = constrain(
      integralNueva,
      -MAX_INTEGRAL,
      MAX_INTEGRAL
  );

  // ------------------------------------------
  // ACCION DERIVATIVA
  // Derivada sobre la medicion
  // ------------------------------------------

  derivada =
      -(temp_filtrada - temp_anterior) / dt;

  // ------------------------------------------
  // CALCULO PID
  // ------------------------------------------

  float P = Kp * error;

  float D = Kd * derivada;

  float salidaSinIntegral =
      P + D + Ki * integralNueva;

  float limiteSuperior =
      (ANGULO_LEJOS - ANGULO_CERCA) / 2.0f;

  float salidaLimitada = constrain(
      salidaSinIntegral,
      -limiteSuperior,
      limiteSuperior
  );

  // Anti-windup:
  // Evita acumular integral cuando la salida
  // esta saturada y el error la empuja mas.

  bool saturacionPositiva =
      salidaSinIntegral > limiteSuperior && error > 0;

  bool saturacionNegativa =
      salidaSinIntegral < -limiteSuperior && error < 0;

  if (!saturacionPositiva && !saturacionNegativa) {
    integral = integralNueva;
  } else {
    integral = integralAnterior;
  }

  accion_PID =
      P + Ki * integral + D;

  accion_PID = constrain(
      accion_PID,
      -limiteSuperior,
      limiteSuperior
  );

  temp_anterior = temp_filtrada;

  // ------------------------------------------
  // CONVERSION DE PID A ANGULO
  // ------------------------------------------

  float centro =
      (ANGULO_CERCA + ANGULO_LEJOS) / 2.0f;

  angulo_objetivo =
      centro + SENTIDO_PID * accion_PID;

  angulo_objetivo = constrain(
      angulo_objetivo,
      ANGULO_CERCA,
      ANGULO_LEJOS
  );

  // ------------------------------------------
  // MOVIMIENTO PROGRESIVO DEL SERVO
  // ------------------------------------------

  actualizarServo(angulo_objetivo, dt);

  // ------------------------------------------
  // DATOS PARA MONITOR SERIAL
  // ------------------------------------------

  Serial.print("Tem:");
  Serial.print(temp_filtrada);

  Serial.print(",Ang:");
  Serial.print(angulo_actual);

  Serial.print(",SP:");
  Serial.println(SETPOINT);

}
