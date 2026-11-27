#include <Arduino.h>
#include <Wire.h>

#define MPU_ADDR 0x68
#define SDA_PIN 21 //A4 
#define SCL_PIN 22 //A5 

// Período de lectura de ángulo-aceleración-giroscopio
const unsigned long PERIODO_US = 5000;  // 5 ms = 200 Hz
const unsigned long PRINT_MS = 50;

// Constante de filtro digital
const float ALPHA = 0.98f;

// Variables de sensor
float ax = 0.0f;
float az = 0.0f;
float gy = 0.0f;

float angleAcc = 0.0f;
float angle = 0.0f;

float offsetGY = 0.0f;

unsigned long tAnterior = 0;
unsigned long tPrint = 0;

// Pines de motores
#define ENA 25
#define IN1 26 
#define IN2 27 
#define ENB 14 
#define IN3 32 
#define IN4 33 

// Variables de control
float setpoint = -4.7;  
float kp = 70.0; //70
float kd = 2.7; //2.7
float ki = 0.0;
float errorAnterior = 0; 
float derivadaError = 0;
float integralError = 0;

// Función lectura de MPU6050
bool leerMPU(float &ax, float &az, float &gy, float &angleAcc) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  // 14 bytes se almacen en buffer Wire
  if (Wire.requestFrom(MPU_ADDR, 14) != 14)
    return false;

  // Aceleración traslacional X (tangencial)
  int16_t rawX = (int16_t)(
    (Wire.read() << 8) | Wire.read()
  );

  // Ignora aceleración traslacional Y (no hay GL ahí)
  Wire.read();
  Wire.read();

  // Aceleración traslacional Z (centrípeta/gravedad)
  int16_t rawZ = (int16_t)(
    (Wire.read() << 8) | Wire.read()
  );

  // Ignora temperatura
  Wire.read();
  Wire.read();

  // Ignora giroscopio X
  Wire.read();
  Wire.read();

  // Velocidad angular/giroscopio Y
  int16_t rawGY = (int16_t)(
    (Wire.read() << 8) | Wire.read()
  );

  // Ignora giroscopio Z
  Wire.read();
  Wire.read();

  // Convierte a unidades de g (+/-2g)
  ax = rawX / 16384.0f;
  az = rawZ / 16384.0f;

  // Ángulo entre aceleraciones traslacionales (tal que sea 0 en pos. vert.)
  angleAcc = atan2f(ax, az) * 180.0f / PI + 180.0f;

if (angleAcc > 180.0f)
    angleAcc -= 360.0f;

  // Velocidad angular Y en deg.
  gy = rawGY / 131.0f - offsetGY;

  return true;
}

// Función de calibración del sensor (ESPERAR 3 SEGUNDOS QUIETO AL PRENDER)
void calibrarGyro() {

  float suma = 0.0f;

  for (int i = 0; i < 500; i++) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x45);
    Wire.endTransmission(false);

    if (Wire.requestFrom(MPU_ADDR, 2) != 2)
      continue;

    int16_t rawGY = (int16_t)(
      (Wire.read() << 8) | Wire.read()
    );

    suma += rawGY / 131.0f;

    delay(2); //500 veces -> Casi 2 segundos
    
  }

  offsetGY = suma / 500.0f;
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(18, OUTPUT);       // VCC del buzzer
  digitalWrite(18, HIGH);    // Alimentación de 3,3 V
  pinMode(19, OUTPUT);       // Señal del buzzer
  digitalWrite(19, LOW);     // Inicialmente apagado

  Serial.begin(115200);

  tone(19, 2000, 500); //Aviso

  // Inicialización de MPU6050

  Wire.begin(SDA_PIN, SCL_PIN); // Wire.begin();
  Wire.setClock(400000);

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Accelerometer +/-2g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // Gyroscope +/-250 degrees/s
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Filtro digital interno DLPF
// Acelerometro: 94 Hz
// Giroscopio: 98 Hz
Wire.beginTransmission(MPU_ADDR);
Wire.write(0x1A);
Wire.write(0x02);
Wire.endTransmission();

  delay(100);

  // ESPERAR 3 SEGUNDOS QUIETO AL PRENDER
  calibrarGyro();

  // inicializa el filtro digital con un valor RAW del ángulo (pues es recursiva)
  if (leerMPU(ax, az, gy, angleAcc)) {
    angle = angleAcc;
  }

  tAnterior = micros();
  tPrint = millis();

  
  noTone(19); //Apaga buzzer.
}


void loop() {

  unsigned long ahora = micros();

  if ((unsigned long)(ahora - tAnterior) < PERIODO_US)
    return;

  float dt = (ahora - tAnterior) / 1000000.0f;
  tAnterior = ahora;

  if (!leerMPU(ax, az, gy, angleAcc)) {
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);
    return;
  }

  float gyroRate = -gy; // Se pone negativo para que ángulo incremente con velocidad angular de Y (no deben ser opuestos)

  // Filtro digital
  float predicted = angle + gyroRate * dt;
  float difference = angleAcc - predicted;

  if (difference > 180.0f)
    difference -= 360.0f;

  if (difference < -180.0f)
    difference += 360.0f;

  angle = predicted + (1.0f - ALPHA) * difference;

  if (angle > 180.0f)
    angle -= 360.0f;

  if (angle < -180.0f)
    angle += 360.0f;


// Control PID
float error = setpoint - angle;

// Integral por trapecios
if (ki != 0.0f) {
    integralError += (error + errorAnterior) * dt / 2.0f;

    // Límite de acumulación
    if (integralError > 20.0f)
      integralError = 20.0f;
    if (integralError < -20.0f)
      integralError = -20.0f;
} else {
    integralError = 0.0f;
}

// Derivada del giroscopio (ya que la velocidad angular es la primer derivada del ángulo)
float derivadaError = -gyroRate;

// PID output
int pwm = kp * error + ki * integralError + kd * derivadaError;

errorAnterior = error; 

  // Corte por caída
  if (fabsf(error) > 75.0f) {//Módulo
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);
    tone(19, 2000, 100);
    return;
  }

    noTone(19);

  // Dirección de motores
  if (pwm > 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else if (pwm < 0) {
    pwm = -pwm;
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  if (pwm > 255)
    pwm = 255;

  analogWrite(ENA, pwm); 
  analogWrite(ENB, pwm);

 /* // Impresión cada 50 ms
  if (millis() - tPrint >= PRINT_MS) {
    tPrint = millis();

    Serial.print("Angle: ");
    Serial.print(angle, 2);

    Serial.print(" | Gyro: ");
    Serial.print(gyroRate, 2);

    Serial.print(" | Error: ");
    Serial.print(error, 2);

    Serial.print(" | PWM: ");
    Serial.println(pwm);
  }*/

  /*// Impresión para Serial Plotter
if (millis() - tPrint >= PRINT_MS) {
    tPrint = millis();

    Serial.print("Angulo:");
    Serial.print(angle, 2);

    Serial.print("\tReferencia:");
    Serial.println(setpoint, 2);
}*/
}

