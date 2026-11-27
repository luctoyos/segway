
#include <Arduino.h>
#include <Wire.h>

#define MPU_ADDR 0x68
#define SDA_PIN 21
#define SCL_PIN 22

float ax, az, gy, angle;

float offsetGY = 0;

void calibrarGyro() {
  float suma = 0;

  for (int i = 0; i < 500; i++) {
    // Leer los registros del giroscopio Y
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x45);
    Wire.endTransmission(false);

    Wire.requestFrom(MPU_ADDR, 2);

    int16_t rawGY = (int16_t)((Wire.read() << 8) | Wire.read());

    suma += rawGY / 131.0f;
    delay(2);
  }

  offsetGY = suma / 500.0f;
}

bool leerAceleracion(float &ax, float &az, float &gy, float &angle) {

  // Seleccionar registro inicial
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) //?
    return false;

  // Leer 6 bytes consecutivos
  if (Wire.requestFrom(MPU_ADDR, 12) != 12)
    return false;

  // Aceleracion X
  uint8_t xH = Wire.read(); //Cómo funciona
  uint8_t xL = Wire.read();

  // Ignorar aceleracion Y
  Wire.read();
  Wire.read();

  // Aceleracion Z
  uint8_t zH = Wire.read();
  uint8_t zL = Wire.read();

  int16_t rawX = (int16_t)((xH << 8) | xL);  //?
  int16_t rawZ = (int16_t)((zH << 8) | zL);

  // Convertir a unidades de g (rango +/-2g)
  ax = rawX / 16384.0f;
  az = rawZ / 16384.0f;

  angle = atan((float)rawX / (float)rawZ) * 180 / PI;

//ignoramos la temperatura
  Wire.read();
  Wire.read();
//Ignogramos gyro en x
  Wire.read();
  Wire.read();
// guardamos gyro en y
  uint8_t gyro_YH = Wire.read();
  uint8_t gyro_YL = Wire.read();

  int16_t rawGY = (int16_t)((gyro_YH << 8) | gyro_YL); //Se hace esto para que gyro tenga signo.

  gy = rawGY / 131.0f - offsetGY;
  // AQUI PODES COLOCAR TU PID
 // error = referencia - angulo;
  return true;
}

void setup() {

  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);

  // I2C a 400 kHz
  Wire.setClock(400000);

  // Despertar MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Configurar acelerometro en +/-2g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // Filtro digital interno DLPF
// Acelerometro: 94 Hz
// Giroscopio: 98 Hz
Wire.beginTransmission(MPU_ADDR);
Wire.write(0x1A);
Wire.write(0x02);
Wire.endTransmission();

  calibrarGyro();
}

void loop() {

  if (leerAceleracion(ax, az, gy, angle)) {

    // Imprimir cada 50 ms
    static unsigned long tAnterior = 0;

    if (millis() - tAnterior >= 50) {
      tAnterior = millis();

      Serial.print("Ax: ");
      Serial.print(ax, 3);

      Serial.print(" | Az: ");
      Serial.print(az, 3);
      
      Serial.print(" | Gy: ");
      Serial.print(gy, 3);

      Serial.print(" | Angle: ");
      Serial.println(angle, 3);
    }
  }
}
