
const int ENA = 5;
const int IN1 = 6;
const int IN2 = 7;
const int IN3 = 8;
const int IN4 = 11;
const int ENB = 10;

const int IR_A = 2;
const int IR_B = 3;

// Number of detected pulses per wheel revolution
const float PULSES_PER_REV = 20.0;

// Motor PWM (0 to 255)
int pwmA = 190;
int pwmB = 150;

volatile unsigned long pulsesA = 0;
volatile unsigned long pulsesB = 0;

unsigned long previousTime = 0;
const unsigned long interval = 500; // ms

void countA() {
  pulsesA++;
}

void countB() {
  pulsesB++;
}

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(IR_A, INPUT_PULLUP);
  pinMode(IR_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(IR_A),
                  countA, FALLING);

  attachInterrupt(digitalPinToInterrupt(IR_B),
                  countB, FALLING);

  // Both motors forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, pwmA);
  analogWrite(ENB, pwmB);

  previousTime = millis();
}

void loop() {
  unsigned long currentTime = millis();

  if (currentTime - previousTime >= interval) {

    unsigned long countA;
    unsigned long countB;

    noInterrupts();
    countA = pulsesA;
    countB = pulsesB;
    pulsesA = 0;
    pulsesB = 0;
    interrupts();

    unsigned long elapsed = currentTime - previousTime;
    previousTime = currentTime;

    float rpmA = (countA * 60000.0) /
                 (PULSES_PER_REV * elapsed);

    float rpmB = (countB * 60000.0) /
                 (PULSES_PER_REV * elapsed);

    Serial.print("Motor A: ");
    Serial.print(rpmA, 2);
    Serial.print(" RPM | Motor B: ");
    Serial.print(rpmB, 2);
    Serial.println(" RPM");
  }
}
