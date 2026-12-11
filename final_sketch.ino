#include <Servo.h>
#include <SoftwareSerial.h>

// Пины сервопривода
const int SERVO_PIN = 7;

// Пины драйвера шагового мотора
const int STEP_PIN = 12;
const int DIR_PIN  = 11;
const int EN_PIN   = 10;

// Пины TF-Luna
const int LIDAR_RX_PIN = 2;
const int LIDAR_TX_PIN = 3;

// Настройки шагового мотора (внешний цикл)
const long STEPS_PER_REV = 200;
const float OUTER_MAX_DEG = 180.0;
const int OUTER_STEP_DEG = 5;
const unsigned int STEP_DELAY_US = 2500;

// Настройки сервопривода (внутренний цикл, шаг 5 градусов)
const int SERVO_MIN_DEG = 0;
const int SERVO_MAX_DEG = 180;
const int SERVO_STEP_DEG = 5;
const unsigned int SERVO_SETTLE_MS = 400;

// Время измерения LiDAR
const unsigned long LIDAR_WAIT_MS = 160;

Servo scanServo;
SoftwareSerial lidarSerial(LIDAR_RX_PIN, LIDAR_TX_PIN);


// Чтение одного корректного кадра TF-Luna
int readLidarCm() {
  while (lidarSerial.available() >= 9) {
    if (lidarSerial.read() == 0x59) {
      if (lidarSerial.peek() == 0x59) {
        lidarSerial.read();

        uint8_t frame[7];
        for (int i = 0; i < 7; i++) {
          frame[i] = lidarSerial.read();
        }

        uint16_t sum = 0x59 + 0x59;
        for (int i = 0; i < 6; i++) {
          sum += frame[i];
        }

        if ((sum & 0xFF) == frame[6]) {
          int distCm = frame[0] + (frame[1] << 8);
          if (distCm > 0) {
            return distCm;
          }
        }
      }
    }
  }
  return -1;
}


// Включение приёма LiDAR и получение измерений
int getStableDistanceCm() {
  lidarSerial.listen();

  while (lidarSerial.available()) {
    lidarSerial.read();
  }

  unsigned long start = millis();
  int lastValid = -1;

  while (millis() - start < LIDAR_WAIT_MS) {
    int d = readLidarCm();
    if (d > 0) {
      lastValid = d;
    }
    delay(1);
  }

  lidarSerial.stopListening();
  return lastValid;
}


// Поворот шагового двигателя
void moveStepperSteps(long steps, bool dirHigh) {
  if (steps <= 0) return;

  digitalWrite(EN_PIN, LOW);
  digitalWrite(DIR_PIN, dirHigh ? HIGH : LOW);
  delayMicroseconds(50);

  for (long i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);

    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
}


void setup() {
  Serial.begin(115200);

  lidarSerial.begin(115200);
  lidarSerial.stopListening();

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  digitalWrite(EN_PIN, LOW);

  scanServo.attach(SERVO_PIN);
  scanServo.write(SERVO_MIN_DEG);
  delay(500);

  Serial.println("outer_deg,servo_deg,distance_cm");
}


void loop() {
  long totalOuterSteps = (long)((OUTER_MAX_DEG / 360.0) * STEPS_PER_REV);
  long stepsPerOuterIncrement = max(1L, (long)((OUTER_STEP_DEG / 360.0) * STEPS_PER_REV));
  long movedSteps = 0;
  int currentOuterDeg = 0;
  bool forwardServo = true; // true: SERVO_MIN_DEG -> SERVO_MAX_DEG, false: обратно

  // Внешний цикл: шаговый двигатель от 0° до OUTER_MAX_DEG
  while (movedSteps <= totalOuterSteps) {

    // Внутренний цикл: сервопривод без резкого возврата в 0° после прохода
    if (forwardServo) {
      for (int servoDeg = SERVO_MIN_DEG; servoDeg <= SERVO_MAX_DEG; servoDeg += SERVO_STEP_DEG) {
        lidarSerial.stopListening();
        scanServo.write(servoDeg);
        delay(SERVO_SETTLE_MS);

        int distCm = getStableDistanceCm();

        Serial.print(currentOuterDeg);
        Serial.print(",");
        Serial.print(servoDeg);
        Serial.print(",");
        Serial.println(distCm);
      }
    } else {
      for (int servoDeg = SERVO_MAX_DEG; servoDeg >= SERVO_MIN_DEG; servoDeg -= SERVO_STEP_DEG) {
        lidarSerial.stopListening();
        scanServo.write(servoDeg);
        delay(SERVO_SETTLE_MS);

        int distCm = getStableDistanceCm();

        Serial.print(currentOuterDeg);
        Serial.print(",");
        Serial.print(servoDeg);
        Serial.print(",");
        Serial.println(distCm);
      }
    }

    if (movedSteps >= totalOuterSteps) {
      break;
    }

    // Поворачиваем шаговый двигатель на следующий шаг
    long nextStepChunk = min(stepsPerOuterIncrement, totalOuterSteps - movedSteps);
    moveStepperSteps(nextStepChunk, true);

    movedSteps += nextStepChunk;
    currentOuterDeg = (int)((movedSteps * 360.0) / STEPS_PER_REV);

    // Следующий проход серво начнёт с того края, где остановился
    forwardServo = !forwardServo;
  }

  // Возврат шагового двигателя в исходную точку (0°)
  moveStepperSteps(movedSteps, false);
  digitalWrite(EN_PIN, HIGH);

  delay(2000);

  while (true) {
    delay(1000);
  }
}