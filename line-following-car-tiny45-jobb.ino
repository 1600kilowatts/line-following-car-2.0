#include <Arduino.h>
#include <math.h>

// motor lábak (PWM kimenetek)
constexpr uint8_t MOTOR1_PIN = PB0;
constexpr uint8_t MOTOR2_PIN = PB1;

// szenzor lábak (LDR bemenetek)
constexpr uint8_t SENSOR_LEFT_PIN   = PB4;
constexpr uint8_t SENSOR_CENTER_PIN = PB2;
constexpr uint8_t SENSOR_RIGHT_PIN  = PB3;

// sebesség határok (0 - 255)
constexpr uint8_t BASE_SPEED = 170;
constexpr uint8_t MIN_SPEED  = 0;

// érzékenység és exponenciális kanyarodás beállításai
constexpr int HYSTERESIS    = 35;    // holtsáv: ennyin belül nem rángatja a kormányt
constexpr int MAX_DELTA     = 200;   // mekkora fényeltérésnél legyen 100%-os kanyar
constexpr float EXP_POWER   = 2.0f;  // 2.0 = négyzetes (exponenciális) görbe
constexpr bool LINE_IS_LOWER = true; // sötét vonal = alacsonyabb ADC érték

// TESZT KAPCSOLÓ:
// true  -> előre megadott tesztértékeket használ (szimulációs demóhoz)
// false -> a valódi analogRead() szenzorértékeket olvassa
constexpr bool USE_SIM_INPUT = true;

// Kalibrált középértékek
int leftMid   = 512;
int centerMid = 512;
int rightMid  = 512;

// szintetikus tesztminta: egyenes -> enyhe -> közepes -> erős bal kanyar
//                        -> enyhe -> közepes -> erős jobb kanyar
constexpr int SIM_STEPS = 7;
constexpr int SIM_LEFT[SIM_STEPS]  = {512, 460, 410, 300, 512, 512, 512};
constexpr int SIM_RIGHT[SIM_STEPS] = {512, 512, 512, 512, 460, 410, 300};
int simIndex = 0;

void setMotors(uint8_t m1Speed, uint8_t m2Speed) {
  analogWrite(MOTOR1_PIN, m1Speed);
  analogWrite(MOTOR2_PIN, m2Speed);
}

// exponenciális kormányzási érték számítása (-1.0 és +1.0 között)
float deltaToExpSteer(int val, int mid) {
  float delta = LINE_IS_LOWER ? (float)(mid - val) : (float)(val - mid);

  // Ha a holtsávon belül van, ne csináljon semmit
  if (fabs(delta) < HYSTERESIS) return 0.0f;

  // normalizálás -1.0 és +1.0 közé
  float norm = constrain(delta / (float)MAX_DELTA, -1.0f, 1.0f);
  float sign = (norm >= 0.0f) ? 1.0f : -1.0f;

  // négyzetes (exponenciális) görbe
  return sign * pow(fabs(norm), EXP_POWER);
}

void calibrateMidpoints() {
  long sumL = 0, sumC = 0, sumR = 0;
  constexpr int samples = 64;

  for (int i = 0; i < samples; ++i) {
    sumL += analogRead(SENSOR_LEFT_PIN);
    sumC += analogRead(SENSOR_CENTER_PIN);
    sumR += analogRead(SENSOR_RIGHT_PIN);
    delay(8);
  }

  leftMid   = sumL / samples;
  centerMid = sumC / samples;
  rightMid  = sumR / samples;
}

void setup() {
  pinMode(MOTOR1_PIN, OUTPUT);
  pinMode(MOTOR2_PIN, OUTPUT);

  pinMode(SENSOR_LEFT_PIN, INPUT);
  pinMode(SENSOR_CENTER_PIN, INPUT);
  pinMode(SENSOR_RIGHT_PIN, INPUT);

  setMotors(0, 0);
  delay(500);

  // ha nem tesztmódban vagyunk, valódi kalibrálást végez
  if (!USE_SIM_INPUT) {
    calibrateMidpoints();
  }
}

void loop() {
  int valL = USE_SIM_INPUT ? SIM_LEFT[simIndex]  : analogRead(SENSOR_LEFT_PIN);
  int valR = USE_SIM_INPUT ? SIM_RIGHT[simIndex] : analogRead(SENSOR_RIGHT_PIN);

  float steerL = deltaToExpSteer(valL, leftMid);
  float steerR = deltaToExpSteer(valR, rightMid);

  // összesített kormányzási érték (-1.0 = teljes bal, 0 = egyenes, +1.0 = teljes jobb)
  float steer = constrain(steerR - steerL, -1.0f, 1.0f);

  // motorok PWM sebességének kiszámítása
  int m1 = (int)(BASE_SPEED + steer * (BASE_SPEED - MIN_SPEED));
  int m2 = (int)(BASE_SPEED - steer * (BASE_SPEED - MIN_SPEED));

  m1 = constrain(m1, MIN_SPEED, 255);
  m2 = constrain(m2, MIN_SPEED, 255);

  setMotors((uint8_t)m1, (uint8_t)m2);

  if (USE_SIM_INPUT) {
    // tesztmódban fél másodpercenként lép a következő kanyarfázisra
    simIndex = (simIndex + 1) % SIM_STEPS;
    delay(500);
  } else {
    delay(5);
  }
}
