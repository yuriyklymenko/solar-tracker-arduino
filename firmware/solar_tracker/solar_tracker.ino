/*
 * ============================================================================
 *  Solar Tracker with Digital Voltmeter (Arduino Uno)
 *  Сонячний трекер з цифровим вольтметром на LCD-дисплеї
 * ============================================================================
 *  Курсовий проєкт з дисципліни «Програмно-апаратні засоби Internet-речей»
 *  Автор:    Клименко Юрій Васильович, група МТ-340
 *  Керівник: Колодій Данило Романович
 *  Ліцензія: MIT (див. файл LICENSE)
 *
 *  Апаратна частина:
 *    - Arduino Uno (ATmega328P, 16 МГц, АЦП 10 біт)
 *    - 2 × фоторезистор GL5506 у дільниках напруги з резисторами 10 кОм
 *    - сервопривід SG90 (0…180°) — поворот сонячної панелі по одній осі
 *    - LCD 1602 з I2C-адаптером PCF8574 (адреса 0x27)
 *    - дільник напруги 20 кОм / 10 кОм для вимірювання напруги панелі (0…15 В)
 *
 *  Бібліотеки:
 *    - Servo             v1.3.0  (Arduino, LGPL-2.1)
 *    - Wire              (вбудована в Arduino AVR core)
 *    - LiquidCrystal_I2C v1.1.4  (Frank de Brabander / johnrickman)
 *
 *  Принцип роботи:
 *    Два фоторезистори розміщені по різні боки непрозорої перегородки.
 *    Якщо одна сторона освітлена сильніше, сервопривід повертає панель
 *    у її бік, доки різниця освітленості не стане меншою за «мертву зону».
 *    Напруга панелі вимірюється через резистивний дільник і виводиться
 *    на LCD разом з кутом повороту та станом трекера.
 * ============================================================================
 */

#include <Wire.h>
#include <Servo.h>
#include <LiquidCrystal_I2C.h>

// ----------------------------------------------------------------------------
//  Призначення пінів
// ----------------------------------------------------------------------------
const uint8_t PIN_LDR_LEFT  = A0;   // лівий фоторезистор (бік кута 180°)
const uint8_t PIN_LDR_RIGHT = A1;   // правий фоторезистор (бік кута 0°)
const uint8_t PIN_VOLTAGE   = A2;   // вихід дільника напруги сонячної панелі
const uint8_t PIN_SERVO     = 9;    // сигнальний (PWM) вивід сервоприводу SG90
// I2C LCD: SDA -> A4, SCL -> A5 (апаратний I2C ATmega328P)

// ----------------------------------------------------------------------------
//  Параметри трекера
// ----------------------------------------------------------------------------
const int  SERVO_MIN_ANGLE   = 10;   // мінімальний кут (механічний запас)
const int  SERVO_MAX_ANGLE   = 170;  // максимальний кут
const int  SERVO_PARK_ANGLE  = 90;   // положення «паркування» вночі
const int  DEADBAND          = 25;   // мертва зона різниці освітленості (од. АЦП)
const int  NIGHT_THRESHOLD   = 300;  // нижче цього рівня світла — нічний режим (калібрується)
const unsigned long TRACK_INTERVAL_MS = 30;   // період кроку сервоприводу
const unsigned long LCD_INTERVAL_MS   = 250;  // період оновлення дисплея
const unsigned long LOG_INTERVAL_MS   = 1000; // період виводу в Serial

// ----------------------------------------------------------------------------
//  Параметри вольтметра
// ----------------------------------------------------------------------------
const float ADC_VREF      = 5.00;    // опорна напруга АЦП, В (калібрується)
const float R_TOP         = 20000.0; // верхній резистор дільника, Ом
const float R_BOTTOM      = 10000.0; // нижній резистор дільника, Ом
const float DIVIDER_RATIO = (R_TOP + R_BOTTOM) / R_BOTTOM; // = 3.0
const float CAL_FACTOR    = 1.000;   // поправочний коефіцієнт після калібрування
const uint8_t ADC_SAMPLES = 16;      // кількість вибірок для усереднення

// ----------------------------------------------------------------------------
//  Глобальні об'єкти та змінні
// ----------------------------------------------------------------------------
LiquidCrystal_I2C lcd(0x27, 16, 2);  // адреса 0x27, 16 символів × 2 рядки
Servo trackerServo;

enum TrackerState { STATE_TRACK, STATE_HOLD, STATE_NIGHT };

int   servoAngle  = SERVO_PARK_ANGLE; // поточний кут сервоприводу
int   lightLeft   = 0;                // рівень світла зліва (0…1023)
int   lightRight  = 0;                // рівень світла справа (0…1023)
float panelVoltage = 0.0;             // напруга панелі, В
TrackerState state = STATE_HOLD;

unsigned long lastTrackMs = 0;
unsigned long lastLcdMs   = 0;
unsigned long lastLogMs   = 0;

// ----------------------------------------------------------------------------
//  readAveraged(pin) — усереднене значення АЦП для зменшення шуму
//  pin: аналоговий вхід; повертає 0…1023
// ----------------------------------------------------------------------------
int readAveraged(uint8_t pin) {
  long sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
  }
  return (int)(sum / ADC_SAMPLES);
}

// ----------------------------------------------------------------------------
//  readLight(pin) — рівень освітленості з фоторезистора
//  Схема: +5 В — 10 кОм — (вхід АЦП) — GL5506 — GND.
//  Більше світла -> менший опір GL5506 -> нижча напруга на вході.
//  Тому значення інвертується: 0 = темрява, 1023 = яскраве світло.
// ----------------------------------------------------------------------------
int readLight(uint8_t pin) {
  return 1023 - readAveraged(pin);
}

// ----------------------------------------------------------------------------
//  readPanelVoltage() — напруга сонячної панелі, В
//  U = ADC / 1023 * Vref * (R_TOP + R_BOTTOM) / R_BOTTOM * CAL_FACTOR
// ----------------------------------------------------------------------------
float readPanelVoltage() {
  int raw = readAveraged(PIN_VOLTAGE);
  float vAdc = raw * ADC_VREF / 1023.0;
  return vAdc * DIVIDER_RATIO * CAL_FACTOR;
}

// ----------------------------------------------------------------------------
//  updateTracker() — один крок алгоритму стеження
//  Порівнює освітленість двох датчиків і зсуває сервопривід на 1°
//  у бік яскравішого датчика. Вночі паркує панель у середнє положення.
// ----------------------------------------------------------------------------
void updateTracker() {
  int average = (lightLeft + lightRight) / 2;
  int diff    = lightLeft - lightRight;

  if (average < NIGHT_THRESHOLD) {
    // Нічний режим: плавно повертаємося у положення паркування
    state = STATE_NIGHT;
    if (servoAngle < SERVO_PARK_ANGLE) servoAngle++;
    else if (servoAngle > SERVO_PARK_ANGLE) servoAngle--;
  } else if (abs(diff) > DEADBAND) {
    // Стеження: лівий датчик яскравіший -> збільшуємо кут, і навпаки
    state = STATE_TRACK;
    servoAngle += (diff > 0) ? 1 : -1;
  } else {
    // Різниця в межах мертвої зони — панель орієнтована на джерело світла
    state = STATE_HOLD;
  }

  servoAngle = constrain(servoAngle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  trackerServo.write(servoAngle);
}

// ----------------------------------------------------------------------------
//  stateName() — короткий текст стану для LCD та Serial
// ----------------------------------------------------------------------------
const char* stateName() {
  switch (state) {
    case STATE_TRACK: return "TRK";
    case STATE_NIGHT: return "NGT";
    default:          return "OK ";
  }
}

// ----------------------------------------------------------------------------
//  updateDisplay() — вивід даних на LCD 1602
//  Рядок 1: "U=12.34V  A=090"
//  Рядок 2: "L0512 R0498 TRK"
// ----------------------------------------------------------------------------
void updateDisplay() {
  char line[17];
  char volt[7];
  dtostrf(panelVoltage, 5, 2, volt);  // float -> рядок "12.34"

  snprintf(line, sizeof(line), "U=%sV  A=%03d", volt, servoAngle);
  lcd.setCursor(0, 0);
  lcd.print(line);

  snprintf(line, sizeof(line), "L%04d R%04d %s", lightLeft, lightRight, stateName());
  lcd.setCursor(0, 1);
  lcd.print(line);
}

// ----------------------------------------------------------------------------
//  logSerial() — журнал у форматі CSV для тестування та побудови графіків
//  time_ms;light_left;light_right;angle;voltage;state
// ----------------------------------------------------------------------------
void logSerial() {
  Serial.print(millis());       Serial.print(';');
  Serial.print(lightLeft);      Serial.print(';');
  Serial.print(lightRight);     Serial.print(';');
  Serial.print(servoAngle);     Serial.print(';');
  Serial.print(panelVoltage, 2); Serial.print(';');
  Serial.println(stateName());
}

// ----------------------------------------------------------------------------
//  setup() — ініціалізація периферії
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(9600);

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print(" Solar Tracker  ");
  lcd.setCursor(0, 1);
  lcd.print(" MT-340  v1.0   ");

  trackerServo.attach(PIN_SERVO);
  trackerServo.write(servoAngle);

  delay(1500);                  // час на відображення заставки
  lcd.clear();
  Serial.println(F("time_ms;light_left;light_right;angle;voltage;state"));
}

// ----------------------------------------------------------------------------
//  loop() — основний цикл (неблокуючий, на основі millis())
// ----------------------------------------------------------------------------
void loop() {
  unsigned long now = millis();

  if (now - lastTrackMs >= TRACK_INTERVAL_MS) {
    lastTrackMs = now;
    lightLeft  = readLight(PIN_LDR_LEFT);
    lightRight = readLight(PIN_LDR_RIGHT);
    updateTracker();
  }

  if (now - lastLcdMs >= LCD_INTERVAL_MS) {
    lastLcdMs = now;
    panelVoltage = readPanelVoltage();
    updateDisplay();
  }

  if (now - lastLogMs >= LOG_INTERVAL_MS) {
    lastLogMs = now;
    logSerial();
  }
}
