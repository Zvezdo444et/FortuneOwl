/*
  СОВА-ПРЕДСКАЗАТЕЛЬНИЦА (Arduino Nano)

  ======================== ПОДКЛЮЧЕНИЕ ========================

  Датчик расстояния GY-53 (UART):
    GY-53 TX   -> D2
    GY-53 VCC  -> 5V
    GY-53 GND  -> GND

  Плеер DFPlayer Mini:
    DFPlayer RX   -> D7 через резистор 1 кОм
    DFPlayer TX   -> не подключаем
    DFPlayer BUSY -> D4
    DFPlayer VCC  -> 5V
    DFPlayer GND  -> GND
    DFPlayer SPK1 и SPK2 -> динамик (один динамик, на два параллельно может не хватить мощности)

  Глаза (светодиоды, ШИМ):
    Левый глаз  -> D5 через резистор 220 Ом -> GND
    Правый глаз -> D6 через резистор 220 Ом -> GND
    (плюс светодиода к пину, минус через резистор к GND)

  Мотор головы 28BYJ-48 + драйвер ULN2003:
    ULN2003 IN1 -> D8
    ULN2003 IN2 -> D9
    ULN2003 IN3 -> D10
    ULN2003 IN4 -> D11
    Питание ULN2003: отдельный блок под ваш мотор (5 В или 12 В),
    GND блока ОБЯЗАТЕЛЬНО соединить с GND Nano.

  Свободные / служебные пины:
    D3 - заглушка для SoftwareSerial плеера (ничего не подключать)
    A5 - заглушка для TX датчика (ничего не подключать)
    A0 - оставить свободным (шум для генератора случайных чисел)

  Общая земля: GND Nano, датчика, плеера, драйвера мотора и блока питания мотора.
  Мотор и динамик от Nano не питать.

  ======================== SD-КАРТА (FAT32) ========================

    Файлы лежат В КОРНЕ карты (без папки MP3).
    Команда play(n) берёт n-й файл по порядку КОПИРОВАНИЯ на карту,
    поэтому копируйте файлы по одному, строго по порядку: 1, 2, 3, ...
    Номера в списках ниже = порядковые номера файлов на карте.

  ======================== БИБЛИОТЕКИ ========================

    DFRobotDFPlayerMini, AccelStepper

  ======================== СЦЕНАРИЙ ========================

    1. Человек подходит (датчик расстояния)
    2. Сразу играет случайный звук из SOUNDS_GREETING (два раза подряд один и тот же не играет)
    3. С началом этого звука одновременно: голова крутится в случайную
       сторону (влево или вправо) и загораются глаза
    4. Когда звук закончился - играет случайный звук из SOUNDS_BEFORE_PREDICTION
       (повторы подряд разрешены)
    5. Когда он закончился - играет случайное предсказание из PREDICTIONS
       (два раза подряд одно и то же не играет). Пока оно звучит,
       голова возвращается назад
    6. Предсказание закончилось - глаза гаснут
    7. Таймаут 10 секунд, затем сова ждёт следующего человека
*/

#include <SoftwareSerial.h>
#include <DFRobotDFPlayerMini.h>
#include <AccelStepper.h>

// ============================ НАСТРОЙКИ ============================

// --- Треки на SD-карте (порядковые номера файлов в корне карты) ---

// Звуки, когда человек подошёл (без повторов подряд)
const uint16_t SOUNDS_GREETING[] = { 1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };

// Звуки перед предсказанием (повторы подряд разрешены)
const uint16_t SOUNDS_BEFORE_PREDICTION[] = { 14, 15 }; 

// Предсказания (без повторов подряд)
const uint16_t PREDICTIONS[] = { 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45 };

// --- Пины ---
const uint8_t PIN_SENSOR_RX   = 2;   // сюда идёт TX датчика GY-53
const uint8_t PIN_PLAYER_TX   = 7;   // Arduino -> RX плеера (через 1 кОм)
const uint8_t PIN_PLAYER_RX   = 3;   // не используется, но нужен для SoftwareSerial
const uint8_t PIN_PLAYER_BUSY = 4;   // LOW = плеер играет
const uint8_t PIN_EYE_LEFT    = 5;   // PWM
const uint8_t PIN_EYE_RIGHT   = 6;   // PWM

// Драйвер ULN2003 (IN1, IN2, IN3, IN4)
const uint8_t PIN_MOTOR_IN1 = 8;
const uint8_t PIN_MOTOR_IN2 = 9;
const uint8_t PIN_MOTOR_IN3 = 10;
const uint8_t PIN_MOTOR_IN4 = 11;

// --- Датчик ---
const unsigned long SENSOR_BAUD    = 9600;  // у GY-53 по умолчанию 9600 (если нет данных, попробуйте 115200)
const uint16_t TRIGGER_DISTANCE_MM = 700;   // ближе этого расстояния = "человек подошёл"
const uint16_t MIN_VALID_MM        = 30;    // всё что ближе, считаем помехой
const unsigned long PERSON_HOLD_MS = 400;   // сколько человек должен простоять (защита от ложных срабатываний)
const unsigned long PERSON_GONE_MS = 2000;  // сколько человека не видно, чтобы считать, что он ушёл

// --- Плеер ---
const uint8_t PLAYER_VOLUME = 25;  // громкость 0..30

// --- Мотор (28BYJ-48 в режиме half-step: 4096 шагов = полный оборот) ---
const long  HEAD_TURN_STEPS = 1024;  // 1024 шага = 90 градусов (направление выбирается случайно)
const float MOTOR_MAX_SPEED = 600;   // шагов в секунду
const float MOTOR_ACCEL     = 400;   // плавный разгон и торможение

// --- Глаза ---
const uint8_t EYE_MAX_BRIGHTNESS = 255;
const uint8_t EYE_FADE_STEP      = 5;   // на сколько меняется яркость за один шаг
const unsigned long EYE_FADE_INTERVAL_MS = 10;

// --- Паузы ---
const unsigned long COOLDOWN_MS = 10000;  // таймаут после показа (10 секунд)

// true  = после таймаута сова ждёт, пока человек отойдёт, и только потом снова реагирует
// false = после таймаута сразу реагирует, даже если человек всё ещё стоит рядом
const bool REQUIRE_PERSON_LEFT = false;

// ============================ ОБЪЕКТЫ ============================

SoftwareSerial sensorSerial(PIN_SENSOR_RX, A5);  // A5 - заглушка для TX (датчику ничего не шлём)
SoftwareSerial playerSerial(PIN_PLAYER_RX, PIN_PLAYER_TX);
DFRobotDFPlayerMini player;

// У 28BYJ-48 порядок обмоток: IN1, IN3, IN2, IN4 - это не опечатка
AccelStepper headMotor(AccelStepper::HALF4WIRE,
                       PIN_MOTOR_IN1, PIN_MOTOR_IN3,
                       PIN_MOTOR_IN2, PIN_MOTOR_IN4);

// ============================ СОСТОЯНИЯ ============================

enum State {
  WAITING,          // ждём человека
  PLAY_GREETING,    // играет первый звук (голова крутится, глаза горят)
  PLAY_PRE_SOUND,   // звук перед предсказанием
  PLAY_PREDICTION,  // предсказание (голова возвращается назад)
  RESET_OWL,        // глаза гаснут, ждём остановки головы
  COOLDOWN          // таймаут 10 секунд
};

State state = WAITING;

// ============================ ПЕРЕМЕННЫЕ ============================

// Датчик
uint16_t distanceMm = 0;
unsigned long presenceStartedAt = 0;  // с какого момента человек рядом (0 = не рядом)
unsigned long lastSeenAt        = 0;  // когда человека видели в последний раз

bool sensorActive = true;  // слушаем ли датчик прямо сейчас

// Плеер
unsigned long trackStartedAt = 0;

// Что играло в прошлый раз (чтобы не повторять один и тот же трек подряд)
uint16_t lastGreeting   = 0;
uint16_t lastPrediction = 0;

// Глаза
uint8_t eyeBrightness = 0;
uint8_t eyeTarget     = 0;
unsigned long lastEyeUpdate = 0;

// Конец шоу
unsigned long showFinishedAt = 0;

// ============================ ДАТЧИК ============================

/*
  Читает поток данных от GY-53.
  Формат кадра (8 байт):
    0x5A 0x5A 0x15 0x03 [дист.Hi] [дист.Lo] [статус] [контрольная сумма]
  Контрольная сумма = сумма первых 7 байт (младший байт).
  Возвращает true, если пришёл новый корректный кадр.
*/
bool readSensorFrame() {
  static uint8_t frame[8];
  static uint8_t index = 0;

  while (sensorSerial.available()) {
    uint8_t b = sensorSerial.read();

    // Ищем два байта заголовка 0x5A 0x5A
    if (index < 2) {
      if (b == 0x5A) frame[index++] = b;
      else index = 0;
      continue;
    }

    frame[index++] = b;

    if (index == 8) {
      index = 0;

      uint8_t sum = 0;
      for (uint8_t i = 0; i < 7; i++) sum += frame[i];

      if (sum == frame[7]) {
        distanceMm = ((uint16_t)frame[4] << 8) | frame[5];
        return true;
      }
    }
  }
  return false;
}

// Обновляет информацию о том, стоит ли человек рядом
void updateSensor() {
  if (!readSensorFrame()) return;

  bool personInRange = (distanceMm >= MIN_VALID_MM && distanceMm <= TRIGGER_DISTANCE_MM);

  if (personInRange) {
    lastSeenAt = millis();
    if (presenceStartedAt == 0) presenceStartedAt = millis();
  } else {
    presenceStartedAt = 0;
  }
}

// Человек подошёл и стоит достаточно долго
bool personArrived() {
  return presenceStartedAt != 0 && (millis() - presenceStartedAt >= PERSON_HOLD_MS);
}

// Человека давно не видно
bool personLeft() {
  return millis() - lastSeenAt >= PERSON_GONE_MS;
}

/*
  SoftwareSerial на приёме загружает процессор: датчик шлёт кадры постоянно,
  из-за этого звук обрывался или не запускался. Поэтому во время шоу датчик
  ОТКЛЮЧАЕМ, а включаем обратно, когда шоу закончилось.
*/
void sensorOff() {
  sensorSerial.end();
  sensorActive = false;
}

void sensorOn() {
  sensorSerial.begin(SENSOR_BAUD);
  sensorSerial.listen();
  sensorActive = true;
  presenceStartedAt = 0;
  lastSeenAt = millis();  // считаем, что человек ещё рядом, пока датчик не скажет обратное
}

// ============================ ПЛЕЕР ============================

uint16_t currentTrack = 0;
uint8_t  playRetries  = 0;

// Проигрывает n-й файл из корня SD
void playTrack(uint16_t track) {
  currentTrack = track;
  playRetries  = 0;
  player.play(track);
  trackStartedAt = millis();
}

// true, пока трек играет. Плеер не сразу опускает BUSY в LOW,
// поэтому первые 800 мс считаем, что играет. Трек считается
// законченным, только если BUSY стабильно HIGH 400 мс подряд
// (защита от коротких скачков, из-за которых звук обрывался).
bool isPlaying() {
  static unsigned long highSince = 0;

  if (millis() - trackStartedAt < 800) {
    highSince = 0;
    // Если плеер за 400 мс так и не начал играть (BUSY всё ещё HIGH),
    // значит команда потерялась: отправляем её ещё раз (до 3 попыток)
    if (millis() - trackStartedAt > 400 && playRetries < 3 &&
        digitalRead(PIN_PLAYER_BUSY) == HIGH) {
      playRetries++;
      Serial.print(F("Команда потерялась, повтор трека №"));
      Serial.println(currentTrack);
      player.play(currentTrack);
      trackStartedAt = millis();
    }
    return true;
  }
  if (digitalRead(PIN_PLAYER_BUSY) == LOW) {
    highSince = 0;
    return true;
  }
  if (highSince == 0) highSince = millis();
  return millis() - highSince < 400;
}

// Считает, сколько элементов в списке
#define LIST_SIZE(list) (sizeof(list) / sizeof(list[0]))

// Случайный трек из списка БЕЗ повтора предыдущего.
// previous - переменная, где хранится прошлый выбор для этого списка.
uint16_t pickRandom(const uint16_t *list, uint8_t count, uint16_t &previous) {
  uint16_t track;
  do {
    track = list[random(count)];
  } while (track == previous && count > 1);
  previous = track;
  return track;
}

// Случайный трек из списка, повторы подряд разрешены
uint16_t pickAny(const uint16_t *list, uint8_t count) {
  return list[random(count)];
}

// ============================ ГЛАЗА ============================

void setEyes(uint8_t target) {
  eyeTarget = target;
}

// Плавно приближает яркость к целевой (вызывать в loop)
void updateEyes() {
  if (eyeBrightness == eyeTarget) return;
  if (millis() - lastEyeUpdate < EYE_FADE_INTERVAL_MS) return;
  lastEyeUpdate = millis();

  if (eyeBrightness < eyeTarget) {
    eyeBrightness = min((int)eyeBrightness + EYE_FADE_STEP, (int)eyeTarget);
  } else {
    eyeBrightness = max((int)eyeBrightness - EYE_FADE_STEP, (int)eyeTarget);
  }

  analogWrite(PIN_EYE_LEFT,  eyeBrightness);
  analogWrite(PIN_EYE_RIGHT, eyeBrightness);
}

bool eyesReachedTarget() {
  return eyeBrightness == eyeTarget;
}

// ============================ ГОЛОВА ============================

// Поворот в случайную сторону (влево или вправо)
void turnHeadRandom() {
  long steps = random(2) ? HEAD_TURN_STEPS : -HEAD_TURN_STEPS;
  Serial.println(steps > 0 ? F("Голова: направо") : F("Голова: налево"));
  headMotor.moveTo(steps);
}

void turnHeadBack() { headMotor.moveTo(0); }
bool headStopped()  { return headMotor.distanceToGo() == 0; }

// ============================ SETUP ============================

void setup() {
  Serial.begin(115200);  // для отладки в мониторе порта

  pinMode(PIN_PLAYER_BUSY, INPUT);
  pinMode(PIN_EYE_LEFT, OUTPUT);
  pinMode(PIN_EYE_RIGHT, OUTPUT);

  // Для случайного выбора используем шум с неподключённого пина
  randomSeed(analogRead(A0));

  // Мотор
  headMotor.setMaxSpeed(MOTOR_MAX_SPEED);
  headMotor.setAcceleration(MOTOR_ACCEL);
  headMotor.setCurrentPosition(0);  // при включении голова смотрит прямо

  // Плеер: настройки как в рабочем тесте (без ack, без сброса)
  playerSerial.begin(9600);
  player.begin(playerSerial, false, false);
  delay(500);
  player.volume(PLAYER_VOLUME);
  delay(100);

  // Датчик. listen() последним, чтобы SoftwareSerial слушал именно его
  sensorSerial.begin(SENSOR_BAUD);
  sensorSerial.listen();

  Serial.println(F("Сова готова"));
}

// ============================ LOOP ============================

void loop() {
  // Эти функции работают постоянно и не блокируют программу
  if (sensorActive) updateSensor();
  updateEyes();
  headMotor.run();

  switch (state) {

    case WAITING:
      if (personArrived()) {
        sensorOff();                            // на время шоу датчик отключаем
        delay(50);                              // даём плееру и линии успокоиться
        randomSeed(micros() ^ analogRead(A0));
        // Сразу звук + одновременно голова в случайную сторону и глаза
        uint16_t track = pickRandom(SOUNDS_GREETING, LIST_SIZE(SOUNDS_GREETING), lastGreeting);
        Serial.print(F("Человек подошёл, звук №"));
        Serial.println(track);
        playTrack(track);
        turnHeadRandom();
        setEyes(EYE_MAX_BRIGHTNESS);
        state = PLAY_GREETING;
      }
      break;

    case PLAY_GREETING:
      // Первый звук закончился: играем звук перед предсказанием (повторы разрешены)
      if (!isPlaying()) {
        uint16_t track = pickAny(SOUNDS_BEFORE_PREDICTION, LIST_SIZE(SOUNDS_BEFORE_PREDICTION));
        Serial.print(F("Звук перед предсказанием №"));
        Serial.println(track);
        playTrack(track);
        state = PLAY_PRE_SOUND;
      }
      break;

    case PLAY_PRE_SOUND:
      // Звук закончился: предсказание, и в этот момент голова возвращается назад
      if (!isPlaying()) {
        uint16_t track = pickRandom(PREDICTIONS, LIST_SIZE(PREDICTIONS), lastPrediction);
        Serial.print(F("Предсказание №"));
        Serial.println(track);
        playTrack(track);
        turnHeadBack();
        state = PLAY_PREDICTION;
      }
      break;

    case PLAY_PREDICTION:
      // Предсказание закончилось: гасим глаза
      if (!isPlaying()) {
        Serial.println(F("Глаза гаснут"));
        setEyes(0);
        state = RESET_OWL;
      }
      break;

    case RESET_OWL:
      // Ждём, пока глаза погаснут и голова точно встанет на место
      if (headStopped() && eyesReachedTarget()) {
        headMotor.disableOutputs();  // отключаем обмотки, чтобы мотор и драйвер не грелись
        showFinishedAt = millis();
        sensorOn();  // шоу закончилось - снова слушаем датчик
        Serial.println(F("Таймаут 10 секунд"));
        state = COOLDOWN;
      }
      break;

    case COOLDOWN:
      if (millis() - showFinishedAt >= COOLDOWN_MS) {
        if (!REQUIRE_PERSON_LEFT || personLeft()) {
          Serial.println(F("Жду следующего человека"));
          state = WAITING;
        }
      }
      break;
  }
}