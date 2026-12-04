const uint8_t ULTRASONIC_TRIG_PIN = 7;
const uint8_t ULTRASONIC_ECHO_PIN = 8;
const uint8_t SOUND_PIN = A0;

// When disabled, the sound field remains present with a value of 0.
const bool SOUND_SENSOR_ENABLED = true;

const unsigned long SERIAL_BAUD = 115200;

// HC-SR04 should normally be triggered no faster than about once per 60 ms.
const unsigned long SAMPLE_INTERVAL_MS = 60;

// A timeout is reported as 0.00 cm, below Python's valid_min_cm.
const unsigned long ECHO_TIMEOUT_US = 30000;

unsigned long lastSampleMs = 0;


float readDistanceCm() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  const unsigned long echoDurationUs = pulseIn(
    ULTRASONIC_ECHO_PIN,
    HIGH,
    ECHO_TIMEOUT_US
  );

  if (echoDurationUs == 0) {
    return 0.0;
  }

  // Sound speed is approximately 0.0343 cm/us; divide for the round trip.
  return echoDurationUs * 0.0343 / 2.0;
}


int readSoundLevel() {
  if (!SOUND_SENSOR_ENABLED) {
    return 0;
  }

  return analogRead(SOUND_PIN);
}


void setup() {
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  if (SOUND_SENSOR_ENABLED) {
    pinMode(SOUND_PIN, INPUT);
  }

  analogReference(DEFAULT);
  Serial.begin(SERIAL_BAUD);
}


void loop() {
  const unsigned long nowMs = millis();
  if (nowMs - lastSampleMs < SAMPLE_INTERVAL_MS) {
    return;
  }
  lastSampleMs = nowMs;

  const float distanceCm = readDistanceCm();
  const int soundLevel = readSoundLevel();

  // controller.py expects exactly two numeric CSV fields.
  Serial.print(distanceCm, 2);
  Serial.print(',');
  Serial.println(soundLevel);
}
