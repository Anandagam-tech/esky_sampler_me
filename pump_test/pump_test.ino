// Pump test: runs the peristaltic pump forward for 5 seconds, once,
// and prints the Hall sensor reading so you can see whether the shaft turns.
// Uses the same pins as esky_sampler_me.ino. Press reset to run it again.

#define PUMP_REV_PIN    2
#define PUMP_FWD_PIN    3
#define SPEED           13    // L298N ENA (PWM)
#define SWA             67    // switched 3V3 supply for the Hall sensor
#define HALL_SENSOR_PIN A9
#define RUN_MS          5000

void setup() {
  Serial.begin(9600);
  pinMode(PUMP_FWD_PIN, OUTPUT);
  pinMode(PUMP_REV_PIN, OUTPUT);
  pinMode(SPEED, OUTPUT);
  pinMode(SWA, OUTPUT);
  pinMode(HALL_SENSOR_PIN, INPUT);
  digitalWrite(PUMP_FWD_PIN, LOW);
  digitalWrite(PUMP_REV_PIN, LOW);

  delay(2000);
  Serial.println(F("Pump forward for 5 s"));

  digitalWrite(SWA, HIGH);
  analogWrite(SPEED, 255);
  digitalWrite(PUMP_FWD_PIN, HIGH);

  // A turning pump makes the reading swing up and down once per revolution.
  // 512 means no magnet near the sensor.
  unsigned long start = millis();
  while (millis() - start < RUN_MS) {
    Serial.print(millis() - start);
    Serial.print(F(" ms  hall "));
    Serial.println(analogRead(HALL_SENSOR_PIN));
    delay(50);
  }

  digitalWrite(PUMP_FWD_PIN, LOW);
  analogWrite(SPEED, 0);
  digitalWrite(SWA, LOW);
  Serial.println(F("Done. Press reset to run again."));
}

void loop() {}
