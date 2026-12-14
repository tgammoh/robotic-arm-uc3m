// Base motor keyboard jog: ESP32 + TB6612FNG (driver 1, channel A)
const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;
const int STBY = 4;

const int PWM_FREQ = 20000;   // 20 kHz, silent
const int PWM_BITS = 8;       // duty range 0..255

int duty = 70;                // start low (about 27 percent)
const int DUTY_MIN = 20;
const int DUTY_MAX = 255;
const int DUTY_STEP = 10;

const unsigned long TIMEOUT_MS = 250;   // failsafe: stop if no command arrives
unsigned long lastCmd = 0;
char state = 'S';             // 'L', 'R' or 'S'

void pwmWrite(int v) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWMA, v);
#else
  ledcWrite(0, v);
#endif
}

void applyMotor() {
  if (state == 'L') {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    pwmWrite(duty);
  } else if (state == 'R') {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    pwmWrite(duty);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    pwmWrite(0);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PWMA, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PWMA, 0);
#endif
  digitalWrite(STBY, HIGH);   // driver enabled
  applyMotor();
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'L' || c == 'R' || c == 'S') {
      state = c;
      lastCmd = millis();
      applyMotor();
    } else if (c == '+') {
      duty = min(duty + DUTY_STEP, DUTY_MAX);
      applyMotor();
      Serial.printf("duty %d/255\n", duty);
    } else if (c == '-') {
      duty = max(duty - DUTY_STEP, DUTY_MIN);
      applyMotor();
      Serial.printf("duty %d/255\n", duty);
    }
  }
  if (state != 'S' && millis() - lastCmd > TIMEOUT_MS) {
    state = 'S';
    applyMotor();
  }
}
