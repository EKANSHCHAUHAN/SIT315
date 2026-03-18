// ---------------- Pin Definitions ----------------
#define PIR_PIN         2      // PIR motion sensor connected to pin 2 (interrupt pin)
#define BUTTON_PIN      8      // Push button connected to pin 8 (PCINT)

#define TRIG_PIN        6      // Ultrasonic trigger pin
#define ECHO_PIN        7      // Ultrasonic echo pin

#define LED_ALARM       3      // Alarm LED
#define LED_PIR         4      // PIR status LED
#define LED_ULTRASONIC  5      // Ultrasonic status LED

#define BUZZER_PIN      10     // Buzzer output pin
#define LDR_PIN         A0     // LDR (light sensor) analog pin

// ---------------- Interrupt Flags ----------------
volatile bool pirFlag = false;        // Set when PIR interrupt occurs
volatile bool buttonFlag = false;     // Set when button interrupt occurs
volatile bool timerFlag = false;      // Set every 1 second by Timer1
volatile uint8_t lastPortBState = 0;  // Stores last state of Port B (for PCINT comparison)

// ---------------- Runtime Variables ----------------
unsigned long lastUltrasonicRead = 0;         // Last time ultrasonic sensor was triggered
const unsigned long ultrasonicInterval = 250; // Read ultrasonic every 250 ms

unsigned long pirLastSeen = 0;                // Time when motion was last detected
const unsigned long pirActiveWindow = 5000;  // PIR stays active for 5 seconds

unsigned long buttonPressedSince = 0;         // Last button press time
const unsigned long buttonRecentWindow = 4000; // Button considered "recent" for 4 seconds

unsigned long lastButtonHandled = 0;          // Last debounce time
const unsigned long debounceMs = 50;          // Debounce delay (50 ms)

bool objectClose = false;     // True if object detected within threshold distance
float lastDistance = -1;      // Last measured distance from ultrasonic sensor

int LDR_THRESHOLD = 300;      // Threshold to detect darkness
bool alarmActive = false;     // Alarm state
bool userToggleState = false; // Manual toggle state via button

// ---------------- SETUP ----------------
void setup() {

  Serial.begin(9600);  // Initialize serial communication

  pinMode(PIR_PIN, INPUT);            // PIR sensor input
  pinMode(BUTTON_PIN, INPUT_PULLUP);  // Button with internal pull-up resistor

  pinMode(TRIG_PIN, OUTPUT);  // Ultrasonic trigger as output
  pinMode(ECHO_PIN, INPUT);   // Ultrasonic echo as input

  pinMode(LED_ALARM, OUTPUT);      // Alarm LED
  pinMode(LED_PIR, OUTPUT);        // PIR LED
  pinMode(LED_ULTRASONIC, OUTPUT); // Ultrasonic LED
  pinMode(BUZZER_PIN, OUTPUT);     // Buzzer output

  digitalWrite(LED_ALARM, LOW);       // Ensure LEDs are off at start
  digitalWrite(LED_PIR, LOW);
  digitalWrite(LED_ULTRASONIC, LOW);

  attachInterrupt(digitalPinToInterrupt(PIR_PIN), pirISR, RISING); // External interrupt for PIR

  setupPCINT();   // Setup pin-change interrupt for button
  setupTimer1();  // Setup timer interrupt

  Serial.println("=== FINAL DISTINCTION SYSTEM (NO LDR LED) ===");
}

// ---------------- External Interrupt ISR ----------------
void pirISR() {
  pirFlag = true; // Set flag when motion detected
}

// ---------------- PCINT Setup ----------------
void setupPCINT() {
  cli(); // Disable global interrupts

  PCICR |= (1 << PCIE0);  // Enable Pin Change Interrupt for Port B
  PCMSK0 |= (1 << PCINT0); // Enable PCINT for PB0 (Pin 8)

  lastPortBState = PINB; // Store initial state of Port B

  sei(); // Enable global interrupts
}

// ---------------- PCINT ISR ----------------
ISR(PCINT0_vect) {

  uint8_t currentState = PINB; // Read current port state
  uint8_t changed = currentState ^ lastPortBState; // Detect changed bits

  if (changed & (1 << PB0)) {  // Check if PB0 changed (button pin)
    if (!(currentState & (1 << PB0))) { // Detect falling edge (button pressed)
      buttonFlag = true; // Set button flag
    }
  }

  lastPortBState = currentState; // Update stored state
}

// ---------------- Timer1 Setup ----------------
void setupTimer1() {

  cli(); // Disable interrupts

  TCCR1A = 0; // Clear Timer1 control register A
  TCCR1B = 0; // Clear Timer1 control register B
  TCNT1  = 0; // Reset counter

  OCR1A = 15624; // Compare value for 1 second (16MHz / 1024)

  TCCR1B |= (1 << WGM12); // CTC mode (Clear Timer on Compare)
  TCCR1B |= (1 << CS12) | (1 << CS10); // Prescaler = 1024

  TIMSK1 |= (1 << OCIE1A); // Enable Timer1 compare interrupt

  sei(); // Enable interrupts
}

// ---------------- Timer ISR ----------------
ISR(TIMER1_COMPA_vect) {
  timerFlag = true; // Set flag every 1 second
}

// ---------------- MAIN LOOP ----------------
void loop() {

  handlePIR();         // Process PIR events
  handleButton();      // Process button events
  handleTimer();       // Process timer events
  handleUltrasonic();  // Read ultrasonic sensor
  evaluateAlarm();     // Evaluate alarm condition

  delay(1); // Small delay for stability
}

// ---------------- PIR Handling ----------------
void handlePIR() {

  if (pirFlag) {  // If interrupt triggered

    pirFlag = false;             // Reset flag
    pirLastSeen = millis();      // Record detection time

    digitalWrite(LED_PIR, HIGH); // Turn on PIR LED
    tone(BUZZER_PIN, 900, 120);  // Short beep

    Serial.println("[EVENT] Motion detected (External INT)");
  }

  // Keep LED ON for active window duration
  if (millis() - pirLastSeen < pirActiveWindow) {
    digitalWrite(LED_PIR, HIGH);
  } else {
    digitalWrite(LED_PIR, LOW);
  }
}

// ---------------- Button Handling ----------------
void handleButton() {

  if (!buttonFlag) return; // Exit if no button event

  unsigned long now = millis(); // Current time
  buttonFlag = false;           // Reset flag

  // Debounce check
  if (now - lastButtonHandled < debounceMs) return;
  lastButtonHandled = now;

  buttonPressedSince = now;        // Store press time
  userToggleState = !userToggleState; // Toggle user state

  tone(BUZZER_PIN, 1000, 80); // Beep

  Serial.println("[EVENT] Button Pressed (PCINT)");
}

// ---------------- Timer Handling ----------------
void handleTimer() {

  if (!timerFlag) return; // Run only if timer triggered

  timerFlag = false; // Reset flag

  int ldrValue = analogRead(LDR_PIN); // Read light level

  Serial.print("[TIMER] LDR: ");
  Serial.println(ldrValue);

  // If dark
  if (ldrValue < LDR_THRESHOLD) {
    tone(BUZZER_PIN, 800, 150); // Beep
    Serial.println("[ACTION] Dark detected");
  }
}

// ---------------- Ultrasonic ----------------
void handleUltrasonic() {

  if (millis() - lastUltrasonicRead < ultrasonicInterval) return; // Limit frequency

  lastUltrasonicRead = millis(); // Update timestamp

  // Send trigger pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure echo duration
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 20000);

  if (duration == 0) { // Timeout case
    objectClose = false;
    digitalWrite(LED_ULTRASONIC, LOW);
    return;
  }

  lastDistance = (duration * 0.034) / 2; // Convert to cm

  Serial.print("[ULTRA] Distance: ");
  Serial.println(lastDistance);

  // Check if object is close
  if (lastDistance < 20 && lastDistance > 0) {
    objectClose = true;
    digitalWrite(LED_ULTRASONIC, HIGH);
    tone(BUZZER_PIN, 1200, 80);
  } else {
    objectClose = false;
    digitalWrite(LED_ULTRASONIC, LOW);
  }
}

// ---------------- Alarm Logic ----------------
void evaluateAlarm() {

  bool pirActive = (millis() - pirLastSeen < pirActiveWindow); // PIR recently active
  bool buttonRecent = (millis() - buttonPressedSince < buttonRecentWindow); // Button recent

  bool newAlarm = pirActive && (buttonRecent || objectClose); // Alarm condition

  if (newAlarm && !alarmActive) {
    Serial.println("[ALARM] ACTIVATED");
    tone(BUZZER_PIN, 1500, 200);
  }

  if (!newAlarm && alarmActive) {
    Serial.println("[ALARM] CLEARED");
  }

  alarmActive = newAlarm; // Update state

  // Control alarm LED
  if (alarmActive)
    digitalWrite(LED_ALARM, HIGH);
  else
    digitalWrite(LED_ALARM, userToggleState ? HIGH : LOW); // Manual override
}
