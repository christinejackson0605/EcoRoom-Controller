//=====================================================================
//  Room controller - Serial version (Arduino Mega 2560)
//
//  Same behaviour as the register/UART version, but written with the
//  Arduino functions: Serial, pinMode/digitalWrite/analogWrite, analogRead,
//  pulseIn, millis/delay. Logging goes out through Serial at 9600 baud.
//
//  States : OFF (white LED), IDLE (yellow), ACTIVE (green), ERROR (red)
//  Test   : send 'e' in the Serial Monitor to force the ERROR state (RESET clears it)
//=====================================================================
#include<DHT.h>
#include<Wire.h>
#include "RTClib.h"
#include <LiquidCrystal.h>

#define DHT_PIN 3
#define DHT_TYPE DHT11

//State Indication on LEDS
const int WHITE_LED = 52;                                  //OFF LED
const int YELLOW_LED = 53;                                 //Idle LED
const int GREEN_LED = 50;                                  //ACTIVE LED
const int RED_LED = 51;                                    //ERROR LED

//Button
const int ON_BUTTON = 2;                                   //Turns the system ON
const int OFF_BUTTON = 18;                                 //Turns the system OFF
const int RESET_BUTTON = 19;                               //Resets the system

//System states (drive the status LEDs, the state log and the LCD)
const int ST_NONE = 0;                                     //before the first loop
const int ST_OFF = 1;
const int ST_IDLE = 2;
const int ST_ACTIVE = 3;
const int ST_ERROR = 4;
int currentState = ST_NONE;

//Button state
bool systemEnabled = true;                                 //starts in IDLE at power-up; only the OFF button turns it off
bool systemError = false;                                  //set when a sensor fault is detected
const char* errorReason = "";                              //what caused the fault (for the log)
volatile bool onFlag = false;
volatile bool offFlag = false;
volatile bool resetFlag = false;

RTC_DS1307 rtc;

const int LED_PIN = 9;
const int Photo_PIN = A0;
const int THRESHOLD = 600;

const int EN_PIN = 4;                                      //Enable(speed)
const int IN1_PIN = 5;                                     //Direction
const int IN2_PIN = 6;                                     //Direction

//Ultrasonic
const int TRIG_PIN = 7;
const int ECHO_PIN = 8;

//LCD pins
const int LCD_RS = 22;
const int LCD_E = 23;
const int LCD_D4 = 24;
const int LCD_D5 = 25;
const int LCD_D6 = 26;
const int LCD_D7 = 27;

//Thresholds
const int TEMP_ON = 70;                                    //degree F - fan turns on above this
const int TEMP_OFF = 68;                                   //degree F - fan turns off below this
const int FAN_SPEED = 180;                                 //255, capped for 5V motor
const int OCCUPIED_CM = 150;                               //Within this distance is occupied
const int NEAR_CM = 5;
const int HUMIDITY_HIGH = 60;                              //%RH, fan on above this
const int HUMIDITY_LOW = 57;                               //%RH, fan off below this (hysteresis)
const int MIN_BRIGHTNESS = 80;                             //0-255, lowest LED level when it is on

//Fault detection (ERROR state)
const int FAULT_LIMIT = 3;                                 //consecutive bad readings before ERROR
const float TEMP_MIN_VALID = 32.0;                         //degree F - DHT11 rated range is 0-50 C
const float TEMP_MAX_VALID = 122.0;
const int ADC_MIN_VALID = 2;                               //light reading stuck at the rails = open/shorted sensor
const int ADC_MAX_VALID = 1021;
const unsigned long STUCK_TIMEOUT_MS = 60000UL;            //light reading never changes this long = sensor dead
int dhtFailCount = 0;
int adcBadCount = 0;
int lastLight = -1;
unsigned long lastLightChange = 0;

//Schedule window(24-Hour format)
const int LIGHTS_ON_HOUR = 19;                             //7:00PM
const int LIGHTS_ON_MIN = 0;
const int LIGHTS_OFF_HOUR = 23;                            //11:00PM
const int LIGHTS_OFF_MIN = 0;

DHT dht(DHT_PIN, DHT_TYPE);
LiquidCrystal lcd( LCD_RS, LCD_E, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
bool fanOn = false;
bool ledLogged = false;                                    //last LED state written to the log
bool fanLogged = false;                                    //last fan state written to the log

//A real button press is still LOW a moment later; a noise spike (e.g. from the motor) is not
bool pressConfirmed(int pin){
  delayMicroseconds(2000);
  return digitalRead(pin) == LOW;
}

//ISRs: setting the flags - stated above
void onButtonISR() {
  static unsigned long last = 0;
  if (millis() - last > 50 && pressConfirmed(ON_BUTTON)) {
    onFlag = true; last = millis();
  }
}
void offButtonISR() {
  static unsigned long last = 0;
  if (millis() - last > 50 && pressConfirmed(OFF_BUTTON)) {
    offFlag = true; last = millis();
  }
}
void resetButtonISR() {
  static unsigned long last = 0;
  if (millis() - last > 50 && pressConfirmed(RESET_BUTTON)) {
    resetFlag = true; last = millis();
  }
}

long readDistanceCM(){
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);          //30ms timeout
  if(duration == 0) return 999;
  return duration / 58;                                    //converts micro to centimeters
}

bool scheduleAllowsLighting (){
  DateTime now = rtc.now();
  int currentMinutes = now.hour() * 60 + now.minute();
  int onMinutes = LIGHTS_ON_HOUR * 60 + LIGHTS_ON_MIN;
  int offMinutes = LIGHTS_OFF_HOUR * 60 + LIGHTS_OFF_MIN;

  //Past midnight
  if (onMinutes <= offMinutes) {
    return (currentMinutes >= onMinutes && currentMinutes < offMinutes);
  }else {
    return (currentMinutes >= onMinutes || currentMinutes < offMinutes);
  }
}

//---------- logging helpers ----------
//Reads the RTC and rejects corrupted reads (e.g. I2C noise when the motor switches).
//Retries up to 3 times, then falls back to the last good time instead of logging garbage.
bool timeValid(const DateTime& t){
  return t.year() >= 2020 && t.year() <= 2099 &&
         t.month() >= 1 && t.month() <= 12 &&
         t.day() >= 1 && t.day() <= 31 &&
         t.hour() < 24 && t.minute() < 60 && t.second() < 60;
}

DateTime getTime(){
  static DateTime lastGoodTime;
  for(int i = 0; i < 3; i++){
    DateTime t = rtc.now();
    if(timeValid(t)){
      lastGoodTime = t;
      return t;
    }
  }
  return lastGoodTime;
}

void print2(int v){
  if(v < 10) Serial.print("0");
  Serial.print(v);
}

void printTimestamp(){
  DateTime t = getTime();
  Serial.print("[");
  Serial.print(t.year());
  Serial.print("-");
  print2(t.month());
  Serial.print("-");
  print2(t.day());
  Serial.print(" ");
  print2(t.hour());
  Serial.print(":");
  print2(t.minute());
  Serial.print(":");
  print2(t.second());
  Serial.print("]");
}

const char* stateName(int s){
  switch(s){
    case ST_OFF:    return "OFF";
    case ST_IDLE:   return "IDLE";
    case ST_ACTIVE: return "ACTIVE";
    case ST_ERROR:  return "ERROR";
  }
  return "?";
}

//One LED per state: white = OFF, yellow = IDLE, green = ACTIVE, red = ERROR
void updateStatusLEDs(int s){
  digitalWrite(WHITE_LED,  s == ST_OFF    ? HIGH : LOW);
  digitalWrite(YELLOW_LED, s == ST_IDLE   ? HIGH : LOW);
  digitalWrite(GREEN_LED,  s == ST_ACTIVE ? HIGH : LOW);
  digitalWrite(RED_LED,    s == ST_ERROR  ? HIGH : LOW);
}

//Switches state, updates the status LED and logs the entry with a timestamp (only when the state changes)
void changeState(int s){
  if(s == currentState) return;
  currentState = s;
  updateStatusLEDs(s);

  printTimestamp();
  Serial.print(" STATE -> ");
  Serial.print(stateName(s));
  if(s == ST_ERROR){
    Serial.print(" (");
    Serial.print(errorReason);
    Serial.print(") - press RESET");
  }
  Serial.println();
}

//Logs an actuator ON/OFF event with a timestamp, only when its state actually changes
void logActuators(bool led, bool fan){
  if(led != ledLogged){
    ledLogged = led;
    printTimestamp();
    Serial.println(led ? " ACTUATOR Room LED -> ON" : " ACTUATOR Room LED -> OFF");
  }
  if(fan != fanLogged){
    fanLogged = fan;
    printTimestamp();
    Serial.println(fan ? " ACTUATOR Fan -> ON" : " ACTUATOR Fan -> OFF");
  }
}

//---------- safe state / fault helpers ----------
void stopActuators(){
  analogWrite(LED_PIN, 0);                                 //room LED off
  analogWrite(EN_PIN, 0);                                  //fan off
  digitalWrite(IN1_PIN, HIGH);                             //forward direction for next start
  digitalWrite(IN2_PIN, LOW);
  fanOn = false;
  logActuators(false, false);                              //log the actuators turning OFF
}

void resetFaultTracking(){
  dhtFailCount = 0;
  adcBadCount = 0;
  lastLight = -1;
  lastLightChange = millis();
}

//Actuators off immediately, red LED, log with timestamp. System stays here until RESET.
void enterError(const char* reason){
  systemError = true;
  errorReason = reason;
  stopActuators();
  changeState(ST_ERROR);
}

void handleButtons(){
  if(onFlag){                                              //ISR fired: ON button was pressed
    onFlag = false;                                        //clear the flag so this runs only once per press
    systemEnabled = true;                                  //enable the system; sensors and actuators resume
    printTimestamp();
    Serial.println(" EVENT: ON button pressed");
  }

  if(offFlag){                                             //ISR fired: OFF button was pressed
    offFlag = false;
    systemEnabled = false;                                 //loop() will show the OFF state
    printTimestamp();
    Serial.println(" EVENT: OFF button pressed");
    stopActuators();
    lcd.clear();                                           //wipe the LCD so the next loop() redraws it
  }

  if(resetFlag){                                           //ISR fired: RESET button was pressed
    resetFlag = false;

    systemError = false;                                   //clear the fault
    printTimestamp();
    Serial.println(" EVENT: RESET button pressed");
    errorReason = "";
    stopActuators();
    resetFaultTracking();
    systemEnabled = true;                                  //enabled + actuators off = IDLE

    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("Status: Idle    ");                         //16 chars
    lcd.setCursor(0,1);
    lcd.print("System reset    ");                         //16 chars

    changeState(ST_IDLE);                                  //yellow LED right away, logged with timestamp
    delay(1000);
  }
}

void setup() {
  Serial.begin(9600);
  dht.begin ();

  //Status Indication
  pinMode(WHITE_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);

  //Button
  pinMode(ON_BUTTON, INPUT_PULLUP);
  pinMode(OFF_BUTTON, INPUT_PULLUP);
  pinMode(RESET_BUTTON, INPUT_PULLUP);

  //Interrupts
  attachInterrupt(digitalPinToInterrupt(ON_BUTTON), onButtonISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(OFF_BUTTON), offButtonISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(RESET_BUTTON), resetButtonISR, FALLING);

  //LED BRIGHTNESS
  pinMode(LED_PIN,OUTPUT);

  //Fan & Temperature
  pinMode(EN_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);

  //Motor direction (forward)
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);

  analogWrite(EN_PIN, 0);                                  //fan off at start

  //Ultrasonic
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  //LCD
  lcd.begin(16,2);

  //RTC
  if(!rtc.begin()){
    Serial.println("Couldn't find RTC");
    while(1);
  }

  if(!rtc.isrunning()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
}

void loop() {
  handleButtons ();

  //Test command: send 'e' from the Serial Monitor to force the ERROR state (RESET clears it)
  while(Serial.available()){
    char c = Serial.read();
    if((c == 'e' || c == 'E') && systemEnabled && !systemError){
      printTimestamp();
      Serial.println(" EVENT: manual error test (serial 'e')");
      enterError("Manual test command");
    }
  }

  //---------- ERROR: actuators off, red LED, stays here until RESET ----------
  if(systemError){
    stopActuators();
    changeState(ST_ERROR);

    lcd.setCursor(0,0);
    lcd.print("ERROR:          ");
    lcd.setCursor(0,1);
    if((millis() / 2000) % 2 == 0) lcd.print("Sensor Fault    ");
    else                           lcd.print("Press RESET     ");

    delay(500);
    return;
  }

  //---------- OFF ----------
  if(!systemEnabled){
    stopActuators();
    resetFaultTracking();                                  //so a long OFF period can't look like a stuck sensor
    changeState(ST_OFF);

    lcd.setCursor(0,0);
    lcd.print("Status: OFF     ");                         //padded to overwrite leftovers
    lcd.setCursor(0,1);
    lcd.print("System disabled ");

    delay(500);
    return;
  }

  //---------- Read sensors ----------
  int lightlevel = analogRead(Photo_PIN);                  //0 = dark, 1023 = bright
  float temp = dht.readTemperature (true);                 //degree F
  float humidity = dht.readHumidity ();
  long dist = readDistanceCM();

  //---------- Fault checks ----------
  //DHT11: no data (disconnected), checksum failure (corrupted) or impossible values
  bool dhtBad = isnan(temp) || isnan(humidity) ||
                temp < TEMP_MIN_VALID || temp > TEMP_MAX_VALID ||
                humidity < 0 || humidity > 100;
  if(dhtBad){
    dhtFailCount++;
    printTimestamp();
    Serial.println(" DHT read invalid");
    if(dhtFailCount >= FAULT_LIMIT){
      enterError("DHT11 no/invalid data");
      return;
    }
    delay(1000);                                           //skip this cycle, don't act on bad data
    return;
  }
  dhtFailCount = 0;

  //Light sensor: ADC reading outside the expected range (open or shorted sensor)
  if(lightlevel < ADC_MIN_VALID || lightlevel > ADC_MAX_VALID){
    adcBadCount++;
    printTimestamp();
    Serial.print(" Light ADC out of range: ");
    Serial.println(lightlevel);
    if(adcBadCount >= FAULT_LIMIT){
      enterError("Light sensor out of range");
      return;
    }
  }else{
    adcBadCount = 0;
  }

  //Light sensor: no variation for an extended time
  if(lightlevel != lastLight){
    lastLight = lightlevel;
    lastLightChange = millis();
  }else if(millis() - lastLightChange > STUCK_TIMEOUT_MS){
    enterError("Light sensor not changing");
    return;
  }

  //---------- Conditions ----------
  DateTime now = getTime();
  bool roomOccupied = (dist > NEAR_CM && dist < OCCUPIED_CM);        //from ultrasonic

  int brightness = map(lightlevel, 0, 1023, 255, 0);       //darker = brighter LED
  brightness = constrain(brightness, 0, 255);

  bool roomDark = lightlevel < THRESHOLD;                  //low reading = dark

  //---------- Actuators ----------
  //LED on only when someone is within range AND the room is dark; bright light turns it off
  bool lightOn = roomOccupied && roomDark;
  if(lightOn){
    analogWrite(LED_PIN, max(brightness, MIN_BRIGHTNESS)); //darker room = brighter LED
  }else{
    analogWrite(LED_PIN, 0);
  }

  //Fan: needs presence (distance in range) AND temperature or humidity over its threshold (with hysteresis)
  if(fanOn && (!roomOccupied || (temp < TEMP_OFF && humidity < HUMIDITY_LOW))){
    fanOn = false;                                         //room empty, or both readings back in the safe range
  }else if(!fanOn && roomOccupied && (temp > TEMP_ON || humidity > HUMIDITY_HIGH)){
    fanOn = true;                                          //someone in range AND a threshold exceeded: turn on automatically
  }

  analogWrite(EN_PIN, fanOn ? FAN_SPEED : 0 );

  logActuators(lightOn, fanOn);                            //log LED / fan ON-OFF changes

  //---------- State: ACTIVE while any actuator is on, IDLE when both are off ----------
  changeState((fanOn || lightOn) ? ST_ACTIVE : ST_IDLE);
  const char* status = (currentState == ST_ACTIVE) ? "Active" : "Idle";

  //LCD row 1: status
  lcd.setCursor(0,0);
  lcd.print("Status: ");
  lcd.print(status);
  lcd.print("      ");                                      //clear leftover characters

  //LCD row 2 rotates every 3 s: page 0 = temp/humidity, page 1 = light/distance, page 2 = date/time
  int page = (millis() / 3000) % 3;
  lcd.setCursor(0,1);
  lcd.print("                ");                              //blank the row so pages don't leave leftovers
  lcd.setCursor(0,1);
  if(page == 0){
    lcd.print("T:");
    lcd.print((int)temp);
    lcd.print("F H:");
    lcd.print((int)humidity);
    lcd.print("%");
  }else if(page == 1){
    lcd.print("Lt:");
    lcd.print(lightlevel);
    lcd.print(" D:");
    lcd.print(dist);
    lcd.print("cm");
  }else{
    lcd.print(now.month());
    lcd.print("/");
    lcd.print(now.day());
    lcd.print("/");
    lcd.print(now.year() - 2000);
    lcd.print(" ");
    if(now.hour() < 10) lcd.print("0");
    lcd.print(now.hour());
    lcd.print(":");
    if(now.minute() < 10) lcd.print("0");
    lcd.print(now.minute());
  }

  //---------- Serial log: one timestamped line per reading ----------
  printTimestamp();
  Serial.print(" State: ");
  Serial.print(stateName(currentState));
  Serial.print(" Light: ");
  Serial.print(lightlevel);
  Serial.print(" Dark: ");
  Serial.print(roomDark ? "Y" : "N");
  Serial.print(" Temp: ");
  Serial.print(temp, 1);
  Serial.print(" F Hum: ");
  Serial.print(humidity, 1);
  Serial.print(" % Dist: ");
  Serial.print(dist);
  Serial.print(" cm Occupied: ");
  Serial.print(roomOccupied ? "YES" : "NO");
  Serial.print(" Fan: ");
  Serial.print(fanOn ? "ON" : "OFF");
  Serial.print(" LED: ");
  Serial.println(lightOn ? "ON" : "OFF");

  delay(1000);                                             //Pause before reading again
}
