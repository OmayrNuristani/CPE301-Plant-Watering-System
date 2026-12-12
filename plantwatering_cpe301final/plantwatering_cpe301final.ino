//Group 15: Omayr Nuristani
//CPE301 Final Project - smart plant watering system
#include <LiquidCrystal.h>
#include <DHT.h>
#include <RTClib.h>

//port A: OFF button = pin 22, RESET button = pin 23, relay = pin 24, buzzer = pin 25
volatile unsigned char* port_a = (unsigned char*) 0x22;
volatile unsigned char* ddr_a  = (unsigned char*) 0x21;
volatile unsigned char* pin_a  = (unsigned char*) 0x20;

//state LEDs: pin 30(red), 31(green), 32(white), 33(yellow)
volatile unsigned char* port_c = (unsigned char*) 0x28;
volatile unsigned char* ddr_c  = (unsigned char*) 0x27;

//ON button: pin 2 (interrupt pin)
volatile unsigned char* port_e = (unsigned char*) 0x2E;
volatile unsigned char* ddr_e  = (unsigned char*) 0x2D;

//UART0
volatile unsigned char* myUCSR0A = (unsigned char*) 0xC0;
volatile unsigned char* myUCSR0B = (unsigned char*) 0xC1;
volatile unsigned char* myUCSR0C = (unsigned char*) 0xC2;
volatile unsigned int*  myUBRR0  = (unsigned int*)  0xC4;
volatile unsigned char* myUDR0   = (unsigned char*) 0xC6;

//ADC
volatile unsigned char* my_ADMUX  = (unsigned char*) 0x7C;
volatile unsigned char* my_ADCSRB = (unsigned char*) 0x7B;
volatile unsigned char* my_ADCSRA = (unsigned char*) 0x7A;
volatile unsigned int*  my_ADC_DATA = (unsigned int*) 0x78;

LiquidCrystal lcd(11, 12, 4, 5, 6, 7);   // RS, EN, D4, D5, D6, D7
DHT dht(26, DHT11);                      //pin 26
RTC_DS1307 rtc;

const int OFF_STATE = 0;
const int IDLE_STATE = 1;
const int ACTIVE_STATE = 2;
const int ERROR_STATE = 3;

//LED mask and name for each state
const unsigned char ledMask[4] = {0x80, 0x40, 0x20, 0x10};
const char* stateName[4] = {"System OFF", "IDLE", "ACTIVE", "ERROR"};

//soil sensor (higher reading = drier)
const unsigned int SOIL_DRY = 390;        // at or above: dry
const unsigned int SOIL_WET = 320;        // at or below: wet enough
const unsigned int SOIL_BAD_LOW = 30;     // below: sensor fault
const unsigned int SOIL_BAD_HIGH = 950;   // above: sensor fault

//water level sensor
const unsigned int WATER_LOW = 400;       // below: low water

//holds off watering when too hot or humid
const int TEMP_TOO_HOT = 90;              // degrees F
const int HUMID_TOO_HIGH = 80;            // percent
const int DHT_MAX_FAILS = 3;              //failed reads before ERROR
const int DHT_BAD_TEMP = 0;               //no valid reading

//true if the module turns on when its pin is LOW
const bool RELAY_ACTIVE_LOW = true;
const bool BUZZER_ACTIVE_LOW = false;

//times in milliseconds
const unsigned long MAX_RUN_TIME = 10000;       // longest relay on time
const unsigned long SOAK_TIME = 10000;          // wait between waterings
const unsigned long DISPLAY_INTERVAL = 60000;   // LCD and log update
const unsigned long DHT_INTERVAL = 10000;       // DHT11 read
const unsigned long BEEP_PERIOD = 5000;         // time between beeps
const unsigned long BEEP_LENGTH = 200;          // length of each beep

//variables
volatile int state = OFF_STATE;
volatile bool startFlag = false;          // set by the ON button ISR

unsigned int soilValue = 0;
unsigned int waterValue = 0;
int tempF = 0;
int humidity = 0;
bool waterLow = false;
bool weatherHold = false;                 // too hot or humid to water
bool dhtError = false;                    // true = DHT11 error, false = soil error
int dhtFails = 0;                         // consecutive failed reads
bool rtcOk = false;
bool relayIsOn = false;
bool soaking = false;                     // waiting after watering
bool displayNeeded = false;               // LCD redraw

unsigned long activeStart = 0;
unsigned long soakStart = 0;
unsigned long lastDisplay = 0;
unsigned long lastDht = 0;
unsigned long lastPress = 0;
bool lastOff = false;
bool lastReset = false;

//setup / loop
void setup() {
  //buttons: inputs with pull-ups
  *ddr_e &= ~(1 << 4);
  *port_e |= (1 << 4);
  *ddr_a &= ~0x03;
  *port_a |= 0x03;
  *ddr_c |= 0xF0;
  //relay and buzzer start OFF, then become outputs
  setRelay(false);
  setBuzzer(false);
  *ddr_a |= 0x0C;
  U0init();
  adc_init();
  lcd.begin(16, 2);
  dht.begin();
  rtcOk = rtc.begin();
  if (rtcOk && !rtc.isrunning()) {      // set the clock if it was never set
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
  setState(OFF_STATE);
  attachInterrupt(digitalPinToInterrupt(2), onButtonISR, FALLING);
}

void loop() {
  checkStartFlag();
  if (state != OFF_STATE) {
    waterValue = adc_read_avg(1);       // A1
    checkWater();
    readDht();
    checkWeather();
    if (state != ERROR_STATE) {         // soil is skipped in ERROR
      soilValue = adc_read_avg(0);      // A0
      updateState();
    }
    if (displayNeeded || millis() - lastDisplay >= DISPLAY_INTERVAL) {
      updateDisplay();
    }
  }
  updateBuzzer();                       // runs in every state
  checkButtons();
}

//state logic
//changes states based on sensor values
void updateState() {
  bool soilBad = (soilValue < SOIL_BAD_LOW || soilValue > SOIL_BAD_HIGH);
  bool dhtBad = (dhtFails >= DHT_MAX_FAILS || tempF == DHT_BAD_TEMP);
  bool soakDone = (!soaking || millis() - soakStart >= SOAK_TIME);
  bool timeUp = (millis() - activeStart >= MAX_RUN_TIME);

  if (soilBad) {
    logEvent("ERROR: soil sensor reading out of range");
    dhtError = false;
    setState(ERROR_STATE);
  } else if (dhtBad) {
    logEvent("ERROR: DHT11 sensor not giving readings");
    dhtError = true;
    setState(ERROR_STATE);
  } else if (state == IDLE_STATE && soilValue >= SOIL_DRY && !waterLow && !weatherHold && soakDone) {
    setState(ACTIVE_STATE);
  } else if (state == ACTIVE_STATE && (soilValue <= SOIL_WET || waterLow || timeUp)) {
    setState(IDLE_STATE);
  }
}

//all state changes go through here
void setState(int newState) {
  int oldState = state;
  state = newState;

  //start the soak wait after watering
  soaking = (oldState == ACTIVE_STATE && newState == IDLE_STATE);
  if (soaking) {
    soakStart = millis();
  }
  if (newState == ACTIVE_STATE) {
    activeStart = millis();
  }
  if (oldState == OFF_STATE || oldState == ERROR_STATE) {
    lastDht = millis() - DHT_INTERVAL;  // force a fresh DHT11 read
    dhtFails = 0;
  }

  logTime();
  printString("State: ");
  printString(stateName[state]);
  U0putchar('\n');

  setRelay(newState == ACTIVE_STATE);   // on in ACTIVE only

  *port_c &= ~0xF0;
  *port_c |= ledMask[state];

  if (state == OFF_STATE) {
    lcd.clear();
    lcd.print("System OFF");
    displayNeeded = false;
  } else {
    displayNeeded = true;               // drawn after the sensors are read
  }
}

//buttons
//ON button interrupt, only used in OFF
void onButtonISR() {
  if (state == OFF_STATE) {
    startFlag = true;
  }
}

void checkStartFlag() {
  if (startFlag) {
    startFlag = false;
    setState(IDLE_STATE);
    lastPress = millis();
  }
}

//OFF and RESET buttons (pressed = LOW)
void checkButtons() {
  bool offPressed   = !(*pin_a & (1 << 0));
  bool resetPressed = !(*pin_a & (1 << 1));

  //detect a new press
  bool offEdge   = offPressed && !lastOff;
  bool resetEdge = resetPressed && !lastReset;
  lastOff = offPressed;
  lastReset = resetPressed;

  if (state == OFF_STATE || millis() - lastPress < 200) {
    return;                             // ignore presses in OFF or during button bounce
  }
  if (offEdge) {
    lastPress = millis();
    setState(OFF_STATE);
  } else if (resetEdge) {
    lastPress = millis();
    setState(IDLE_STATE);
  }
}

//sensors
void checkWater() {
  bool nowLow = (waterValue < WATER_LOW);
  if (nowLow != waterLow) {
    waterLow = nowLow;
    displayNeeded = true;
    logEvent(waterLow ? "Refill water" : "Water OK");
  }
}

//holds off new watering
void checkWeather() {
  bool nowHold = (tempF >= TEMP_TOO_HOT || humidity > HUMID_TOO_HIGH);
  if (nowHold != weatherHold) {
    weatherHold = nowHold;
    logEvent(weatherHold ? "Too hot/humid: watering on hold" : "Weather OK: watering allowed");
  }
}

//keeps the old values if a read fails
void readDht() {
  if (millis() - lastDht < DHT_INTERVAL) {
    return;
  }
  lastDht = millis();

  float t = dht.readTemperature(true);  // Fahrenheit
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    dhtFails++;
  } else {
    dhtFails = 0;
    tempF = (int)(t + 0.5);
    humidity = (int)(h + 0.5);
  }
}

//outputs
//sets the relay pin and logs changes
void setRelay(bool on) {
  bool pinHigh = RELAY_ACTIVE_LOW ? !on : on;
  if (pinHigh) {
    *port_a |= (1 << 2);
  } else {
    *port_a &= ~(1 << 2);
  }
  if (on != relayIsOn) {
    relayIsOn = on;
    logEvent(on ? "Relay ON" : "Relay OFF");
  }
}

void setBuzzer(bool on) {
  bool pinHigh = BUZZER_ACTIVE_LOW ? !on : on;
  if (pinHigh) {
    *port_a |= (1 << 3);
  } else {
    *port_a &= ~(1 << 3);
  }
}

//beeps for low water or ERROR
void updateBuzzer() {
  bool wanted = (state == ERROR_STATE) || (state != OFF_STATE && waterLow);
  if (wanted && millis() % BEEP_PERIOD < BEEP_LENGTH) {
    setBuzzer(true);
  } else {
    setBuzzer(false);
  }
}

//line 1: state and air readings (or the failed sensor)
//line 2: sensor values (or "Sensor Fault")
void updateDisplay() {
  lastDisplay = millis();
  displayNeeded = false;

  lcd.clear();
  if (state == ERROR_STATE) {
    lcd.print(dhtError ? "ERROR DHT" : "ERROR SOIL");
  } else {
    lcd.print(stateName[state]);
    lcd.setCursor(7, 0);
    lcd.print(tempF);
    lcd.print("F ");
    lcd.print(humidity);
    lcd.print("%");
  }

  lcd.setCursor(0, 1);
  if (state == ERROR_STATE) {
    lcd.print("Sensor Fault");
  } else {
    lcd.print("S: ");
    lcd.print(soilValue);
    lcd.print("; W: ");
    lcd.print(waterValue);
  }

  logReadings();
}

//logging (RTC time stamp + Serial Monitor)
//two-digit number
void printTwo(int n) {
  U0putchar('0' + n / 10);
  U0putchar('0' + n % 10);
}

//time stamp
void logTime() {
  if (!rtcOk) {
    printString("[no RTC] ");
    return;
  }
  DateTime now = rtc.now();
  U0putchar('[');
  printNumber(now.year());
  U0putchar('-');
  printTwo(now.month());
  U0putchar('-');
  printTwo(now.day());
  U0putchar(' ');
  printTwo(now.hour());
  U0putchar(':');
  printTwo(now.minute());
  U0putchar(':');
  printTwo(now.second());
  printString("] ");
}

void logEvent(const char* text) {
  logTime();
  printString(text);
  U0putchar('\n');
}

void logReadings() {
  logTime();
  printString("Soil: ");
  printNumber(soilValue);
  printString("  Water: ");
  printNumber(waterValue);
  printString("  Temp: ");
  printNumber(tempF);
  printString("F  Hum: ");
  printNumber(humidity);
  printString("%\n");
}

//ADC
//ADC setup
void adc_init() {
  *my_ADCSRA = 0x87;
  *my_ADCSRB = 0x00;
  *my_ADMUX  = 0x40;
}

//reads one channel
unsigned int adc_read(unsigned char channel) {
  *my_ADMUX = 0x40 | channel;
  *my_ADCSRA |= 0x40;                   // start conversion
  while ((*my_ADCSRA & 0x40) != 0);     // wait until done
  return *my_ADC_DATA;
}

//averages several reads
unsigned int adc_read_avg(unsigned char channel) {
  adc_read(channel);
  unsigned int sum = 0;
  for (int i = 0; i < 4; i++) {
    sum += adc_read(channel);
  }
  return sum / 4;
}

//UART0
void U0init() {
  *myUCSR0B = 0x08;
  *myUCSR0C = 0x06;
  *myUBRR0  = 103;
}

void U0putchar(unsigned char c) {
  while ((*myUCSR0A & 0x20) == 0);      // wait until ready
  *myUDR0 = c;
}

void printString(const char* text) {
  int i = 0;
  while (text[i] != '\0') {
    U0putchar(text[i]);
    i++;
  }
}

void printNumber(unsigned int num) {
  if (num >= 1000) U0putchar('0' + num / 1000);
  if (num >= 100)  U0putchar('0' + (num / 100) % 10);
  if (num >= 10)   U0putchar('0' + (num / 10) % 10);
  U0putchar('0' + num % 10);
}