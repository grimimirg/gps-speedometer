#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BMP280.h>
#include <SimpleKalmanFilter.h>

// --- DISPLAY CONFIG ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

#define SDA 20
#define SCL 21

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// --- GPS CONFIG ---
TinyGPSPlus gps;
HardwareSerial serialGPS(2);

#define RX 48
#define GPS_BAUD 9600

#define LINE_HEIGHT 10

// --- BAROMETRO CONFIG ---
#define BARO_SDA 35
#define BARO_SCL 36

#define STATIC_QNH 1013.25 //USA standard pressure value in hPa at sea level
float DYNAMIC_QNH = 0;

TwoWire barometerBus = TwoWire(1); // Keeping Display and Barometer busses separate
Adafruit_BMP280 bmp(&barometerBus);

float baroAltitude = 0;
float baroPressure = 0;

// --- KALMAN FILTER CONFIG ---
SimpleKalmanFilter kalmanAltitude(2, 2, 0.01);
float gpsAltitude = 0;
float fusedAltitude = 0;

unsigned long lastGPSUpdate = 0;

// Time lapse for corrections
const unsigned long gpsUpdateInterval = 5000;

int currentLine = 0;
bool acqSignal = false;

// --- SPEED ---
double prevLat = 0.0;
double prevLon = 0.0;

long prevTime = 0;

// --- DISPLAY UTILS ---
void clearDisplay() {
  display.clearDisplay();
}

void printLine(const String& text, int line, int size = 1) {
  display.setCursor(0, line * LINE_HEIGHT * size);
  display.setTextSize(size);
  display.setTextColor(SSD1306_WHITE);
  display.println(text);
}

void refreshDisplay() {
  display.display();
}

void clearLog() {
  display.clearDisplay();
  currentLine = 0;
}

void logLine(const String& text, int size = 1) {
  display.setCursor(0, currentLine * LINE_HEIGHT * size);
  display.setTextSize(size);
  display.setTextColor(SSD1306_WHITE);
  display.println(text);
  display.display();
  currentLine++;
}

void printCoordinates() {
  if (gps.location.isValid()) {
    printLine("Lat: " + String(gps.location.lat(), 6), 0);
    printLine("Lon: " + String(gps.location.lng(), 6), 1);
  } else {
    printLine("Lat: ON HOLD...", 0);
    printLine("Lon: ON HOLD...", 1);
  }
}

float calculateDynamicQNH(float pressure, float altitude) {
  return pressure / pow(1.0 - (altitude / 44330.0), 5.255);
}

void printAltitude() {
  if (gps.location.isValid()) {
    baroPressure = bmp.readPressure() / 100.0; // value in hPa
    gpsAltitude = gps.altitude.meters();

    if (millis() - lastGPSUpdate > gpsUpdateInterval && gps.altitude.isValid()) {
      float newQNH = calculateDynamicQNH(baroPressure, gpsAltitude);
      DYNAMIC_QNH = 0.9 * DYNAMIC_QNH + 0.1 * newQNH;
      lastGPSUpdate = millis();
    }

    baroAltitude = bmp.readAltitude(/*STATIC_QNH*/DYNAMIC_QNH);
    fusedAltitude = kalmanAltitude.updateEstimate(baroAltitude);

    printLine("Alt GPS: " + String(gpsAltitude, 1) + " m", 2);
    printLine("Alt Baro: " + String(baroAltitude, 1) + " m", 3);
    printLine("Alt Fused: " + String(fusedAltitude, 1) + " m", 4);
  } else {
    printLine("Alt GPS: ON HOLD...", 2);
    printLine("Alt Baro: ON HOLD...", 3);
    printLine("Alt Fused: ON HOLD...", 4);
  }
}

void printSpeed() {
  float speed = gps.speed.kmph();
  printLine("Speed: " + String(speed, 1) + " km/h", 5);
}

//--------------------------------------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA, SCL);

  // --- DISPLAY ---
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("Display not found!");
    for (;;);
  }

  clearLog();
  logLine("Display found");

  // --- GPS ---
  serialGPS.begin(GPS_BAUD, SERIAL_8N1, RX, -1);
  logLine("GPS found");

  // --- Barometer ---
  barometerBus.begin(BARO_SDA, BARO_SCL);
  if (!bmp.begin(0x76)) {
    logLine("Barometer not found");
    while (1);
  }
  
  logLine("BMP280 found");

  delay(4000);
}

void loop() {
  clearDisplay();

  // --- Read from GPS ---
  while (serialGPS.available() > 0) {
    gps.encode(serialGPS.read());
  }

  printCoordinates();
  printAltitude();
  printSpeed();

  refreshDisplay();

  delay(1000);
}
