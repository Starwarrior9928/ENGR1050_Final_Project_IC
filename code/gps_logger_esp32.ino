// gps_logger_esp32  (ESP32 dev board + NEO-M8N GPS)
// Logs the car's position and speed to the ESP32's own flash as a CSV file.
// No SD card needed. Pull the file onto a laptop with telemetry_download.py.
//
// Wiring (Wiring Book Step 29):
//   GPS VCC -> ESP32 3V3      GPS GND -> ESP32 GND
//   GPS TX  -> ESP32 GPIO16 (RX2)
//   GPS RX  -> ESP32 GPIO17 (TX2)
//
// Libraries: TinyGPSPlus by Mikal Hart (Library Manager). LittleFS comes with the ESP32 core.
// Board: ESP32 Dev Module. Tools > Partition Scheme: anything with SPIFFS/LittleFS space
//        (the default "Default 4MB with spiffs" works).
//
// Serial Monitor at 115200 baud, line ending Newline. Commands:
//   s  status: fix, satellites, rows logged, free space
//   d  dump the whole log, ending with a line that says END
//   e  erase the log and start a new one
//   p  pause logging      r  resume logging
//
// The onboard LED (GPIO2): slow blink = waiting for a fix, solid = logging.

#include <TinyGPSPlus.h>
#include <LittleFS.h>

const int GPS_RX_PIN = 16;   // ESP32 receives on this pin (GPS TX)
const int GPS_TX_PIN = 17;   // ESP32 sends on this pin (GPS RX)
const int LED_PIN = 2;
const char *LOG_PATH = "/log.csv";
const unsigned long LOG_EVERY_MS = 200;     // 5 rows a second
const unsigned long FLUSH_EVERY_MS = 2000;  // save to flash every 2 s

TinyGPSPlus gps;
HardwareSerial GPSSerial(2);
File logFile;
bool logging = true;
unsigned long rows = 0;
unsigned long lastLogMs = 0;
unsigned long lastFlushMs = 0;

// UBX command: measure 5 times a second instead of once (CFG-RATE, 200 ms)
const uint8_t UBX_RATE_5HZ[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
                                0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A};

void openLog() {
  bool isNew = !LittleFS.exists(LOG_PATH);
  logFile = LittleFS.open(LOG_PATH, FILE_APPEND);
  if (!logFile) {
    Serial.println(F("Could not open the log file."));
    return;
  }
  if (isNew) {
    logFile.println(F("ms,utc,lat,lon,speed_kmh,course_deg,sats,hdop,alt_m"));
  }
}

void countRows() {
  rows = 0;
  File f = LittleFS.open(LOG_PATH, FILE_READ);
  if (!f) return;
  while (f.available()) {
    if (f.read() == '\n') rows++;
  }
  f.close();
  if (rows > 0) rows--;  // header line
}

void dumpLog() {
  if (logFile) logFile.close();
  File f = LittleFS.open(LOG_PATH, FILE_READ);
  if (f) {
    while (f.available()) Serial.write(f.read());
    f.close();
  }
  Serial.println(F("END"));
  openLog();
}

void eraseLog() {
  if (logFile) logFile.close();
  LittleFS.remove(LOG_PATH);
  rows = 0;
  openLog();
  Serial.println(F("Log erased."));
}

void printStatus() {
  Serial.printf("fix %s, sats %u, hdop %.1f, rows %lu, logging %s, free %u bytes\n",
                gps.location.isValid() ? "yes" : "no",
                gps.satellites.isValid() ? gps.satellites.value() : 0,
                gps.hdop.isValid() ? gps.hdop.hdop() : 99.9,
                rows, logging ? "on" : "paused",
                (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
}

void handleCommand(char c) {
  switch (c) {
    case 's': printStatus(); break;
    case 'd': dumpLog(); break;
    case 'e': eraseLog(); break;
    case 'p': logging = false; if (logFile) logFile.flush(); Serial.println(F("Paused.")); break;
    case 'r': logging = true; Serial.println(F("Logging.")); break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  GPSSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(200);
  GPSSerial.write(UBX_RATE_5HZ, sizeof(UBX_RATE_5HZ));

  if (!LittleFS.begin(true)) {   // true formats the flash the first time
    Serial.println(F("LittleFS failed to start."));
  }
  openLog();
  countRows();
  Serial.println(F("gps_logger_esp32 started. Type s for status."));
}

void loop() {
  while (GPSSerial.available()) gps.encode(GPSSerial.read());
  while (Serial.available()) handleCommand(Serial.read());

  unsigned long now = millis();
  bool fix = gps.location.isValid() && gps.location.age() < 2000;
  digitalWrite(LED_PIN, fix && logging ? HIGH : (now / 500) % 2);

  if (fix && logging && logFile && now - lastLogMs >= LOG_EVERY_MS) {
    lastLogMs = now;
    char utc[16] = "";
    if (gps.time.isValid()) {
      snprintf(utc, sizeof(utc), "%02d:%02d:%02d.%02d", gps.time.hour(),
               gps.time.minute(), gps.time.second(), gps.time.centisecond());
    }
    logFile.printf("%lu,%s,%.7f,%.7f,%.2f,%.1f,%u,%.2f,%.1f\n",
                   now, utc, gps.location.lat(), gps.location.lng(),
                   gps.speed.kmph(), gps.course.isValid() ? gps.course.deg() : 0.0,
                   gps.satellites.value(), gps.hdop.hdop(), gps.altitude.meters());
    rows++;
  }

  if (logFile && now - lastFlushMs >= FLUSH_EVERY_MS) {
    lastFlushMs = now;
    logFile.flush();
  }
}
