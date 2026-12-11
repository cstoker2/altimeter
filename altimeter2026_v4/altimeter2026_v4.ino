// altimeter2026_v4.ino
#define FW_VERSION 4  //firmware version

#include <Arduino.h>
#include <FastLED.h>
#include <Adafruit_ICM20649.h>
#include "Adafruit_BMP3XX.h"
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include "FS.h"   // SD file system lib
#include "SD.h"   // SD card lib
#include "SPI.h"  // spi lib for connecting to SD card
#include <Servo.h>
#include <TFT_eSPI.h>  // Graphics and font library for ILI9341 driver chip -- has been modified for waveshare lcd
#include <SPI.h>
#include <Encoder.h>
#include "RunningAverage.h"  // running average library: calculates average and max / min easily
#include <Battery.h>
#include <TaskScheduler.h>
#include "header.h"

rocket_t rocket;
flight_t flight;     // once-per-flight values, written to meta file at boot
log_t lastLog;       // most recent record for serial output
logBuf_t logBuf[2];  // big log buffers (2, alternating)

Servo brakeServo;  // brakes
Servo latchServo;  // dual deploy latch

Encoder myEnc(6, 7);  //rotary encoder

Adafruit_ICM20649 icm;  // accelerometer
Adafruit_BMP3XX bmp;    // barometric sensor

CRGB leds[NUM_LEDS];  //rgb led

TFT_eSPI tft = TFT_eSPI();  // display screen 172x320px

RunningAverage averageLaunchAlt(500);    // alt of the ground in m, avg 500 measurments (5 seconds 100hz)
RunningAverage averageSeaLevelAlt(100);  // alt above sea level in m, avg 100 measurments (1 second 100hz)

Battery battery(6400, 8400, BATT_SENSE_PIN, 12);  //voltage in mV , 2s lipo on 12bit adc

//core0
void mainTaskCB();
void readSensorsCB();
void writeOutputsCB();
void serialOutputCB();

Scheduler tasks0;

Task readSensors(10, TASK_FOREVER, &readSensorsCB, &tasks0);     // read sensors at 100hz
Task mainTask(0, TASK_ONCE, &mainTaskCB, &tasks0);               // enabled from run sensors
Task writeOutputs(25, TASK_FOREVER, &writeOutputsCB, &tasks0);   // servo, led update rate
Task serialOutput(333, TASK_FOREVER, &serialOutputCB, &tasks0);  // serial output

//core1
void sdWriterCB();
void displayCB();
void menuCB();

Scheduler tasks1;

Task menu(250, TASK_FOREVER, &menuCB, &tasks1);         // 4 hz, turned off at launch
Task display(250, TASK_FOREVER, &displayCB, &tasks1);   // 4 hz
Task sdWriter(50, TASK_FOREVER, &sdWriterCB, &tasks1);  // 20hz writes to SD


void setup() {
  rp2040.idleOtherCore();  // turn off core1 for setup
  Serial.begin(115200);
  delay(1000);

  if (SERIAL_DEBUG) Serial.println("Altimeter startup");

  tft.init();
  tft.setRotation(2);  // usbport at bottom
  tft.fillScreen(TFT_GREY);
  tft.setCursor(0, 0, 4);                  // Set "cursor" at top left corner of display (0,0) and select font 4
  tft.setTextColor(TFT_GREEN, TFT_BLACK);  // Set the font colour to be white with a black background,
  tft.setTextSize(1);                      //set text size multiplier to 1
  tft.print("Altimeter V");
  tft.println(FW_VERSION);

  FastLED.addLeds<WS2812, LED_DATA_PIN>(leds, NUM_LEDS);  // GRB ordering is assumed

  pinMode(SWITCH_PIN, INPUT_PULLUP);  // set encoder button pin high so presses are detected by pulling down to gnd

  analogReadResolution(12);
  battery.begin(3300, (10.41 + 6.55) / 6.55, &asigmoidal);
  tft.println("Battery:");
  tft.print(battery.voltage() / 1000.0);
  tft.print("v ");

  setupSD();
  setupSensors();

  //prompt to enter log transfer mode
  tft.print("Xfer..? ");
  Serial.println("Press T within 10 seconds to enter log transfer menu...");
  unsigned long promptStart = millis();
  while (millis() - promptStart < 10000) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'T' || c == 't') {
        serialLogTransfer();
        break;
      }
    }
  }

  tft.fillScreen(TFT_BLACK);

  // flight meta file, written once
  writeMetaFile();

  // start with an empty binary log and both buffers free
  if (SD.exists(binPath)) SD.remove(binPath);
  for (int i = 0; i < 2; i++) {
    logBuf[i].count = 0;
    logBuf[i].state = BUF_FREE;
  }

  brakeServo.attach(BRAKE_SERVO_PIN, 1000, 2000);
  rocket.brakeServoPosition = rocket.BRAKE_CLOSE;
  brakeServo.write(rocket.brakeServoPosition);

  latchServo.attach(LATCH_SERVO_PIN, 1000, 2000);
  rocket.latchServoPosition = rocket.LATCH_CLOSE;
  latchServo.write(rocket.latchServoPosition);

  //start core0 tasks
  readSensors.enable();
  writeOutputs.enable();
  if (SERIAL_DEBUG) { serialOutput.enable(); }

  // start core1 tasks
  menu.enable();
  display.enable();
  sdWriter.enable();

  // not enabled
  //mainTask   // reset from sensorRead

  rp2040.resumeOtherCore();  // turn on core 1 again
}

void setup1() {
  delay(1);
}
// CSV column headers
const char *LOG_CSV_HEADER = "millisec,altitude_m,smaltitude_m,accelX_mpss,accelY_mpss,accelZ_mpss,rate_mps,brakePosition,apogee1,apogee2,launch,latch,millivolts";

// format of CSV line
int formatLogCSV(char *out, size_t len, const log_t &r) {

  return snprintf(out, len, "%lu,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%d\n",
                  (unsigned long)r.millisec, r.altitude_m, r.smaltitude_m,
                  r.accelX_mpss, r.accelY_mpss, r.accelZ_mpss, r.rate_mps,
                  r.brakePosition, r.apogee1, r.apogee2, r.launch, r.latch, r.millivolts);
}

//logging function to read 5 characters from a file on card
int read3File(SDClass &fs, const char *path) {
  Serial.printf("Reading file: %s\n", path);
  File file = fs.open(path, FILE_READ);
  if (!file) {
    Serial.println("Failed to open file for reading");
    return -1;
  }
  char fileContent[10];
  int i = 0;
  while (file.available() && i < 5) {  //reads first 5 characters of a textfile, contents need to be 5 ascii digits
    fileContent[i] = file.read();
    i++;
  }
  fileContent[i] = '\0';  // terminate string
  file.close();
  return atoi(fileContent);  // return file digits as integer
}

int writeFile(SDClass &fs, const char *path, const char *message) {
  File file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return (0);
  }
  if (file.println(message)) {
    //Serial.print("");   // don't do serial for speedup
    file.close();
    return (1);
  } else {
    Serial.println("write failed");
    file.close();
    return (0);
  }
}

void serialLogTransfer() {  // select and send log file out over serial
  char fileList[50][20];
  int fileCount = 0;

  //Scan for log files
  auto scanFiles = [&]() {
    fileCount = 0;
    File root = SD.open("/");
    if (!root) {
      Serial.println("Failed to open root directory");
      return;
    }
    while (fileCount < 50) {
      File entry = root.openNextFile();
      if (!entry) break;  // no more files
      if (entry.isDirectory()) {
        entry.close();
        continue;
      }
      const char *name = entry.name();
      int len = strlen(name);
      // match binary log files ending in ".bin" (format: FN#####.bin)
      if (len >= 4 && strcmp(name + len - 4, ".bin") == 0) {
        strncpy(fileList[fileCount], name, 19);
        fileList[fileCount][19] = '\0';
        fileCount++;
      }
      entry.close();
    }
    root.close();
  };

  // Print menu
  auto printMenu = [&]() {
    Serial.println();
    Serial.println("=== Log File Menu ===");
    Serial.print("Files found: ");
    Serial.println(fileCount);
    for (int i = 0; i < fileCount; i++) {
      Serial.print(" ");
      Serial.print(i + 1);
      Serial.print(") ");
      Serial.println(fileList[i]);
    }
    Serial.println("Enter 1-50 to send, R to refresh, X to exit:");
  };

  // Send csv file: print meta file, then bin file converted to CSV
  auto sendFile = [&](int index) {
    static log_t chunk[LOG_READ_CHUNK];
    char path[32];
    char mpath[32];
    char line[160];

    snprintf(path, sizeof(path), "/%s", fileList[index]);
    int baseLen = strlen(fileList[index]) - 4;  // name prefix
    snprintf(mpath, sizeof(mpath), "/%.*smeta.txt", baseLen, fileList[index]);

    File file = SD.open(path, FILE_READ);
    if (!file) {
      Serial.print("Failed to open: ");
      Serial.println(path);
      return;
    }

    long fileSize = file.size();
    Serial.println();
    Serial.print("--- BEGIN ");
    Serial.print(fileList[index]);
    Serial.print(" (");
    Serial.print(fileSize);
    Serial.print(" bytes, ");
    Serial.print(fileSize / (long)sizeof(log_t));
    Serial.println(" records) ---");

    // meta file
    File meta = SD.open(mpath, FILE_READ);
    if (meta) {
      uint8_t mbuf[128];
      int n;
      while ((n = meta.read(mbuf, sizeof(mbuf))) > 0) {
        Serial.write(mbuf, n);
      }
      meta.close();
    } else {
      Serial.print("(no meta file: ");
      Serial.print(mpath);
      Serial.println(")");
    }

    // CSV header and records
    Serial.println(LOG_CSV_HEADER);
    long records = 0;
    int bytesRead;
    while ((bytesRead = file.read((uint8_t *)chunk, sizeof(chunk))) > 0) {
      int nrec = bytesRead / sizeof(log_t);
      for (int i = 0; i < nrec; i++) {
        formatLogCSV(line, sizeof(line), chunk[i]);
        Serial.print(line);
        records++;
      }
    }
    file.close();

    Serial.print("--- END ");
    Serial.print(fileList[index]);
    Serial.print(" --- ");
    Serial.print(records);
    Serial.println(" records sent");
    if (fileSize % sizeof(log_t) != 0) {
      Serial.print("WARNING: file size is not a multiple of ");
      Serial.print(sizeof(log_t));
      Serial.println(" bytes, last partial record skipped");
    }
  };

  // menu loop
  scanFiles();
  printMenu();

  while (true) {
    if (Serial.available()) {
      String input = Serial.readStringUntil('\n');
      input.trim();

      if (input.equalsIgnoreCase("X")) {
        Serial.println("Exiting log menu.");
        break;

      } else if (input.equalsIgnoreCase("R")) {
        scanFiles();
        printMenu();

      } else {
        int selection = input.toInt();
        if (selection >= 1 && selection <= fileCount) {
          sendFile(selection - 1);
          printMenu();  // re-show menu after transfer
        } else {
          Serial.print("Invalid selection: ");
          Serial.println(input);
          Serial.println("Enter 1-50 to send, R to refresh, X to exit:");
        }
      }
    }
  }
}

void setupSD() {  // setup SD and read files

  // needed for SD card, pins card is wired to SPI1
  int sck = 10;   //
  int miso = 12;  //
  int mosi = 11;  //
  int cs = 15;    //
  bool SDinit;

  if (SERIAL_DEBUG) Serial.println("SD setup starting");
  SPI1.setRX(miso);
  SPI1.setTX(mosi);
  SPI1.setSCK(sck);
  SDinit = SD.begin(cs, SPI1);

  if (!SDinit) {
    if (SERIAL_DEBUG) Serial.println("Card Mount Failed");
    tft.println("SD Fail");
    return;
  }
  if (SERIAL_DEBUG) Serial.println("Card OK");
  tft.println("SD ok");

  // read flight variables from SD card
  char numString[8];            // short string for logging flight numbers
  if (SD.exists("/hpa.txt")) {  // ground level air pressure
    rocket.HPA = read3File(SD, "/hpa.txt");
    SD.remove("/hpa.txt");
  }
  sprintf(numString, "%05d", rocket.HPA);
  writeFile(SD, "/hpa.txt", numString);
  tft.print("HPA:");
  tft.println(rocket.HPA);

  if (SD.exists("/test.txt")) {  // ground level air pressure
    rocket.TESTMODE = read3File(SD, "/test.txt");
    SD.remove("/test.txt");
  }
  sprintf(numString, "%05d", rocket.TESTMODE);
  writeFile(SD, "/test.txt", numString);
  tft.print("TESTMODE:");
  tft.println(rocket.TESTMODE);

  if (SD.exists("/target.txt")) {                                   // target altitude
    rocket.TARGET_ALT_M = (int)read3File(SD, "/target.txt") * 0.1;  //store in decimeters, use in M
    SD.remove("/target.txt");
  }                                                               //
  sprintf(numString, "%05d", (int)(rocket.TARGET_ALT_M * 10.0));  //store in Decimeters
  writeFile(SD, "/target.txt", numString);
  tft.print("target ft:");
  tft.println(rocket.TARGET_ALT_M * M2FEET);

  if (SD.exists("/DEPLOY_DELAY.txt")) {  //dual deploy temporary delay
    rocket.DEPLOY_DELAY = read3File(SD, "/DEPLOY_DELAY.txt");
    SD.remove("/DEPLOY_DELAY.txt");
  }
  sprintf(numString, "%05d", rocket.DEPLOY_DELAY);
  writeFile(SD, "/DEPLOY_DELAY.txt", numString);
  tft.print("deploy: ");
  tft.println(rocket.DEPLOY_DELAY);

  if (SD.exists("/fn.txt")) {
    rocket.FLIGHT_NUM = read3File(SD, "/fn.txt");  // flight number
  } else rocket.FLIGHT_NUM = 0;                    // reset if missing
  rocket.FLIGHT_NUM += 1;                          //increment
  tft.print("FN:");
  tft.println(rocket.FLIGHT_NUM);

  if (SD.exists("/fn.txt")) {
    SD.remove("/fn.txt");
  }
  sprintf(numString, "%05d", rocket.FLIGHT_NUM);
  writeFile(SD, "/fn.txt", numString);

  snprintf(binPath, sizeof(binPath), "/FN%05d.bin", rocket.FLIGHT_NUM);        // binary log file path name
  snprintf(metaPath, sizeof(metaPath), "/FN%05dmeta.txt", rocket.FLIGHT_NUM);  // flight meta file path name

  if (SD.exists("/latchopen.txt")) { rocket.LATCH_OPEN = read3File(SD, "/latchopen.txt"); }
  if (SD.exists("/latchshut.txt")) { rocket.LATCH_CLOSE = read3File(SD, "/latchshut.txt"); }
  if (SD.exists("/brakeopen.txt")) { rocket.BRAKE_OPEN = read3File(SD, "/brakeopen.txt"); }
  if (SD.exists("/brakeshut.txt")) { rocket.BRAKE_CLOSE = read3File(SD, "/brakeshut.txt"); }

  if (SERIAL_DEBUG) {
    Serial.print("HPA = ");
    Serial.println(rocket.HPA);
    Serial.print("Read DEPLOY_DELAY.txt and got delay  = ");
    Serial.println(rocket.DEPLOY_DELAY);
    Serial.print("Read target.txt and got target  = ");
    Serial.println(rocket.TARGET_ALT_M * M2FEET);
    Serial.print("Read fn.txt and got FN  = ");
    Serial.println(rocket.FLIGHT_NUM);
  }
}

void setupSensors() {      //initialize sensors and calibrate zero altitude
  if (!icm.begin_I2C()) {  // accel sensor
    if (SERIAL_DEBUG) Serial.println("Failed to find ICM20649 chip");
    tft.println("ACCEL fail");

    while (1) {
      delay(10);
    }
    if (SERIAL_DEBUG) Serial.println("ICM20649 Found!");
    tft.println("ACCEL ok");
  }
  icm.setAccelDLPF();  // turn off low pass filter so readings are fast
  icm.setAccelRange(ICM20649_ACCEL_RANGE_30_G);
  icm.setGyroRange(ICM20649_GYRO_RANGE_500_DPS);
  icm.setAccelRateDivisor(4);  // small divisor so rate is high
  uint16_t accel_divisor = icm.getAccelRateDivisor();
  float accel_rate = 1125 / (1.0 + accel_divisor);

  if (SERIAL_DEBUG) {
    Serial.print("Accelerometer data rate divisor set to: ");
    Serial.println(accel_divisor);
    Serial.print("Accelerometer data rate (Hz) is approximately: ");
    Serial.println(accel_rate);
  }
  icm.setGyroRateDivisor(4);
  uint8_t gyro_divisor = icm.getGyroRateDivisor();
  float gyro_rate = 1100 / (1.0 + gyro_divisor);

  if (SERIAL_DEBUG) {
    Serial.print("Gyro data rate divisor set to: ");
    Serial.println(gyro_divisor);
    Serial.print("Gyro data rate (Hz) is approximately: ");
    Serial.println(gyro_rate);
  }

  //barometric pressure sensor
  if (!bmp.begin_I2C()) {  // hardware I2C mode, can pass in address & alt Wire
    if (SERIAL_DEBUG) Serial.println("Could not find a valid BMP3 sensor, check wiring!");
    tft.println("BMP fail");
    while (1)
      ;
  }
  // Set up oversampling and filter initialization
  bmp.setTemperatureOversampling(BMP3_NO_OVERSAMPLING);  // settings for drop detection from guide. No oversample, low coeff for high rate.
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_2X);
  bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
  bmp.setOutputDataRate(BMP3_ODR_100_HZ);  //option changed from   BMP3_ODR_50_HZ

  if (SERIAL_DEBUG) Serial.println("BMP390 Found!");
  tft.println("BMP ok");

  Wire.setClock(400000);  // higher than the default speed IIC for sensors

  if (SERIAL_DEBUG) Serial.println("averaging sensor altitude readings ...");
  tft.println("averaging...");
  for (int i = 0; i < 300; i++) {  // take readings for 15 sec
    //bmp.performReading();  //redundant
    averageLaunchAlt.addValue(bmp.readAltitude(rocket.HPA));
    delay(25);  // blink LED while averaging...
    leds[0] = CRGB::Blue;
    FastLED.show();
    delay(25);
    leds[0] = CRGB::Yellow;
    FastLED.show();
  }

  leds[0] = CRGB::Red;
  FastLED.show();

  rocket.gnd_alt = averageLaunchAlt.getAverageLast(100);  // set base altitude average of last 5 sec. of readings. Throw out first 10s of readings while sensor stabilizes.

  averageLaunchAlt.clear();  //clear running average data, max and min will only be from this point on

  if (SERIAL_DEBUG) {
    Serial.print("GND (ft): ");
    Serial.println(rocket.gnd_alt * M2FEET);
    tft.print("GND: ");
    tft.println(rocket.gnd_alt * M2FEET);
  }
}

void writeMetaFile() {  // fill flight data and write it to FN#####meta.txt
  flight.fwVersion = FW_VERSION;
  flight.number = rocket.FLIGHT_NUM;
  flight.groundAltitude = rocket.gnd_alt;
  flight.HPA = rocket.HPA;
  flight.targetAlt = rocket.TARGET_ALT_M;
  flight.targetDuration = 0;
  flight.DEPLOY_DELAY = rocket.DEPLOY_DELAY;
  flight.LATCH_OPEN = rocket.LATCH_OPEN;
  flight.LATCH_CLOSE = rocket.LATCH_CLOSE;
  flight.BRAKE_OPEN = rocket.BRAKE_OPEN;
  flight.BRAKE_CLOSE = rocket.BRAKE_CLOSE;
  flight.recordSize = sizeof(log_t);
  flight.sampleInterval_ms = readSensors.getInterval();

  char meta[512];
  snprintf(meta, sizeof(meta),
           "---fw_version: %d\n"
           "---flight_number: %d\n"
           "---hpa: %d\n"
           "---target_alt_m: %.2f\n"
           "---target_alt_ft: %.2f\n"
           "---deploy_delay_ms: %d\n"
           "---latch_open: %d\n"
           "---latch_close: %d\n"
           "---brake_open: %d\n"
           "---brake_close: %d\n"
           "---ground_alt_m: %.2f\n"
           "---ground_alt_ft: %.2f\n"
           "---record_size_bytes: %d\n"
           "---sample_interval_ms: %d",  // writeFile adds the final newline
           flight.fwVersion, flight.number, flight.HPA,
           flight.targetAlt, flight.targetAlt * M2FEET,
           flight.DEPLOY_DELAY, flight.LATCH_OPEN, flight.LATCH_CLOSE,
           flight.BRAKE_OPEN, flight.BRAKE_CLOSE,
           flight.groundAltitude, flight.groundAltitude * M2FEET,
           flight.recordSize, flight.sampleInterval_ms);

  if (SD.exists(metaPath)) SD.remove(metaPath);
  writeFile(SD, metaPath, meta);
}

void displayCB() {
  char battString[8];  // short battery "7.55v" string
  tft.setCursor(5, 0, 4);
  tft.setTextColor(TFT_BLUE, TFT_BLACK);  //blue is actually red on lcd
  //topline
  tft.print("r");  // version
  tft.print(FW_VERSION);
  tft.print("#");
  tft.print(rocket.FLIGHT_NUM);
  tft.print(" ");
  dtostrf((battery.voltage() / 1000.0), 2, 2, battString);
  tft.println(battString);
  tft.print("v");
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  //Altitude
  tft.setCursor(0, 1 * PIXELPERLINE, 4);
  tft.print("h: ");
  tft.print(rocket.altitudeGroundLevel * M2FEET);
  tft.setCursor(86, 1 * PIXELPERLINE, 4);
  tft.print("s");
  tft.println(round(millis() / 1000), 0);  // display without decimals
  //Max
  tft.setCursor(0, 2 * PIXELPERLINE, 4);
  tft.print("Max: ");
  tft.print((averageSeaLevelAlt.getMax() - rocket.gnd_alt) * M2FEET);
  //LA1A2T
  tft.setCursor(0, 3 * PIXELPERLINE, 4);
  tft.print("La1a2t: ");
  tft.print(rocket.launch);
  tft.print(rocket.apogee1);
  tft.print(rocket.apogee2);
  tft.println(rocket.TESTMODE);
}

void menuCB() {                  // MENU
  static int menuState = 0;      // state numbers ending in 0 are states, ending in 5 are edit modes
  static int prevMenuState = 0;  // for detecting change of menustate
  int knobInc = 0;               // increment
  static bool lcdUpdate = 1;
  bool switchClick = 0;            // store encoder switch state
  static long oldPosition = -999;  // for encoder
  char numString[8];               // short string for logging fn, "%05d" needs 6 bytes

  long newPosition = myEnc.read();
  if (newPosition != oldPosition) {
    if (oldPosition < newPosition) knobInc = 1;
    if (oldPosition > newPosition) knobInc = -1;
    oldPosition = newPosition;
  } else {
    knobInc = 0;
  }
  switchClick = !digitalRead(SWITCH_PIN);  // read switch presses 1=press, 0 = no press

  if (lcdUpdate && (menuState < 99)) {  // refresh main menu display
    //Target
    tft.setCursor(0, 4 * PIXELPERLINE, 4);
    tft.print("Target: ");
    tft.println((int)round(rocket.TARGET_ALT_M * M2FEET));
    //HPA
    tft.setCursor(0, 5 * PIXELPERLINE, 4);
    tft.print("TESTMODE: ");
    tft.println(rocket.TESTMODE);
    //Chute
    tft.setCursor(0, 6 * PIXELPERLINE, 4);
    tft.print("Deploy: ");
    tft.println(rocket.DEPLOY_DELAY);
    // //LA1A2T
    // tft.setCursor(0, 6 * PIXELPERLINE, 4);
    // tft.print("La1a2t: ");
    // tft.print(rocket.launch);
    // tft.print(rocket.apogee1);
    // tft.print(rocket.apogee2);
    // tft.println(rocket.TESTMODE);

    //BrakeStatus
    tft.setCursor(0, 7 * PIXELPERLINE, 4);
    tft.print("Brakes: ");
    if (rocket.brakeServoPosition == rocket.BRAKE_OPEN) {
      tft.print("OPEN");
    } else if (rocket.brakeServoPosition == rocket.BRAKE_CLOSE) {
      tft.print("SHUT");
    } else {
      tft.print(map(rocket.brakeServoPosition, rocket.BRAKE_CLOSE, rocket.BRAKE_OPEN, 0, 100));
      tft.print("%");
    }
    //LatchStatus
    tft.setCursor(0, 8 * PIXELPERLINE, 4);
    tft.print("Latch: ");
    if (rocket.latchServoPosition == rocket.LATCH_OPEN) {
      tft.print("OPEN ");
    } else if (rocket.latchServoPosition == rocket.LATCH_CLOSE) {
      tft.print("CLOSE");
    } else {
      tft.print(map(rocket.latchServoPosition, rocket.LATCH_OPEN, rocket.LATCH_CLOSE, 0, 100));
      tft.print("%");
    }

    tft.setCursor(0, 9 * PIXELPERLINE, 4);
    tft.print("   EDIT   ");

    tft.setCursor(0, 10 * PIXELPERLINE, 4);
    tft.print("   DONE   ");
  }

  if (lcdUpdate && (menuState > 99)) {  // refresh main menu display
    //Target
    tft.setCursor(0, 4 * PIXELPERLINE, 4);
    tft.print("Target: ");
    tft.print((int)round(rocket.TARGET_ALT_M * M2FEET));
    //TEST
    tft.setCursor(0, 5 * PIXELPERLINE, 4);
    tft.print("TESTMODE: ");
    tft.print(rocket.TESTMODE);
    //Chute
    tft.setCursor(0, 6 * PIXELPERLINE, 4);
    tft.print("Deploy: ");
    tft.print(rocket.DEPLOY_DELAY);
    //BrakeEndpoints
    tft.setCursor(0, 7 * PIXELPERLINE, 4);
    tft.print("BrkMin:");
    tft.print(rocket.BRAKE_CLOSE);
    tft.setCursor(0, 8 * PIXELPERLINE, 4);
    tft.print("BrkMax:");
    tft.print(rocket.BRAKE_OPEN);
    //LatchEndpoints
    tft.setCursor(0, 9 * PIXELPERLINE, 4);
    tft.print("LtchMin:");
    tft.print(rocket.LATCH_OPEN);
    tft.setCursor(0, 10 * PIXELPERLINE, 4);
    tft.print("LtchMax:");
    tft.print(rocket.LATCH_CLOSE);
    tft.setCursor(0, 11 * PIXELPERLINE, 4);
    tft.print("   SAVE   ");
  }

  switch (menuState) {
    case 0:                             // main, no hilite
      if (switchClick) menuState = 20;  // jump to highlite w/ click
      break;

    case 10:  // wraparound to end of main
      menuState = 50;
      break;

    case 20:  //Brake Operate
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("Brakes: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (rocket.brakeServoPosition == rocket.BRAKE_OPEN) {
        tft.print("OPEN");
      } else if (rocket.brakeServoPosition == rocket.BRAKE_CLOSE) {
        tft.print("SHUT");
      } else {
        tft.print(map(rocket.brakeServoPosition, 1220, 1925, 0, 100));
        tft.print("%");
      }
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 25:
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.print("Brakes: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      if (rocket.brakeServoPosition == rocket.BRAKE_OPEN) {
        tft.print("OPEN ");
      } else if (rocket.brakeServoPosition == rocket.BRAKE_CLOSE) {
        tft.print("SHUT");
      } else {
        tft.print(map(rocket.brakeServoPosition, 1220, 1925, 0, 100));
        tft.print("%");
      }
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain

      if (knobInc) {
        switch (knobInc) {
          case 1:
            rocket.brakeServoPosition = rocket.BRAKE_OPEN;
            break;
          case -1:
            rocket.brakeServoPosition = rocket.BRAKE_CLOSE;
            break;
        }
      }
      if (switchClick) menuState = menuState - 5;
      break;

    case 30:  //Latch Operate
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("Latch: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (rocket.latchServoPosition == rocket.LATCH_OPEN) {
        tft.print("OPEN");
      } else if (rocket.latchServoPosition == rocket.LATCH_CLOSE) {
        tft.print("CLOSE");
      } else {
        tft.print(map(rocket.latchServoPosition, 2000, 1000, 0, 100));
        tft.print("%");
      }
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 35:
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.print("Latch: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      if (rocket.latchServoPosition == rocket.LATCH_OPEN) {
        tft.print("OPEN ");
      } else if (rocket.latchServoPosition == rocket.LATCH_CLOSE) {
        tft.print("CLOSE");
      } else {
        tft.print(map(rocket.latchServoPosition, 2000, 1000, 0, 100));
        tft.print("%");
      }
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (knobInc) {
        switch (knobInc) {
          case 1:
            rocket.latchServoPosition = rocket.LATCH_CLOSE;
            break;
          case -1:
            rocket.latchServoPosition = rocket.LATCH_OPEN;
            break;
        }
      }
      if (switchClick) menuState = menuState - 5;
      break;

    case 40:  //EDIT
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("   EDIT   ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      menuState = menuState + 10 * knobInc;
      if (switchClick) menuState = 110;  //Click to edit
      break;

    case 50:  //DONE
      tft.setCursor(0, 10 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("   DONE   ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      menuState = menuState + 10 * knobInc;
      if (switchClick) menuState = 0;  //Click to go unhilited main
      break;

    case 60:  // wraparound to top of main
      menuState = 20;
      break;

    case 100:  // wraparound to end of edit
      menuState = 180;
      break;

    case 110:                                  // Target
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.setCursor(0, 4 * PIXELPERLINE, 4);
      tft.print("Target: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print((int)round(rocket.TARGET_ALT_M * M2FEET));
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 115:
      tft.setCursor(0, 4 * PIXELPERLINE, 4);
      tft.print("Target: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print((int)round(rocket.TARGET_ALT_M * M2FEET));
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.TARGET_ALT_M += (knobInc * FEET2M);  //increment by foot
      break;

    case 120:                                  // TEST
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.setCursor(0, 5 * PIXELPERLINE, 4);
      tft.print("TESTMODE: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print(rocket.TESTMODE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 125:
      tft.setCursor(0, 5 * PIXELPERLINE, 4);
      tft.print("TESTMODE: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print(rocket.TESTMODE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.TESTMODE += knobInc;
      if (rocket.TESTMODE >= 1) rocket.TESTMODE = 1;
      if (rocket.TESTMODE <= 0) rocket.TESTMODE = 0;

      break;

    case 130:  //deploy
      tft.setCursor(0, 6 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("Deploy: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print(rocket.DEPLOY_DELAY);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 135:
      tft.setCursor(0, 6 * PIXELPERLINE, 4);
      tft.print("Deploy: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.DEPLOY_DELAY);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.DEPLOY_DELAY += 100 * knobInc;
      break;

    case 140:  //brakeMin
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("BrkMin:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print(rocket.BRAKE_CLOSE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 145:
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.print("BrkMin:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print(rocket.BRAKE_CLOSE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.BRAKE_CLOSE += 5 * knobInc;
      rocket.brakeServoPosition = rocket.BRAKE_CLOSE;
      break;

    case 150:  //brakeMax
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("BrkMax:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print(rocket.BRAKE_OPEN);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 155:
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.print("BrkMax:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print(rocket.BRAKE_OPEN);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.BRAKE_OPEN += 5 * knobInc;
      rocket.brakeServoPosition = rocket.BRAKE_OPEN;
      break;

    case 160:  //latchMin
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("LtchMin:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print(rocket.LATCH_OPEN);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 165:
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.print("LtchMin:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print(rocket.LATCH_OPEN);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.LATCH_OPEN += 5 * knobInc;
      rocket.latchServoPosition = rocket.LATCH_OPEN;
      break;

    case 170:  //latchMax
      tft.setCursor(0, 10 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("LtchMax:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.print(rocket.LATCH_CLOSE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 175:
      tft.setCursor(0, 10 * PIXELPERLINE, 4);
      tft.print("LtchMax:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print(rocket.LATCH_CLOSE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.LATCH_CLOSE += 5 * knobInc;
      rocket.latchServoPosition = rocket.LATCH_CLOSE;
      break;


    case 180:  //Save
      tft.setCursor(0, 11 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("   SAVE   ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain

      if (switchClick) menuState = 0;  //Click to save
      {
        if (SD.exists("/target.txt")) SD.remove("/target.txt");
        sprintf(numString, "%05d", (int)(rocket.TARGET_ALT_M * 10.0));  //store in decimeters
        writeFile(SD, "/target.txt", numString);

        if (SD.exists("/latchopen.txt")) SD.remove("/latchopen.txt");
        sprintf(numString, "%05d", rocket.LATCH_OPEN);
        writeFile(SD, "/latchopen.txt", numString);

        if (SD.exists("/latchshut.txt")) SD.remove("/latchshut.txt");
        sprintf(numString, "%05d", rocket.LATCH_CLOSE);
        writeFile(SD, "/latchshut.txt", numString);

        if (SD.exists("/brakeopen.txt")) SD.remove("/brakeopen.txt");
        sprintf(numString, "%05d", rocket.BRAKE_OPEN);
        writeFile(SD, "/brakeopen.txt", numString);

        if (SD.exists("/brakeshut.txt")) SD.remove("/brakeshut.txt");
        sprintf(numString, "%05d", rocket.BRAKE_CLOSE);
        writeFile(SD, "/brakeshut.txt", numString);

        if (SD.exists("/hpa.txt")) SD.remove("/hpa.txt");
        sprintf(numString, "%05d", rocket.HPA);
        writeFile(SD, "/hpa.txt", numString);

        if (SD.exists("/test.txt")) SD.remove("/test.txt");
        sprintf(numString, "%05d", rocket.TESTMODE);
        writeFile(SD, "/test.txt", numString);

        if (SD.exists("/DEPLOY_DELAY.txt")) SD.remove("/DEPLOY_DELAY.txt");
        sprintf(numString, "%05d", rocket.DEPLOY_DELAY);
        writeFile(SD, "/DEPLOY_DELAY.txt", numString);
      }
      menuState = menuState + 10 * knobInc;
      break;

    case 190:           //wraparound
      menuState = 110;  //back to top
      break;

    default:  // state 0
      // if nothing else matches, do the default
      // default is optional
      break;
  }

  lcdUpdate = true;
  if (prevMenuState == menuState) lcdUpdate = false;
  if (abs(prevMenuState - menuState) > 100) {  // wipe background black if switching menu <-> edit
    tft.fillScreen(TFT_BLACK);
  }
  prevMenuState = menuState;
}

void mainTaskCB() {
  static uint32_t lastloop = 0;
  static float prevRate = 0;
  static float dragForce = 0;
  static float dragError = 0;
  static float predictedApogee = 0;

  leds[0] = CRGB::Green;

  rocket.smoothAltGroundLevel = averageSeaLevelAlt.getAverageLast(4) - rocket.gnd_alt;

  rocket.deltaT = (rocket.millisec - lastloop) * 0.001;  // Convert to seconds
  lastloop = rocket.millisec;

  // Calculate rate
  if (averageSeaLevelAlt.getCount() >= SAMPLE_WINDOW) {                   // calculate once 20 samples stored
    float newest = averageSeaLevelAlt.getAverageLast(SAMPLE_WINDOW / 2);  // Average of newest half  (0.1 sec)
    float older = averageSeaLevelAlt.getAverageLast(SAMPLE_WINDOW);       // Average of all SAMPLE_WINDOW readings (0.2 sec)
    rocket.rate = (newest - older) / (5 * rocket.deltaT);                 // averages are 5 deltas apart
  }
  rocket.deltaRate = (rocket.rate - prevRate) / rocket.deltaT;  // should equal +x acceleration
  dragForce = rocket.deltaRate - 9.8;                           // subtract gravity
  dragError = rocket.deltaRate - rocket.accel.acceleration.x;
  rocket.predictedApogee = (rocket.rate * rocket.rate) / (2 * rocket.deltaRate) + rocket.altitudeGroundLevel;  // predicted apogee height above ground in M


  // test for flight states:
  // no launch
  if (!rocket.launch) {  //hasn't launched, keep updating Ground level

    if (abs(averageSeaLevelAlt.getAverageLast(10)) > DRIFT_THRESHOLD_M) {  // Check if we need to correct for drift, gnd_alt should be same as altitudeGroundLevel
      rocket.gnd_alt = averageSeaLevelAlt.getAverageLast(50);              // Reset groundlevel using running average of prev 50 altitudes
      averageSeaLevelAlt.clear();                                          //clear buffer
      averageSeaLevelAlt.fillValue(rocket.gnd_alt, 100);                   //refill with current gnd_alt that is average of previous 50 samples
    }

    if (rocket.rate > LAUNCH_THRESHOLD_MpS) {  // moving up at > 10m/s and hasn't launched yet
      rocket.launch = true;
      rocket.launchTime = rocket.millisec;  // record launch time

      if (SERIAL_DEBUG) {
        Serial.println("Launch detected!");
        Serial.print("Launch velocity: ");
        Serial.print(rocket.rate);
        Serial.println(" m/s");
      }
    }
  }

  // launched!
  if (rocket.launch && !(rocket.apogee1 || rocket.apogee2)) {  // flying up, neither apogee

    if (menu.isEnabled()) {
      menu.disable();
    }

    unsigned long tPlusMs = rocket.millisec - rocket.launchTime;

    if (rocket.TESTMODE) {
      if ((tPlusMs >= 1000) && (tPlusMs < 2500)) {  //50% for 1.0-2.5 sec
        rocket.brakeServoPosition = 1565;           //50% open :50 *((rocket.BRAKE_OPEN - rocket.BRAKE_CLOSE -100) / 100)+1000;
      }

      if ((tPlusMs >= 2500) && (tPlusMs < 4000)) {  // 100% for 2.5-4.0 sec
        rocket.brakeServoPosition = rocket.BRAKE_OPEN;
      }

      if ((tPlusMs >= 4000) && (tPlusMs < 5500)) {  // 0% for 4.0-5.5 sec
        rocket.brakeServoPosition = rocket.BRAKE_CLOSE;
      }
    }

    //method 1 average compare:
    if ((averageSeaLevelAlt.getMax() - averageSeaLevelAlt.getAverageLast(6)) > APOGEE_THRESHOLD_M) {  // if max is 20 more then average of last 0.06 sec, apogee happened
      rocket.apogee1 = true;
      rocket.apogeeTime = rocket.millisec;  // record apogee time
    }

    //method 2 max no longer increasing / inflection:
    static float prevMax_alt = 0;                                               // previous max alt value for apogee detect method 2, default value ony 1st run
    static uint32_t maxInflectTime = 0;                                         // inflection time for apogee detect method 2, default value ony 1st run
    if ((prevMax_alt > averageSeaLevelAlt.getMax()) && !rocket.maxInflected) {  //check if max is not increasing..
      maxInflectTime = rocket.millisec;
      rocket.maxInflected = true;
    }
    if (prevMax_alt <= averageSeaLevelAlt.getMax()) {
      prevMax_alt = averageSeaLevelAlt.getMax();  // record max alt
      rocket.maxInflected = false;
    }
    if (rocket.maxInflected && (rocket.millisec - maxInflectTime > 300)) {  //if it was not inxreasing for 1/3 sec then apogee...
      rocket.apogee2 = true;
      rocket.apogeeTime = rocket.millisec;
    }
  }

  if (rocket.apogee1 || rocket.apogee2) {  // has an apogee, so open latch after deploy delay time
    rocket.brakeServoPosition = rocket.BRAKE_CLOSE;
    if (rocket.millisec - rocket.apogeeTime > rocket.DEPLOY_DELAY) {  //deploy delay is in ms of a sec so 10000 ms = 10 s
      rocket.latchServoPosition = rocket.LATCH_OPEN;
      rocket.latch = false;
    }
  }
  logData();
}

void sdWriterCB() {  // write a full buffer to the .bin file
  static uint8_t writeIdx = 0;
  logBuf_t &buffer = logBuf[writeIdx];

  if (buffer.state != BUF_READY) return;
  __sync_synchronize();  // see core0's records before reading them

  File file = SD.open(binPath, FILE_WRITE);
  if (file) {
    file.seek(file.size());  // append at end of file
    size_t len = buffer.count * sizeof(log_t);
    if (file.write((const uint8_t *)buffer.rec, len) != len) {
      Serial.println("Log write failed");
    }
    file.close();
  } else {
    Serial.print("Failed to open ");
    Serial.println(binPath);
  }

  __sync_synchronize();
  buffer.state = BUF_FREE;  // ok to fill now
  writeIdx ^= 1;
}

void readSensorsCB() {
  icm.getEvent(&rocket.accel, &rocket.gyro, &rocket.temp);
  rocket.altitudeSeaLevel = bmp.readAltitude(rocket.HPA);

  rocket.altitudeGroundLevel = rocket.altitudeSeaLevel - rocket.gnd_alt;

  rocket.millisec = millis();  // sensor sampling time

  averageSeaLevelAlt.addValue(rocket.altitudeSeaLevel);  // Store altitude in averaging buffer

  mainTask.restart();
}

void writeOutputsCB() {
  FastLED.show();
  brakeServo.write(rocket.brakeServoPosition);
  latchServo.write(rocket.latchServoPosition);
}

void serialOutputCB() {
  if (SERIAL_DEBUG) {
    char line[160];
    formatLogCSV(line, sizeof(line), lastLog);
    Serial.print(" log: ");
    Serial.print(line);
  }
}

//LOG  add one log record to the current buffer
void logData() {
  static uint8_t fillIdx = 0;  // active buffer
  logBuf_t &buffer = logBuf[fillIdx];

  if (buffer.state != BUF_FILLING) {
    if (buffer.state == BUF_FREE) {  // claim the free buffer
      buffer.count = 0;
      buffer.state = BUF_FILLING;
    } else {
      return;  // overrun: drop records
    }
  }

  log_t &record = buffer.rec[buffer.count];
  record.millisec = rocket.millisec;
  record.altitude_m = rocket.altitudeGroundLevel;
  record.smaltitude_m = rocket.smoothAltGroundLevel;
  record.accelX_mpss = rocket.accel.acceleration.x;
  record.accelY_mpss = rocket.accel.acceleration.y;
  record.accelZ_mpss = rocket.accel.acceleration.z;
  record.rate_mps = rocket.rate;
  record.brakePosition = rocket.brakeServoPosition;
  record.apogee1 = rocket.apogee1;
  record.apogee2 = rocket.apogee2;
  record.launch = rocket.launch;
  record.latch = rocket.latch;
  record.millivolts = battery.voltage();
  lastLog = record;  // copy for serial debug output

  buffer.count = buffer.count + 1;
  if (buffer.count >= LOG_RECORDS_PER_BUF) {  // buffer full: hand it to core1, switch to the other one
    __sync_synchronize();                     // records complete in memory before core1 can see READY
    buffer.state = BUF_READY;
    fillIdx ^= 1;
  }
}

void loop() {
  tasks0.execute();
}

void loop1() {
  tasks1.execute();
}