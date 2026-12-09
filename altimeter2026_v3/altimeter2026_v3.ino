// altimeter2026_v3.ino
#define FW_VERSION 03  //firmware version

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

Servo brakeServo;  // brakes
Servo latchServo;  // dual deploy latch

Encoder myEnc(6, 7);  //rotary encoder

Adafruit_ICM20649 icm;  // accelerometer
Adafruit_BMP3XX bmp;    // barometric sensor

CRGB leds[NUM_LEDS];  //rgb led

TFT_eSPI tft = TFT_eSPI();  // display screen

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
void writeSDdataCB();
void displayCB();
void menuCB();

Scheduler tasks1;

Task menu(250, TASK_FOREVER, &menuCB, &tasks1);           // 4 hz, turned off at launch
Task display(250, TASK_FOREVER, &displayCB, &tasks1);     // 4 hz
Task writeSDdata(0, TASK_ONCE, &writeSDdataCB, &tasks1);  // run from main loop

//logging function to append data to the end of the file
void appendFile(SDClass &fs, const char *path, const char *message) {
  //Serial.printf("Appending to file: %s\n", path);  // don't do serial upon sucess, slows it down
  File file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.print("Failed to open");
    Serial.print(path);
    Serial.println(" for appending");
    return;
  }
  file.seek(EOF);
  if (file.print(message)) {
    //Serial.print("");   // don't do serial for speedup
  } else {
    Serial.println("Append failed");
  }
  file.close();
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
      // match files ending in "log.txt" (format: FN#####log.txt)
      if (len >= 7 && strcmp(name + len - 7, "log.txt") == 0) {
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

  // Send file
  auto sendFile = [&](int index) {
    char path[22];
    snprintf(path, sizeof(path), "/%s", fileList[index]);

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
    Serial.println(" bytes) ---");

    uint8_t buf[512];
    long bytesSent = 0;
    while (file.available()) {
      int bytesRead = file.read(buf, sizeof(buf));
      if (bytesRead > 0) {
        Serial.write(buf, bytesRead);
        bytesSent += bytesRead;
      }
    }
    file.close();

    Serial.println();
    Serial.print("--- END ");
    Serial.print(fileList[index]);
    Serial.print(" --- ");
    Serial.print(bytesSent);
    Serial.println(" bytes sent");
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
  char numString[6];            // short string for logging fn
  if (SD.exists("/hpa.txt")) {  // ground level air pressure in text file
    rocket.HPA = read3File(SD, "/hpa.txt");
    SD.remove("/hpa.txt");
  }
  sprintf(numString, "%05d", rocket.HPA);
  writeFile(SD, "/hpa.txt", numString);
  tft.print("HPA:");
  tft.println(rocket.HPA);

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

  sprintf(rocketLog, "FN%05dlog.txt", rocket.FLIGHT_NUM);  // setup logfile name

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

  brakeServo.attach(BRAKE_SERVO_PIN, 1000, 2000);
  rocket.brakeServoPosition = rocket.BRAKE_CLOSE;

  latchServo.attach(LATCH_SERVO_PIN, 1000, 2000);
  rocket.latchServoPosition = rocket.LATCH_OPEN;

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

  // log data header to card

  sprintf(dataString, "FN: %d, GND: %4.2f, Target: %4.2f, HPA: %d, Delay: %d\n", rocket.FLIGHT_NUM, rocket.gnd_alt * M2FEET, rocket.TARGET_ALT_M * M2FEET, rocket.HPA, rocket.DEPLOY_DELAY);
  appendFile(SD, rocketLog, dataString);  // headers for data file
                                          //FlightNum, seconds, altitude(ft), rate(m/s), ground level (ft), max(ft), brakesrvo, latchsrvo, launch, apogee1, apogee2, X, Y, Z(m/s^2), batt(mV)
  appendFile(SD, rocketLog, "FN, seconds, altitude(ft), rate(m/s), ground level (ft), max(ft), brakesvo, latchsvo, launch, apogee1, apogee2, X, Y, Z(m/s^2), battery(mV)\n");

  //start core0 tasks
  readSensors.enable();
  writeOutputs.enable();
  if (SERIAL_DEBUG) { serialOutput.enable(); }

  // start core1 tasks
  menu.enable();
  display.enable();

  // not enabled
  //mainTask
  //writeSDdata


  rp2040.resumeOtherCore();  // turn on core 1 again
}

void setup1() {
  delay(1);
}

void displayCB() {
  char battString[8];  // short battery "7.55v" string
  tft.setCursor(5, 0, 4);
  tft.setTextColor(TFT_BLUE, TFT_BLACK);  //blue is actually red on lcd
  //topline
  tft.print("V");
  tft.print(FW_VERSION);
  tft.print("FN");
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
  tft.print(" s");
  tft.println(round(millis() / 1000), 0);  // display without decimals
  //Max
  tft.setCursor(0, 2 * PIXELPERLINE, 4);
  tft.print("Max: ");
  tft.print((averageSeaLevelAlt.getMax() - rocket.gnd_alt) * M2FEET);
}

void menuCB() {                  // MENU
  static int menuState = 0;      // state numbers ending in 0 are states, ending in 5 are edit modes
  static int prevMenuState = 0;  // for detecting change of menustate
  int knobInc = 0;               // increment
  static bool lcdUpdate = 1;
  bool switchClick = 0;            // store encoder switch state
  static long oldPosition = -999;  // for encoder
  char numString[5];               // short string for logging fn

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
    tft.setCursor(0, 3 * PIXELPERLINE, 4);
    tft.print("Target: ");
    tft.println((int)round(rocket.TARGET_ALT_M * M2FEET));
    //HPA
    tft.setCursor(0, 4 * PIXELPERLINE, 4);
    tft.print("HPA: ");
    tft.println(rocket.HPA);
    //Chute
    tft.setCursor(0, 5 * PIXELPERLINE, 4);
    tft.print("Deploy: ");
    tft.println(rocket.DEPLOY_DELAY);
    //Chute
    tft.setCursor(0, 6 * PIXELPERLINE, 4);
    tft.print("LA12: ");
    tft.print(rocket.apogee1);
    tft.print(rocket.apogee2);
    tft.println(rocket.launch);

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
    tft.setCursor(0, 3 * PIXELPERLINE, 4);
    tft.print("Target: ");
    tft.println((int)round(rocket.TARGET_ALT_M * M2FEET));
    //HPA
    tft.setCursor(0, 4 * PIXELPERLINE, 4);
    tft.print("HPA: ");
    tft.println(rocket.HPA);
    //Chute
    tft.setCursor(0, 5 * PIXELPERLINE, 4);
    tft.print("Deploy: ");
    tft.println(rocket.DEPLOY_DELAY);
    //BrakeEndpoints
    tft.setCursor(0, 6 * PIXELPERLINE, 4);
    tft.print("BrkMin:");
    tft.println(rocket.BRAKE_CLOSE);
    tft.setCursor(0, 7 * PIXELPERLINE, 4);
    tft.print("BrkMax:");
    tft.println(rocket.BRAKE_OPEN);
    //LatchEndpoints
    tft.setCursor(0, 8 * PIXELPERLINE, 4);
    tft.print("LtchMin:");
    tft.println(rocket.LATCH_OPEN);
    tft.setCursor(0, 9 * PIXELPERLINE, 4);
    tft.print("LtchMax:");
    tft.println(rocket.LATCH_CLOSE);
    tft.setCursor(0, 10 * PIXELPERLINE, 4);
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
      tft.setCursor(0, 3 * PIXELPERLINE, 4);
      tft.print("Target: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println((int)round(rocket.TARGET_ALT_M * M2FEET));
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 115:
      tft.setCursor(0, 3 * PIXELPERLINE, 4);
      tft.print("Target: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println((int)round(rocket.TARGET_ALT_M * M2FEET));
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.TARGET_ALT_M += (knobInc * FEET2M);  //increment by foot
      break;

    case 120:                                  // HPA
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.setCursor(0, 4 * PIXELPERLINE, 4);
      tft.print("HPA: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(rocket.HPA);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 125:
      tft.setCursor(0, 4 * PIXELPERLINE, 4);
      tft.print("HPA: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.HPA);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.HPA += knobInc;
      break;

    case 130:  //deploy
      tft.setCursor(0, 5 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("Deploy: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(rocket.DEPLOY_DELAY);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 135:
      tft.setCursor(0, 5 * PIXELPERLINE, 4);
      tft.print("Deploy: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.DEPLOY_DELAY);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.DEPLOY_DELAY += 100 * knobInc;
      break;

    case 140:  //brakeMin
      tft.setCursor(0, 6 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("BrkMin:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(rocket.BRAKE_CLOSE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 145:
      tft.setCursor(0, 6 * PIXELPERLINE, 4);
      tft.print("BrkMin:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.BRAKE_CLOSE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.BRAKE_CLOSE += 5 * knobInc;
      rocket.brakeServoPosition = rocket.BRAKE_CLOSE;
      break;

    case 150:  //brakeMax
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("BrkMax:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(rocket.BRAKE_OPEN);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 155:
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.print("BrkMax:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.BRAKE_OPEN);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.BRAKE_OPEN += 5 * knobInc;
      rocket.brakeServoPosition = rocket.BRAKE_OPEN;
      break;

    case 160:  //latchMin
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("LtchMin:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(rocket.LATCH_OPEN);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 165:
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.print("LtchMin:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.LATCH_OPEN);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.LATCH_OPEN += 5 * knobInc;
      rocket.latchServoPosition = rocket.LATCH_OPEN;
      break;

    case 170:  //latchMax
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("LtchMax:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(rocket.LATCH_CLOSE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 175:
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.print("LtchMax:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(rocket.LATCH_CLOSE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      rocket.LATCH_CLOSE += 5 * knobInc;
      rocket.latchServoPosition = rocket.LATCH_CLOSE;
      break;


    case 180:  //Save
      tft.setCursor(0, 10 * PIXELPERLINE, 4);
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
  leds[0] = CRGB::Green;

  rocket.smoothAlt = averageSeaLevelAlt.getAverageLast(4);

  rocket.deltaT = (rocket.millisec - lastloop) * 0.001;  // Convert to seconds
  lastloop = rocket.millisec;

  // Calculate rate
  if (averageSeaLevelAlt.getCount() >= SAMPLE_WINDOW) {                   // calculate once 20 samples stored
    float newest = averageSeaLevelAlt.getAverageLast(SAMPLE_WINDOW / 2);  // Average of newest half  (0.1 sec)
    float older = averageSeaLevelAlt.getAverageLast(SAMPLE_WINDOW);       // Average of all SAMPLE_WINDOW readings (0.2 sec)
    rocket.rate = (newest - older) / (5 * rocket.deltaT);                 // averages are 5 deltas apart
  }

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
    if (rocket.maxInflected && (rocket.millisec - maxInflectTime > 333)) {  //if it was not inxreasing for 1/3 sec then apogee...
      rocket.apogee2 = true;
      rocket.apogeeTime = rocket.millisec;
    }
  }

  if (rocket.apogee1 || rocket.apogee2) {                             // has an apogee, so open latch after deploy delay time
    if (rocket.millisec - rocket.apogeeTime > rocket.DEPLOY_DELAY) {  //deploy delay is in ms of a sec so 10000 ms = 10 s
      rocket.latchServoPosition = rocket.LATCH_OPEN;
    }
  }
  logData();
}

//LOG
void logData() {
  //fill datastring with logging data:

  //millisec,altitude_m,smaltitude_m,accelX_mpss,accelY_mpss,accelZ_mpss,rate_mps,brakePosition,apogee1,apogee2,launch,latch, millivolts

  sprintf(dataString, "FN%d,%4.3f,%4.2f,%4.2f,%4.2f,%4.2f,%d,%d,%d,%d,%d,%4.1f,%4.1f,%4.1f,%d\n",
          rocket.FLIGHT_NUM, rocket.millisec * .001, rocket.altitudeGroundLevel * M2FEET,
          rocket.rate, rocket.gnd_alt * M2FEET, (averageSeaLevelAlt.getMax() - rocket.gnd_alt) * M2FEET,
          rocket.brakeServoPosition, rocket.latchServoPosition, rocket.launch,
          rocket.apogee1, rocket.apogee2, (float)rocket.accel.acceleration.x,
          (float)rocket.accel.acceleration.y, (float)rocket.accel.acceleration.z, battery.voltage());

  // add line to buffer
  if (rocket.bufferIndex <= 9000) {
    rocket.bufferIndex += sprintf((buffer + rocket.bufferIndex), dataString);
  }

  if (rocket.bufferIndex > 9000) {
    if (!writeSDdata.isEnabled()) {  // if it's not going, restart sd write
      writeSDdata.setInterval(0);
      writeSDdata.restart();
    }
  }
}

void writeSDdataCB() {  //if buffer is getting full, write to SD, only runs once

  appendFile(SD, rocketLog, buffer);
  rocket.bufferIndex = 0;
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
    Serial.print(" dataString: ");
    Serial.println(dataString);
  }
}

void loop() {
  tasks0.execute();
}

void loop1() {
  tasks1.execute();
}