// altimeter2026_v3.ino
int fwVersionNumber = 03;  //firmware version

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

Servo brakeServo;               // brakes
Servo latchServo;               // dual deploy latch

Encoder myEnc(6, 7);      //rotary encoder

Adafruit_ICM20649 icm;  // accelerometer
Adafruit_BMP3XX bmp;    // barometric sensor

CRGB leds[NUM_LEDS];

TFT_eSPI tft = TFT_eSPI();  // lcd library instance

RunningAverage altRA(500);  // store 500 measurments (25 seconds of data at 20hz sample rate) in a runningAverage buffer

Battery battery(6000, 8400, BATT_SENSE_PIN, 12);  //2s lipo on 12bit adc

//core0
void mainTaskCB();
void readSensorsCB();
void writeOutputsCB();

Scheduler tasks0;

Task mainTask(15, TASK_FOREVER, &mainTaskCB, &tasks0);
Task readSensors(0, TASK_FOREVER, &readSensorsCB, &tasks0);
Task writeOutputs(15, TASK_FOREVER, &writeOutputsCB, &tasks0);

//core1
void writeSDdataCB();
void displayCB();
void menuCB();

Scheduler tasks1;

Task menu(250, TASK_FOREVER, &menuCB, &tasks1);
Task display(1000, TASK_FOREVER, &displayCB, &tasks1);
Task writeSDdata(0, TASK_FOREVER, &writeSDdataCB, &tasks1);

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

void setup() {
  Serial.begin(115200);
  delay(2000);

  if (SERIAL_DEBUG) Serial.println("Altimeter startup");

  pinMode(SWITCH_PIN, INPUT_PULLUP);  // set encoder button pin high so presses are detected by pulling down to gnd

  tft.init();
  tft.setRotation(2);  // usbport at bottom
  tft.fillScreen(TFT_GREY);
  tft.setCursor(0, 0, 4);                  // Set "cursor" at top left corner of display (0,0) and select font 4
  tft.setTextColor(TFT_GREEN, TFT_BLACK);  // Set the font colour to be white with a black background,
  tft.setTextSize(1);                      //set text size multiplier to 1
  tft.print("Altimeter V");
  tft.println(fwVersionNumber);

  pinMode(BATT_SENSE_PIN, INPUT);
  analogReadResolution(12);
  battery.begin(3300, (10.41 + 6.55) / 6.55, &asigmoidal);

  tft.println("Battery:");
  tft.print(battery.voltage() / 1000.0);
  tft.print("v ");
  // tft.print(battery.level());
  // tft.println("%");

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
  if (SD.exists("/hpa.txt")) {
    HPA = read3File(SD, "/hpa.txt");
    SD.remove("/hpa.txt");
  }  // ground level air pressure in text file
  sprintf(numString, "%05d", HPA);
  writeFile(SD, "/hpa.txt", numString);
  tft.print("HPA:");
  tft.println(HPA);

  if (SD.exists("/target.txt")) {
    TARGET_ALT_M = (int)read3File(SD, "/target.txt") * 0.1;  //store in decimeters, use in M
    SD.remove("/target.txt");
  }                                                        // desired release height in ft in text file
  sprintf(numString, "%05d", (int)(TARGET_ALT_M * 10.0));  //store in Decimeters
  writeFile(SD, "/target.txt", numString);
  tft.print("target ft:");
  tft.println(TARGET_ALT_M * M2FEET);

  if (SD.exists("/deploydelay.txt")) {
    deployDelay = read3File(SD, "/deploydelay.txt");
    SD.remove("/deploydelay.txt");
  }  // desired release height in ft in text file
  sprintf(numString, "%05d", deployDelay);
  writeFile(SD, "/deploydelay.txt", numString);
  tft.print("deploy: ");
  tft.println(deployDelay);

  FLIGHT_NUM = read3File(SD, "/fn.txt");  // desired release height in ft in text file

  FLIGHT_NUM = FLIGHT_NUM + 1;
  //FLIGHT_NUM = 1;    //for resetting
  tft.print("FN:");
  tft.println(FLIGHT_NUM);

  if (SD.exists("/fn.txt")) {
    SD.remove("/fn.txt");
  }
  sprintf(numString, "%05d", FLIGHT_NUM);
  writeFile(SD, "/fn.txt", numString);

  sprintf(rocketLog, "FN%05dlog.txt", FLIGHT_NUM);  // setup logfile name

  if (SD.exists("/latchopen.txt")) { LATCH_OPEN = read3File(SD, "/latchopen.txt"); }
  if (SD.exists("/latchshut.txt")) { LATCH_CLOSE = read3File(SD, "/latchcshut.txt"); }
  if (SD.exists("/brakeopen.txt")) { BRAKE_OPEN = read3File(SD, "/brakeopen.txt"); }
  if (SD.exists("/brakeshut.txt")) { BRAKE_CLOSE = read3File(SD, "/brakeshut.txt"); }

  if (SERIAL_DEBUG) {
    Serial.print("HPA = ");
    Serial.println(HPA);
    Serial.print("Read deploydelay.txt and got delay  = ");
    Serial.println(deployDelay);
    Serial.print("Read target.txt and got target  = ");
    Serial.println(TARGET_ALT_M * M2FEET);
    Serial.print("Read fn.txt and got FN  = ");
    Serial.println(FLIGHT_NUM);
  }

  brakeServo.attach(BRAKE_SERVO_PIN, 1000, 2000);
  latchServo.attach(LATCH_SERVO_PIN, 1000, 2000);

  if (!icm.begin_I2C()) {
    if (SERIAL_DEBUG) Serial.println("Failed to find ICM20649 chip");
    tft.println("ACCEL fail");

    while (1) {
      delay(10);
    }
    if (SERIAL_DEBUG) Serial.println("ICM20649 Found!");
    tft.println("ACCEL ok");
  }
  icm.setAccelDLPF();
  icm.setAccelRange(ICM20649_ACCEL_RANGE_30_G);
  icm.setGyroRange(ICM20649_GYRO_RANGE_500_DPS);
  icm.setAccelRateDivisor(4);
  uint16_t accel_divisor = icm.getAccelRateDivisor();
  float accel_rate = 1125 / (1.0 + accel_divisor);

  Serial.print("Accelerometer data rate divisor set to: ");
  Serial.println(accel_divisor);
  Serial.print("Accelerometer data rate (Hz) is approximately: ");
  Serial.println(accel_rate);

  icm.setGyroRateDivisor(4);
  uint8_t gyro_divisor = icm.getGyroRateDivisor();
  float gyro_rate = 1100 / (1.0 + gyro_divisor);

  Serial.print("Gyro data rate divisor set to: ");
  Serial.println(gyro_divisor);
  Serial.print("Gyro data rate (Hz) is approximately: ");
  Serial.println(gyro_rate);

  if (!bmp.begin_I2C()) {  // hardware I2C mode, can pass in address & alt Wire
    if (SERIAL_DEBUG) Serial.println("Could not find a valid BMP3 sensor, check wiring!");
    tft.println("BMP fail");
    while (1)
      ;
  }
  // Set up oversampling and filter initialization
  bmp.setTemperatureOversampling(BMP3_NO_OVERSAMPLING);
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_2X);
  bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
  bmp.setOutputDataRate(BMP3_ODR_100_HZ);  //option changed from   BMP3_ODR_50_HZ

  if (SERIAL_DEBUG) Serial.println("BMP390 Found!");
  tft.println("BMP ok");

  Wire.setClock(400000);   // higher speed IIC for sensors

  FastLED.addLeds<WS2812, DATA_PIN>(leds, NUM_LEDS);  // GRB ordering is assumed
  leds[0] = CRGB::Red;
  FastLED.show();

  if (SERIAL_DEBUG) Serial.println("averaging sensor altitude readings ...");
  tft.println("averaging...");
  for (int i = 0; i < 300; i++) {  // take readings for 15 sec
    bmp.performReading();
    altRA.addValue(bmp.readAltitude(HPA));
    delay(25);
    leds[0] = CRGB::Blue;
    FastLED.show();
    delay(25);
    leds[0] = CRGB::Yellow;
    FastLED.show();
  }

  leds[0] = CRGB::Red;
  FastLED.show();

  ini_alt = altRA.getAverageLast(100);  // set base altitude average of last 5 sec. of readings
  gnd_alt = ini_alt;
  altRA.clear();  //clear running average data, max and min will only be from this point on

  if (SERIAL_DEBUG) Serial.println(gnd_alt);
  tft.print("GND: ");
  tft.println(gnd_alt * M2FEET);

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

  sprintf(dataString, "FN: %d, GND: %4.2f, Target: %4.2f, HPA: %d, Delay: %d\n", FLIGHT_NUM, gnd_alt * M2FEET, TARGET_ALT_M * M2FEET, HPA, deployDelay);
  appendFile(SD, rocketLog, dataString);  // headers for data file
                                          //FlightNum, seconds, altitude(ft), rate(m/s), ground level (ft), max(ft), brakesrvo, latchsrvo, launch, apogee1, apogee2, X, Y, Z(m/s^2), batt(mV)
  appendFile(SD, rocketLog, "FN, seconds, altitude(ft), rate(m/s), ground level (ft), max(ft), brakesvo, latchsvo, launch, apogee1, apogee2, X, Y, Z(m/s^2), battery(mV)\n");
}

void setup1() {
  delay(1);
}

void displayCB() {
  tft.setCursor(5, 0, 4);
  tft.setTextColor(TFT_BLUE, TFT_BLACK);  //blue is actual red
  //topline
  tft.print("V");
  tft.print(fwVersionNumber);
  tft.print("FN");
  tft.print(FLIGHT_NUM);
  tft.print(" ");
  dtostrf((battery.voltage() / 1000.0), 2, 2, battString);
  tft.println(battString);
  tft.print("v");
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  //Alt
  tft.setCursor(0, 1 * PIXELPERLINE, 4);
  tft.print("h: ");
  tft.print(dif_alt * M2FEET);
  tft.print(" s");
  tft.println(round(millis() / 1000), 0);  // display without decimals
  //Max
  tft.setCursor(0, 2 * PIXELPERLINE, 4);
  tft.print("Max: ");
  tft.print((altRA.getMax() - gnd_alt) * M2FEET);
}

void menuCB() {
  // MENU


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
    tft.println((int)round(TARGET_ALT_M * M2FEET));
    //HPA
    tft.setCursor(0, 4 * PIXELPERLINE, 4);
    tft.print("HPA: ");
    tft.println(HPA);
    //Chute
    tft.setCursor(0, 5 * PIXELPERLINE, 4);
    tft.print("Deploy: ");
    tft.println(deployDelay);
    //Chute
    tft.setCursor(0, 6 * PIXELPERLINE, 4);
    tft.print("LA12: ");
    tft.print(apogee1_detected);
    tft.print(apogee2_detected);
    tft.println(launch_detected);

    //BrakeStatus
    tft.setCursor(0, 7 * PIXELPERLINE, 4);
    tft.print("Brakes: ");
    if (brakeServoPosition == BRAKE_OPEN) {
      tft.print("OPEN");
    } else if (brakeServoPosition == BRAKE_CLOSE) {
      tft.print("SHUT");
    } else {
      tft.print(map(brakeServoPosition, BRAKE_CLOSE, BRAKE_OPEN, 0, 100));
      tft.print("%");
    }
    //LatchStatus
    tft.setCursor(0, 8 * PIXELPERLINE, 4);
    tft.print("Latch: ");
    if (latchServoPosition == LATCH_OPEN) {
      tft.print("OPEN ");
    } else if (latchServoPosition == LATCH_CLOSE) {
      tft.print("CLOSE");
    } else {
      tft.print(map(latchServoPosition, LATCH_OPEN, LATCH_CLOSE, 0, 100));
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
    tft.println((int)round(TARGET_ALT_M * M2FEET));
    //HPA
    tft.setCursor(0, 4 * PIXELPERLINE, 4);
    tft.print("HPA: ");
    tft.println(HPA);
    //Chute
    tft.setCursor(0, 5 * PIXELPERLINE, 4);
    tft.print("Deploy: ");
    tft.println(deployDelay);
    //BrakeEndpoints
    tft.setCursor(0, 6 * PIXELPERLINE, 4);
    tft.print("BrkMin:");
    tft.println(BRAKE_CLOSE);
    tft.setCursor(0, 7 * PIXELPERLINE, 4);
    tft.print("BrkMax:");
    tft.println(BRAKE_OPEN);
    //LatchEndpoints
    tft.setCursor(0, 8 * PIXELPERLINE, 4);
    tft.print("LtchMin:");
    tft.println(LATCH_OPEN);
    tft.setCursor(0, 9 * PIXELPERLINE, 4);
    tft.print("LtchMax:");
    tft.println(LATCH_CLOSE);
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
      if (brakeServoPosition == BRAKE_OPEN) {
        tft.print("OPEN");
      } else if (brakeServoPosition == BRAKE_CLOSE) {
        tft.print("SHUT");
      } else {
        tft.print(map(brakeServoPosition, 1220, 1925, 0, 100));
        tft.print("%");
      }
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 25:
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.print("Brakes: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      if (brakeServoPosition == BRAKE_OPEN) {
        tft.print("OPEN ");
      } else if (brakeServoPosition == BRAKE_CLOSE) {
        tft.print("SHUT");
      } else {
        tft.print(map(brakeServoPosition, 1220, 1925, 0, 100));
        tft.print("%");
      }
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain

      if (knobInc) {
        switch (knobInc) {
          case 1:
            brakeServoPosition = BRAKE_OPEN;
            break;
          case -1:
            brakeServoPosition = BRAKE_CLOSE;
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
      if (latchServoPosition == LATCH_OPEN) {
        tft.print("OPEN");
      } else if (latchServoPosition == LATCH_CLOSE) {
        tft.print("CLOSE");
      } else {
        tft.print(map(latchServoPosition, 2000, 1000, 0, 100));
        tft.print("%");
      }
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 35:
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.print("Latch: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      if (latchServoPosition == LATCH_OPEN) {
        tft.print("OPEN ");
      } else if (latchServoPosition == LATCH_CLOSE) {
        tft.print("CLOSE");
      } else {
        tft.print(map(latchServoPosition, 2000, 1000, 0, 100));
        tft.print("%");
      }
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (knobInc) {
        switch (knobInc) {
          case 1:
            latchServoPosition = LATCH_CLOSE;
            break;
          case -1:
            latchServoPosition = LATCH_OPEN;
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
      tft.println((int)round(TARGET_ALT_M * M2FEET));
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 115:
      tft.setCursor(0, 3 * PIXELPERLINE, 4);
      tft.print("Target: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println((int)round(TARGET_ALT_M * M2FEET));
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      TARGET_ALT_M = TARGET_ALT_M + (knobInc * FEET2M);  //increment by foot
      break;

    case 120:                                  // HPA
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.setCursor(0, 4 * PIXELPERLINE, 4);
      tft.print("HPA: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(HPA);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 125:
      tft.setCursor(0, 4 * PIXELPERLINE, 4);
      tft.print("HPA: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(HPA);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      HPA = HPA + knobInc;
      break;

    case 130:  //deploy
      tft.setCursor(0, 5 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("Deploy: ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(deployDelay);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 135:
      tft.setCursor(0, 5 * PIXELPERLINE, 4);
      tft.print("Deploy: ");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(deployDelay);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      deployDelay = deployDelay + 100 * knobInc;
      break;

    case 140:  //brakeMin
      tft.setCursor(0, 6 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("BrkMin:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(BRAKE_CLOSE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 145:
      tft.setCursor(0, 6 * PIXELPERLINE, 4);
      tft.print("BrkMin:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(BRAKE_CLOSE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      BRAKE_CLOSE = BRAKE_CLOSE + 5 * knobInc;
      brakeServoPosition = BRAKE_CLOSE;
      break;

    case 150:  //brakeMax
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("BrkMax:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(BRAKE_OPEN);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 155:
      tft.setCursor(0, 7 * PIXELPERLINE, 4);
      tft.print("BrkMax:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(BRAKE_OPEN);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      BRAKE_OPEN = BRAKE_OPEN + 5 * knobInc;
      brakeServoPosition = BRAKE_OPEN;
      break;

    case 160:  //latchMin
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("LtchMin:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(LATCH_OPEN);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 165:
      tft.setCursor(0, 8 * PIXELPERLINE, 4);
      tft.print("LtchMin:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(LATCH_OPEN);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      LATCH_OPEN = LATCH_OPEN + 5 * knobInc;
      latchServoPosition = LATCH_OPEN;
      break;

    case 170:  //latchMax
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("LtchMax:");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      tft.println(LATCH_CLOSE);
      if (switchClick) menuState = menuState + 5;
      menuState = menuState + 10 * knobInc;
      break;
    case 175:
      tft.setCursor(0, 9 * PIXELPERLINE, 4);
      tft.print("LtchMax:");
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.println(LATCH_CLOSE);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain
      if (switchClick) menuState = menuState - 5;
      LATCH_CLOSE = LATCH_CLOSE + 5 * knobInc;
      latchServoPosition = LATCH_CLOSE;
      break;


    case 180:  //Save
      tft.setCursor(0, 10 * PIXELPERLINE, 4);
      tft.setTextColor(TFT_BLACK, TFT_WHITE);  //highlite
      tft.print("   SAVE   ");
      tft.setTextColor(TFT_WHITE, TFT_BLACK);  //plain

      if (switchClick) menuState = 0;  //Click to save
      {
        if (SD.exists("/target.txt")) SD.remove("/target.txt");
        sprintf(numString, "%05d", (int)(TARGET_ALT_M * 10.0));  //store in decimeters
        writeFile(SD, "/target.txt", numString);

        if (SD.exists("/latchopen.txt")) SD.remove("/latchopen.txt");
        sprintf(numString, "%05d", LATCH_OPEN);
        writeFile(SD, "/latchopen.txt", numString);

        if (SD.exists("/latchshut.txt")) SD.remove("/latchshut.txt");
        sprintf(numString, "%05d", LATCH_CLOSE);
        writeFile(SD, "/latchshut.txt", numString);

        if (SD.exists("/brakeopen.txt")) SD.remove("/brakeopen.txt");
        sprintf(numString, "%05d", BRAKE_OPEN);
        writeFile(SD, "/brakeopen.txt", numString);

        if (SD.exists("/brakeshut.txt")) SD.remove("/brakeshut.txt");
        sprintf(numString, "%05d", BRAKE_CLOSE);
        writeFile(SD, "/brakeshut.txt", numString);

        if (SD.exists("/hpa.txt")) SD.remove("/hpa.txt");
        sprintf(numString, "%05d", HPA);
        writeFile(SD, "/hpa.txt", numString);

        if (SD.exists("/deploydelay.txt")) SD.remove("/deploydelay.txt");
        sprintf(numString, "%05d", deployDelay);
        writeFile(SD, "/deploydelay.txt", numString);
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
  leds[0] = CRGB::Green;

  currentTime = millis();
  deltaT = (currentTime - lastloop) / 1000.0;  // Convert to seconds
  lastloop = currentTime;

  // Calculate rate
  if (altRA.getCount() >= SAMPLE_WINDOW) {                   // calculate once 20samples stored
    float newest = altRA.getAverageLast(SAMPLE_WINDOW / 2);  // Average of newest half
    float older = altRA.getAverageLast(SAMPLE_WINDOW);       // Average of all SAMPLE_WINDOW readings
    rate = (newest - older) / deltaT;                        // rate of change between the averages
  }

  // test for flight states:
  // no launch
  if (!launch_detected) {  //hasn't launched, keep updating Ground level
    // Check if we need to correct for drift
    dif_alt = current_alt - gnd_alt;
    if (abs(dif_alt) > DRIFT_THRESHOLD_M) {
      gnd_alt = altRA.getAverage();  // Reset groundlevel  using running average
      // i think this is redundant, but leaving for double check...
      //dif_alt = current_alt - gnd_alt;  // reset current height to gnd so it doesn't jummp as gnd changed.
    }

    if (rate > LAUNCH_THRESHOLD_MpS) {  // moving up at > 10m/s
      launch_detected = true;

      if (SERIAL_DEBUG) {
        Serial.println("Launch detected!");
        Serial.print("Launch velocity: ");
        Serial.print(rate);
        Serial.println(" m/s");
      }
    }
  } else {                            // launched! update altitude
    dif_alt = current_alt - gnd_alt;  // setting dif_alt each loop
  }

  if (launch_detected && !(apogee1_detected || apogee2_detected)) {  // flying up, neither apogee
    //method 1 average compare:
    if ((altRA.getMax() - altRA.getAverageLast(6)) > APOGEE_THRESHOLD_M) {  // if max is 20 more then average of last 0.2 sec, apogee happened
      apogee1_detected = true;
      apogeeTime = millis();
    }

    //method 2 max inflection:
    if (prevMax_alt > altRA.getMax() && !maxInflected) {  //check if max is not increasing..
      maxInflectTime = millis();
      maxInflected = true;
    }
    if (prevMax_alt <= altRA.getMax()) {
      prevMax_alt = altRA.getMax();  // record max alt
      maxInflected = false;
    }
    if (maxInflected && (millis() - maxInflectTime > 330)) {  //if it was not inxreasing for 1/3 sec then apogee...
      apogee2_detected = true;
      apogeeTime = millis();
    }
  }

  if (apogee1_detected || apogee2_detected) {   // has turned around
    if (millis() - apogeeTime > deployDelay) {  //deploy delay is in ms of a sec so 10000 ms = 10 s
      latchServoPosition = LATCH_OPEN;
    }
  }

  //LOGGING

  //fill datastring with logging data:
  //FlightNum, seconds, altitude(ft), rate(m/s), ground level (ft), max(ft), brakesrvo, latchsrvo, launch, apogee1, apogee2, X, Y, Z(m/s^2), batt(mV)
  sprintf(dataString, "FN%d,%4.3f,%4.2f,%4.2f,%4.2f,%4.2f,%d,%d,%d,%d,%d,%4.1f,%4.1f,%4.1f,%d\n",
          FLIGHT_NUM, currentTime * .001, dif_alt * M2FEET, rate, gnd_alt * M2FEET, (altRA.getMax() - ini_alt) * M2FEET,
          brakeServoPosition, latchServoPosition, launch_detected, apogee1_detected, apogee2_detected,
          (float)accel.acceleration.x, (float)accel.acceleration.y, (float)accel.acceleration.z, battery.voltage());

  // fill buffer
  if (i <= 9000) {
    i += sprintf(buffer + i, dataString);
  }
}

void readSensorsCB() {
  //  /* Get a new normalized sensor event */
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;

  icm.getEvent(&accel, &gyro, &temp);
  current_alt = bmp.readAltitude(HPA);
  altRA.addValue(current_alt);  // Store actual altitude
}

void writeSDdataCB() {
  if (i > 9000) {
    appendFile(SD, rocketLog, buffer);
    i = 0;
  }
}

void writeOutputsCB() {
  FastLED.show();
  brakeServo.write(brakeServoPosition);
  latchServo.write(latchServoPosition);
}

void serialOutputCB() {
  serialLoop = millis();
  if (SERIAL_DEBUG) {

    Serial.print(" hZ:");
    float deltaMs = (float)(millis() - lastloop);
    if (deltaMs > 0) {
      Serial.print(1000.0 / deltaMs);
    } else {
      Serial.print("--");
    }
    Serial.print(" menuState ");
    Serial.print(menuState);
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