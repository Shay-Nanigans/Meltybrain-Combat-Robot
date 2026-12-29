#include <ESP32_ppm.h>
#include <SparkFun_LIS331.h>
#include <Wire.h>
#include <Math.h>
#include <McuBleTerminal.h>
#include <Preferences.h>

//config
float accelDist = 1.8;  //distance between accelerometers in cm
float accelDistFloor = 0.5;
float accelDistCeil = 3.0;
int accel1Orientation = 2;      //orientation of accelerometer1: x=0 y=1 z=2
int accel2Orientation = 2;      //orientation of accelerometer2: x=0 y=1 z=2
bool accelSame = false;          //whether one accel is flipped
int timeoutlength = 1500000;    //how long without a signal before the bot shuts down, in microseconds
long guideLEDwidthMin = 300;    //width of the guide minimum
long guideLEDwidthMax = 1800;   //width of guide at max RPM
long guideLEDRPMmin = 500;      //RPM where the guide LED starts to grow
long guideLEDRPMmax = 6000;     //what RPM it hits the max width
long guideLEDrearSpacing = 50;  //space between front and rear guide colours
long driveLEDwidthMin = 150;    //width of the drive indicator
long driveLEDwidthMax = 450;
long driveWidth = 900;          //valid times to go in direction
int gMax = 370;                 //when Gs hits this point, motor power will be 0
int gThrottle = 350;            //point where motors start to get throttled
int maxPower = 200;             //Maximum PWM duty (max 255)
int driveControlFreq = 4000;    //Oneshot125 is 4000hz Oneshot42 is 12000hz
int telemetryFrequency = 1000;  //frequency of telemetry in ms
const int runningAvgLen = 6;    //how many datapoints to use for the running average
int weaponDirectionRev = -1;
int meltDriveSet = 5;       //melty drive braking speed diviser
int rpmPerPowerMax = 3000;   //limit power until this point
int rpmPerPowerFloor = 120;  //floor of limit
int accelMaxG = 400;

//pins
const int pinPPM = D0;
const int pinLED1 = D1;
const int pinLED2 = D2;
const int pinLED3 = D3;
const int pinMotor1 = D8;
const int pinMotor2 = D9;

//directions relative to "Forwards" in degrees*10
long dirMotor1 = 0;
long dirMotor2 = 1800;
long dirLED = 1420+1800;

//accel variables
LIS331 accel1;
LIS331 accel2;
int16_t a1x;
int16_t a2x;
int16_t a1y;
int16_t a2y;
int16_t a1z;
int16_t a2z;
float a1val;
float a2val;
float a1xOffset = 0;
float a2xOffset = 0;
float a1yOffset = 0;
float a2yOffset = 0;
float a1zOffset = 0;
float a2zOffset = 0;

float a1Arr[runningAvgLen];
float a2Arr[runningAvgLen];
int aArrPos = 0;

//misc variables and objects
ppmReader ppmRX;  //[?? , RStickY, RStickX, LStickY, LStickX, SwL, SwR,??]
int* ppmArray;
long lastRead = 0;
Preferences preferences;

long driveAngle = 0;   //angle of drive, 3600 degrees per rotation
float direction = 0;   //current angle, 3600 degrees per rotation
long weaponSpeed = 0;  //how fast it should be melting
int weaponDirection = 1;
long driveSpeed = 0;  //how fast it should be moving
float rpm = 0;
float meltyTick = 1000000;  //number of microseconds per revolution
long lastTick = 0;          //last time time was calculated
long lastConfig = 0;
long lastTele = 0;  //last time since telemetry sent
long melttime = 0;
int maxReadRPM = 0;
TaskHandle_t accelLoop;
int pinSettings[30];

long processTime = 0;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Wire.begin();
  WirelessSerial.begin("RenegadeBladeTelemetry");

  preferences.begin("storage", false);
  if (preferences.getFloat("accelDist", -1.0) < 0) {
    preferences.putFloat("accelDist", accelDist);
  } else {
    accelDist = preferences.getFloat("accelDist", -1.0);
  }
  preferences.end();

  for (int x = 0; x < 30; x++) {
    pinSettings[x] = -6969;
  }

  // motor initialize
  ledcAttach(pinMotor1, driveControlFreq, 11);
  // setMotor(pinMotor1, 0);

  ledcAttach(pinMotor2, driveControlFreq, 11);
  // setMotor(pinMotor2, 0);

  setMotor(pinMotor1, 0);
  setMotor(pinMotor2, 0);
  delay(1000);
  ledcWrite(pinMotor1, 0);
  ledcWrite(pinMotor2, 0);
  pinSettings[pinMotor1] = -6969;
  pinSettings[pinMotor2] = -6969;

  // accel initialize
  accel1.setI2CAddr(0x18);
  accel2.setI2CAddr(0x19);
  accel1.begin(LIS331::USE_I2C);
  accel2.begin(LIS331::USE_I2C);
  accel1.setFullScale(LIS331::HIGH_RANGE);
  accel2.setFullScale(LIS331::HIGH_RANGE);
  accel1.setODR(LIS331::DR_1000HZ);
  accel2.setODR(LIS331::DR_1000HZ);
  //accelerometers randomly start+-4G, this counteracts that
  for (int i = 0; i < 100; i++) {
    accel1.readAxes(a1x, a1y, a1z);
    accel2.readAxes(a2x, a2y, a2z);
    a1xOffset = a1xOffset + accel1.convertToG(accelMaxG, a1x);
    a1yOffset = a1yOffset + accel1.convertToG(accelMaxG, a1y);
    a1zOffset = a1zOffset + accel1.convertToG(accelMaxG, a1z);
    a2xOffset = a2xOffset + accel2.convertToG(accelMaxG, a2x);
    a2yOffset = a2yOffset + accel2.convertToG(accelMaxG, a2y);
    a2zOffset = a2zOffset + accel2.convertToG(accelMaxG, a2z);
  }
  a1xOffset = a1xOffset / 100;
  a1yOffset = a1yOffset / 100;
  a1zOffset = a1zOffset / 100;
  a2xOffset = a2xOffset / 100;
  a2yOffset = a2yOffset / 100;
  a2zOffset = a2zOffset / 100;
  //if the melty is already spinning, the offsets will be wrong so we ignore them
  if (abs(a1xOffset) > 8) a1xOffset = 0;
  if (abs(a1yOffset) > 8) a1yOffset = 0;
  if (abs(a1zOffset) > 8) a1zOffset = 0;
  if (abs(a2xOffset) > 8) a2xOffset = 0;
  if (abs(a2yOffset) > 8) a2yOffset = 0;
  if (abs(a2zOffset) > 8) a2zOffset = 0;

  //LED init
  pinMode(pinLED1, OUTPUT);
  pinMode(pinLED2, OUTPUT);
  pinMode(pinLED3, OUTPUT);
  //radio init
  //[?? , RStickY, RStickX, LStickY, LStickX, SwL, SwR,??]
  ppmArray = ppmRX.begin(pinPPM);
  ppmRX.start();

  //accel loop start
  xTaskCreatePinnedToCore(accelLoopCode, "accelLoop", 10000, NULL, 1, &accelLoop, 0);

  //wait until radio
  while (ppmRX.newFrame() == 0) {
    if (millis() % 1000 < 500) {
      digitalWriteCheck(pinLED2, 0);
    } else {
      digitalWriteCheck(pinLED2, 255);
    }
    Serial.println("-----");
    Serial.println(accel1.convertToG(accelMaxG, a1z));
    Serial.println(accel2.convertToG(accelMaxG, a2z));
    Serial.println(a1zOffset);
    Serial.println(a2zOffset);
    delay(50);
  }


  digitalWriteCheck(pinLED2, 0);
}

void loop() {
  long thisframe = ppmRX.newFrame();
  if (thisframe != 0) {
    lastRead = thisframe;
    processSignal();
  }

  if (micros() > lastRead + timeoutlength) {
    //safe mode
    digitalWriteCheck(pinLED1, 0);
    digitalWriteCheck(pinLED3, 0);
    if (millis() % 1000 < 500) {
      digitalWriteCheck(pinLED2, 0);
    } else {
      digitalWriteCheck(pinLED2, 255);
    }
    ledcWrite(pinMotor1, 0);
    ledcWrite(pinMotor2, 0);
    pinSettings[pinMotor1] = -6969;
    pinSettings[pinMotor2] = -6969;
    lastTick = micros();
    delay(50);
  } else {

    //active mode
    if (weaponSpeed < 10) {
      for (int i = 1; i < ppmArray[0]; i++) Serial.printf("%d  ", ppmArray[i]);
      Serial.println("");
      Serial.print("Accel: ");
      Serial.print(a1val);
      Serial.print(", ");
      Serial.println(a2val);
      Serial.println(ppmRX.newFrame());
      digitalWriteCheck(pinLED1, 255);
      digitalWriteCheck(pinLED2, 255);
      digitalWriteCheck(pinLED3, 255);
      // digitalWriteCheck(pinLED1, weaponSpeed);
      Serial.print("driveSpeed: ");
      Serial.print(driveSpeed);
      Serial.print(" driveAngle: ");
      Serial.println(driveAngle);
      lastTick = micros();
      regularDrive();
    } else {
      // Serial.println(rpm);
      // if (micros() - processTime > 200) Serial.println(micros() - processTime);
      // processTime = micros();
      calc();

      meltyLED();

      melty();
    }
    //REMOVE THIS DELAY
    // delay(100);
  }
}

//calculates direction pointing (degrees*10)
void calc() {
  long newTime = micros();
  direction = (direction + (3600 * (newTime - lastTick) / meltyTick));
  while (direction > 3600) direction -= 3600;
  if (newTime - lastTick < 1000000) {
    melttime += newTime - lastTick;
  }
  lastTick = newTime;
}

void accelLoopCode(void* pvParameters) {
  while (true) {
    readAccel();
    sendTelemetry();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
void readAccel() {
  accel1.readAxes(a1x, a1y, a1z);
  accel2.readAxes(a2x, a2y, a2z);
  accelCorrection();

  if (ppmArray[6] > 1250 && ppmArray[6] < 1750) {  //60 rpm spoof test
    rpm = 30.0;
  } else {
    //calculate RPM
    if (accelSame) {  //if they are in the same direction, they subtract from each other
      rpm = sqrt(abs(a1val - a2val) / (accelDist * 0.00001118));
    } else {  //double negatives ig
      rpm = sqrt(abs(a1val + a2val) / (accelDist * 0.00001118));
    }
  }
  if (maxReadRPM < rpm) maxReadRPM = rpm;
  meltyTick = 60.0 * 1000000.0 / rpm;
}

//takes raw accelerometer readings and puts it into a1val
void accelCorrection() {
  float a1valtemp;
  float a2valtemp;
  if (accel1Orientation == 0) {
    a1valtemp = accel1.convertToG(accelMaxG, a1x) - a1xOffset;
  } else if (accel1Orientation == 1) {
    a1valtemp = accel1.convertToG(accelMaxG, a1y) - a1yOffset;
  } else {  //it may seem like im picking the z axis as my favorite. Yes. Yes I am.
    a1valtemp = accel1.convertToG(accelMaxG, a1z) - a1zOffset;
  }
  if (accel2Orientation == 0) {
    a2valtemp = accel2.convertToG(accelMaxG, a2x) - a2xOffset;
  } else if (accel2Orientation == 1) {
    a2valtemp = accel2.convertToG(accelMaxG, a2y) - a2yOffset;
  } else {
    a2valtemp = accel2.convertToG(accelMaxG, a2z) - a2zOffset;
  }

  a1val = a1val + (a1valtemp / runningAvgLen) - a1Arr[aArrPos];
  a1Arr[aArrPos] = a1valtemp / runningAvgLen;
  a2val = a2val + (a2valtemp / runningAvgLen) - a2Arr[aArrPos];
  a2Arr[aArrPos] = a2valtemp / runningAvgLen;
  aArrPos = (aArrPos + 1) % runningAvgLen;
}

void melty() {
  if (driveSpeed > 10) {
    if (meltyDirectionLogic(driveAngle, driveWidth * driveSpeed / 255, dirMotor1 + 1800)) {
      setMotor(pinMotor1, weaponDirectionRev * weaponDirection * meltDriveSet);
    } else {
      setMotor(pinMotor1, weaponDirectionRev * weaponDirection * weaponSpeed);
    }
    if (meltyDirectionLogic(driveAngle, driveWidth * driveSpeed / 255, dirMotor2 + 1800)) {
      setMotor(pinMotor2, weaponDirectionRev * weaponDirection * meltDriveSet);
    } else {
      setMotor(pinMotor2, weaponDirectionRev * weaponDirection * weaponSpeed);
    }
  } else {
    setMotor(pinMotor1, gThrottleAdjust(weaponDirectionRev * weaponDirection * weaponSpeed));
    setMotor(pinMotor2, gThrottleAdjust(weaponDirectionRev * weaponDirection * weaponSpeed));
  }
}

void meltyLED() {
  long guideLEDwidth;
  if (rpm < guideLEDRPMmin) {
    guideLEDwidth = guideLEDwidthMin;
  } else if (rpm > guideLEDRPMmax) {
    guideLEDwidth = guideLEDwidthMax;
  } else {
    guideLEDwidth = guideLEDwidthMin + (guideLEDwidthMax - guideLEDwidthMin) * (rpm - guideLEDRPMmin) / (guideLEDRPMmax - guideLEDRPMmin);
  }

  if (ppmArray[6] > 1500) {  // if config mode
    // Serial.println("config");
    if (meltyDirectionLogic(0, guideLEDwidth, dirLED)) {
      digitalWriteCheck(pinLED2, 255);
    } else {
      digitalWriteCheck(pinLED2, 0);
    }
    digitalWriteCheck(pinLED1, 0);
    digitalWriteCheck(pinLED3, 0);
  } else {
    // Serial.println("normal");
    //Guide LED Front
    if (meltyDirectionLogic(0, guideLEDwidth, dirLED)) {
      digitalWriteCheck(pinLED1, 255);
    } else {
      digitalWriteCheck(pinLED1, 0);
    }
    //Guide LED Back
    if (!meltyDirectionLogic(0, guideLEDwidth+2*guideLEDrearSpacing, dirLED)) {
      digitalWriteCheck(pinLED3, 255);
    } else {
      digitalWriteCheck(pinLED3, 0);
    }

    //drive LED
    if (meltyDirectionLogic(driveAngle, driveLEDwidthMin, dirLED) && (driveSpeed > 10)) {
      digitalWriteCheck(pinLED2, 255);
    } else {
      digitalWriteCheck(pinLED2, 0);
    }
  }
}

bool meltyDirectionLogic(long angle, long width, long offset) {
  return (long(direction + offset + angle) % 3600 < width / 2) || (long(direction + offset + angle) % 3600 > (3600 - (width / 2)));
}

//regular drive
void regularDrive() {                            //Crude mixing
  if (weaponSpeed == 0 && ppmArray[6] > 1500) {  //motor test
    if (ppmArray[4] - 1500 < 0) {
      setMotor(pinMotor1, abs(ppmArray[4] - 1500) / 2);
      setMotor(pinMotor2, 0);
    } else if ((ppmArray[4] - 1500 > 0)) {
      setMotor(pinMotor1, 0);
      setMotor(pinMotor2, abs(ppmArray[4] - 1500) / 2);
    } else {
      setMotor(pinMotor1, 0);
      setMotor(pinMotor2, 0);
    }

  } else {
    long leftMotor;
    long rightMotor;

    leftMotor = driveSpeed * (cos(float(driveAngle / 10) * PI / 180) + sin(float(driveAngle / 10) * PI / 180) / 2);
    rightMotor = -(driveSpeed * (cos(float(driveAngle / 10) * PI / 180) - sin(float(driveAngle / 10) * PI / 180) / 2));

    //clamp to 255
    if (max(abs(leftMotor), abs(rightMotor)) > 255) {
      int m = max(abs(leftMotor), abs(rightMotor));
      leftMotor = leftMotor * 255 / m;
      rightMotor = rightMotor * 255 / m;
    }

    //write to motors
    setMotor(pinMotor1, leftMotor);
    setMotor(pinMotor2, rightMotor);
  }
}
//set ledcWrite for drive motor
void setMotor(int pin, int speed) {
  //clamp between -255 to 255
  if (speed > maxPower) {
    speed = maxPower;
  } else if (speed < -maxPower) {
    speed = -maxPower;
  }
  //
  if (speed != pinSettings[pin]) {
    ledcWrite(pin, 512 + speed);
    pinSettings[pin] = speed;
  }
}
int gThrottleAdjust(int setpoint) {
  float g = max(abs(a1val), abs(a2val));
  if (g > gMax) {
    return 0;
  } else if (g > gThrottle) {
    return setpoint * (gMax - g) / (gMax - gThrottle);
  } else {
    return setpoint;
  }
}
int powerRpmCap(int setpoint) {
  int setpointsign = 1;
  if (setpoint < 0) setpointsign = -1;
  setpoint = abs(setpoint);
  if (setpoint > rpmPerPowerFloor && rpm < rpmPerPowerMax) {
    if (setpoint > 255 * rpm / rpmPerPowerMax) setpoint = 255 * rpm / rpmPerPowerMax;
    if (setpoint < rpmPerPowerFloor) setpoint = rpmPerPowerFloor;
  }
  return setpoint * setpointsign;
}

void processSignal() {
  //melting speed
  if (ppmArray[3] > 1050) {
    weaponSpeed = (ppmArray[3] - 1000) / 4;
    if (ppmArray[5] < 1500) {
      weaponDirection = 1;
    } else {
      weaponDirection = -1;
    }
  } else {
    weaponSpeed = 0;
  }

  //driving
  int deltaX = ppmArray[1] - 1500;
  int deltaY = ppmArray[2] - 1500;
  driveAngle = (int(atan2(deltaX, deltaY) * 572.95779513082320876798154814105) + 3600) % 3600;  //57 degrees per rad, but angle is 3600
  if (abs(deltaX) > 10 || abs(deltaY) > 10) {
    if (abs(deltaX) > abs(deltaY)) {
      driveSpeed = abs(deltaX) / 2;
    } else {
      driveSpeed = abs(deltaY) / 2;
    }
  } else {
    driveSpeed = 0;
  }

  //config
  if (weaponSpeed > 0 && ppmArray[6] > 1750) {
    if (millis() > lastConfig + 100) {
      float oldAccelDist = accelDist;
      accelDist = accelDist + (ppmArray[4] - 1500) / 50000.00;
      if (accelDist < accelDistFloor) {
        accelDist = accelDistFloor;
      } else if (accelDist > accelDistCeil) {
        accelDist = accelDistCeil;
      }
      if (accelDist != oldAccelDist) {
        preferences.begin("storage", false);
        preferences.putFloat("accelDist", accelDist);
        preferences.end();
      }

      lastConfig = millis();
    }
  }
}

void digitalWriteCheck(int pin, int setting) {
  if (setting != pinSettings[pin]) {
    if (setting > 0) {
      digitalWrite(pin, HIGH);
    } else {
      digitalWrite(pin, LOW);
    }

    pinSettings[pin] = setting;
  }
}

void sendTelemetry() {
  if (millis() > lastTele + telemetryFrequency) {
    WirelessSerial.print("-----");
    WirelessSerial.print("RPM: " + String(int(rpm)) + " Max: " + String(int(maxReadRPM)));
    WirelessSerial.print("acceldist: " + String(int(accelDist * 1000)));
    WirelessSerial.print("Accel1: " + String(int(a1val)) + " Accel2: " + String(int(a2val)));
    WirelessSerial.print("Meltytime: " + String(int(melttime / 1000)));
    lastTele = millis();
  }
}