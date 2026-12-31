// doesnt disconnet serial :(
#include "DualMC33926MotorShield.h"   //Pololu 3A motor shield 
                                      // speed input vales 0-400

DualMC33926MotorShield md;           // fans are 24V 4" SEAFLO 3A Max

#define MOTORTHRESHOLD 50           // where the fans start spinning
#define PRINTCHANGES false

// Pins used by mc33926
//    A0 - M1FB
//    A1 - M2FB
//    4 - D2
//    7  - m1DIR
//    8  - m2DIR
//    9  - m1PWM
//    10 - m2PWM
//    12 - SF

int serialpin = 2;  // SPDT center terminal to ground (14)
int manualpin = 3;  // serial-manual switch 
int knobpin = A2;    // pot knob pin for manual speed or max serial speed  (also GND, +5V)

int knobpos;
int switchpos;
int prev_switch = 0;
int prev_knob = 0;

int LSpeed;
int RSpeed;

byte bytesBuffer[6] = {0};
bool serialActive = true;  // Flag to manage serial connection
unsigned long lastReceivedTime = 0;
const unsigned long timeoutInterval = 1000;  // Timeout interval in milliseconds
bool serialConnected = false;

// Threshold values for 0% and 100% in DRSM (these are the stop and full-speed byte patterns)
const byte stopByte[] = {0x00, 0x00};  // Expected stop pattern at 0% (e.g., 00 00)
const byte fullSpeedByte[] = {0xFF, 0xFF}; // Expected full-speed pattern at 100% (e.g., FF FF)


// SETUP ***********************************************

void setup() {
  Serial.begin(115200);  // Start serial communication
  md.init();
  pinMode(serialpin, INPUT_PULLUP);
  pinMode(manualpin, INPUT_PULLUP);
}


void loop() {
  handleSerial();
  switchloop();
  printcurrent();
}

// Handle serial communication state
void handleSerial() {
  // Only check for serial when needed (during setup or re-connection)
  if (serialConnected && Serial.available() > 0) {
    char incomingByte = Serial.read();
  //  Serial.print("Received: ");
  //  Serial.println(incomingByte);
    lastReceivedTime = millis();  // Reset inactivity timer
  }

  // If serial is disconnected, stop checking serial entirely
  if (!serialConnected) {
    return;  // Do nothing if serial is disconnected
  }

  // Check for timeout on serial disconnection
  if (serialConnected && (millis() - lastReceivedTime > timeoutInterval)) {
    serialConnected = false;
   // Serial.println("Serial connection lost.");
  }
}



// switch case
void switchloop() {
  switch (getSwitch()) {
    case 1 : {
        LSpeed = ReadKnob();
        RSpeed = LSpeed;
        blow(LSpeed, RSpeed);
        break;
      }
    case -1 : {
        if (serialActive) {
        ReadData();
        blow(LSpeed, RSpeed);
      } else {
          blow(0, 0);
        }
        break;
      }
    case 0 : {
        blow(0, 0);
        break;
      }
  }
}

// CHECK SWITCH ***********************************************
int getSwitch() {
  // 0 is off
  // 1 is manual knob
  // -1 is serial
  int value = 0;
  // get switch position
  int manualpos = digitalRead( manualpin );
  int serialpos = digitalRead( serialpin );
  delay (1);
  if (manualpos == LOW && serialpos == HIGH ) value = 1;
  if (manualpos == HIGH && serialpos == LOW  ) value = -1;

  if (value != prev_switch && PRINTCHANGES) {
    Serial.println(value);
  }
  prev_switch = value;
  return value;
}

// BLOW ***********************************************
void blow( int LSpeedIn, int RSpeedIn) {
  //  don't spin until threshold
  LSpeed = (LSpeedIn <= MOTORTHRESHOLD) ? 0 : LSpeedIn;
  RSpeed = (RSpeedIn <= MOTORTHRESHOLD) ? 0 : RSpeedIn;

  md.setM1Speed(LSpeed);
  md.setM2Speed(RSpeed);
  //printcurrent();
}

//  READ KNOB ********************************************
int ReadKnob() {
  int rawvalue = analogRead( knobpin );
  knobpos = MOTORTHRESHOLD + map(rawvalue, 0, 1023, 0, 400-MOTORTHRESHOLD);
  delay (1);
  if (knobpos != prev_knob && PRINTCHANGES) {
    Serial.print("Knob ");
    Serial.println(knobpos);
  }
  prev_knob = knobpos;
  return knobpos;
}

//  READ SERIAL  ********************************************
void ReadData() {
    if (!serialConnected) return;  // Skip if serial is disconnected

  int maxspeed = ReadKnob();
  // Check if at least 2 bytes are available to read from the serial port
  if (Serial.available() >= 2) {
    byte received[2];
    for (int i = 0; i < 2; i++) {
      received[i] = Serial.read();  // Read the incoming bytes
    }

    int LpwmValue = map(received[0], 0x00, 0xFF, 0, 255);  // Map to motor speed (0-255)
    int RpwmValue = map(received[1], 0x00, 0xFF, 0, 255);  // Map to motor speed (0-255)

      // Set the pins values
      LSpeed = MOTORTHRESHOLD + map(LpwmValue, 0, 255, 0, 400-MOTORTHRESHOLD);
      RSpeed = MOTORTHRESHOLD + map(RpwmValue, 0, 255, 0, 400-MOTORTHRESHOLD);

      // knob sets maximum
      LSpeed = map(LSpeed, MOTORTHRESHOLD, 400, MOTORTHRESHOLD, maxspeed);
      RSpeed = map(RSpeed, MOTORTHRESHOLD, 400, MOTORTHRESHOLD, maxspeed);
    }
  }

  // FAULT ***********************************************
void stopIfFault() {
  if (md.getFault()) {
    md.setM1Speed(0);
    md.setM2Speed(0);
    //    Serial.println("fault");
    while (1);
  }
}

// PRINT DEBUGGING***********************************************
void printcurrent() {
  return;
  switch (getSwitch()) {
    case 0 : {
        Serial.println("OFF: ");
        break;
      }
    case 1 : {
        Serial.println("Manual: ");
        printdata();
        break;
      }
    case -1 : {
        if (serialActive) {
        Serial.print("Serial: ");
        printdata();
        } else {
          Serial.println("Serial connection stopped.");
        }
        break;
      }
  }

}

void printdata() {
  return;
  Serial.print(serialActive);
  Serial.print(knobpos);
  Serial.print("  M1: ");
  Serial.print(LSpeed);
  Serial.print("  mA:");
  Serial.print(md.getM1CurrentMilliamps());
  Serial.print("  M2: ");
  Serial.print(RSpeed);
  Serial.print("  mA:");
  Serial.println(md.getM2CurrentMilliamps());
}
