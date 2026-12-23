//PID values need to be adjusted for the robot
//When the robot would be done,u need to increase each time after every try and to find balance for my sensors
#include <QTRSensors.h>
#define AIN1
#define AIN2  //pins need to be set by every motor pin and also for stby,pwma,pwmb
#define BIN1
#define BIN2
#define PWMA
#define PWMB
#define STBY
#define A0
#define A1
#define A2
#define LED_PIN LED_BUILTIN

int reading = 0;
static bool start = true;
int currentPosition;
float kp = 0.05;
float kd = 0.3;
int threshold = 0;    //the threshold for every sensor to know the maximum
int setPoint = 2000;  //the center of sensors also need to be adjusted
int lastError = 0;    //thanks last_Eror we can renew every time sensors data
int turnSpeed = 160;
int normalSpeed = 160;
QTRSensors qtr;
const uint8_t SensorCount = 3;
uint16_t sensorValues[SensorCount];
int lastTurn = 0;
int minValue[3] = { 1023, 1023, 1023 };
int maxValue[3] = { 0, 0, 0 };


void setup() {
  Serial.begin(9600);
  Serial.println("Start");
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){ A0, A1, A2 }, SensorCount);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(LED_PIN, OUTPUT);

}

//Outputs on monitor current TCRT5000 values
void outputResults() {
  for (int i = 0; i < 3; i++) {
    Serial.print(String("Sensor") + i + " " + sensorValues[i] + " ");
  }
  Serial.println();  //break to new line
}
//read_Position reads tcrt5000 sensors and the findings
//@returns current position which is necessary for pid formula
int readPosition(int position) {
  int value[] = { analogRead(A0), analogRead(A1), analogRead(A2) };
  for (int i = 0; i < SensorCount; i++) {
    if (value[i] < position) {  //Values below a 350 are ignored
      sensorValues[i] = 0;
    } else if (value[i] > position) {  //We are remembering the values from the sensors
      sensorValues[i] = value[i];
    }
  }
  if (sensorSum == 0) {
    return -1;
  }
  long sensorSum = (sensorValues[0] + sensorValues[1] + sensorValues[2]);
  long linePosition = ((long)sensorValues[0] * 1000 + (long)sensorValues[1] * 2000 + (long)sensorValues[2] * 3000);

  if (sensorSum == 0) {
    Serial.print("Sensors have lost the line or non working sensors");
    return -1;
  }
  currentPosition = linePosition / sensorSum;

  return currentPosition;
}
//
struct motorSpeed {
  int left;
  int right;
};
//@returns calculated speed to stay strictly on the line
motorSpeed calculatePid(int position) {

  int error = setPoint - position;
  float PID = error * kp + kd * (error - lastError);
  lastError = error;
  motorSpeed speed;

  speed.left = normalSpeed - PID;
  speed.right = normalSpeed + PID;

  return speed;
}
//@returns sum of min and max of all 3 sensors
int calibrate() {  //helps to set sensors correct values
  for (int j = 0; j < 200; j++) {
    qtr.read(sensorValues);
    for (int i = 0; i < 3; i++) {
      if (sensorValues[i] < minValue[i]) {
        minValue[i] = sensorValues[i];
      } else if (sensorValues[i] > maxValue[i]) {
        maxValue[i] = sensorValues[i];
      }
    }
    delay(20);
  }

  int minAverage = (minValue[0] + minValue[1] + minValue[2]) / 3;
  int maxAverage = (maxValue[0] + maxValue[1] + maxValue[2]) / 3;
  threshold = (minAverage + maxAverage) / 2;
  return threshold;
}

//Motor function receives values and starts robot's motors
void motor(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -200, 200);
  rightSpeed = constrain(rightSpeed, -200, 200);

  if (rightSpeed > 0) {
    analogWrite(PWMB, rightSpeed);
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else if (rightSpeed == 0) {
    analogWrite(PWMB, rightSpeed);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  } else if (rightSpeed < 0) {
    rightSpeed = -(rightSpeed);
    analogWrite(PWMB, rightSpeed);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
  if (leftSpeed > 0) {
    analogWrite(PWMA, leftSpeed);
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else if (leftSpeed == 0) {
    analogWrite(PWMA, leftSpeed);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  } else if (leftSpeed < 0) {
    leftSpeed = -(leftSpeed);
    analogWrite(PWMA, leftSpeed);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }
}

void loop() {
  outputResults();
  qtr.read(sensorValues);
  int position = readPosition(reading);
  if (start) {
    digitalWrite(LED_PIN, HIGH);
    reading = calibrate();
    start = false;
    digitalWrite(LED_PIN, LOW);
  }
  if (sensorValues[0] < threshold && sensorValues[1] < threshold && sensorValues[2] > threshold) {  //The robot last turned into the left site
    lastTurn = 1;
  } else if (sensorValues[0] > threshold && sensorValues[1] < threshold && sensorValues[2] < threshold) {  //The robot last turned into the right site
    lastTurn = 2;
  }

  if (currentPosition == -1) {  //when all sensors in white,that means when robot completly lost the line
    if (lastTurn == 1) {
      motor(-turnSpeed, turnSpeed);
    } else if (lastTurn == 2) {
      motor(turnSpeed, -turnSpeed);
    }
  } else {
    motorSpeed speed = calculatePid(position);
    motor(speed.left, speed.right);
  }
}
