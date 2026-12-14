  //PID values need to be adjusted for the robot
  //When the robot would be done,u need to increase each time after every try and to find balance for my sensors 
    #define AIN1 
    #define AIN2 //pins need to be set by every motor pin and also for stby,pwma,pwmb 
    #define BIN1
    #define BIN2
    #define PWMA
    #define PWMB
    #define STBY
    #define Lsensor A0
    #define Csensor A1
    #define Rsensor A2
    #define LED_PIN LED_BUILTIN
    
    int position;
    int left_Speed;
    int right_Speed;
    static bool start = true;
    float kp = 0.05;
    float kd = 0.3; 
    bool isDone = false;
    int threshold = 0;//the threshold for every sensor to know the maximum
    int set_Point = 0;//the center of sensors also need to be adjusted
    int last_Error = 0;//thanks last_Eror we can renew every time sensors data
    int turn_Speed = 160; 
    int normal_Speed = 160;
    unsigned long lastActivity;
    QTRSensors qtr;
    const uint8_t SensorCount = 3;
    uint16_t sensorValues[SensorCount];
    int last_Turn = 0;
    int min_Value[3] = {1023,1023,1023};
    int max_Value[3] = {0,0,0};

    void setup() {
        Serial.begin(9600);
        Serial.println("Start");
        qtr.setTypeAnalog();
        qtr.setSensorPins((const uint8_t[]){A0, A1, A2}, SensorCount);
        pinMode(BIN1, OUTPUT);
        pinMode(BIN2, OUTPUT);
        pinMode(PWMB,OUTPUT);
        pinMode(PWMA,OUTPUT);
        pinMode(AIN1, OUTPUT);
        pinMode(AIN2, OUTPUT);
        pinMode(STBY, OUTPUT);
        digitalWrite(STBY,HIGH);
        pinMode(LED_BUILTIN,OUTPUT);
  }
    int sensor_1 = analogRead(A0);
    int sensor_2 = analogRead(A1);
    int sensor_3 = analogRead(A2);

    void Output_on_monitor () {
      Serial.print("Sensor 1",sensor_1);
      Serial.print("Sensor_2",sensor_2);
      Serial.print("Sensor_3",sensor_3);
        for (int i = 0; i < 3; i++) {
          Serial.print(String("Sensor") + i + " " + sensor[i]);
        }
    }
  //read_Position reads tcrt5000 sensors and the  findings
  //@returns position that is neccessary for formula for pid
    int read_Position(int qalibration_result) { 
      
        for (int i = 0; i < SensorCount; i++) {
            int value[] = analogRead(A0,A1,A2);
          if (value[i] < qalibration_result) {
            sensorValues[i] = value[i];  
          }
            else if (value[i] > qalibration_result) {
                sensorValues[i] = value[i];
          }
          int sensor_Sum = {sensorValues[0] + sensorValues[1] + sensorValues[2]};
          int line_Position = {sensorValues[0] * 1000 + sensorValues[1] * 2000 + sensorValues[2] * 3000};
        }
        if (sensor_Sum == 0) {
          Serial.print("Sensors need to be repeared");
          return -1;
        }
          int position = line_Position/sensor_Sum;

        return position;
        }
  //this the method that  used to structurize pid funcion,instead of returning two motor values that was calculated,we are doing next thing->
    struct motorSpeed {
      int left;
      int right;
    }

    motorSpeed Pid_algorithm (int position) {//pid function makes robot easily and faster move and just x3 times better then simple comprarison 
      
      int error = set_Point - position;
      float PID = error * kp + kd * (error - last_Error);
      last_Error = error;
      MotorSpeed speed;

      int speed.left = normal_Speed - PID;
      int speed.right = normal_Speed + PID;
      
      return speed;  
    }
    //@returns sum of min and max of all 3 sensors 
    int qalibration () {//helps to set sensors correct values
          
            if (sensor_1 < min_Value) {//when the first sensor from the left site is more than current min_Value then chenge them.
              min_Value[1] = sensor_1;
            }

            if (sensor_2 < min_Value) {
              min_Value[2] = sensor_2;
            }

            if (sensor_3 < min_Value) {
              min_Value[3] = sensor_3;
            }

            if (sensor_1 > max_Value) {
              max_Value[1] = sensor_1;
            }

            if (sensor_2 > max_Value) {
              max_Value[2] = sensor_2;
            }

            if (sensor_3 > max_Value) {
              max_Value[3] = sensor_3;
            }
            //here is summarization of all 3 qalibrated sensors that got min and max value per each sensor and then we are coming to one variable that is like between lowest and highest value
              min_Value = (min_Value[1] + min_Value[2] + min_Value[3]) / 3;
              max_Value = (max_Value[1] + max_Value[2] + max_Value[3]) / 3;
              threshold = (min_Value + max_Value) / 2;

            return threshold;
        }
        
  //motor function doing next thing:comes motor values from pid function that was calculated earlier and there is constraintments so that robot doesnt drived to fast
  void motor (int leftspeed,int rightspeed) {
    /*При подключении проверить какой мотор к pwmb а какой к pwma*/
    leftspeed = constrain(leftspeed, -200 , 200);
    rightspeed = constrain(rightspeed , -200 , 200);

    if (rightspeed > 0) {
      analogWrite(PWMB,rightspeed);
      digitalWrite(BIN1,HIGH);
      digitalWrite(BIN2,LOW);
    }

    else if (rightspeed == 0) {
      analogWrite(PWMB,rightspeed);
      digitalWrite(BIN1,LOW);
      digitalWrite(BIN2,LOW);
    }

    else if (rightspeed < 0) {
      rightspeed = -(rightspeed);
      analogWrite(PWMB,rightspeed);
      digitalWrite(BIN1,LOW);
      digitalWrite(BIN2,HIGH);
    }
  
    if (leftspeed > 0) {
      analogWrite(PWMA,leftspeed);
      digitalWrite(AIN1,HIGH);
      digitalWrite(AIN2,LOW);
    }

    else if (leftspeed == 0) {
      analogWrite(PWMA,leftspeed);
      digitalWrite(AIN1,LOW);
      digitalWrite(AIN2,LOW);
    }

    else if (leftspeed < 0) {
      leftspeed = -(leftspeed);
      analogWrite(PWMA,leftspeed);
      digitalWrite(AIN1,LOW);
      digitalWrite(AIN2,HIGH);
    }
  }

  void loop() {
    Output_on_monitor();
    qtr.read(sensorValues);
    sensor_1 = analogRead(A0);
    sensor_2 = analogRead(A1);
    sensor_3 = analogRead(A2);
    if (start) {
      int reading = qalibration();
      start = false;
    }

      if (sensorValues[0] < threshold && sensorValues[1] > threshold && sensorValues[2] > threshold) { //last turned into the left site
          last_Turn = 1;
      }
      else if (sensorValues[0] > threshold && sensorValues[1] > threshold && sensorValues[2] < threshold) {//last turned into the right site
          last_Turn = 2;
      }

      if (sensorValues[0] < threshold && sensorValues[1] < threshold && sensorValues[2] < threshold) {//when all sensors in white,when completly lost line
        if (last_Turn == 1) {
          motor(-left_Speed,right_Speed);
          last_Turn = 0;
        }
        else if (last_Turn == 2) {
          motor(left_Speed,-right_Speed);
          last_Turn = 0;
        }
        read_Position(reading);
      }


    int position = read_Position(reading);
    motorSpeed speed = Pid_algorithm(position);
    motor(speed.left,speed.right);
    }
