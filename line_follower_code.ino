//PD Controlled Line Follower
//-----------------------------------------------PINS VARS-----------------------------------------------//
const int S0 = A1;
const int S1 = A0;
const int S2 = A3;
const int S3 = A4;
const int MUX_OUT = A2;

const int IN1 = 9;
const int IN2 = 8;
const int ENA = 10;
const int ENB = 5;
const int IN3 = 7;
const int IN4 = 6;

//----------------------------------------------SENSOR VARS----------------------------------------------//
const int NUM_SENSORS = 16;
const int MUX_SETTLE_DELAY_US = 100;
int sensorADC[NUM_SENSORS];
int sensorDigital[NUM_SENSORS];
long int bitWeight[NUM_SENSORS] = { 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768 };
long int WeightValue[NUM_SENSORS] = { 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160 };
long int threshold[NUM_SENSORS] = { 225, 111, 154, 118, 34, 36, 107, 63, 33, 45, 33, 36, 40, 116, 142, 204 };
int thres = 500;
int sumOnSensor;
long int sensorWeight;
long int bitSensor;

//------------------------------------------------PID VARS------------------------------------------------//
float line_position;
float error;
float center_position = 85;
float derivative, previous_error;
int kp = 8;
int kd = 100;

//----------------------------------------------MOTION VARS----------------------------------------------//
int base_speed = 250;
String direction = "straight";
#define delay_before_turn 50 
#define turnSpeed 150
#define stop_time 20
uint16_t test_time = 500; //measured distance
int measured_distance = 30;

void setup() {
  Serial.begin(9600);
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT); 
} 

void loop() {
  PID_Controller(base_speed, kp, kd);
}

//-------------------------------------------SENSOR READING-------------------------------------------//
//White :  33,   31,   28,   28,  27,  27,   29,  29,  26,  26,  26,  28,  26,   29,   30,   33
//Black : 416,  192,  280,  208,  40,  44,  185,  97,  39,  64,  40,  44,  53,  203,  254,  375
//Aveg. : 225,  111,  154,  118,  34,  36,  107,  63,  33,  45,  33,  36,  40,  116,  142,  204
void read_sensor() {
  sumOnSensor = 0;
  sensorWeight = 0;
  bitSensor = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    selectChannel(i);
    delayMicroseconds(20);
    sensorADC[i] = analogRead(MUX_OUT);
    //map analog value
    if (sensorADC[i] < threshold[i]) {
      sensorADC[i] = 0;
    } else if (sensorADC[i] > threshold[i]) {
      sensorADC[i] = 1000;
    }
    //analog to digital
    if (sensorADC[i] > thres) {
      sensorDigital[i] = 1;
    } else {
      sensorDigital[i] = 0;
    }
    sumOnSensor += sensorDigital[i];
    sensorWeight += sensorDigital[i] * WeightValue[i];
    bitSensor += sensorDigital[i] * bitWeight[15 - i];
  }
}

void selectChannel(byte channel) {
  // S0 is LSB, S3 is MSB
  digitalWrite(S0, (channel & 0x01) ? HIGH : LOW); // bit 0
  digitalWrite(S1, (channel & 0x02) ? HIGH : LOW); // bit 1
  digitalWrite(S2, (channel & 0x04) ? HIGH : LOW); // bit 2
  digitalWrite(S3, (channel & 0x08) ? HIGH : LOW); // bit 3
  delayMicroseconds(MUX_SETTLE_DELAY_US);          // multiplexer settle time
}

//----------------------------------------PID AND MOTION ALGO----------------------------------------//
void PID_Controller(int base_speed, int p, int d) {
  read_sensor();
  if (sumOnSensor > 0) line_position = sensorWeight / sumOnSensor;
  error = center_position - line_position;
  derivative = error - previous_error;
  switch (bitSensor) {
    //left side detection
    case 0b1111111100000000: direction = "left"; break;
    case 0b1111111110000000: direction = "left"; break;
    case 0b1111111111000000: direction = "left"; break;
    case 0b1111111111100000: direction = "left"; break;
    case 0b1111111111110000: direction = "left"; break;
    case 0b1111111111111000: direction = "left"; break;

    //right side detection
    case 0b00000000111111111: direction = "right"; break;
    case 0b00000001111111111: direction = "right"; break;
    case 0b00000011111111111: direction = "right"; break;
    case 0b00000111111111111: direction = "right"; break;
    case 0b00001111111111111: direction = "right"; break;
    case 0b00011111111111111: direction = "right"; break;
  }

  if (bitSensor == 0) {
    if (direction != "straight") {
      delay(delay_before_turn);
      if (direction == "right") {
        turnRight(turnSpeed, turnSpeed);
      } else {
        turnLeft(turnSpeed, turnSpeed);
      }
    }
  }else if (bitSensor == 65535) {
    //stop, T intersection, Cross intersection.
    distance(5);                   //move 10cm forward.
    read_sensor();                //read sensor value
    while (bitSensor == 65535) {   //if sensor value still on black line. that means its stop point
      stop();                   //robot stop
      read_sensor();           //update sensor if it's changing
    }
    if (bitSensor == 0) {
      direction = "right";  //turn for T intersection.
    } else {
      if (bitSensor > 0 && bitSensor < 65535) {
        direction = "straight";  //for Cross intersection
      }
    }
  }
  int right_motor_correction = base_speed + (error * p + derivative * d);
  int left_motor_correction = base_speed - (error * p + derivative * d);
  previous_error = error;
  motor(left_motor_correction, right_motor_correction);
}

//------------------------------------------MOTORS COMMANDS------------------------------------------//
void motor(int LPWM, int RPWM) {
  //Left Motor
  if (LPWM > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  //Right Motor
  if (RPWM > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  LPWM = constrain(LPWM, -255, 255);
  RPWM = constrain(RPWM, -255, 255);
  analogWrite(ENA, abs(LPWM));
  analogWrite(ENB, abs(RPWM));
}

void turnRight(int L, int R) {
  while (sensorDigital[8] != 1) {
    motor(L, -R);
    read_sensor();
    direction = "straight";
  }
}

void turnLeft(int L, int R) {
  while (sensorDigital[8] != 1) {
    motor(-L, R);
    read_sensor();
    direction = "straight";
  }
}

void stop() {
  motor(0, 0);
}

void distance(uint16_t dist) {
  int time_per_cm = test_time / measured_distance;
  unsigned long moveTime = dist * time_per_cm;
  unsigned long startTime = millis();

  while (millis() - startTime < moveTime) {
    motor(base_speed, base_speed);  //forward movement
  }
}