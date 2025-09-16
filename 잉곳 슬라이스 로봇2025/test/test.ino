#define Z_actuator_in1 5
#define Z_actuator_in2 6
#define ENABLE_PIN 9
#define gripper_actuator_in3 8
#define gripper_actuator_in4 7
#define MAX_SPEED 255
#define HOLD 150

void setup() {
  Serial.begin(115200);
  pinMode(Z_actuator_in1, OUTPUT);
  pinMode(Z_actuator_in2, OUTPUT);
  pinMode(gripper_actuator_in3, OUTPUT);
  pinMode(gripper_actuator_in4, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  delay(1500);
}

void loop(){
  //Gripper_delay_GO(6000);
  //Z_actuator_delay_UP(1500);
  Gripper_delay_Reverse(6000);
  Z_actuator_delay_DOWN(5000); //들고 1200하강
  while(1){
    
  }
}

void Z_actuator_delay_UP(unsigned long delay_time){
  digitalWrite(Z_actuator_in1, HIGH);
  digitalWrite(Z_actuator_in2, LOW);
  analogWrite(ENABLE_PIN, 255);
  delay(delay_time);
  digitalWrite(Z_actuator_in1, LOW);
  digitalWrite(Z_actuator_in2, LOW);
  delay(100);
}

void Z_actuator_delay_DOWN(unsigned long delay_time){
  digitalWrite(Z_actuator_in1, LOW);
  digitalWrite(Z_actuator_in2, HIGH);
  analogWrite(ENABLE_PIN, 255);
  delay(delay_time);
  digitalWrite(Z_actuator_in1, LOW);
  digitalWrite(Z_actuator_in2, LOW);
  delay(100);
  digitalWrite(Z_actuator_in1, HIGH);
  digitalWrite(Z_actuator_in2, LOW);
  analogWrite(ENABLE_PIN, HOLD);
  delay(100);
  analogWrite(ENABLE_PIN, 0);
}

void Gripper_delay_GO(unsigned long delay_time){
  digitalWrite(gripper_actuator_in3, HIGH);
  digitalWrite(gripper_actuator_in4, LOW);
  delay(delay_time);
  digitalWrite(gripper_actuator_in3, LOW);
  digitalWrite(gripper_actuator_in4, LOW);
  delay(100);
}

void Gripper_delay_Reverse(unsigned long delay_time){
  digitalWrite(gripper_actuator_in3, LOW);
  digitalWrite(gripper_actuator_in4, HIGH);
  delay(delay_time);
  digitalWrite(gripper_actuator_in3, LOW);
  digitalWrite(gripper_actuator_in4, LOW);
  delay(100);
}
