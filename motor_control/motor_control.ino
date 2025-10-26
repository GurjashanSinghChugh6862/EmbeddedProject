const int EnableR = 2;
const int HighR = 3;
const int LowR  = 4;

const int EnableL = 9;
const int HighL = 7;
const int LowL  = 8;

const int p1 = 5;  //21
const int p2 = 6;  //22
const int p3 = 10;  //23
const int p4 = 11;   //24

int a,b,c,d,data;

void setup() {
  Serial.begin(9600);
  pinMode(EnableR, OUTPUT);
  pinMode(HighR, OUTPUT);
  pinMode(LowR, OUTPUT);

  pinMode(EnableL, OUTPUT);
  pinMode(HighL, OUTPUT);
  pinMode(LowL, OUTPUT);
}

void Data(){
  a = digitalRead(p1);
  b = digitalRead(p2);
  c = digitalRead(p3);
  d = digitalRead(p4);

  data = 8 * d + 4 * c + 2 * b + a;
}

void forward() {
  digitalWrite(HighR, HIGH);
  digitalWrite(LowR, LOW);
  analogWrite(EnableR, 255);

  digitalWrite(HighL, HIGH);
  digitalWrite(LowL, LOW);
  analogWrite(EnableL, 255);

  delay(500);
  stop();
  delay(4000);
}
void backward() {
  digitalWrite(HighR, LOW);
  digitalWrite(LowR, HIGH);
  analogWrite(EnableR, 150);

  digitalWrite(HighL, LOW);
  digitalWrite(LowL, HIGH);
  analogWrite(EnableL, 0);
}

void right() {
  // Right motor forward, left motor reverse — proper left turn
  digitalWrite(HighR, HIGH);
  digitalWrite(LowR, LOW);
  analogWrite(EnableR, 255);

  digitalWrite(HighL, LOW);
  digitalWrite(LowL, HIGH);
  analogWrite(EnableL, 120);

  delay(200);
  stop();
  delay(4000);
}


void left() {
  // Right motor forward, left motor reverse — proper left turn
  digitalWrite(HighR, LOW);
  digitalWrite(LowR, HIGH);
  analogWrite(EnableR, 255);

  digitalWrite(HighL, HIGH);
  digitalWrite(LowL, LOW);
  analogWrite(EnableL, 255);
  delay(200);
  stop();
  delay(4000);
}


void stop() {
  // Fully stop both motors
  digitalWrite(HighR, LOW);
  digitalWrite(LowR, LOW);
  analogWrite(EnableR, 0);

  digitalWrite(HighL, LOW);
  digitalWrite(LowL, LOW);
  analogWrite(EnableL, 0);
}

void loop() {
  Data();
  Serial.println(data);
  if(data == 0){
    forward();
  } else if(data ==1){
    left();
  }else if(data == 2){
    right();
  }else{
    stop();
  }


  
}
