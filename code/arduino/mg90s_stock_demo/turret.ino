/* Servo - Sweep
 * by BARRAGAN <http://barraganstudio.com>
 * This example code is in the public domain.
 *
 * modified 28 May 2015 by Michael C. Miller
 * modified 8 Nov 2013 by Scott Fitzgerald
 *
 * http://arduino.cc/en/Tutorial/Sweep
 * https://github.com/esp8266/Arduino/blob/master/libraries/Servo/examples/Sweep/Sweep.ino
 */

#include <Servo.h>

Servo base; 
Servo top; 

const int SW_PIN = 5; 
const int LASER_PIN = 4; 
const int BASE_PIN = 3; 
const int TOP_PIN = 2;
const int BASE_READ = A2;
const int TOP_READ = A3;
 

void setup()
{
  base.attach(BASE_PIN);
  top.attach(TOP_PIN);
  pinMode(BASE_READ, INPUT);
  pinMode(TOP_READ, INPUT);
  pinMode(SW_PIN, INPUT);
  pinMode(LASER_PIN, OUTPUT);

  Serial.begin(9600);
}

void loop()
{
  float b = analogRead(BASE_READ);
  float t = analogRead(TOP_READ);
  int s = digitalRead(SW_PIN);
  Serial.print(s);
  Serial.print("\t - ");
  Serial.print(b);
  Serial.print("\t - ");
  Serial.println(t);
  base.write(b*180/1024);
  if(t<=180) t=180;
  top.write(t*180/1024);
  
}
