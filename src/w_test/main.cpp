#include <Arduino.h>

void setup()
{
    pinMode(PD4, OUTPUT);
    pinMode(PD5, OUTPUT);
}

void loop()
{
    digitalWrite(PD4, HIGH);
    digitalWrite(PD5, LOW);
    delay(500);
    digitalWrite(PD4, LOW);
    digitalWrite(PD5, HIGH);
    delay(500);
}
