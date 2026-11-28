#include <Arduino.h>

void setup()
{
    pinMode(PD3, OUTPUT);
}

void loop()
{
    digitalWrite(PD3, HIGH);
    delay(500);
    digitalWrite(PD3, LOW);
    delay(500);
}
