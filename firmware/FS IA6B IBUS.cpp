#include <Arduino.h>
#include <FlyskyIBUS.h>

// Creates an IBUS receiver ready to use
// FlyskyIBUS ibus(); // UART2 - Pin 16 default
FlyskyIBUS ibus(Serial2, 16);

//
void setup()
{
    Serial.begin(115200);

    // Starts IBUS receiving
    ibus.begin();
}

//
void loop()
{
    // Simply get channel values
    auto ch_01 = ibus.getChannel(0);
    auto ch_02 = ibus.getChannel(1);
    auto ch_03 = ibus.getChannel(2);
    auto ch_04 = ibus.getChannel(3);
    auto ch_05 = ibus.getChannel(4);
    auto ch_06 = ibus.getChannel(5);
    auto failsafeActive = ibus.isFailsafe();

    // Prints the channels to serial for example
    Serial.print(" ");
    Serial.print(ch_01);
    Serial.print(", ");
    Serial.print(ch_02);
    Serial.print(", ");
    Serial.print(ch_03);
    Serial.print(", ");
    Serial.print(ch_04);
    Serial.print(", ");
    Serial.print(ch_05);
    Serial.print(", ");
    Serial.print(ch_06);
    Serial.print(", Failsafe: ");
    Serial.println(failsafeActive ? "true" : "false");

    // Not flooding serial port
    delay(50);
}
