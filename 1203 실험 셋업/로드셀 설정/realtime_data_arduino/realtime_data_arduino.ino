
const int loadcellPin = A0;
const int numSamples = 50;

float zeroVoltage = 0.0;

float readVoltage() {
    uint32_t sum = 0;

    for (int i = 0; i < numSamples; i++) {
        sum += analogRead(loadcellPin);
        delayMicroseconds(100);
    }

    float adcValue = (float)sum / numSamples;

    return adcValue * 3.3 / 4095.0;
}

void setup() {
    Serial.begin(115200);
    analogReadResolution(12);

    delay(2000);

    // Initial zero calibration
    for (int i = 0; i < 100; i++) {
        zeroVoltage += readVoltage();
    }

    zeroVoltage /= 100.0;
}

void loop() {
    float voltage = readVoltage();

    // Voltage change in mV
    float delta_mV = (voltage - zeroVoltage) * 1000.0;

    Serial.println(delta_mV, 3);

    delay(10);
}
