// 6-channel load cell reader (raw voltages).  2026-12-21
// Sends one line per sample:  ch1,ch2,ch3,ch4,ch5,ch6   = voltage of A0..A5 in mV (0..3300), no zeroing, no conversion.
// The PC program (1220 loadcell20.py) takes the zero itself and uses the FIRST value (A0) as the fingertip force channel,
// so A0 must stay on the same wire as before.  Old single-value sketch: 1203 .../realtime_data_arduino (still supported by the PC program).
// NOT yet run on the real board.

const int NCH = 6;
const int PINS[NCH] = {A0, A1, A2, A3, A4, A5};   // change here if the six outputs are wired to other pins
const int ROUNDS = 16;                            // readings averaged per channel (more = less noise, slower)

void setup() {
    Serial.begin(115200);
    analogReadResolution(12);
    delay(500);
}

void loop() {
    uint32_t sum[NCH];
    for (int c = 0; c < NCH; c++) sum[c] = 0;

    for (int r = 0; r < ROUNDS; r++) {
        for (int c = 0; c < NCH; c++) {
            analogRead(PINS[c]);                  // first reading after switching the pin is thrown away
            sum[c] += analogRead(PINS[c]);
        }
    }

    for (int c = 0; c < NCH; c++) {
        float mV = (float)sum[c] / ROUNDS * 3300.0 / 4095.0;
        Serial.print(mV, 2);
        Serial.print(c < NCH - 1 ? ',' : '\n');
    }
}
