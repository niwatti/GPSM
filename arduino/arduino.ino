// version 0.0.1

const float STEP = 0.01125; //mm (72mm/6400); just for information, same as STEP_DISTANCE_MM in gamepad_measure.py
const int STEP_DELAY = 1995; //microseconds

const int STEP_PIN = 2;
const int DIRECTION_PIN = 5;

const int DEFAULT_POS = 0;
long current_pos = 0;

void setup() {
    Serial.begin(115200);
    
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIRECTION_PIN, OUTPUT);

    digitalWrite(DIRECTION_PIN, HIGH);

}

void slide() {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY);
}

void loop() {
    if (Serial.available()) {
        long target_pos;

        String line = Serial.readStringUntil('\n');
        // Command format: "S<target position in steps>"
        if (line.length() > 1 && line.charAt(0) == 'S') {
            target_pos = line.substring(1).toInt();
        } else {
            return;
        }

        long diff = 0;

        if (target_pos < current_pos) {
            diff = current_pos - target_pos;
        } else if (target_pos > current_pos) {
            diff = target_pos - current_pos;
        }

        for (long i = 0; i < diff; i++) {
            if (target_pos < current_pos) {
                digitalWrite(DIRECTION_PIN, HIGH);
            } else if (target_pos > current_pos) {
                digitalWrite(DIRECTION_PIN, LOW);
            }
            slide();
        }

        current_pos = target_pos;

        // Reply "S<current position in steps>" after the movement is finished
        Serial.print('S');
        Serial.println(current_pos);
    }
}