// these are like username and password to connect to the blynk server's my project 
#define BLYNK_TEMPLATE_ID   "TMPL6U_otrRXl"
#define BLYNK_TEMPLATE_NAME "Defence System"
#define BLYNK_AUTH_TOKEN    "rkJFwvZwEj9Wu6eKqCWZ7KMEZkxq_5CC" 

// including the headers file over here
#include "RPLidarC1.h"
#include <ESP32Servo.h>
#include <math.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

// giving the wifi name and the pass              
const char* ssid = "Joker";
const char* pass = "jokerinthepoker";

// defining the pins
#define LIDAR_RX_PIN     33
#define LIDAR_TX_PIN     26
#define SERVO_A_PIN      18
#define SERVO_B_PIN      19
#define SERVO_A_TRIGGER  16
#define SERVO_B_TRIGGER  17
#define ALERT_LED_PIN     2
#define GREEN_LED_PIN    15

// setting the pre-defined value 
#define servoLidDis   6.2f
#define MIN_QUALITY   10
#define CLUSTER_WINDOW_MS  200
#define CLUSTER_ANGLE_GAP  15.0f
#define MAX_CLUSTER_POINTS 50

float RANGE_MIN_MM = 100.0f;
float RANGE_MAX_MM = 300.0f;
bool  lidarEnabled = true;
int   posA = 90, posB = 90;

// objects made
BlynkTimer timer;
RPLidarC1  lidar(&Serial2);
Servo servoA, servoB, servoC, servoD;

struct Detection { float angle, distance; };
Detection cluster[MAX_CLUSTER_POINTS];
int clusterCount = 0;


// Replaces delay() everywhere — keeps WiFi alive while waiting 
void blynkDelay(unsigned long ms) {
    unsigned long start = millis();
    while (millis() - start < ms) {
        Blynk.run();
        timer.run();
    }
}

// pointing the servo slowly to the target
void slowMove(Servo &servo, int &currentPos, int targetPos, int stepDelay = 15) {
    targetPos = constrain(targetPos, 0, 180);
    int step = (targetPos > currentPos) ? 1 : -1;
    while (abs(targetPos - currentPos) > 1) {
        currentPos += step;
        servo.write(currentPos);
        blynkDelay(stepDelay);
    }
    currentPos = targetPos;
    servo.write(currentPos);
}

// returning the servo slowly to 90 after hitting the target
void slowReturn(Servo &servo, int &currentPos, int stepDelay = 15) {
    int step = (currentPos < 90) ? 1 : -1;
    while (abs(currentPos - 90) > 1) {
        currentPos += step;
        servo.write(currentPos);
        blynkDelay(stepDelay);
    }
    currentPos = 90;
    servo.write(90);
}

// whenever the user interacts from the blinks widgets the values are obtained over here and changed
BLYNK_WRITE(V0) {
    lidarEnabled = param.asInt();
    if (lidarEnabled) {
        lidar.start_scan();
        digitalWrite(GREEN_LED_PIN, HIGH);
    } else {
        lidar.stop_scan();
        digitalWrite(GREEN_LED_PIN, LOW);
    }
}
BLYNK_WRITE(V4) { RANGE_MIN_MM = param.asFloat(); }
BLYNK_WRITE(V5) { RANGE_MAX_MM = param.asFloat(); }
// getting the previously saved value from the blynk server
BLYNK_CONNECTED() { Blynk.syncVirtual(V0, V4, V5); }

// getting the centre of the target 
Detection findClusterCentre(Detection* points, int count) {
    if (count == 0) return {0, 0};
    if (count == 1) return points[0];

    // sort by angle
    for (int i = 0; i < count - 1; i++){
        for (int j = i + 1; j < count; j++) 
            if (points[j].angle < points[i].angle) { 
                Detection temp = points[i];
                points[i] = points[j];
                points[j] = temp;
            }
    }

    // find the biggest gap between consecutive angles
    float biggestGap = 0;
    int   gapIndex   = 0;
    for (int i = 0; i < count - 1; i++) {
        float gap = points[i+1].angle - points[i].angle;
        if (gap > biggestGap) { biggestGap = gap; gapIndex = i; }
    }

    // pick the larger segment if there is a real gap
    int start = 0, segCount = count;
    if (biggestGap >= CLUSTER_ANGLE_GAP) {
        int leftSize  = gapIndex + 1;
        int rightSize = count - gapIndex - 1;
        if (rightSize > leftSize) { start = gapIndex + 1; segCount = rightSize; }
        else                      { start = 0;             segCount = leftSize;  }
    }

    float totalDist = 0;
    for (int i = start; i < start + segCount; i++) totalDist += points[i].distance;

    return {
        (points[start].angle + points[start + segCount - 1].angle) / 2.0f,
        totalDist / segCount
    };
}


// pointing the respective servo to the target
void pointServosToAngle(float lidarAngle, float distance) {
    if (lidarAngle < 0)    lidarAngle += 360;
    if (lidarAngle >= 360) lidarAngle -= 360;

    float distanceCm = distance / 10.0f;

    // send data to Blynk dashboard
    Blynk.virtualWrite(V1, lidarAngle);
    Blynk.virtualWrite(V2, distanceCm);
    Blynk.virtualWrite(V3, 1);
    timer.setTimeout(2000L, []() { Blynk.virtualWrite(V3, 0); });

    digitalWrite(ALERT_LED_PIN, HIGH);
    digitalWrite(GREEN_LED_PIN, LOW);

    // calculate servo correction angle using triangle geometry
    float refAngle, alpha, theta;
    int   servoPos;

    bool rightSide = (lidarAngle > 0   && lidarAngle < 180);
    bool leftSide  = (lidarAngle > 180 && lidarAngle < 360);

    if (rightSide) {
        refAngle = (lidarAngle < 90) ? (90 - lidarAngle) : (lidarAngle - 90);
        alpha    = refAngle * M_PI / 180.0f;
        theta    = atan((distanceCm * sin(alpha)) /
                        (distanceCm * cos(alpha) - servoLidDis)) * 180.0f / M_PI;
        servoPos = (lidarAngle < 90) ? 90 + abs((int)theta)
                                     : 90 - abs((int)theta);
        servoPos = constrain(servoPos, 0, 180);

        Serial.printf("Firing Right | angle=%.1f dist=%.1fcm servo=%d Boss\n",
                      lidarAngle, distanceCm, servoPos);

        slowMove(servoA, posA, servoPos);
        blynkDelay(500);
        servoC.write(0);   blynkDelay(800);
        servoC.write(180); blynkDelay(800);
        slowReturn(servoA, posA);
        Serial.println("Right servo returned to centre Boss");

    } else if (leftSide) {
        refAngle = (lidarAngle < 270) ? (270 - lidarAngle) : (lidarAngle - 270);
        alpha    = refAngle * M_PI / 180.0f;
        theta    = atan((distanceCm * sin(alpha)) /
                        (distanceCm * cos(alpha) - servoLidDis)) * 180.0f / M_PI;
        servoPos = (lidarAngle < 270) ? 90 + abs((int)theta)
                                      : 90 - abs((int)theta);
        servoPos = constrain(servoPos, 0, 180);

        Serial.printf("Firing Left | angle=%.1f dist=%.1fcm servo=%d Boss\n",
                      lidarAngle, distanceCm, servoPos);

        slowMove(servoB, posB, servoPos);
        blynkDelay(500);
        servoD.write(0);   blynkDelay(1000);
        servoD.write(180); blynkDelay(1000);
        slowReturn(servoB, posB);
        Serial.println("Left servo returned to centre Boss");
    }

    digitalWrite(ALERT_LED_PIN, LOW);
    digitalWrite(GREEN_LED_PIN, HIGH);
}

void setup() {
    Serial.begin(460800);
    delay(500);

    pinMode(ALERT_LED_PIN, OUTPUT);
    pinMode(GREEN_LED_PIN, OUTPUT);
    digitalWrite(ALERT_LED_PIN, LOW); 
    digitalWrite(GREEN_LED_PIN, LOW);

    Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
    Serial.println("Blynk connected Boss");

    for (int i = 0; i < 4; i++) ESP32PWM::allocateTimer(i); 

    servoA.setPeriodHertz(50); servoA.attach(SERVO_A_PIN,     500, 2400); servoA.writeMicroseconds(1450);
    servoB.setPeriodHertz(50); servoB.attach(SERVO_B_PIN,     500, 2400); servoB.writeMicroseconds(1450);
    blynkDelay(50);
    servoA.setPeriodHertz(50); servoA.attach(SERVO_A_PIN,     500, 2400); servoA.writeMicroseconds(1450);
    servoB.setPeriodHertz(50); servoB.attach(SERVO_B_PIN,     500, 2400); servoB.writeMicroseconds(1450);
    servoC.setPeriodHertz(50); servoC.attach(SERVO_A_TRIGGER, 500, 2400); servoC.writeMicroseconds(2400);
    servoD.setPeriodHertz(50); servoD.attach(SERVO_B_TRIGGER, 500, 2400); servoD.writeMicroseconds(2400);
    delay(800);
    Serial.println("Servos setup completed Boss");

    Serial2.begin(460800, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);

    if (!lidar.begin(460800, 3000, LIDAR_RX_PIN, LIDAR_TX_PIN)) {
        Serial.println("LiDAR init failed Boss");
        while (true) { digitalWrite(ALERT_LED_PIN, HIGH); delay(200);
                       digitalWrite(ALERT_LED_PIN, LOW);  delay(200); }
    }
    if (!lidar.start_scan()) {
        Serial.println("LiDAR start scan failed Boss");
        while (true) { digitalWrite(ALERT_LED_PIN, HIGH); delay(200);
                       digitalWrite(ALERT_LED_PIN, LOW);  delay(200); }
    }

    digitalWrite(GREEN_LED_PIN, HIGH);
    Serial.println("LiDAR is scanning Boss");
}


void loop() {
    Blynk.run();
    timer.run();
    if (!lidarEnabled) return;

    RPLidarMeasurement meas;

    if (!lidar.get_measurement(&meas)) {
        Serial.println("LiDAR timed out restarting Boss");
        lidar.stop_scan();
        blynkDelay(200); 
        while (Serial2.available()) Serial2.read();
        if (!lidar.start_scan()) blynkDelay(2000);
        return;
    }

    if (meas.distance == 0 || meas.quality < MIN_QUALITY) return;

    bool inRange = (meas.distance >= RANGE_MIN_MM && meas.distance <= RANGE_MAX_MM);
    if (!inRange) return;

    Serial.println("Target detected Boss");

    clusterCount = 0;
    cluster[clusterCount++] = { meas.angle, meas.distance }; 

    unsigned long startTime = millis(); 
    while (millis() - startTime < CLUSTER_WINDOW_MS) {
        Blynk.run(); timer.run();
        if (!lidar.get_measurement(&meas)) break; 
        if (meas.distance == 0 || meas.quality < MIN_QUALITY) continue; 
        if (meas.distance >= RANGE_MIN_MM && meas.distance <= RANGE_MAX_MM
            && clusterCount < MAX_CLUSTER_POINTS)
            cluster[clusterCount++] = { meas.angle, meas.distance };
    }

    Detection centre = findClusterCentre(cluster, clusterCount);
    Serial.printf("%d points collected | centre at %.1f degrees %.0fmm Boss\n",
                  clusterCount, centre.angle, centre.distance);

    lidar.stop_scan();
    Serial.println("LiDAR stopped Boss");

    pointServosToAngle(centre.angle, centre.distance);
    blynkDelay(100);
    while (Serial2.available()) Serial2.read();
    lidar.start_scan();

    Serial.println("Scanning is resumed Boss");
}