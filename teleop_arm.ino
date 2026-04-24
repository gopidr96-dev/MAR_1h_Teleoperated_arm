#include <Servo.h>

Servo baseServo, shoulderServo, elbowServo, wristServo;

// === Arm dimensions (cm) ===
float h  = 10.0;   // base height
float L1 = 15.2;  // shoulder → elbow
float L2 = 13.3;   // elbow → wrist
float L3 = 14.0;   // wrist → gripper

void setup() {
  Serial.begin(115200);

  baseServo.attach(3);
  shoulderServo.attach(5);
  elbowServo.attach(6);
  wristServo.attach(9);

  Serial.println("Enter X Y Z:");
}

void loop() {
  if (Serial.available()) {
    float x = Serial.parseFloat();
    float y = Serial.parseFloat();
    float z = Serial.parseFloat();

    moveToXYZ(x, y, z);
  }
}

void moveToXYZ(float x, float y, float z) {

  // === Step 1: Base rotation ===
  float theta1 = atan2(y, x);  // radians

  // === Step 2: Convert to planar ===
  float r = sqrt(x*x + y*y);

  // Adjust height relative to shoulder
  float z_eff = z - h;

  // Adjust for gripper length (projected horizontally)
  float r_eff = r - L3;

  // Distance from shoulder joint
  float d = sqrt(r_eff*r_eff + z_eff*z_eff);

  // === Reach check ===
  if (d > (L1 + L2) || d < abs(L1 - L2)) {
    Serial.println("❌ Target out of reach");
    return;
  }

  // === Step 3: Elbow angle ===
  float cos_theta3 = (d*d - L1*L1 - L2*L2) / (2 * L1 * L2);
  float theta3 = acos(cos_theta3);  // elbow

  // === Step 4: Shoulder angle ===
  float theta2 = atan2(z_eff, r_eff) -
                 atan2(L2 * sin(theta3), L1 + L2 * cos(theta3));

  // === Step 5: Wrist angle (keep gripper horizontal) ===
  float theta4 = -(theta2 + theta3);

  // === Convert to degrees ===
  float baseDeg     = degrees(theta1);
  float shoulderDeg = degrees(theta2);
  float elbowDeg    = degrees(theta3);
  float wristDeg    = degrees(theta4);

  // === Print angles ===
  Serial.println("=== Angles ===");
  Serial.print("Base: "); Serial.println(baseDeg);
  Serial.print("Shoulder: "); Serial.println(shoulderDeg);
  Serial.print("Elbow: "); Serial.println(elbowDeg);
  Serial.print("Wrist: "); Serial.println(wristDeg);

  // === Servo mapping (IMPORTANT: adjust offsets!) ===
  baseServo.write(constrain(baseDeg + 90, 0, 180));
  shoulderServo.write(constrain(90 - shoulderDeg, 0, 180));
  elbowServo.write(constrain(elbowDeg, 0, 180));
  wristServo.write(constrain(90 + wristDeg, 0, 180));
}
