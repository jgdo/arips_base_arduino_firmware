#include <Arduino.h>
#include <ArduinoJson.h>

#include <host_clock.h>
#include <stepper_motors.h>
#include <battery.h>

#ifdef ENABLE_IMU
#include <MPU9250.h>
MPU9250 mpu;
static bool imuReady = false;
#endif

// Constants
static constexpr auto WHEEL_DIST = drive::wheelSpacing;
static constexpr size_t SERIAL_BUF_SIZE = 1000;
static const char* const ODOM_CHILD_FRAME_ID = "arips_wheel_center";

static HostClock hostClock;
static bool publishTfOdomEnabled = false;

// Serial input buffer
static char inputBuf[SERIAL_BUF_SIZE];
static size_t inputLen = 0;

// Return synchronized time in milliseconds
static uint64_t syncedMillis() { return hostClock.now(millis()); }

// ---------------------------------------------------------------------------
// Helpers for publishing (sending JSON lines over SerialUSB)
// ---------------------------------------------------------------------------

#ifdef ENABLE_IMU
static void publishImu(const char* frameId, uint32_t sec, uint32_t nsec,
                       double qx, double qy, double qz, double qw,
                       double gx, double gy, double gz,
                       double ax, double ay, double az)
{
  StaticJsonDocument<1024> doc;

  JsonObject header = doc.createNestedObject("header");
  JsonObject stamp = header.createNestedObject("stamp");
  stamp["sec"] = sec;
  stamp["nanosec"] = nsec;
  header["frame_id"] = frameId;

  JsonObject orientation = doc.createNestedObject("orientation");
  orientation["x"] = qx;
  orientation["y"] = qy;
  orientation["z"] = qz;
  orientation["w"] = qw;

  JsonArray oc = doc.createNestedArray("orientation_covariance");
  for (int i = 0; i < 9; i++) oc.add(0.0);
  oc[0] = 0.0025; oc[4] = 0.0025; oc[8] = 0.0025;

  JsonObject angular_velocity = doc.createNestedObject("angular_velocity");
  angular_velocity["x"] = gx;
  angular_velocity["y"] = gy;
  angular_velocity["z"] = gz;

  JsonArray avc = doc.createNestedArray("angular_velocity_covariance");
  for (int i = 0; i < 9; i++) avc.add(0.0);
  avc[0] = 0.0025; avc[4] = 0.0025; avc[8] = 0.0025;

  JsonObject linear_acceleration = doc.createNestedObject("linear_acceleration");
  linear_acceleration["x"] = ax;
  linear_acceleration["y"] = ay;
  linear_acceleration["z"] = az;

  JsonArray lac = doc.createNestedArray("linear_acceleration_covariance");
  for (int i = 0; i < 9; i++) lac.add(0.0);
  lac[0] = 0.0025; lac[4] = 0.0025; lac[8] = 0.0025;

  SerialUSB.print("pub imu sensor_msgs/msg/Imu ");
  serializeJson(doc, SerialUSB);
  SerialUSB.println();
}

#endif

static void publishBatteryState(uint32_t sec, uint32_t nsec,
                                float voltage, bool present)
{
  StaticJsonDocument<384> doc;

  JsonObject header = doc.createNestedObject("header");
  JsonObject stamp = header.createNestedObject("stamp");
  stamp["sec"] = sec;
  stamp["nanosec"] = nsec;

  doc["voltage"] = voltage;
  doc["current"] = (const char*)nullptr; // NaN -> null
  doc["charge"] = (const char*)nullptr;
  doc["capacity"] = (const char*)nullptr;
  doc["design_capacity"] = (const char*)nullptr;
  doc["percentage"] = (const char*)nullptr;
  doc["power_supply_status"] = 0; // UNKNOWN
  doc["power_supply_health"] = 0; // UNKNOWN
  doc["power_supply_technology"] = 2; // LION
  doc["present"] = present;

  SerialUSB.print("pub base_battery_state sensor_msgs/msg/BatteryState ");
  serializeJson(doc, SerialUSB);
  SerialUSB.println();
}

static void publishOdometry(uint32_t sec, uint32_t nsec,
                            double posX, double posY, double yaw,
                            double speed, double rotSpeed,
                            const double poseCovariance[36],
                            const double twistCovariance[36])
{
  StaticJsonDocument<2048> doc;

  JsonObject header = doc.createNestedObject("header");
  JsonObject stamp = header.createNestedObject("stamp");
  stamp["sec"] = sec;
  stamp["nanosec"] = nsec;
  header["frame_id"] = "odom";
  doc["child_frame_id"] = ODOM_CHILD_FRAME_ID;

  JsonObject pose = doc.createNestedObject("pose");
  JsonObject pose_pose = pose.createNestedObject("pose");
  JsonObject pos = pose_pose.createNestedObject("position");
  pos["x"] = posX;
  pos["y"] = posY;
  pos["z"] = 0.0;

  double cy = cos(yaw * 0.5);
  double sy = sin(yaw * 0.5);
  JsonObject ori = pose_pose.createNestedObject("orientation");
  ori["x"] = 0.0;
  ori["y"] = 0.0;
  ori["z"] = sy;
  ori["w"] = cy;

  JsonArray pc = pose.createNestedArray("covariance");
  for (int i = 0; i < 36; i++) pc.add(poseCovariance[i]);

  JsonObject twist = doc.createNestedObject("twist");
  JsonObject twist_twist = twist.createNestedObject("twist");
  JsonObject lin = twist_twist.createNestedObject("linear");
  lin["x"] = speed;
  lin["y"] = 0.0;
  lin["z"] = 0.0;
  JsonObject ang = twist_twist.createNestedObject("angular");
  ang["x"] = 0.0;
  ang["y"] = 0.0;
  ang["z"] = rotSpeed;

  JsonArray tc = twist.createNestedArray("covariance");
  for (int i = 0; i < 36; i++) tc.add(twistCovariance[i]);

  SerialUSB.print("pub wheel_odom nav_msgs/msg/Odometry ");
  serializeJson(doc, SerialUSB);
  SerialUSB.println();
}

static void publishTfOdom(uint32_t sec, uint32_t nsec,
                          double posX, double posY, double yaw)
{
  StaticJsonDocument<512> doc;

  JsonArray transforms = doc.createNestedArray("transforms");
  JsonObject tf = transforms.createNestedObject();

  JsonObject header = tf.createNestedObject("header");
  JsonObject stamp = header.createNestedObject("stamp");
  stamp["sec"] = sec;
  stamp["nanosec"] = nsec;
  header["frame_id"] = "odom";
  tf["child_frame_id"] = ODOM_CHILD_FRAME_ID;

  JsonObject transform = tf.createNestedObject("transform");
  JsonObject translation = transform.createNestedObject("translation");
  translation["x"] = posX;
  translation["y"] = posY;
  translation["z"] = 0.0;

  double cy = cos(yaw * 0.5);
  double sy = sin(yaw * 0.5);
  JsonObject rotation = transform.createNestedObject("rotation");
  rotation["x"] = 0.0;
  rotation["y"] = 0.0;
  rotation["z"] = sy;
  rotation["w"] = cy;

  SerialUSB.print("pub /tf tf2_msgs/msg/TFMessage ");
  serializeJson(doc, SerialUSB);
  SerialUSB.println();
}

// ---------------------------------------------------------------------------
// Subscription handlers
// ---------------------------------------------------------------------------

static void handleCmdVel(JsonObjectConst json)
{
  const auto stamp = json["header"]["stamp"];
  const int32_t stampSec = stamp["sec"] | -1;
  const uint32_t stampNsec = stamp["nanosec"] | 1000000000u;
  const auto twist = json["twist"];
  drive::Wheels target;
  if (!hostClock.fresh(millis(), stampSec, stampNsec) ||
      !drive::wheelTargets(twist["linear"]["x"] | 0.0f, twist["angular"]["z"] | 0.0f, target))
  {
    steppersStop();
    return;
  }
  steppersCommand(target);
}

static void handleBatteryEnable(JsonObjectConst json)
{
  uint32_t secs = json["data"] | 0u;
  steppersSetPower(secs <= UINT32_MAX / 1000 ? secs * 1000 : 0);
}

static void handleEnablePublishTf(JsonObjectConst json)
{
  publishTfOdomEnabled = json["data"] | false;
}

#ifdef ENABLE_IMU
static void handleCalibrateAccelGyro()
{
  if (!imuReady || batteryGetState()) return;
  constexpr auto numTries = 2;

  float accBias[3] = {0, 0, 0};
  float gyroBias[3] = {0, 0, 0};

  for (int t = 0; t < numTries; t++)
  {
    watchdogReset();
    mpu.setAccBias(0, 0, 0);
    mpu.setGyroBias(0, 0, 0);

    delay(10);
    mpu.calibrateAccelGyro();

    for (int i = 0; i < 3; i++)
      accBias[i] += mpu.getAccBias(i);

    for (int i = 0; i < 3; i++)
      gyroBias[i] += mpu.getGyroBias(i);
  }

  for (int i = 0; i < 3; i++)
    accBias[i] /= numTries;

  for (int i = 0; i < 3; i++)
    gyroBias[i] /= numTries;

  char stringbuf[120];
  snprintf(stringbuf, sizeof(stringbuf),
           "acc bias: %f, %f, %f\n gyro bias: %f, %f, %f",
           accBias[0], accBias[1], accBias[2],
           gyroBias[0], gyroBias[1], gyroBias[2]);
  Serial.println(stringbuf);
}
#endif

// Odometry state (file-level so it can be reset externally)
static double odomPosX = 0;
static double odomPosY = 0;
static double odomYaw = 0;
static double odomOldStepsLeft = 0;
static double odomOldStepsRight = 0;
static uint32_t previousSampleUs = 0;
static double odomTravel = 0;
static double previousSpeed = 0, previousTurnRate = 0;

static void handleResetOdometry()
{
  odomPosX = 0;
  odomPosY = 0;
  odomYaw = 0;
  previousSampleUs = micros();
  steppersGetDist(odomOldStepsLeft, odomOldStepsRight);
  odomTravel = previousSpeed = previousTurnRate = 0;
  Serial.println("Odometry reset");
}


// ---------------------------------------------------------------------------
// Parse an incoming serial line
// ---------------------------------------------------------------------------

static void processLine(const char* line)
{
  // Handle "list_subs" command
  if (strcmp(line, "list_subs") == 0)
  {
    SerialUSB.println("subscriptions ["
      "{\"gseg\": \"arips_base_msgs/msg/GeoSegment\"}, "
      "{\"cmd_vel\": \"geometry_msgs/msg/TwistStamped\"}, "
      "{\"base_battery_enable_for_sec\": \"std_msgs/msg/UInt32\"}, "
      "{\"enable_publish_tf\": \"std_msgs/msg/Bool\"}, "
#ifdef ENABLE_IMU
      "{\"imu/calibrate_accel_gyro\": \"std_msgs/msg/Empty\"}, "
#endif
      "{\"base_reset_odometry\": \"std_msgs/msg/Empty\"}"
      "]");
    return;
  }

  // Handle "timestamp <sec> <nsec>" command
  if (strncmp(line, "timestamp ", 10) == 0)
  {
    uint32_t sec = 0, nsec = 0;
    if (sscanf(line + 10, "%lu %lu", &sec, &nsec) < 1 ||
        !hostClock.sync(millis(), sec, nsec))
      steppersStop();
    return;
  }

  // Format: "pub <topic> <type> <json>"
  // Expect "pub" as first word
  if (strncmp(line, "pub ", 4) != 0) return;
  const char* rest = line + 4;

  // Find first space -> topic
  const char* p1 = strchr(rest, ' ');
  if (!p1) return;

  size_t topicLen = p1 - rest;
  char topic[64];
  if (topicLen >= sizeof(topic)) return;
  memcpy(topic, rest, topicLen);
  topic[topicLen] = '\0';

  // Find second space -> type (we skip type for dispatch, but need to find json start)
  const char* p2 = strchr(p1 + 1, ' ');
  if (!p2) return;

  const char* jsonStr = p2 + 1;

  if (strcmp(topic, "gseg") == 0)
  {
    StaticJsonDocument<512> doc;
    if (deserializeJson(doc, jsonStr)) return;
    const auto duration = doc["duration"];
    const uint32_t sec = duration["sec"] | UINT32_MAX;
    const uint32_t ns = duration["nanosec"] | UINT32_MAX;
    if (sec > 1 || ns >= 1000000000u || (sec && ns)) return;
    if (!doc["linear"].is<float>() || !doc["rot"].is<float>()) return;
    steppersSegment({doc["linear"].as<float>(), doc["rot"].as<float>(),
                     sec * 1000000000u + ns, doc["id"] | -1,
                     doc["after_id"] | -1, doc["after_completion_fraction"] | 1.f});
  }
  else if (strcmp(topic, "cmd_vel") == 0)
  {
    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, jsonStr);
    if (err)
    {
      steppersStop();
      Serial.print("cmd_vel JSON parse error: ");
      Serial.println(err.c_str());
      return;
    }
    handleCmdVel(doc.as<JsonObjectConst>());
  }
  else if (strcmp(topic, "base_battery_enable_for_sec") == 0)
  {
    StaticJsonDocument<64> doc;
    DeserializationError err = deserializeJson(doc, jsonStr);
    if (err)
    {
      Serial.print("battery_enable JSON parse error: ");
      Serial.println(err.c_str());
      return;
    }
    handleBatteryEnable(doc.as<JsonObjectConst>());
  }
  else if (strcmp(topic, "enable_publish_tf") == 0)
  {
    StaticJsonDocument<64> doc;
    DeserializationError err = deserializeJson(doc, jsonStr);
    if (err)
    {
      Serial.print("enable_publish_tf JSON parse error: ");
      Serial.println(err.c_str());
      return;
    }
    handleEnablePublishTf(doc.as<JsonObjectConst>());
  }
#ifdef ENABLE_IMU
  else if (strcmp(topic, "imu/calibrate_accel_gyro") == 0)
  {
    // Empty message, no JSON payload needed
    handleCalibrateAccelGyro();
  }
#endif
  else if (strcmp(topic, "base_reset_odometry") == 0)
  {
    // Empty message, no JSON payload needed
    handleResetOdometry();
  }
  else
  {
    Serial.print("Unknown topic: ");
    Serial.println(topic);
  }
}

// ---------------------------------------------------------------------------
// Read incoming serial data, process complete lines
// ---------------------------------------------------------------------------

static void readSerial()
{
  static bool discarding = false;
  size_t budget = SERIAL_BUF_SIZE;
  while (budget-- && SerialUSB.available())
  {
    char c = SerialUSB.read();
    if (c == '\n' || c == '\r')
    {
      discarding = false;
      if (inputLen > 0)
      {
        inputBuf[inputLen] = '\0';
        processLine(inputBuf);
        inputLen = 0;
      }
    }
    else if (!discarding)
    {
      if (inputLen < SERIAL_BUF_SIZE - 1)
      {
        inputBuf[inputLen++] = c;
      }
      else
      {
        discarding = true;
        Serial.println("Input line too long, discarding");
        inputLen = 0;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Periodic update functions
// ---------------------------------------------------------------------------

#ifdef ENABLE_IMU
static void update_imu()
{
  if (imuReady && mpu.update())
  {
    static uint32_t prev_ms = millis();
    if (millis() - prev_ms >= 25)
    {
      uint64_t now = syncedMillis();
      publishImu("imu",
                  (uint32_t)(now / 1000),
                  (uint32_t)((now % 1000) * 1000000),
                  mpu.getQuaternionX(),
                  -mpu.getQuaternionY(),
                  -mpu.getQuaternionZ(),
                  mpu.getQuaternionW(),
                  mpu.getGyroX() / (float)MPU9250::CALIB_GYRO_SENSITIVITY,
                  mpu.getGyroY() / (float)MPU9250::CALIB_GYRO_SENSITIVITY,
                  mpu.getGyroZ() / (float)MPU9250::CALIB_GYRO_SENSITIVITY,
                  mpu.getLinearAccX(),
                  mpu.getLinearAccY(),
                  mpu.getLinearAccZ() + 9.81F);

      prev_ms = millis();
    }
  }
}

#endif

static void update_battery_voltage()
{
  static uint32_t prev_ms = millis();
  if (millis() - prev_ms >= 1000)
  {
    uint64_t now = syncedMillis();
    publishBatteryState(
      (uint32_t)(now / 1000),
      (uint32_t)((now % 1000) * 1000000),
      batteryReadVoltage(),
      batteryGetState());

    prev_ms = millis();
  }
}

static void publishProgress(uint64_t now, drive::Progress progress)
{
  StaticJsonDocument<384> doc;
  auto header = doc.createNestedObject("header");
  header["frame_id"] = ODOM_CHILD_FRAME_ID;
  auto stamp = header.createNestedObject("stamp");
  stamp["sec"] = uint32_t(now / 1000);
  stamp["nanosec"] = uint32_t(now % 1000) * 1000000u;
  doc["id"] = progress.id;
  doc["progress_fraction"] = progress.fraction;
  auto duration = doc.createNestedObject("remaining_duration");
  duration["sec"] = progress.remainingNs / 1000000000u;
  duration["nanosec"] = progress.remainingNs % 1000000000u;
  SerialUSB.print("pub gseg_progress arips_base_msgs/msg/GeoSegmentProgress ");
  serializeJson(doc, SerialUSB);
  SerialUSB.println();
}

static void integrate(double left, double right)
{
  const double dl = left - odomOldStepsLeft, dr = right - odomOldStepsRight;
  if (!dl && !dr) return;
  odomOldStepsLeft = left;
  odomOldStepsRight = right;
  const double half = (dr - dl) / (2 * WHEEL_DIST);
  const double chord = (dl + dr) * .5 * (half ? sin(half) / half : 1);
  odomPosX += chord * cos(odomYaw + half);
  odomPosY += chord * sin(odomYaw + half);
  odomYaw += 2 * half;
  if (odomYaw > PI) odomYaw -= 2 * PI;
  if (odomYaw < -PI) odomYaw += 2 * PI;
  odomTravel += (fabs(dl) + fabs(dr)) * .5;
}

static void update_odometry()
{
  const uint32_t sampleUs = micros();
  const uint32_t elapsedUs = sampleUs - previousSampleUs;
  if (elapsedUs >= 41000u)
  {
    // Steps continue during USB publishing. Time both endpoints at the snapshots.
    previousSampleUs = sampleUs;
    double left, right;
    const auto progress = steppersSample(left, right);
    const uint64_t now = syncedMillis();
    const auto dL = left - odomOldStepsLeft;
    const auto dR = right - odomOldStepsRight;
    double sampleLeft, sampleRight;
    while (steppersNextSample(sampleLeft, sampleRight))
      integrate(sampleLeft, sampleRight);
    integrate(left, right);

    const auto dDist = (dL + dR) / 2.0;
    const auto dYaw = (dR - dL) / WHEEL_DIST;
    const auto dt = elapsedUs * 1e-6;
    const auto speed = dDist / dt;
    const auto rotSpeed = dYaw / dt;

    // Open-loop estimates, not measured slip. Tune these noise assumptions
    // against ground truth: pose drift grows with total wheel travel, while
    // twist uncertainty includes changes within the sampling interval.

    double poseCov[36] = {}, twistCov[36] = {};
    poseCov[0] = poseCov[7] = 0.03 + 0.0025 * odomTravel;
    poseCov[35] = 0.03 + 0.01 * odomTravel;
    const auto square = [](double x) { return x * x; };
    twistCov[0] = 0.03 + square(0.05 * speed) + square(speed - previousSpeed) / 12;
    twistCov[35] = 0.03 + square(0.05 * rotSpeed) + square(rotSpeed - previousTurnRate) / 12;
    twistCov[7] = 0.03;
    previousSpeed = speed;
    previousTurnRate = rotSpeed;
    poseCov[14] = poseCov[21] = poseCov[28] = 1;
    twistCov[14] = twistCov[21] = twistCov[28] = 1;

    publishOdometry(
      (uint32_t)(now / 1000),
      (uint32_t)((now % 1000) * 1000000),
      odomPosX, odomPosY, odomYaw,
      speed, rotSpeed,
      poseCov, twistCov);

    publishProgress(now, progress);
    if (publishTfOdomEnabled)
    {
      publishTfOdom(
        (uint32_t)(now / 1000),
        (uint32_t)((now % 1000) * 1000000),
        odomPosX, odomPosY, odomYaw);
    }
  }
}

// ---------------------------------------------------------------------------
// Arduino setup & loop
// ---------------------------------------------------------------------------

// SAM3X WDT_MR is write-once. Override the core's early disable hook.
void watchdogSetup()
{
#ifdef ENABLE_IMU
  watchdogEnable(3000); // A single powered-off calibration pass takes ~2 s.
#else
  watchdogEnable(1000);
#endif
}

void setup()
{
  batteryInit();
  steppersInit();

  Serial.begin(115200);
  Serial.println("Initializing...");

  SerialUSB.begin(1000000);

  analogReadResolution(12);


  pinMode(LED_BUILTIN, OUTPUT);
#ifdef ENABLE_IMU
  Wire.begin();
  imuReady = mpu.setup(0x68);
  if (!imuReady) Serial.println("MPU9250 unavailable");
#endif

  Serial.println("Setup complete!");
  digitalWrite(LED_BUILTIN, HIGH);
  delay(500);
  digitalWrite(LED_BUILTIN, LOW);

  previousSampleUs = micros();
}

void loop()
{
  watchdogReset();

  readSerial();

#ifdef ENABLE_IMU
  update_imu();
#endif
  update_battery_voltage();
  update_odometry();

  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
}
