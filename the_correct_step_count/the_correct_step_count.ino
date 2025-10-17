#include <WiFi.h>
#include <WebServer.h>
#include <QMI8658.h>
#include <math.h>

QMI8658 imu;

int stepCount = 0;
bool stepDetected = false;
int painMarkedStep = -1;

// Filtering / gravity estimation
float grav_x = 0.0;
float grav_y = 0.0;
float grav_z = 0.0;
const float GRAV_ALPHA = 0.98;  // low-pass for gravity estimate (0.98 works well for ~50Hz)

// recent linear-magnitude buffer for dynamic threshold
const int BUF_LEN = 25;
float recentBuf[BUF_LEN];
int bufIdx = 0;
bool bufFull = false;

// 3-sample peak detector values
float s_prev2 = 0.0;
float s_prev1 = 0.0;
float s_curr = 0.0;

// detection parameters (tuned for below-knee placement, adult obese)
const float BASE_THRESHOLD = 0.6;             // base threshold in g for peaks (adjustable)
const float DYNAMIC_MULTIPLIER = 0.6;         // multiply recent std to add to base threshold
const unsigned long MIN_STEP_INTERVAL = 600;  // minimum ms between steps (600 ms ~ 100 steps/min max)

// Web server
WebServer server(80);

// Replace with your Wi-Fi credentials
const char* ssid = "MarsLabs";
const char* password = "makerspaces";

// HTML page with live step count and mark pain button
String htmlPage() {
  String html = "<!DOCTYPE html><html><head><title>Step Counter</title>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<style>body{font-family:Arial;text-align:center;margin-top:50px;} ";
  html += "h1{font-size:30px;} h2{font-size:24px;} button{padding:15px;font-size:20px;margin-top:20px;}</style>";
  html += "<script>";
  html += "function updateData(){";
  html += "fetch('/steps',{cache:'no-store'}).then(r=>r.text()).then(d=>document.getElementById('stepCount').innerText=d);";
  html += "fetch('/pain',{cache:'no-store'}).then(r=>r.text()).then(d=>document.getElementById('painStep').innerText=d);";
  html += "}";
  html += "setInterval(updateData,500);";  // refresh every 0.5s
  html += "function markPain(){fetch('/mark',{method:'POST'}).then(updateData);}";
  html += "window.onload=updateData;";
  html += "</script></head><body>";
  html += "<h1>ESP32 Step Counter</h1>";
  html += "<h2>Steps: <span id='stepCount'>0</span></h2>";
  html += "<button onclick='markPain()'>Mark Knee Pain Step</button>";
  html += "<p>Last Pain Step: <span id='painStep'>-</span></p>";
  html += "<p style='font-size:12px;color:#666;'>Sensor placed below the knee</p>";
  html += "</body></html>";
  return html;
}

// Endpoint for current step count
void handleSteps() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "text/plain", String(stepCount));
}

// Endpoint for last pain marked step
void handlePain() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "text/plain", (painMarkedStep >= 0) ? String(painMarkedStep) : "-");
}

// Endpoint to mark pain at current step
void handleMarkPain() {
  painMarkedStep = stepCount;
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "text/plain", "Marked pain at step " + String(painMarkedStep));
}

unsigned long lastStepTime = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("🚀 QMI8658 Step Counter (below-knee tuned)");

  // Initialize QMI8658
  if (!imu.begin(11, 12)) {
    Serial.println("❌ Failed to initialize QMI8658!");
    while (1) delay(5000);
  }

  imu.setAccelRange(QMI8658_ACCEL_RANGE_8G);
  imu.setAccelODR(QMI8658_ACCEL_ODR_1000HZ);
  imu.setGyroRange(QMI8658_GYRO_RANGE_512DPS);
  imu.setGyroODR(QMI8658_GYRO_ODR_1000HZ);
  imu.setAccelUnit_mg(true);
  imu.setGyroUnit_dps(true);
  imu.setDisplayPrecision(6);
  imu.enableSensors(QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);

  // Connect to Wi-Fi
  WiFi.begin(ssid, password);
  Serial.print("📡 Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("✅ Connected! ESP32 IP Address: ");
  Serial.println(WiFi.localIP());

  server.on("/", []() {
    server.send(200, "text/html", htmlPage());
  });
  server.on("/steps", handleSteps);
  server.on("/pain", handlePain);
  server.on("/mark", HTTP_POST, handleMarkPain);
  server.begin();
  Serial.println("🌐 Webserver started!");
}

// compute mean and std dev of recentBuf
void computeStats(float& meanOut, float& stdOut) {
  int n = bufFull ? BUF_LEN : bufIdx;
  if (n == 0) {
    meanOut = 0.0;
    stdOut = 0.0;
    return;
  }
  float sum = 0.0;
  for (int i = 0; i < n; ++i) sum += recentBuf[i];
  float mean = sum / n;
  float var = 0.0;
  for (int i = 0; i < n; ++i) {
    float d = recentBuf[i] - mean;
    var += d * d;
  }
  var = var / n;
  meanOut = mean;
  stdOut = sqrt(var);
}

void loop() {
  server.handleClient();

  QMI8658_Data data;
  if (imu.readSensorData(data)) {
    // convert mg -> g
    float ax = data.accelX / 1000.0;
    float ay = data.accelY / 1000.0;
    float az = data.accelZ / 1000.0;

    // Low-pass filter to estimate gravity per axis
    grav_x = GRAV_ALPHA * grav_x + (1.0 - GRAV_ALPHA) * ax;
    grav_y = GRAV_ALPHA * grav_y + (1.0 - GRAV_ALPHA) * ay;
    grav_z = GRAV_ALPHA * grav_z + (1.0 - GRAV_ALPHA) * az;

    // Linear acceleration (remove gravity)
    float lin_x = ax - grav_x;
    float lin_y = ay - grav_y;
    float lin_z = az - grav_z;

    // Use magnitude of linear acceleration (dominant vertical for below-knee)
    float lin_mag = sqrt(lin_x * lin_x + lin_y * lin_y + lin_z * lin_z);

    // add to circular buffer for recent noise estimate
    recentBuf[bufIdx++] = lin_mag;
    if (bufIdx >= BUF_LEN) {
      bufIdx = 0;
      bufFull = true;
    }

    // shift 3-sample window
    s_prev2 = s_prev1;
    s_prev1 = s_curr;
    s_curr = lin_mag;

    // Compute dynamic threshold using recent std
    float meanRecent, stdRecent;
    computeStats(meanRecent, stdRecent);
    float dynamicThreshold = BASE_THRESHOLD + DYNAMIC_MULTIPLIER * stdRecent;

    // Peak detection (middle sample s_prev1 is a peak if greater than neighbors and above threshold)
    unsigned long now = millis();
    if ((s_prev1 > s_prev2) && (s_prev1 > s_curr) && (s_prev1 > dynamicThreshold) && (now - lastStepTime > MIN_STEP_INTERVAL)) {
      // register step (peak detected)
      stepCount++;
      lastStepTime = now;
      Serial.print("👣 Step #");
      Serial.print(stepCount);
      Serial.print("  peak=");
      Serial.print(s_prev1, 3);
      Serial.print("  th=");
      Serial.println(dynamicThreshold, 3);
    }

    // Optional: debug print slower (uncomment if debugging)
    // Serial.print("lin_mag: "); Serial.println(lin_mag, 4);
  }

  // aim ~50Hz sampling; ensure non-blocking server handling
  delay(20);
}
