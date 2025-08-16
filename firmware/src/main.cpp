// =====================
// == FIRMWARE SOURCE ==
// =====================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <driver/i2s.h>
#include <HardwareSerial.h>
#include <TinyGPSPlus.h>

// Optional environment sensing
//#define HAS_BME280
//#define HAS_SHT31
#if defined(HAS_BME280)
  #include <Wire.h>
  #include <Adafruit_BME280.h>
  Adafruit_BME280 bme;
#elif defined(HAS_SHT31)
  #include <Wire.h>
  #include <Adafruit_SHT31.h>
  Adafruit_SHT31 sht31 = Adafruit_SHT31();
#endif

/**************** CONFIG ****************/
// ---- Role ----
//#define ROLE_SENSOR
#define ROLE_COORDINATOR

// ---- Node identity ----
static const uint32_t NODE_ID = 0x01; // change per device

// ---- I2S Mic Pins (Sensor role) ----
static const int PIN_I2S_WS   = 25; // LRCL
static const int PIN_I2S_BCLK = 26; // BCLK
static const int PIN_I2S_SD   = 34; // DOUT from mic

// ---- GPS UART & PPS ----
static const int PIN_GPS_RX = 16; // ESP32 RX (to GPS TX)
static const int PIN_GPS_TX = 17; // ESP32 TX (to GPS RX)
static const int PIN_GPS_PPS = 4; // PPS interrupt pin
static const uint32_t GPS_BAUD = 9600;

// ---- I2C ----
static const int PIN_I2C_SDA = 21;
static const int PIN_I2C_SCL = 22;

// ---- Audio / Trigger ----
static const uint32_t I2S_SAMPLE_RATE = 16000; // 16 kHz
static const size_t   I2S_READ_SAMPLES = 512;  // per DMA read
#define DETECTOR_GOERTZEL   // choose: DETECTOR_ENVELOPE or DETECTOR_GOERTZEL
//#define DETECTOR_ENVELOPE

// Envelope detector (biquad band-pass)
static const float BP_CENTER_HZ = 600.0f; // adjust per drone type
static const float BP_Q = 2.0f;
static const float ENV_ATTACK = 0.5f; // 0..1, higher=faster
static const float ENV_RELEASE = 0.05f;
static const uint32_t REFRACTORY_MS = 1200; // min gap between events
static const float ENV_THRESHOLD = 1.2e6f;   // tune in field

// Goertzel detector
static const int GOERTZEL_BINS[] = {200, 400, 600, 800, 1000};
static const int GOERTZEL_NBINS = sizeof(GOERTZEL_BINS)/sizeof(GOERTZEL_BINS[0]);
static const float GOERTZEL_MAG_THRESH = 2.0e7f; // tune in field

// Speed of sound
static float SPEED_OF_SOUND = 343.0f; // updated from sensors if available

// Coordinator clustering & solver
static const uint32_t CLUSTER_WINDOW_MS = 300; // arrivals within this window considered same event
static const int MAX_GN_ITERS = 20;
static const float GN_TOL = 1e-4f; // meters of residual improvement
static const float GN_LAMBDA = 0.0f; // 0 for pure GN; >0 for Levenberg-Marquardt

// Per-node fixed latency (µs) to compensate sensor/ADC pipeline, indexed by node_id (simple map below)
static const uint32_t PER_NODE_US_OFFSET_DEFAULT = 0; // set per deployment

/************** End CONFIG **************/

// ===== Shared Types =====
struct PackedEvent {
  uint32_t node_id;      // who measured
  uint32_t pps_count;    // seconds since boot (PPS ticks)
  uint32_t event_seq;    // per-node event sequence
  uint64_t t_us;         // microseconds since last PPS edge (0..1e6)
  double   lat;          // degrees
  double   lon;          // degrees
  float    alt;          // meters
  float    quality;      // detector metric
};

// ===== Timebase (GPS PPS) =====
TinyGPSPlus gps;
HardwareSerial GPSSerial(1);
volatile uint32_t g_pps_count = 0;      // counts PPS pulses
volatile uint32_t g_pps_micros = 0;     // micros() at last PPS
volatile bool     g_pps_seen = false;

IRAM_ATTR void isr_pps() {
  g_pps_count++;
  g_pps_micros = micros();
  g_pps_seen = true;
}

static inline void get_sync_time(uint32_t &pps_count, uint64_t &us_since_pps) {
  uint32_t m = micros();
  noInterrupts();
  uint32_t pps_m = g_pps_micros;
  uint32_t pps_c = g_pps_count;
  interrupts();
  int32_t delta = (int32_t)(m - pps_m);
  if (delta < 0) delta += 0xFFFFFFFFu; // wrap fix
  pps_count = pps_c;
  us_since_pps = (uint64_t)delta;
}

// ===== ESP-NOW =====
static uint8_t broadcastAddress[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {}
void onDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len);

bool initEspNow(bool receiver) {
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) { Serial.println("[ERR] ESP-NOW init"); return false; }
  esp_now_register_send_cb(onDataSent);
  if (receiver) esp_now_register_recv_cb(onDataRecv);
  esp_now_peer_info_t peer{}; memcpy(peer.peer_addr, broadcastAddress, 6); peer.channel=0; peer.encrypt=false;
  if (esp_now_add_peer(&peer) != ESP_OK) { Serial.println("[ERR] add peer"); return false; }
  return true;
}

// ===== GPS =====
void initGPS() {
  pinMode(PIN_GPS_PPS, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_GPS_PPS), isr_pps, RISING);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}
void pollGPS() { while (GPSSerial.available()) gps.encode(GPSSerial.read()); }
bool getFix(double &lat, double &lon, double &alt) {
  if (gps.location.isUpdated()) { lat = gps.location.lat(); lon = gps.location.lng(); }
  if (gps.altitude.isUpdated()) alt = gps.altitude.meters();
  return gps.location.isValid() && gps.location.age() < 2000;
}

// ===== Env sensing & speed of sound =====
void updateSpeedOfSound() {
  float T = NAN, RH = NAN;
#if defined(HAS_BME280)
  T = bme.readTemperature();
  RH = bme.readHumidity();
#elif defined(HAS_SHT31)
  T = sht31.readTemperature();
  RH = sht31.readHumidity();
#endif
  if (isfinite(T) && isfinite(RH)) {
    // Approximate moist air speed of sound (m/s)
    // c ≈ 331.3 + 0.606*T + 0.0124*RH  (T in °C, RH in %)
    SPEED_OF_SOUND = 331.3f + 0.606f*T + 0.0124f*RH;
  } else {
    // fallback: estimate from temperature if available via GPS (not provided), otherwise keep previous
  }
}

// ===== Utility: per-node fixed offsets =====
uint32_t nodeFixedOffsetUs(uint32_t node_id){
  // TODO: replace with real table/map per deployment
  (void)node_id; return PER_NODE_US_OFFSET_DEFAULT;
}

/**************** I2S + DETECTORS (SENSOR) ****************/
#if defined(ROLE_SENSOR)
static int32_t i2s_buf[I2S_READ_SAMPLES];

bool initI2S() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = I2S_SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = I2S_READ_SAMPLES;
  cfg.use_apll = false; cfg.tx_desc_auto_clear = false; cfg.fixed_mclk = 0;
  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL) != ESP_OK) return false;
  i2s_pin_config_t pins = {}; pins.bck_io_num=PIN_I2S_BCLK; pins.ws_io_num=PIN_I2S_WS; pins.data_out_num=I2S_PIN_NO_CHANGE; pins.data_in_num=PIN_I2S_SD;
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) return false;
  i2s_zero_dma_buffer(I2S_NUM_0);
  return true;
}

// ---- Biquad band-pass + envelope ----
struct Biquad {
  float a0=1, a1=0, a2=0, b1=0, b2=0; float z1=0, z2=0;
  float process(float x){ float y = a0*x + z1; z1 = a1*x - b1*y + z2; z2 = a2*x - b2*y; return y; }
};

void biquadDesignBandPass(float fs, float f0, float Q, Biquad &bq){
  // RBJ cookbook BP (constant skirt gain, peak gain = Q)
  float w0 = 2.0f * PI * (f0/fs);
  float alpha = sinf(w0)/(2.0f*Q);
  float cosw0 = cosf(w0);
  float b0 =   Q*alpha;
  float b1 =   0.0f;
  float b2 =  -Q*alpha;
  float a0 =   1.0f + alpha;
  float a1 =  -2.0f*cosw0;
  float a2 =   1.0f - alpha;
  // Normalize to Direct Form I with a0'=b0/a0, etc. and feedback b1',b2' = a1/a0,a2/a0
  bq.a0 = b0/a0; bq.a1 = b1/a0; bq.a2 = b2/a0; bq.b1 = a1/a0; bq.b2 = a2/a0; bq.z1=0; bq.z2=0;
}

Biquad bp;
float env=0.0f;

// ---- Goertzel ----
struct GoertzelBin { float coeff; float s1; float s2; int k; int f; };
GoertzelBin gBins[8];

void initGoertzel(){
  int N = (int)I2S_READ_SAMPLES;
  for (int i=0;i<GOERTZEL_NBINS && i<8;i++){
    int f = GOERTZEL_BINS[i];
    float kf = 0.5f + (N * (float)f) / I2S_SAMPLE_RATE; // nearest bin
    int k = (int)kf;
    float w = 2.0f * PI * k / N;
    gBins[i].coeff = 2.0f * cosf(w);
    gBins[i].s1 = gBins[i].s2 = 0.0f;
    gBins[i].k = k; gBins[i].f = f;
  }
}

uint32_t last_trigger_ms = 0;
uint32_t event_seq = 0;

bool readAndMaybeTrigger(PackedEvent &out){
  size_t bytes_read = 0;
  if (i2s_read(I2S_NUM_0, (void*)i2s_buf, sizeof(i2s_buf), &bytes_read, 20 / portTICK_PERIOD_MS) != ESP_OK || bytes_read==0) return false;
  size_t n = bytes_read / sizeof(int32_t);

  // DC reject & downshift to 24-bit
  float env_local = env;

#ifdef DETECTOR_ENVELOPE
  // Band-pass then envelope
  float sumEnv = 0;
  for (size_t i=0;i<n;i++){
    int32_t s = (i2s_buf[i] >> 8);
    float x = (float)s;
    float y = bp.process(x);
    float mag = fabsf(y);
    float coeff = (mag > env_local) ? ENV_ATTACK : ENV_RELEASE;
    env_local = env_local + coeff * (mag - env_local);
    sumEnv += env_local;
  }
  env = env_local;
  float quality = sumEnv; // block energy proxy
  bool fired = (quality > ENV_THRESHOLD) && (millis() - last_trigger_ms > REFRACTORY_MS);
#else
  // Goertzel magnitude sum
  for (int b=0;b<GOERTZEL_NBINS && b<8;b++){ gBins[b].s1=0; gBins[b].s2=0; }
  for (size_t i=0;i<n;i++){
    float x = (float)(i2s_buf[i] >> 8);
    for (int b=0;b<GOERTZEL_NBINS && b<8;b++){
      float s0 = x + gBins[b].coeff * gBins[b].s1 - gBins[b].s2;
      gBins[b].s2 = gBins[b].s1; gBins[b].s1 = s0;
    }
  }
  float magSum = 0;
  for (int b=0;b<GOERTZEL_NBINS && b<8;b++){
    float s1 = gBins[b].s1, s2 = gBins[b].s2, c = gBins[b].coeff;
    float mag2 = s1*s1 + s2*s2 - c*s1*s2;
    magSum += sqrtf(fmaxf(0.0f, mag2));
  }
  float quality = magSum;
  bool fired = (quality > GOERTZEL_MAG_THRESH) && (millis() - last_trigger_ms > REFRACTORY_MS);
#endif

  if (!fired) return false;
  last_trigger_ms = millis();

  double lat=0, lon=0; double alt=0; getFix(lat,lon,alt);
  uint32_t ppsCount; uint64_t us; get_sync_time(ppsCount, us);
  us += nodeFixedOffsetUs(NODE_ID); // compensate fixed pipeline latency

  out.node_id = NODE_ID; out.pps_count=ppsCount; out.event_seq=++event_seq; out.t_us=us; out.lat=lat; out.lon=lon; out.alt=(float)alt; out.quality = quality;
  return true;
}
#endif // ROLE_SENSOR

/**************** Coordinator: clustering + Gauss‑Newton solver ****************/
#if defined(ROLE_COORDINATOR)
#include <vector>
#include <algorithm>
#include <math.h>

struct RxEvent { PackedEvent ev; uint32_t rx_ms; };
static std::vector<RxEvent> g_events;

struct RefOrigin { double lat0=0, lon0=0, alt0=0; bool set=false; } ref;
static inline double deg2rad(double d){ return d * 0.017453292519943295; }
void setRefIfNeeded(double lat, double lon, double alt){ if(!ref.set && isfinite(lat) && isfinite(lon)) { ref.lat0=lat; ref.lon0=lon; ref.alt0=alt; ref.set=true; Serial.printf("[REF] ENU origin lat=%.6f lon=%.6f alt=%.1f\n", lat, lon, alt); } }
void llh_to_enu(double lat, double lon, double alt, double &x, double &y, double &z){
  if(!ref.set){ x=y=z=0; return; }
  double R = 6378137.0; // meters
  double dLat = deg2rad(lat - ref.lat0);
  double dLon = deg2rad(lon - ref.lon0);
  double clat = cos(deg2rad((lat + ref.lat0)*0.5));
  x = R * dLon * clat; y = R * dLat; z = alt - ref.alt0;
}

struct Clustered { uint32_t pps_min; std::vector<PackedEvent> hits; };

std::vector<Clustered> clusterEvents(uint32_t now_ms) {
  std::vector<Clustered> clusters;
  if (g_events.empty()) return clusters;
  std::vector<RxEvent> buf = g_events;
  std::sort(buf.begin(), buf.end(), [](const RxEvent&a, const RxEvent&b){
    if (a.ev.pps_count != b.ev.pps_count) return a.ev.pps_count < b.ev.pps_count; return a.ev.t_us < b.ev.t_us; });
  Clustered cur{}; bool have=false; uint64_t base_us=0;
  for(auto &re: buf){
    uint64_t abs_us = (uint64_t)re.ev.pps_count * 1000000ull + re.ev.t_us;
    if(!have){ cur.pps_min = re.ev.pps_count; cur.hits.clear(); cur.hits.push_back(re.ev); base_us = abs_us; have=true; }
    else{
      if ((abs_us - base_us) / 1000ull <= CLUSTER_WINDOW_MS){ cur.hits.push_back(re.ev); }
      else { clusters.push_back(cur); cur.hits.clear(); cur.hits.push_back(re.ev); cur.pps_min = re.ev.pps_count; base_us = abs_us; }
    }
  }
  if(have) clusters.push_back(cur);
  // Age off old RX events
  g_events.erase(std::remove_if(g_events.begin(), g_events.end(), [&](const RxEvent &e){ return (now_ms - e.rx_ms) > 5000; }), g_events.end());
  return clusters;
}

struct XY { double x; double y; };

bool solveTDoA_GaussNewton(const std::vector<PackedEvent>& hits, XY &outXY){
  if (hits.size() < 3) return false;
  struct Node { double x,y; double t_us; uint32_t id; };
  std::vector<Node> nodes; nodes.reserve(hits.size());
  for (auto &h: hits){ double x,y,z; llh_to_enu(h.lat,h.lon,h.alt,x,y,z); double t = (double)h.t_us - (double)nodeFixedOffsetUs(h.node_id); nodes.push_back({x,y,t,h.node_id}); }
  // reference = earliest arrival
  size_t refIdx=0; double tmin=nodes[0].t_us; for(size_t i=1;i<nodes.size();++i){ if(nodes[i].t_us < tmin){ tmin=nodes[i].t_us; refIdx=i; } }

  // Initial guess: centroid of nodes
  double x0=0,y0=0; for(auto &n:nodes){ x0+=n.x; y0+=n.y; } x0/=nodes.size(); y0/=nodes.size();

  double sos_m_per_us = SPEED_OF_SOUND / 1e6;
  for (int iter=0; iter<MAX_GN_ITERS; ++iter){
    // Build residuals r_i = (||p - n_i|| - ||p - n_ref||) - (Δt_i * c)
    double rSum2=0; double J11=0,J12=0,J21=0,J22=0; double g1=0,g2=0; // J^T J and J^T r (2x2)
    double rRef = hypot(x0 - nodes[refIdx].x, y0 - nodes[refIdx].y);
    for (size_t i=0;i<nodes.size();++i){ if(i==refIdx) continue; 
      double dx_i = x0 - nodes[i].x; double dy_i = y0 - nodes[i].y; double ri = hypot(dx_i, dy_i);
      double dd_meas = (nodes[i].t_us - nodes[refIdx].t_us) * sos_m_per_us; // meters
      double dDiff = ri - rRef; // meters
      double r = dDiff - dd_meas; // residual
      rSum2 += r*r;
      // Jacobian wrt [x,y]: ∂r/∂x = (x-xi)/ri - (x-xref)/rRef ; idem y
      double drix = (ri>1e-6)? dx_i/ri : 0; double driy = (ri>1e-6)? dy_i/ri : 0;
      double drrefx = (rRef>1e-6)? (x0 - nodes[refIdx].x)/rRef : 0;
      double drrefy = (rRef>1e-6)? (y0 - nodes[refIdx].y)/rRef : 0;
      double Jx = drix - drrefx; double Jy = driy - drrefy;
      // Accumulate J^T J and J^T r
      J11 += Jx*Jx; J12 += Jx*Jy; J21 += Jy*Jx; J22 += Jy*Jy; g1 += Jx*r; g2 += Jy*r;
    }
    // Damping (LM)
    J11 += GN_LAMBDA; J22 += GN_LAMBDA;
    // Solve 2x2: [J]{dx} = -g
    double det = J11*J22 - J12*J21; if (fabs(det) < 1e-12) break;
    double inv11 =  J22/det, inv12 = -J12/det, inv21 = -J21/det, inv22 = J11/det;
    double dx = -(inv11*g1 + inv12*g2); double dy = -(inv21*g1 + inv22*g2);
    x0 += dx; y0 += dy;
    if (sqrt(dx*dx + dy*dy) < GN_TOL) break;
  }
  outXY.x = x0; outXY.y = y0; return true;
}

#endif // ROLE_COORDINATOR

/**************** Callbacks ****************/
void onDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len){
#if defined(ROLE_COORDINATOR)
  if (len != sizeof(PackedEvent)) return;
  PackedEvent ev; memcpy(&ev, incomingData, sizeof(PackedEvent));
  setRefIfNeeded(ev.lat, ev.lon, ev.alt);
  g_events.push_back({ev, millis()});
  Serial.printf("[RX] node=%u pps=%u t_us=%llu lat=%.6f lon=%.6f q=%.0f\n", ev.node_id, ev.pps_count, (unsigned long long)ev.t_us, ev.lat, ev.lon, ev.quality);
#endif
}

/**************** Setup & Loop ****************/
void setup(){
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32 Drone Sound TDoA (Goertzel/BP + Gauss-Newton + SoS) ===");
  initGPS();
#if defined(HAS_BME280) || defined(HAS_SHT31)
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
#endif
#if defined(HAS_BME280)
  if(!bme.begin(0x76)) Serial.println("[WARN] BME280 not found");
#elif defined(HAS_SHT31)
  if(!sht31.begin(0x44)) Serial.println("[WARN] SHT31 not found");
#endif
  updateSpeedOfSound();

#if defined(ROLE_SENSOR)
  if (!initI2S()) { Serial.println("[ERR] I2S init failed"); while(1) delay(1000); }
  if (!initEspNow(false)) { while(1) delay(1000); }
  biquadDesignBandPass((float)I2S_SAMPLE_RATE, BP_CENTER_HZ, BP_Q, bp);
  initGoertzel();
  Serial.printf("[ROLE] SENSOR  | fs=%lu Hz  SoS=%.1f m/s\n", (unsigned long)I2S_SAMPLE_RATE, SPEED_OF_SOUND);
#elif defined(ROLE_COORDINATOR)
  if (!initEspNow(true)) { while(1) delay(1000); }
  Serial.printf("[ROLE] COORDINATOR | SoS=%.1f m/s\n", SPEED_OF_SOUND);
#endif
}

void loop(){
  pollGPS();
  static uint32_t lastEnv = 0; uint32_t now = millis();
  if (now - lastEnv > 2000) { updateSpeedOfSound(); lastEnv = now; }

#if defined(ROLE_SENSOR)
  PackedEvent ev;
  if (readAndMaybeTrigger(ev)) {
    esp_err_t r = esp_now_send(broadcastAddress, (uint8_t*)&ev, sizeof(PackedEvent));
    Serial.printf("[TX] seq=%u pps=%u t_us=%llu lat=%.6f lon=%.6f q=%.0f status=%d\n", ev.event_seq, ev.pps_count, (unsigned long long)ev.t_us, ev.lat, ev.lon, ev.quality, (int)r);
  }
  delay(1);
#elif defined(ROLE_COORDINATOR)
  static uint32_t lastSolve = 0;
  if (now - lastSolve > 500) {
    lastSolve = now;
    auto clusters = clusterEvents(now);
    for (auto &c : clusters){
      if (c.hits.size() >= 3){
        XY est; if (solveTDoA_GaussNewton(c.hits, est)){
          Serial.printf("[SOLVE] pps=%u hits=%u -> ENU x=%.1f m, y=%.1f m (SoS=%.1f)\n", c.pps_min, (unsigned)c.hits.size(), est.x, est.y, SPEED_OF_SOUND);
        }
      }
    }
  }
  delay(5);
#endif
}

/*
CHANGELOG
- Added Band‑pass + envelope detector (RBJ biquad) and Goertzel harmonic detector. Choose at compile time.
- Replaced grid search with Gauss‑Newton nonlinear least squares solver (optional LM damping).
- Added support for BME280/SHT31; compute speed of sound vs T/RH.
- Added per‑node fixed latency compensation hook.

TUNING
- Detector thresholds: `ENV_THRESHOLD`, `GOERTZEL_MAG_THRESH`.
- Band‑pass: `BP_CENTER_HZ`, `BP_Q`, attack/release.
- Solver: `MAX_GN_ITERS`, `GN_TOL`, `GN_LAMBDA`.
- Cluster window: `CLUSTER_WINDOW_MS`.
*/