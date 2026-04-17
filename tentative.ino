`#include <Arduino.h>
#include <driver/i2s.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =========================
// PINS
// =========================
#define I2S_WS  25
#define I2S_SD  33
#define I2S_SCK 26

#define LED_G 14
#define LED_R 13

#define SAMPLE_RATE 4000
#define I2S_PORT I2S_NUM_0

#define DOWNSAMPLE 10
#define HARD_FLOOR 0.015   // 🔥 lowered for normal breathing

// =========================
// OLED
// =========================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// =========================
// FILTER STATES
// =========================
float s1_x1=0,s1_x2=0,s1_y1=0,s1_y2=0;
float s2_x1=0,s2_x2=0,s2_y1=0,s2_y2=0;
float s3_x1=0,s3_x2=0,s3_y1=0,s3_y2=0;
float s4_x1=0,s4_x2=0,s4_y1=0,s4_y2=0;

// =========================
// GLOBALS
// =========================
float env_sum=0;
int ds_count=0;

float prev_b=0, prev_b2=0;
unsigned long last_peak_ms=0;

unsigned long warmup_start;

// noise logic
float stable_level = 0;

// BPM logic
unsigned long last_breath_time = 0;
float bpm = 0;
float smooth_bpm = 0;

// =========================
// FILTERS
// =========================
float hp80(float x){
  const float b0=0.8948,b1=-1.7897,b2=0.8948;
  const float a1=-1.7786,a2=0.8008;
  float y=b0*x+b1*s1_x1+b2*s1_x2-a1*s1_y1-a2*s1_y2;
  s1_x2=s1_x1; s1_x1=x; s1_y2=s1_y1; s1_y1=y;
  return y;
}

float lp400(float x){
  const float b0=0.0985,b1=0.1969,b2=0.0985;
  const float a1=-0.9428,a2=0.3368;
  float y=b0*x+b1*s2_x1+b2*s2_x2-a1*s2_y1-a2*s2_y2;
  s2_x2=s2_x1; s2_x1=x; s2_y2=s2_y1; s2_y1=y;
  return y;
}

float hp02(float x){
  const float b0=0.9969,b1=-1.9938,b2=0.9969;
  const float a1=-1.9938,a2=0.9938;
  float y=b0*x+b1*s3_x1+b2*s3_x2-a1*s3_y1-a2*s3_y2;
  s3_x2=s3_x1; s3_x1=x; s3_y2=s3_y1; s3_y1=y;
  return y;
}

float lp05(float x){
  const float b0=0.0000,b1=0.0001,b2=0.0000;
  const float a1=-1.9684,a2=0.9685;
  float y=b0*x+b1*s4_x1+b2*s4_x2-a1*s4_y1-a2*s4_y2;
  s4_x2=s4_x1; s4_x1=x; s4_y2=s4_y1; s4_y1=y;
  return y;
}

// =========================
// SETUP
// =========================
void setup(){
  Serial.begin(115200);

  pinMode(LED_G,OUTPUT);
  pinMode(LED_R,OUTPUT);

  Wire.begin(21,22);

  if(!display.begin(SSD1306_SWITCHCAPVCC,0x3C)){
    Serial.println("OLED FAIL");
    while(1);
  }

  display.setTextSize(2);
  display.setTextColor(WHITE);

  i2s_config_t config={
    .mode=(i2s_mode_t)(I2S_MODE_MASTER|I2S_MODE_RX),
    .sample_rate=SAMPLE_RATE,
    .bits_per_sample=I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format=I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format=I2S_COMM_FORMAT_I2S,
    .dma_buf_count=8,
    .dma_buf_len=512
  };

  i2s_pin_config_t pins={
    .bck_io_num=I2S_SCK,
    .ws_io_num=I2S_WS,
    .data_out_num=-1,
    .data_in_num=I2S_SD
  };

  i2s_driver_install(I2S_PORT,&config,0,NULL);
  i2s_set_pin(I2S_PORT,&pins);

  warmup_start=millis();

  Serial.println("SYSTEM READY");
}

// =========================
// LOOP
// =========================
void loop(){

  int32_t raw;
  size_t bytesRead;

  i2s_read(I2S_PORT,&raw,sizeof(raw),&bytesRead,portMAX_DELAY);
  float x = (float)(raw >> 16);

  float bp = lp400(hp80(x));

  env_sum += fabs(bp);
  ds_count++;

  if(ds_count >= DOWNSAMPLE){

    float env = env_sum / DOWNSAMPLE;
    env_sum=0;
    ds_count=0;

    // DC removal
    static float dc=0;
    dc = 0.995*dc + 0.005*env;
    float clean = env - dc;

    // smoothing (slightly improved)
    static float smooth=0;
    smooth = 0.6*smooth + 0.4*clean;

    float breath = lp05(hp02(smooth));

    // =========================
    // NOISE BLOCK
    // =========================
    float diff = fabs(breath - stable_level);
    stable_level = 0.99 * stable_level + 0.01 * breath;

    bool is_flat = diff < 0.005;
    bool small_signal = fabs(breath) < HARD_FLOOR;
    bool noise_block = is_flat && small_signal;

    // =========================
    // WARMUP
    // =========================
    bool warmup = (millis() - warmup_start < 8000);

    if(warmup){
      prev_b = breath;
      prev_b2 = breath;
    }

    // =========================
    // PEAK DETECTION
    // =========================
    bool is_peak = (prev_b > prev_b2) && (prev_b > breath);

    float rise = prev_b - prev_b2;
    bool sharp = rise > 0.005;   // 🔥 lowered

    bool strong = prev_b > HARD_FLOOR;

    bool spacing = (millis() - last_peak_ms > 1500);

    if (!warmup && !noise_block && is_peak && sharp && strong && spacing) {

      unsigned long now = millis();

      if (last_breath_time != 0) {
        float period = (now - last_breath_time) / 1000.0;
        float new_bpm = 60.0 / period;

        if (new_bpm >= 5 && new_bpm <= 40) {
          bpm = new_bpm;
          smooth_bpm = 0.7 * smooth_bpm + 0.3 * bpm;
        }
      }

      last_breath_time = now;
      last_peak_ms = now;

      Serial.print("BPM: ");
      Serial.println(smooth_bpm);
    }

    prev_b2 = prev_b;
    prev_b  = breath;
  }

  // =========================
  // OLED
  // =========================
  static unsigned long disp_t=0;
  if(millis() - disp_t > 1000){

    disp_t = millis();

    display.clearDisplay();
    display.setCursor(0,10);
    display.print("BPM:");
    display.println(smooth_bpm,1);

    display.setCursor(0,30);

    digitalWrite(LED_G,LOW);
    digitalWrite(LED_R,LOW);

    if(smooth_bpm < 8){
      display.println("NO BREATH");
    }
    else if(smooth_bpm <= 25){
      display.println("NORMAL");
      digitalWrite(LED_G,HIGH);
    }
    else{
      display.println("FAST");
      digitalWrite(LED_R,HIGH);
    }

    display.display();
  }

  // =========================
  // DECAY WHEN NO BREATH
  // =========================
  if (last_breath_time != 0) {
    unsigned long now = millis();

    if ((now - last_breath_time) > 4000) {
      smooth_bpm *= 0.9;
    }

    if ((now - last_breath_time) > 8000) {
      smooth_bpm = 0;
      bpm = 0;
    }
  }
}