#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "HX711.h"
#include "esp_camera.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

// ==================== WIFI CONFIG ====================
const char* ssid = "ten_mang";
const char* password = "pass";
const char* serverURL = "http://<ip_may>/scan";

// ==================== OLED CONFIG ====================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ==================== HX711 CONFIG ====================
#define HX711_DOUT 14
#define HX711_SCK 15
HX711 scale;

// ==================== BUTTON CONFIG ====================
#define BUTTON_START 12
#define BUTTON_FINISH 4

// ==================== DEBOUNCE CONFIG ====================
#define DEBOUNCE_DELAY 50
#define STABLE_READ_COUNT 3
#define BUTTON_CHECK_INTERVAL 10

// Button state tracking
struct ButtonState {
  int lastStableState;
  int currentReading;
  unsigned long lastDebounceTime;
  int stableCount;
  bool processed;
};

ButtonState startButton = {HIGH, HIGH, 0, 0, false};
ButtonState finishButton = {HIGH, HIGH, 0, 0, false};

// ==================== CALIBRATION ====================
long ZERO_VALUE = 626023;
float CALIBRATION_FACTOR = 416.963;

// ==================== THRESHOLDS ====================
#define WEIGHT_THRESHOLD 50.0
#define STABLE_TIME 1500
#define STABLE_TOLERANCE 3.0
#define DEAD_ZONE 5.0
#define REMOVE_THRESHOLD 20.0

// ==================== I2C CONFIG ====================
#define OLED_SDA 2
#define OLED_SCL 13
#define OLED_ADDR 0x3C

// ==================== CAMERA CONFIG ESP32-CAM ====================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ==================== SCROLLING TEXT CONFIG ====================
#define SCROLL_SPEED 150        // ms giữa mỗi lần scroll
#define SCROLL_PAUSE_START 1000 // ms dừng ở đầu
#define SCROLL_PAUSE_END 500    // ms dừng ở cuối

// ==================== GLOBAL VARIABLES ====================
float currentWeight = 0;
bool isWorkingMode = false;
unsigned long stableStartTime = 0;
float lastStableWeight = 0;
int processedCount = 0;

// Product info from server
String productName = "";
float productConfidence = 0.0;
String productLabel = "";

// Scrolling text state
int scrollOffset = 0;
unsigned long lastScrollTime = 0;
bool scrollingActive = false;
int maxScrollOffset = 0;
bool scrollDirection = true; // true = scroll left, false = pause

enum SystemState {
  STATE_IDLE,
  STATE_WAITING_OBJECT,
  STATE_OBJECT_DETECTED,
  STATE_STABILIZING,
  STATE_CAPTURING,
  STATE_SUCCESS,
  STATE_WAITING_REMOVE,
  STATE_ERROR
};

SystemState currentState = STATE_IDLE;

// ==================== BUTTON DEBOUNCE FUNCTIONS ====================

bool readButtonWithDebounce(int pin, ButtonState &btnState) {
  int reading = digitalRead(pin);
  
  if (reading != btnState.currentReading) {
    btnState.lastDebounceTime = millis();
    btnState.currentReading = reading;
    btnState.stableCount = 0;
  }
  
  if ((millis() - btnState.lastDebounceTime) > DEBOUNCE_DELAY) {
    if (reading != btnState.lastStableState) {
      btnState.lastStableState = reading;
      
      if (reading == LOW && !btnState.processed) {
        btnState.processed = true;
        Serial.print("Button pressed on PIN ");
        Serial.println(pin);
        return true;
      }
    }
    
    if (reading == HIGH) {
      btnState.processed = false;
    }
  }
  
  return false;
}

bool isButtonHeld(int pin, unsigned long holdTime) {
  if (digitalRead(pin) == LOW) {
    delay(holdTime);
    if (digitalRead(pin) == LOW) {
      return true;
    }
  }
  return false;
}

// ==================== SCROLLING TEXT FUNCTIONS ====================

/**
 * Tính toán độ rộng pixel của text
 */
int getTextWidth(String text, int textSize) {
  return text.length() * 6 * textSize; // 6 pixels per character for size 1
}

/**
 * Kiểm tra xem text có cần scroll không
 */
bool needsScrolling(String text, int textSize, int maxWidth) {
  return getTextWidth(text, textSize) > maxWidth;
}

bool drawScrollingText(String text, int x, int y, int textSize, int maxWidth) {
  display.setTextSize(textSize);
  
  int textWidth = getTextWidth(text, textSize);
  
  // Nếu text ngắn, hiển thị bình thường ở giữa
  if (textWidth <= maxWidth) {
    int centerX = x + (maxWidth - textWidth) / 2;
    display.setCursor(centerX, y);
    display.print(text);
    scrollingActive = false;
    return false;
  }
  
  scrollingActive = true;
  
  // Tính toán maxScrollOffset (khoảng cách cần scroll)
  maxScrollOffset = textWidth - maxWidth + 10; // +10 để tạo khoảng trống
  
  unsigned long currentTime = millis();
  
  // Cập nhật scroll offset
  if (currentTime - lastScrollTime >= SCROLL_SPEED) {
    lastScrollTime = currentTime;
    
    if (scrollDirection) {
      // Scroll từ phải sang trái
      scrollOffset++;
      if (scrollOffset >= maxScrollOffset) {
        scrollOffset = maxScrollOffset;
        scrollDirection = false; // Dừng lại ở cuối
        lastScrollTime = currentTime + SCROLL_PAUSE_END; // Pause
      }
    } else {
      // Đã đến cuối, quay về đầu
      scrollOffset = 0;
      scrollDirection = true;
      lastScrollTime = currentTime + SCROLL_PAUSE_START; // Pause ở đầu
    }
  }
  
  // Vẽ text với offset
  display.setCursor(x - scrollOffset, y);
  display.print(text);
  
  return true;
}

/**
 * Reset scrolling state (gọi khi bắt đầu hiển thị text mới)
 */
void resetScrolling() {
  scrollOffset = 0;
  lastScrollTime = millis() + SCROLL_PAUSE_START; // Pause ở đầu
  scrollingActive = false;
  scrollDirection = true;
  maxScrollOffset = 0;
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== SYSTEM START ===");
  
  // Init buttons
  pinMode(BUTTON_START, INPUT_PULLUP);
  pinMode(BUTTON_FINISH, INPUT_PULLUP);
  
  startButton.lastStableState = digitalRead(BUTTON_START);
  startButton.currentReading = startButton.lastStableState;
  finishButton.lastStableState = digitalRead(BUTTON_FINISH);
  finishButton.currentReading = finishButton.lastStableState;
  
  Serial.println("Buttons init OK with debounce");
  
  // Init I2C
  Wire.begin(OLED_SDA, OLED_SCL);
  delay(100);
  
  // Init OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED init FAILED!");
    for(;;);
  }
  
  Serial.println("OLED init OK");
  display.setTextColor(SSD1306_WHITE);
  
  // Test OLED
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(10, 25);
  display.print("Initializing...");
  display.display();
  delay(1000);
  
  // Init WiFi
  WiFi.begin(ssid, password);
  display.clearDisplay();
  display.setCursor(5, 25);
  display.print("WiFi connecting");
  display.display();
  
  int wifiAttempts = 0;
  while (WiFi.status() != WL_CONNECTED && wifiAttempts < 20) {
    delay(500);
    Serial.print(".");
    wifiAttempts++;
  }
  
  if(WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected!");
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    display.clearDisplay();
    display.setCursor(25, 20);
    display.print("WiFi: OK");
    display.setCursor(5, 35);
    display.print(WiFi.localIP());
    display.display();
    delay(2000);
  } else {
    Serial.println("WiFi FAILED!");
    display.clearDisplay();
    display.setCursor(20, 25);
    display.print("WiFi FAIL");
    display.display();
    delay(3000);
  }
  
  // Init Camera
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  
  if(psramFound()){
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 8;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 10;
    config.fb_count = 1;
  }
  
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    display.clearDisplay();
    display.setCursor(15, 25);
    display.print("Camera FAIL");
    display.display();
    delay(3000);
  } else {
    Serial.println("Camera init OK");
    
    sensor_t * s = esp_camera_sensor_get();
    if (s != NULL) {
      s->set_brightness(s, 1);
      s->set_contrast(s, 1);
      s->set_saturation(s, 0);
      s->set_sharpness(s, 2);
      s->set_exposure_ctrl(s, 1);
      s->set_aec2(s, 1);
      s->set_ae_level(s, 1);
      s->set_aec_value(s, 600);
      s->set_gain_ctrl(s, 1);
      s->set_agc_gain(s, 10);
      s->set_gainceiling(s, (gainceiling_t)6);
      s->set_whitebal(s, 1);
      s->set_awb_gain(s, 1);
      s->set_wb_mode(s, 0);
      s->set_denoise(s, 1);
      s->set_bpc(s, 1);
      s->set_wpc(s, 1);
      s->set_raw_gma(s, 1);
      s->set_lenc(s, 1);
      s->set_hmirror(s, 0);
      s->set_vflip(s, 0);
      s->set_dcw(s, 1);
      s->set_quality(s, 8);
      
      Serial.println("Camera optimized for quality");
    }
    
    display.clearDisplay();
    display.setCursor(20, 25);
    display.print("Camera OK");
    display.display();
    delay(1500);
  }
  
  // Init HX711
  scale.begin(HX711_DOUT, HX711_SCK);
  scale.set_offset(ZERO_VALUE);
  scale.set_scale(CALIBRATION_FACTOR);
  delay(200);
  scale.tare();
  Serial.println("Scale init OK");
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(25, 20);
  display.print("READY!");
  display.setCursor(10, 35);
  display.print("Press START");
  display.display();
  delay(1500);
  
  currentState = STATE_IDLE;
  isWorkingMode = false;
  processedCount = 0;
  
  Serial.println("=== SYSTEM READY ===\n");
}

// ==================== MAIN LOOP ====================

void loop() {
  // Debug button states
  static unsigned long lastDebugTime = 0;
  if (millis() - lastDebugTime > 2000) {
    Serial.print("Button states - START: ");
    Serial.print(digitalRead(BUTTON_START));
    Serial.print(" | FINISH: ");
    Serial.print(digitalRead(BUTTON_FINISH));
    Serial.print(" | State: ");
    Serial.println(currentState);
    lastDebugTime = millis();
  }
  
  // Read weight
  if (scale.is_ready()) {
    float rawWeight = scale.get_units(5);
    
    if(abs(rawWeight) < DEAD_ZONE) {
      currentWeight = 0;
    } else if(rawWeight < 0) {
      currentWeight = 0;
    } else {
      currentWeight = rawWeight;
    }
  }
  
  // ==================== HANDLE START BUTTON ====================
  if(readButtonWithDebounce(BUTTON_START, startButton)) {
    Serial.println("START button detected!");
    if(currentState == STATE_IDLE) {
      isWorkingMode = true;
      processedCount = 0;
      currentState = STATE_WAITING_OBJECT;
      scale.tare();
      Serial.println("\n=== WORK MODE STARTED ===");
      
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(15, 25);
      display.print("WORK MODE ON");
      display.display();
      delay(1000);
    }
  }
  
  // ==================== HANDLE FINISH BUTTON ====================
  if(readButtonWithDebounce(BUTTON_FINISH, finishButton)) {
    Serial.println("FINISH button detected!");
    if(isWorkingMode) {
      isWorkingMode = false;
      Serial.println("\n=== WORK MODE STOPPED ===");
      Serial.printf("Total processed: %d items\n", processedCount);
      
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(20, 15);
      display.print("FINISHED!");
      display.setCursor(15, 35);
      display.print("Total: ");
      display.print(processedCount);
      display.display();
      delay(3000);
      
      currentState = STATE_IDLE;
      processedCount = 0;
    }
  }
  
  // ==================== STATE MACHINE ====================
  switch(currentState) {
    case STATE_IDLE:
      displayIdle();
      break;
      
    case STATE_WAITING_OBJECT:
      displayWaitingObject();
      
      if(currentWeight >= WEIGHT_THRESHOLD) {
        currentState = STATE_OBJECT_DETECTED;
        Serial.printf("Object detected: %.1fg\n", currentWeight);
        
        display.clearDisplay();
        display.setTextSize(1);
        display.setCursor(20, 25);
        display.print("Detected!");
        display.display();
        delay(300);
      }
      break;
      
    case STATE_OBJECT_DETECTED:
      currentState = STATE_STABILIZING;
      stableStartTime = millis();
      lastStableWeight = currentWeight;
      Serial.println("Starting stabilization...");
      break;
      
    case STATE_STABILIZING: {
      float weightDiff = abs(currentWeight - lastStableWeight);
      
      if(weightDiff > STABLE_TOLERANCE) {
        stableStartTime = millis();
        lastStableWeight = currentWeight;
        Serial.printf("Weight unstable, resetting. Diff: %.1fg\n", weightDiff);
      }
      
      if(currentWeight < REMOVE_THRESHOLD) {
        Serial.println("Object removed during stabilization");
        currentState = STATE_WAITING_OBJECT;
        break;
      }
      
      unsigned long elapsed = millis() - stableStartTime;
      int progress = (elapsed * 100) / STABLE_TIME;
      if(progress > 100) progress = 100;
      
      displayProgress(progress);
      
      if(elapsed >= STABLE_TIME) {
        Serial.printf("Stabilized! Weight: %.1fg\n", currentWeight);
        currentState = STATE_CAPTURING;
      }
      break;
    }
    
    case STATE_CAPTURING:
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(15, 25);
      display.print("Capturing...");
      display.display();
      
      Serial.println("Capturing photo...");
      delay(500);
      
      if(captureAndSendPhoto()) {
        currentState = STATE_SUCCESS;
        resetScrolling(); // Reset scroll cho sản phẩm mới
      } else {
        currentState = STATE_ERROR;
      }
      break;
      
    case STATE_SUCCESS:
      processedCount++;
      Serial.printf("=== SUCCESS - Item #%d ===\n", processedCount);
      Serial.printf("Product: %s\n", productName.c_str());
      Serial.printf("Confidence: %.1f%%\n", productConfidence);
      
      displayProductInfo(); // Hiển thị với scrolling
      
      currentState = STATE_WAITING_REMOVE;
      break;
      
    case STATE_WAITING_REMOVE:
      displayWaitingRemove();
      
      if(currentWeight < REMOVE_THRESHOLD) {
        Serial.println("Object removed. Ready for next item.");
        delay(500);
        scale.tare();
        
        display.clearDisplay();
        display.setTextSize(1);
        display.setCursor(25, 25);
        display.print("READY");
        display.display();
        delay(800);
        
        // Clear product info
        productName = "";
        productLabel = "";
        productConfidence = 0.0;
        
        currentState = STATE_WAITING_OBJECT;
      }
      break;
      
    case STATE_ERROR:
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(25, 25);
      display.print("ERROR!");
      display.display();
      
      Serial.println("=== ERROR OCCURRED ===");
      delay(2000);
      
      if(isWorkingMode) {
        currentState = STATE_WAITING_OBJECT;
      } else {
        currentState = STATE_IDLE;
      }
      break;
  }
  
  delay(10);
}

// ==================== CAPTURE AND SEND ====================

bool captureAndSendPhoto() {
  // Skip first frame
  camera_fb_t * fb = esp_camera_fb_get();
  if(fb) {
    esp_camera_fb_return(fb);
    Serial.println("Skipped first frame");
  }
  delay(100);
  
  // Capture photo
  fb = esp_camera_fb_get();
  if(!fb) {
    Serial.println("Camera capture FAILED");
    return false;
  }
  
  Serial.println("Photo captured successfully!");
  Serial.printf("Image size: %d bytes\n", fb->len);
  
  bool success = false;
  
  if(WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.setTimeout(15000);
    http.begin(serverURL);
    http.addHeader("Content-Type", "image/jpeg");
    http.addHeader("Weight", String(currentWeight, 2));
    http.addHeader("Count", String(processedCount + 1));
    
    Serial.println("Uploading to server...");
    
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(15, 25);
    display.print("Uploading...");
    display.display();
    
    int httpResponseCode = http.POST(fb->buf, fb->len);
    
    if(httpResponseCode > 0) {
      Serial.printf("HTTP Response: %d\n", httpResponseCode);
      String response = http.getString();
      Serial.println("Server response: " + response);
      
      // Parse JSON response
      DynamicJsonDocument doc(2048);
      DeserializationError error = deserializeJson(doc, response);
      
      if (!error) {
        // Lấy thông tin sản phẩm từ JSON
        productLabel = doc["label"].as<String>();
        productName = doc["label"].as<String>(); 
        productConfidence = doc["top1"]["prob"].as<float>() * 100.0;
        
        if (doc.containsKey("name")) {
          productName = doc["name"].as<String>();
        }
        
        Serial.println("=== PRODUCT INFO ===");
        Serial.println("Label: " + productLabel);
        Serial.println("Name: " + productName);
        Serial.printf("Confidence: %.1f%%\n", productConfidence);
        
        success = true;
      } else {
        Serial.println("JSON parse error!");
        productName = "Unknown";
        productLabel = "unknown";
        productConfidence = 0.0;
        success = false;
      }
      
    } else {
      Serial.printf("HTTP Error: %d\n", httpResponseCode);
      success = false;
    }
    
    http.end();
  } else {
    Serial.println("WiFi not connected!");
    success = false;
  }
  
  esp_camera_fb_return(fb);
  return success;
}

// ==================== DISPLAY FUNCTIONS ====================

void displayIdle() {
  display.clearDisplay();
  display.setTextSize(1);
  
  display.setCursor(15, 5);
  display.print("SMART SCALE");
  
  display.setTextSize(2);
  display.setCursor(20, 25);
  if(currentWeight < 10) {
    display.print(currentWeight, 1);
  } else if(currentWeight < 100) {
    display.print(currentWeight, 1);
  } else {
    display.print(currentWeight, 0);
  }
  display.setTextSize(1);
  display.print(" g");
  
  display.setTextSize(1);
  display.setCursor(10, 50);
  display.print("Press START");
  
  display.display();
}

void displayWaitingObject() {
  display.clearDisplay();
  display.setTextSize(1);
  
  display.setCursor(25, 2);
  display.print("WORKING");
  
  display.setCursor(10, 18);
  display.print("Place object");
  
  display.setTextSize(2);
  display.setCursor(20, 32);
  display.print(currentWeight, 1);
  display.setTextSize(1);
  display.print("g");
  
  display.setTextSize(1);
  display.setCursor(5, 52);
  display.print("N:");
  display.print(processedCount);
  display.setCursor(60, 52);
  display.print("FINISH");
  
  display.display();
}

void displayProgress(int progress) {
  display.clearDisplay();
  display.setTextSize(1);
  
  display.setCursor(15, 8);
  display.print("Stabilizing");
  
  display.setCursor(20, 22);
  display.print(currentWeight, 1);
  display.print(" g");
  
  // Progress bar
  display.drawRect(10, 38, 108, 10, SSD1306_WHITE);
  int barWidth = (progress * 104) / 100;
  display.fillRect(12, 40, barWidth, 6, SSD1306_WHITE);
  
  display.setCursor(50, 52);
  display.print(progress);
  display.print("%");
  
  display.display();
}

/**
 * Hiển thị thông tin sản phẩm với scrolling text
 */
void displayProductInfo() {
  display.clearDisplay();
  display.setTextSize(1);
  
  display.setCursor(35, 2);
  display.print("SUCCESS!");
  
  // Tên sản phẩm với scrolling
  // Vùng hiển thị: x=0, width=128
  display.setCursor(0, 15);
  display.print("SP:");
  drawScrollingText(productName, 18, 15, 1, 110);
  
  // Confidence
  display.setCursor(0, 28);
  display.print("Conf: ");
  display.print(productConfidence, 1);
  display.print("%");
  
  // Trọng lượng
  display.setCursor(0, 40);
  display.print("Weight: ");
  display.print(currentWeight, 1);
  display.print("g");
  
  // Số thứ tự
  display.setCursor(0, 52);
  display.print("Item #");
  display.print(processedCount);
  
  display.display();
}

/**
 * Hiển thị chờ gỡ sản phẩm với scrolling
 */
void displayWaitingRemove() {
  display.clearDisplay();
  display.setTextSize(1);
  
  // Instruction
  display.setCursor(5, 5);
  display.print("Remove object");
  
  // Tên sản phẩm với scrolling
  display.setCursor(0, 20);
  display.print("SP:");
  drawScrollingText(productName, 18, 20, 1, 110);
  
  // Trọng lượng hiện tại
  display.setTextSize(2);
  display.setCursor(20, 35);
  display.print(currentWeight, 1);
  display.setTextSize(1);
  display.print("g");
  
  // Counter
  display.setTextSize(1);
  display.setCursor(5, 54);
  display.print("Done: ");
  display.print(processedCount);
  
  display.display();
}