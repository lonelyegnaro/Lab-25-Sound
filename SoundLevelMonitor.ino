#include <driver/i2s.h>
#include "sos-iir-filter.h"
#include "FS.h"
#include "SD.h"
#include "SPI.h"

/* -------------------------------------------------------
   1. HARDWARE & LOGIC CONFIGURATION
   ------------------------------------------------------- */
#define LED_PIN           22          // Indicator LED for recording state
#define I2S_WS            15          // I2S Word Select (LRCLK)
#define I2S_SCK           2           // I2S Serial Clock (BCLK)
#define I2S_SD            13          // I2S Serial Data (DOUT)
#define I2S_PORT          I2S_NUM_0   // Internal ESP32 I2S Peripheral 0

/* -------------------------------------------------------
   2. ACOUSTIC & MEASUREMENT SETTINGS
   ------------------------------------------------------- */
#define LEQ_PERIOD        1           // Time window for calculation (Seconds)
#define WEIGHTING         C_weighting // Filter type applied
#define LEQ_UNITS         "LAeq"      
#define DB_UNITS          "dBA"       
#define USE_DISPLAY       0

#define MIC_EQUALIZER     INMP441     // Equalization filter for the specific mic
#define MIC_OFFSET_DB     3.0103      // Stereo to Mono adjustment offset
#define MIC_SENSITIVITY   -26         // Sensitivity from datasheet
#define MIC_REF_DB        94.0        // Reference SPL
#define MIC_OVERLOAD_DB   116.0       
#define MIC_NOISE_DB      33         
#define MIC_BITS          24          
#define MIC_CONVERT(s)    (s >> (SAMPLE_BITS - MIC_BITS))
#define MIC_TIMING_SHIFT  0           

// Pre-calculated reference amplitude for dB conversions
constexpr double MIC_REF_AMPL = pow(10, double(MIC_SENSITIVITY)/20) * ((1<<(MIC_BITS-1))-1);

/* -------------------------------------------------------
   3. FILTER DEFINITIONS (SOS IIR)
   ------------------------------------------------------- */
// DC Blocker to remove low-frequency offset
const SOS_Coefficients dc_coeffs[] = {{ -1.0, 0.0, +0.9992, 0 }};
SOS_IIR_Filter DC_BLOCKER(1, 1.0, dc_coeffs);

// Mic-specific EQ for INMP441
const SOS_Coefficients inmp441_coeffs[] = {{-1.986920458344451, +0.986963226946616, +1.995178510504166, -0.995184322194091}};
SOS_IIR_Filter INMP441(1, 1.00197834654696, inmp441_coeffs);

// C-Weighting Filter coefficients (Standardized)
const SOS_Coefficients c_weighting_coeffs[] = {
  {+1.4604385758204708, +0.5275070373815286, +1.9946144559930252, -0.9946217070140883},
  {+0.2376222404939509, +0.0140411206016894, -1.3396585608422749, -0.4421457807694559},
  {-2.0000000000000000, +1.0000000000000000, +0.3775800047420818, -0.0356365756680430}
};
SOS_IIR_Filter C_weighting(3, -0.491647169337140, c_weighting_coeffs);

/* -------------------------------------------------------
   4. SAMPLING & TASK CONSTANTS
   ------------------------------------------------------- */
#define SAMPLE_RATE       48000 
#define SAMPLE_BITS       32    
#define SAMPLE_T          int32_t 
#define SAMPLES_SHORT     (SAMPLE_RATE / 8)    // 125ms of audio data
#define DMA_BANK_SIZE     (SAMPLES_SHORT / 16)
#define DMA_BANKS         32

// Queue structure to pass processed sums to the main thread
struct sum_queue_t {
  float sum_sqr_L;
  float sum_sqr_R;
  uint32_t proc_ticks;
};
QueueHandle_t samples_queue;

// Processing buffers
float samples_L[SAMPLES_SHORT] __attribute__((aligned(4)));
float samples_R[SAMPLES_SHORT] __attribute__((aligned(4)));

/* -------------------------------------------------------
   5. I2S PERIPHERAL INITIALIZATION
   ------------------------------------------------------- */
void mic_i2s_init() {
  const i2s_config_t i2s_config = {
    mode: i2s_mode_t(I2S_MODE_MASTER | I2S_MODE_RX),
    sample_rate: SAMPLE_RATE,
    bits_per_sample: i2s_bits_per_sample_t(SAMPLE_BITS),
    channel_format: I2S_CHANNEL_FMT_RIGHT_LEFT,
    communication_format: i2s_comm_format_t(I2S_COMM_FORMAT_I2S | I2S_COMM_FORMAT_I2S_MSB),
    intr_alloc_flags: ESP_INTR_FLAG_LEVEL1,
    dma_buf_count: DMA_BANKS,
    dma_buf_len: DMA_BANK_SIZE,
    use_apll: true,
    tx_desc_auto_clear: false,
    fixed_mclk: 0
  };

  const i2s_pin_config_t pin_config = {
    bck_io_num:   I2S_SCK,  
    ws_io_num:    I2S_WS,    
    data_out_num: -1, 
    data_in_num:  I2S_SD   
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
}

/* -------------------------------------------------------
   6. I2S READER TASK (CORES / INTERRUPTS)
   ------------------------------------------------------- */
void mic_i2s_reader_task(void* parameter) {
  mic_i2s_init();

  size_t bytes_to_read = SAMPLES_SHORT * 2 * sizeof(SAMPLE_T);
  SAMPLE_T* raw_buffer = (SAMPLE_T*)malloc(bytes_to_read);

  while (true) {
    size_t bytes_read = 0;
    i2s_read(I2S_PORT, raw_buffer, bytes_to_read, &bytes_read, portMAX_DELAY);

    TickType_t start_tick = xTaskGetTickCount();
    
    // De-interleave: Extracting Left and Right samples from I2S stream
    for(int i=0; i<SAMPLES_SHORT; i++) {
      samples_L[i] = MIC_CONVERT(raw_buffer[i*2]);
      samples_R[i] = MIC_CONVERT(raw_buffer[i*2 + 1]);
    }

    sum_queue_t q;
    
    // Filtering Pipeline: EQ -> Weighting -> Square Summation
    MIC_EQUALIZER.filter(samples_L, samples_L, SAMPLES_SHORT);
    q.sum_sqr_L = WEIGHTING.filter(samples_L, samples_L, SAMPLES_SHORT);

    MIC_EQUALIZER.filter(samples_R, samples_R, SAMPLES_SHORT);
    q.sum_sqr_R = WEIGHTING.filter(samples_R, samples_R, SAMPLES_SHORT);

    q.proc_ticks = xTaskGetTickCount() - start_tick;
    xQueueSend(samples_queue, &q, portMAX_DELAY);
  }
}

/* -------------------------------------------------------
   7. FILE SYSTEM HELPERS
   ------------------------------------------------------- */
char log_filename[20];

void findUniqueFilename() {
  int fileNum = 0;
  while (true) {
    sprintf(log_filename, "/log_%d.csv", fileNum);
    if (!SD.exists(log_filename)) {
      break; 
    }
    fileNum++;
  }
}

/* -------------------------------------------------------
   8. PEAK DETECTION & TIMING LOGIC
   ------------------------------------------------------- */
#define WARMUP_TIME_MS        2500  // Filter stabilization period
#define TRIGGER_THRESHOLD_DB  100   // Sound level required to start logging
#define RECORD_DURATION_SEC   10    // Length of each event recording
#define COOLDOWN_SEC          5     

bool isRecording = false;
uint32_t recordStartTime = 0;

/* -------------------------------------------------------
   9. MAIN SETUP & PROCESSING LOOP
   ------------------------------------------------------- */
void setup() {
  // Pin and Hardware initialization
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  setCpuFrequencyMhz(160); 
  Serial.begin(115200);
  delay(1000); 

  // SD Card Start-up
  if(!SD.begin(5)){
    Serial.println("SD Card Mount Failed! Logging Disabled.");
  } else {
    Serial.println("SD Card Initialized. Awaiting warm-up...");
  }

  // Task creation
  samples_queue = xQueueCreate(16, sizeof(sum_queue_t)); 
  xTaskCreate(mic_i2s_reader_task, "Mic I2S Reader", 4096, NULL, 4, NULL);

  // Variables for SPL integration
  sum_queue_t q;
  double Leq_sum_sqr_L = 0;
  double Leq_sum_sqr_R = 0;
  uint32_t Leq_samples = 0;

  // Primary processing loop (runs inside setup to maintain task priority)
  while (xQueueReceive(samples_queue, &q, portMAX_DELAY)) {
    Leq_sum_sqr_L += q.sum_sqr_L;
    Leq_sum_sqr_R += q.sum_sqr_R;
    Leq_samples += SAMPLES_SHORT;

    // Process when we reach the 1-second integration window
    if (Leq_samples >= SAMPLE_RATE * LEQ_PERIOD) {
      
      // Convert square sums to decibels (SPL)
      double Leq_dB_L = MIC_OFFSET_DB + MIC_REF_DB + 20 * log10(sqrt(Leq_sum_sqr_L / Leq_samples) / MIC_REF_AMPL);
      double Leq_dB_R = MIC_OFFSET_DB + MIC_REF_DB + 20 * log10(sqrt(Leq_sum_sqr_R / Leq_samples) / MIC_REF_AMPL);
      
      bool systemWarmedUp = (millis() > WARMUP_TIME_MS);

      // --- PEAK DETECTION TRIGGER ---
      if (!isRecording && systemWarmedUp && (Leq_dB_L > TRIGGER_THRESHOLD_DB || Leq_dB_R > TRIGGER_THRESHOLD_DB)) {
        
        findUniqueFilename(); 
        File newFile = SD.open(log_filename, FILE_WRITE);

        if(newFile) {
          newFile.println("Time(s),Leq_L(dB),Leq_R(dB)");
          newFile.close();
          
          isRecording = true;
          recordStartTime = millis();
          digitalWrite(LED_PIN, HIGH);
          
          Serial.print(">>> PEAK DETECTED! Logging to: ");
          Serial.println(log_filename);
        } else {
          Serial.println("Error: Could not create new log file!");
        }
      }

      // --- LOGGING EXECUTION ---
      if (isRecording) {
        File dataFile = SD.open(log_filename, FILE_APPEND);
        if (dataFile) {
          double relativeTime = (millis() - recordStartTime) / 1000.0;
          dataFile.printf("%.3f,%.1f,%.1f\n", relativeTime, Leq_dB_L, Leq_dB_R);
          dataFile.close();
        }
        
        Serial.printf("[REC %s] L: %.1f | R: %.1f\n", log_filename, Leq_dB_L, Leq_dB_R);

        // Check if event recording duration is finished
        if (millis() - recordStartTime >= (RECORD_DURATION_SEC * 1000)) {
          isRecording = false;
          digitalWrite(LED_PIN, LOW);
          Serial.println("--- Finished recording this event. ---");
        }
      } else {
        // --- IDLE / MONITORING STATE ---
        if (!systemWarmedUp) {
          Serial.println("Stabilizing filters...");
        } else {
          Serial.printf("Monitoring... L: %.1f | R: %.1f\n", Leq_dB_L, Leq_dB_R);
        }
      }

      // Reset values for next LEQ_PERIOD
      Leq_sum_sqr_L = 0;
      Leq_sum_sqr_R = 0;
      Leq_samples = 0;
    }
  }
}

void loop() {
  // Task is running in setup(), loop stays empty to prevent CPU overhead.
}
