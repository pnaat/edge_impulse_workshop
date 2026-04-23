/*
 * Arduino RP2040 Edge Impulse Inference Example
 * Based on the ESP32 ESP-IDF example and RP2040 IMU implementation.
 */

#include <Arduino_LSM6DSOX.h>

// Update this line for your edge impulse lib
#include "continuos_mpu_inferencing.h"
/* 
 * If you are using the Edge Impulse Arduino library, 
 * you should include <YourProjectName_inferencing.h>
 * Here we use the headers from the ESP-IDF example as a reference.
 */
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include "edge-impulse-sdk/dsp/numpy.hpp"

// --- Configuration from main.cpp ---
#define USE_6_IMU_VALUES 0
#define CONTINUOUS_INFERENCE 1

#if USE_6_IMU_VALUES == 1
#define CONTINUOUS_INFERENCE_STRIDE 6
#else
#define CONTINUOUS_INFERENCE_STRIDE 3
#endif

#define LED_PIN LED_BUILTIN

// --- Global variables for inference ---
static float ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

#if CONTINUOUS_INFERENCE
static unsigned int ei_samples_since_last_inference = 0;
static unsigned int ei_total_samples_written = 0;
#else
static unsigned int ei_feature_buffer_ix = 0;
#endif

/**
 * @brief Callback function for Edge Impulse to get data from our buffer
 */
int raw_feature_get_data(size_t offset, size_t length, float *out_ptr) {
    memcpy(out_ptr, ei_features_buffer + offset, length * sizeof(float));
    return 0;
}

/**
 * @brief Print inference results (ported from main.cpp)
 */
void print_inference_result(ei_impulse_result_t result) {
    ei_printf("Timing: DSP %d ms, inference %d ms, anomaly %d ms\r\n",
              result.timing.dsp, result.timing.classification,
              result.timing.anomaly);

#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    ei_printf("Object detection bounding boxes:\r\n");
    for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
        ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
        if (bb.value == 0) continue;
        ei_printf("  %s (%f) [ x: %u, y: %u, width: %u, height: %u ]\r\n", 
                  bb.label, bb.value, bb.x, bb.y, bb.width, bb.height);
    }
#else
    ei_printf("Predictions:\r\n");
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        ei_printf("  %s: %.5f\r\n", ei_classifier_inferencing_categories[i], result.classification[i].value);
    }
#endif

#if EI_CLASSIFIER_HAS_ANOMALY == 1
    ei_printf("Anomaly prediction: %.3f\r\n", result.anomaly);
#endif
}

void setup() {
    Serial.begin(115200);
    // On some boards Serial might take a while to initialize
    // while (!Serial); 

    pinMode(LED_PIN, OUTPUT);

    if (!IMU.begin()) {
        Serial.println("Failed to initialize IMU!");
        while (1);
    }

    Serial.print("Accelerometer sample rate = ");
    Serial.print(IMU.accelerationSampleRate());
    Serial.println(" Hz");

    if (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE % (USE_6_IMU_VALUES ? 6 : 3) != 0) {
        Serial.print("ERR: EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE is not a multiple of ");
        Serial.println(USE_6_IMU_VALUES ? 6 : 3);
        while (1);
    }

    Serial.println("Edge Impulse standalone inferencing (Raspberry Pi Pico / RP2040)");
}

void loop() {
    float x, y, z;
    float gx = 0, gy = 0, gz = 0;

    // Check if acceleration data is available (Implementation from mpu_rp2040.ino)
    if (IMU.accelerationAvailable()) {
        IMU.readAcceleration(x, y, z);

#if USE_6_IMU_VALUES == 1
        if (IMU.gyroscopeAvailable()) {
            IMU.readGyroscope(gx, gy, gz);
        }
#endif

        // Inference logic ported from main.cpp
#if CONTINUOUS_INFERENCE
        // Shift existing data to the left
        if (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE >= CONTINUOUS_INFERENCE_STRIDE) {
            memmove(ei_features_buffer, 
                    ei_features_buffer + CONTINUOUS_INFERENCE_STRIDE, 
                    (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - CONTINUOUS_INFERENCE_STRIDE) * sizeof(float));
        }

        // Copy new IMU data to the end of the buffer
#if USE_6_IMU_VALUES == 1
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 6 + 0] = x;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 6 + 1] = y;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 6 + 2] = z;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 6 + 3] = gx;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 6 + 4] = gy;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 6 + 5] = gz;
        ei_samples_since_last_inference += 6;
        ei_total_samples_written += 6;
#else
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 3 + 0] = x;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 3 + 1] = y;
        ei_features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - 3 + 2] = z;
        ei_samples_since_last_inference += 3;
        ei_total_samples_written += 3;
#endif

        // Run inference if window is full and stride is reached
        if (ei_total_samples_written >= EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE &&
            ei_samples_since_last_inference >= CONTINUOUS_INFERENCE_STRIDE) {

            digitalWrite(LED_PIN, HIGH);

            signal_t features_signal;
            features_signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
            features_signal.get_data = &raw_feature_get_data;

            ei_impulse_result_t result = {0};
            EI_IMPULSE_ERROR res = run_classifier(&features_signal, &result, false);
            
            if (res != EI_IMPULSE_OK) {
                ei_printf("ERR: Failed to run classifier (%d)\n", res);
            } else {
                print_inference_result(result);
            }

            digitalWrite(LED_PIN, LOW);
            ei_samples_since_last_inference = 0;
        }
#else // Non-continuous mode
#if USE_6_IMU_VALUES == 1
        ei_features_buffer[ei_feature_buffer_ix + 0] = x;
        ei_features_buffer[ei_feature_buffer_ix + 1] = y;
        ei_features_buffer[ei_feature_buffer_ix + 2] = z;
        ei_features_buffer[ei_feature_buffer_ix + 3] = gx;
        ei_features_buffer[ei_feature_buffer_ix + 4] = gy;
        ei_features_buffer[ei_feature_buffer_ix + 5] = gz;
        ei_feature_buffer_ix += 6;
#else
        ei_features_buffer[ei_feature_buffer_ix + 0] = x;
        ei_features_buffer[ei_feature_buffer_ix + 1] = y;
        ei_features_buffer[ei_feature_buffer_ix + 2] = z;
        ei_feature_buffer_ix += 3;
#endif

        if (ei_feature_buffer_ix == EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE) {
            digitalWrite(LED_PIN, HIGH);

            signal_t features_signal;
            features_signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
            features_signal.get_data = &raw_feature_get_data;

            ei_impulse_result_t result = {0};
            EI_IMPULSE_ERROR res = run_classifier(&features_signal, &result, false);
            
            if (res != EI_IMPULSE_OK) {
                ei_printf("ERR: Failed to run classifier (%d)\n", res);
            } else {
                print_inference_result(result);
            }

            digitalWrite(LED_PIN, LOW);
            ei_feature_buffer_ix = 0;
        }
#endif
    }
    
    // Minimal delay to match the 100Hz output (10ms period) from the original sample
    delay(10);
}

/**
 * @brief ei_printf implementation for Arduino
 */
void ei_printf(const char *format, ...) {
    static char print_buf[1024] = { 0 };

    va_list args;
    va_start(args, format);
    int r = vsnprintf(print_buf, sizeof(print_buf), format, args);
    va_end(args);

    if (r > 0) {
        Serial.write(print_buf);
    }
}
