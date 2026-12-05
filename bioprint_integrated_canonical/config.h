/*
 * BioPrintAM Configuration Header
 * ================================
 * Centralized configuration for all motor, thermistor, temperature control,
 * and UI constants across the BioPrintAM firmware ecosystem.
 * 
 * This file is the single source of truth for all calibration values,
 * avoiding duplication across integrated firmware variants and utility sketches.
 * 
 * Standardization Notes:
 * - STEPS_PER_ML: Set to 1009.0f (baseline from motor_controls.ino reference calibration)
 * - ADC Resolution: Unified to 12-bit (4095) for Arduino GIGA board
 * - Thermistor Beta: 3435 for heat mats, 3950 for system sensors
 */

#ifndef CONFIG_H
#define CONFIG_H

// ==================== MOTOR CONFIGURATION ====================
// I2C Addresses for Pololu TIC T825 stepper drivers
#define MOTOR1_ADDRESS 14
#define MOTOR2_ADDRESS 15

// Motor calibration (Actuonix P8-ST-100mm)
// Baseline from motor_controls.ino reference calibration
#define STEPS_PER_ML 1009.0f
#define MM_PER_STEP 0.006f
#define MM_PER_ML 6.05f

// Motor positions
#define LOAD_POSITION 15000L  // Loading position at top (fully retracted)
#define ZERO_ML_POSITION 1600L  // Plunger position where a syringe holds 0 mL (testing apparatus offset)
#define RETRACTION_CRAWL_TARGET -20000L  // steps - far past any real position, so the manual
                                          // zero retraction keeps crawling until the user
                                          // presses the AT ZERO button instead of arriving early

// Speed control
#define MAX_ACCEL 5000  // steps/s²

// Position tracking tolerance
#define POSITION_TOLERANCE 10

// ==================== THERMISTOR CONFIGURATION ====================
// ADC Resolution: Unified 12-bit for Arduino GIGA
#define ADC_MAX_VALUE 4095

// Physical thermistor setup
#define NUM_THERMISTORS 4
#define THERMISTOR_PIN_A0 A0
#define THERMISTOR_PIN_A1 A1
#define THERMISTOR_PIN_A2 A2
#define THERMISTOR_PIN_A3 A3

// Thermistor constants - Heat Mats (A0, A1)
// Type: NTC 10k@25C, Beta coefficient 3435K
#define SERIES_RESISTOR_HEAT 10000.0f
#define THERMISTOR_NOMINAL_HEAT 10000.0f
#define TEMPERATURE_NOMINAL_HEAT 25.0f
#define BETA_COEFFICIENT_HEAT 3435.0f

// Thermistor constants - System Sensors (A2, A3)
// Type: NTC 10k@25C, Beta coefficient 3950K
#define SERIES_RESISTOR_SYSTEM 10000.0f
#define THERMISTOR_NOMINAL_SYSTEM 10000.0f
#define TEMPERATURE_NOMINAL_SYSTEM 25.0f
#define BETA_COEFFICIENT_SYSTEM 3950.0f

// Temperature reading update interval
#define TEMP_UPDATE_INTERVAL 1000  // milliseconds

// ==================== HEAT CONTROL CONFIGURATION ====================
// PWM pin for MOSFET gate (heat control)
#define MOSFET_PIN 9

// PID/P-control parameters for heat mat
#define SETPOINT_HEAT_MAT 80.0f
#define KP_HEAT_MAT 150.0f

// P-control parameters for syringe heat
#define SETPOINT_SYRINGE 35.0f
#define KP_SYRINGE 150.0f

// Temperature stabilization criteria
#define TEMP_STABLE_DURATION 3000  // milliseconds - time temp must be stable
#define TEMP_TOLERANCE 2.0f        // °C - acceptable deviation from setpoint

// Over-temperature backstop: if the syringe reads more than this many °C above
// its setpoint while heating is enabled, heat output is forced to 0 and a fault
// is logged
#define SYRINGE_OVERTEMP_MARGIN 4.0f  // °C above Setpoint_Syringe

// ==================== EXTRUSION BOOST CONFIGURATION ====================
// Slow motors need a short high-speed "boost" phase to overcome static friction.
#define SLOW_SPEED_THRESHOLD 1.0f  // mm/s - below this triggers boost
#define BOOST_SPEED 2.0f           // mm/s - speed during boost phase
#define BOOST_DURATION 1.0f        // seconds - duration of boost
#define MIN_VIABLE_SPEED 0.3f      // mm/s - below this motor stalls
#define MIN_DISTANCE_FOR_BOOST (BOOST_SPEED * BOOST_DURATION * 1.1f)  // 2.2mm with safety margin
#define MIN_DISPENSE_VOLUME_ML 0.01f  // mL - a motor dispensing less than this is treated as not moving

// ==================== UI CONFIGURATION ====================
// Color palette (16-bit RGB565)
#define BG_COLOR 0xFFFF              // White background
#define BUTTON_COLOR 0x0010          // Dark blue
#define BUTTON_SELECTED_COLOR 0x4208 // Bright blue (selected)
#define TEXT_COLOR 0x0010            // Dark blue text
#define BUTTON_TEXT_COLOR 0xFFFF     // White text on buttons
#define CONFIRM_COLOR 0xA9CF         // Light green (confirm)
#define CANCEL_COLOR 0xF800          // Red (cancel)
#define CLEAR_COLOR 0xFD20           // Light color
#define HEAT_ACTIVE_COLOR 0xFC60      // Amber (heat active)
#define DISABLED_COLOR 0x8410        // Gray (unavailable)

// EMERGENCY OFF button (top-right, shown on every page while heat is on).
// Shared by drawHeatIndicator() and the touch check in loop() so the drawn
// button and its touch area can't drift apart.
#define EMERGENCY_BTN_X 350
#define EMERGENCY_BTN_Y 5
#define EMERGENCY_BTN_W 120
#define EMERGENCY_BTN_H 50

#define SYRINGE_LEGEND_Y 790

// CANCEL button shown on every screen where the motors are moving
#define CANCEL_BTN_X 140
#define CANCEL_BTN_Y 690
#define CANCEL_BTN_W 200
#define CANCEL_BTN_H 70

// HOME page bottom buttons
#define HOME_BTN_Y 600
#define HOME_BTN_H 80
#define HOME_CONTINUE_BTN_X 20
#define HOME_CONTINUE_BTN_W 205
#define HOME_SHUTDOWN_BTN_X 235
#define HOME_SHUTDOWN_BTN_W 225

// Parameter page bottom buttons (BACK / HOME / CONFIRM)
#define PARAM_BTN_Y 700
#define PARAM_BTN_W 130
#define PARAM_BTN_H 70
#define PARAM_BACK_BTN_X 30
#define PARAM_HOME_BTN_X 175
#define PARAM_CONFIRM_BTN_X 320

// ==================== TIMING CONSTANTS ====================
// Motor zero retraction
#define RETRACTION_SPEED_MMS 0.5f  // crawl speed while the user watches for physical zero

// Move timeout = expected travel time * factor + margin (covers accel/decel ramps)
#define MOVE_TIMEOUT_FACTOR 1.5f
#define MOVE_TIMEOUT_MARGIN_MS 5000UL

// Shutdown speed derived so a full 0 <-> LOAD_POSITION travel takes FULL_TRAVEL_SECONDS
#define FULL_TRAVEL_SECONDS 90.0f
#define SHUTDOWN_SPEED_MMS (LOAD_POSITION * MM_PER_STEP / FULL_TRAVEL_SECONDS)

#endif  // CONFIG_H
