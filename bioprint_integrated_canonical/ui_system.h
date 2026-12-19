#ifndef UI_SYSTEM_H
#define UI_SYSTEM_H

// ==================== DISPLAY & TOUCH INCLUDES ====================
#include <Arduino_GigaDisplay_GFX.h>
#include <Arduino_GigaDisplayTouch.h>

// External display object (declared in main .ino)
extern GigaDisplay_GFX display;

// Color constants are #define macros from config.h — no extern declarations needed.

// External state variables (declared in main .ino)
extern Page currentPage;
extern float selectedTemp, selectedVol1, selectedVol2, selectedConc;
extern float tempSelection;
extern bool motorsHomed;
extern bool systemReady;
extern bool heatControlEnabled;
extern bool isPrinting;
extern bool syringesTempReached;
extern unsigned long tempStableTime;
extern SystemConfig config;
extern float extrusionVolume;
extern float printTime;
extern float Input_Syringe;
extern float Input_HeatMat;
extern float Output_HeatMat;
extern float Output_Syringe;
extern float Setpoint_Syringe;
extern float currentTemperatures[4];
extern long arduino_pos1, arduino_pos2;
extern float cycleStartDispensed1, cycleStartDispensed2;
extern float cycleTargetVol1, cycleTargetVol2;
extern SystemState current_state;

// ==================== SYRINGE SELECTION HELPERS ====================
inline bool syringeInUse(int motor) {
  if (selectedConc < 0) {
    return true;
  }
  if (motor == 1) {
    return selectedConc > 0;
  }
  return selectedConc < 100;
}

inline float effectiveVolume(int motor) {
  if (!syringeInUse(motor)) {
    return 0.0f;
  }
  if (motor == 1) {
    return selectedVol1;
  }
  return selectedVol2;
}

inline const char* syringeName(int motor) {
  if (motor == 1) {
    return "L";
  }
  return "R";
}

// Font constants (from GigaDisplay library)
extern const GFXfont FreeSansBold18pt7b;
extern const GFXfont FreeSansBold12pt7b;
extern const GFXfont FreeSans9pt7b;

// Functions declared in main file

extern PendingMove pendingMove;

// ==================== PAGE DRAWING FUNCTIONS ====================
// Forward declarations for helpers called before their definitions in this file
void drawHomeButton(int x, int y, const char* label, float value, const char* unit, bool inUse = true);
void drawParameterSummary(int x, int y, const char* label, float value, const char* unit, bool inUse = true);
void drawSyringeTargetLine(int motor, int x, int y, bool showPosition);
void getCurrentPageInfo(const char** title, const char** unit);


// ==================== TEXT HELPERS ====================
#define CENTERED_TEXT_MAX_CHARS 192

// Draws text centered in [areaX, areaX + areaW) (areaW < 0 = to the screen's right
// edge), first baseline at y. wrap = true breaks on spaces / '\n' so each line fits;
// wrap = false draws one line. GFX's own mid-word edge-wrap is always disabled.
// Returns the baseline y of the last line drawn.
int drawCenteredText(const char* text, int y, const GFXfont* font, uint16_t color,
                     int areaX = 0, int areaW = -1, bool wrap = true) {
  if (areaW < 0) {
    areaW = display.width() - areaX;
  }
  display.setFont(font);
  display.setTextColor(color);
  display.setTextWrap(false);

  int16_t offsetX, offsetY;
  uint16_t w, height;
  char buffer[CENTERED_TEXT_MAX_CHARS];
  strncpy(buffer, text, sizeof(buffer) - 1);
  buffer[sizeof(buffer) - 1] = '\0';

  char* line = buffer;
  while (true) {
    char* end = line + strlen(line);         // no wrap: the whole rest is one line
    if (wrap) {
      // Walk word by word; end = last break point where the line still fits
      for (char* scan = line, *lastFit = nullptr; ; scan++) {
        if (*scan != ' ' && *scan != '\n' && *scan != '\0') {
          continue;
        }
        char c = *scan;
        *scan = '\0';
        display.getTextBounds(line, 0, 0, &offsetX, &offsetY, &w, &height);
        *scan = c;
        if ((int)w > areaW && lastFit != nullptr) {
          end = lastFit;
          break;
        }
        lastFit = end = scan;
        if (c != ' ') {                      // '\n' or end of text
          break;
        }
      }
    }
    bool last = (*end == '\0');
    *end = '\0';
    display.getTextBounds(line, 0, 0, &offsetX, &offsetY, &w, &height);
    int lineX = areaX + (areaW - (int)w) / 2 - offsetX;
    if (lineX < areaX) {
      lineX = areaX;
    }
    display.setCursor(lineX, y);
    display.print(line);
    if (last) {
      break;
    }
    line = end + 1;
    y += font->yAdvance;
  }
  display.setTextWrap(true);
  return y;
}


// label2 is optional — omit it (or pass nullptr) for a single centered line,
// or pass it to stack label/label2 as a two-line centered block.
void drawActionButton(int x, int y, int width, int height, int radius, uint16_t buttonColor, const char* label, const GFXfont* font, uint16_t textColor = BUTTON_TEXT_COLOR, const char* label2 = nullptr){
  display.fillRoundRect(x, y, width, height, radius, buttonColor);
  display.setFont(font);   // getTextBounds below measures in this font

  // Vertical centering needs the text height; horizontal centering is done by
  // drawCenteredText. Labels never wrap — the button layout is fixed.
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(label, 0, 0, &x1, &y1, &w, &h);

  if (label2 == nullptr) {
    int textY = y + (height - h) / 2 - y1;
    drawCenteredText(label, textY, font, textColor, x, width, false);
    return;
  }

  int16_t x1b, y1b;
  uint16_t w2, h2;
  display.getTextBounds(label2, 0, 0, &x1b, &y1b, &w2, &h2);

  int lineSpacing = 10;
  int blockHeight = h + lineSpacing + h2;
  int blockTopY = y + (height - blockHeight) / 2;

  drawCenteredText(label,  blockTopY - y1,                    font, textColor, x, width, false);
  drawCenteredText(label2, blockTopY + h + lineSpacing - y1b, font, textColor, x, width, false);
}

void drawCancelButton() {
  drawActionButton(CANCEL_BTN_X, CANCEL_BTN_Y, CANCEL_BTN_W, CANCEL_BTN_H, 10, CANCEL_COLOR, "CANCEL", &FreeSansBold12pt7b);
}

bool isInsideRect(int x, int y, int rectX, int rectY, int rectW, int rectH) {
  return x >= rectX && x <= rectX + rectW &&
         y >= rectY && y <= rectY + rectH;
}

bool isCancelButtonTouch(int x, int y) {
  return x >= CANCEL_BTN_X && x <= CANCEL_BTN_X + CANCEL_BTN_W &&
         y >= CANCEL_BTN_Y && y <= CANCEL_BTN_Y + CANCEL_BTN_H;
}

void drawEmergencyOffButton() {
  uint16_t color = heatControlEnabled ? HEAT_ACTIVE_COLOR : CANCEL_COLOR;
  uint16_t textColor = heatControlEnabled ? TEXT_COLOR : BUTTON_TEXT_COLOR;
  drawActionButton(EMERGENCY_BTN_X, EMERGENCY_BTN_Y, EMERGENCY_BTN_W, EMERGENCY_BTN_H, 10, color,
                   "EMERGENCY", &FreeSans9pt7b, textColor, "OFF");
}

void drawSyringeLegend() {
  drawCenteredText("L = Left syringe   R = Right syringe", SYRINGE_LEGEND_Y, &FreeSans9pt7b, TEXT_COLOR, 0, -1, false);
}

bool isEmergencyOffTouch(int x, int y) {
  return x >= EMERGENCY_BTN_X && x <= EMERGENCY_BTN_X + EMERGENCY_BTN_W &&
         y >= EMERGENCY_BTN_Y && y <= EMERGENCY_BTN_Y + EMERGENCY_BTN_H;
}

// Determines radius of degree measurement ring for temperature display
int degreeRingRadius() {
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds("C", 0, 0, &x1, &y1, &w, &h);
  int r = h / 5;
  return (r < 2) ? 2 : r;
}

// Prints a degree ring followed by "C"
void printDegreesC(uint16_t color) {
  int16_t x = display.getCursorX();
  int16_t y = display.getCursorY();

  // y1 = top edge of a "C" at this cursor, so the ring sits at cap height
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds("C", x, y, &x1, &y1, &w, &h);

  int r = degreeRingRadius();
  display.drawCircle(x + r, y1 + r, r, color);
  if (r >= 4) display.drawCircle(x + r, y1 + r, r - 1, color);  // thicken for large fonts

  display.setCursor(x + 2 * r + 2, y);
  display.print("C");
}

void formatConcentration(char* buffer, size_t bufferSize, float value) {
  int leftPercent = (int)lroundf(value);
  snprintf(buffer, bufferSize, "%d%%:%d%%", leftPercent, 100 - leftPercent);
}

void printParameterValue(float value, const char* unit, uint16_t color) {
  if (unit[0] == '%') {
    char text[16];
    formatConcentration(text, sizeof(text), value);
    display.print(text);
  } else {
    display.print(value, 1);
    display.print(" ");
    if (unit[0] == 'C') {
      printDegreesC(color);
    } else {
      display.print(unit);
    }
  }
}

void drawMotorZeroCheckPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(40, 150);
  display.print("MOTOR SETUP");
  
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(60, 250);
  display.print("Are the motors at");
  display.setCursor(80, 285);
  display.print("zero position?");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 350);
  display.print("Zero = fully retracted");
  display.setCursor(50, 380);
  display.print("(no load on syringes)");
  
  // YES button - large plum
  drawActionButton(50, 480, 180, 120, 10,CONFIRM_COLOR, "YES", &FreeSansBold18pt7b);
  
  // NO button - large red
  drawActionButton(250, 480, 180, 120, 10, CANCEL_COLOR, "NO", &FreeSansBold18pt7b);
  
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(50, 650);
  display.print("If NO: Motors retract slowly");
  display.setCursor(50, 680);
  display.print("until you confirm zero");
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawRetractingToZeroPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);

  display.setCursor(40, 150);
  display.print("RETRACTING");
  display.setCursor(90, 190);
  display.print("TO ZERO");

  display.setFont(&FreeSans9pt7b);
  display.setCursor(80, 280);
  display.print("Moving motors slowly...");
  display.setCursor(50, 320);
  display.print("Watch the syringes and press");
  display.setCursor(50, 350);
  display.print("the button below once they");
  display.setCursor(50, 380);
  display.print("reach true zero.");

  display.setCursor(50, 440);
  display.print("Slow speed: ");
  display.print(RETRACTION_SPEED_MMS, 1);
  display.print(" mm/s");
  display.setCursor(50, 470);
  display.print("Stops automatically after a full stroke");

  // AT ZERO button - halts the motors and confirms this position as zero
  drawActionButton(60, 520, 360, 140, 10, CONFIRM_COLOR, "AT ZERO", &FreeSansBold18pt7b);

  drawCancelButton();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawCalibrationInProgressPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(60, 200);
  display.print("CALIBRATING");
  display.setCursor(130, 240);
  display.print("RANGE");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(80, 320);
  display.print("Establishing 0-" + String(LOAD_POSITION));
  display.setCursor(100, 350);
  display.print("reference range");
  
  display.setCursor(50, 430);
  display.print("Step 1: Moving to MIN (0)");
  display.setCursor(50, 470);
  display.print("Step 2: Moving to MAX (" + String(LOAD_POSITION) + ")");
  
  display.setCursor(100, 560);
  display.print("Please wait...");
  
  display.setCursor(80, 600);
  display.print("Current positions:");
  display.setCursor(80, 630);
  display.print("L: ");
  display.print(arduino_pos1);
  display.print("  R: ");
  display.print(arduino_pos2);

  drawCancelButton();
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawShutdownConfirmPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(CANCEL_COLOR);
  
  display.setCursor(80, 150);
  display.print("SHUTDOWN?");
  
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(60, 250);
  display.print("This will:");
  display.setCursor(60, 285);
  display.print("1. Turn off heaters");
  display.setCursor(60, 320);
  display.print("2. Retract motors to zero");
  display.setCursor(60, 355);
  display.print("3. Prepare for power off");
  
  display.setCursor(60, 420);
  display.print("Continue with shutdown?");
  
  // YES button (red, left)
  drawActionButton(50, 520, 160, 100, 10, CANCEL_COLOR, "YES", &FreeSansBold18pt7b);
  
  // NO button (plum, right)
  drawActionButton(270, 520, 160, 100, 10, CONFIRM_COLOR, "NO", &FreeSansBold18pt7b);

  drawEmergencyOffButton();
  display.endBuffering();
}

void drawShuttingDownPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(60, 150);
  display.print("SHUTTING");
  display.setCursor(120, 200);
  display.print("DOWN");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(80, 300);
  display.print("Heaters: OFF");
  
  display.setCursor(80, 350);
  display.print("Retracting motors...");
  
  display.setCursor(80, 430);
  display.print("Current positions:");
  display.setCursor(80, 465);
  display.print("L: ");
  display.print(arduino_pos1);
  display.print(" steps");
  display.setCursor(80, 500);
  display.print("R: ");
  display.print(arduino_pos2);
  display.print(" steps");
  
  display.setCursor(80, 570);
  display.print("Target: 0 steps (zero)");
  
  display.setCursor(60, 650);
  display.print("Please wait - do not power off");

  drawCancelButton();
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawShutdownCompletePage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(CONFIRM_COLOR);
  
  display.setCursor(70, 200);
  display.print("SHUTDOWN");
  display.setCursor(80, 250);
  display.print("COMPLETE");
  
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(80, 350);
  display.print("Motors: Retracted to zero");
  display.setCursor(80, 385);
  display.print("Heaters: OFF");
  display.setCursor(80, 420);
  display.print("System: Safe");
  
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(60, 520);
  display.print("Safe to power off Arduino");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(80, 600);
  display.print("You may now disconnect power");
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawWelcomePage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(80, 200);
  display.print("BioPrint AM");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(120, 300);
  display.print("v3.1 Integrated");
  
  display.setCursor(70, 400);
  display.print("Temperature Control");
  
  display.setCursor(50, 450);
  display.print("Syringe Range:");
  display.setCursor(50, 475);
  int maxVolume = VOL_OPTIONS[NUM_VOL_OPTIONS - 1];
  display.print("0mL=");
  display.print(volumeToPosition(0));
  display.print("  ");
  display.print(maxVolume);
  display.print("mL=");
  display.print(volumeToPosition(maxVolume));
  
  display.setCursor(80, 520);
  display.print("Heat Mats:");
  display.setCursor(80, 545);
  display.print("A0: ");
  display.print(currentTemperatures[0], 1);
  display.print(" ");
  printDegreesC(TEXT_COLOR);
  display.print("  A1: ");
  display.print(currentTemperatures[1], 1);
  display.print(" ");
  printDegreesC(TEXT_COLOR);
  
  display.setCursor(80, 570);
  if (motorsHomed) {
    display.setTextColor(CONFIRM_COLOR);
    display.print("Motors: HOMED");
  } else {
    display.setTextColor(CANCEL_COLOR);
    display.print("Motors: NOT HOMED!");
  }
  
  drawActionButton(140, 630, 200, 100, 10, BUTTON_COLOR, "START", &FreeSansBold18pt7b);
  
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawHomingPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(100, 200);
  display.print("HOMING...");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 280);
  display.print("1. Moving to load position");
  display.setCursor(65, 310);
  display.print("(" + String(LOAD_POSITION) + " steps)");
  
  display.setCursor(50, 360);
  display.print("2. Moving to volume position");
  drawSyringeTargetLine(1, 65, 390, true);
  drawSyringeTargetLine(2, 65, 420, true);
  
  display.setCursor(80, 480);
  display.print("Please wait...");
  
  display.setCursor(80, 540);
  display.print("L: ");
  display.print(arduino_pos1);
  display.print(" steps");
  display.setCursor(80, 570);
  display.print("R: ");
  display.print(arduino_pos2);
  display.print(" steps");

  drawCancelButton();
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawLoadingSyringesPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(40, 150);
  display.print("LOAD SYRINGES");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 230);
  display.print("Instructions:");
  
  display.setCursor(50, 270);
  display.print("1. Press BEGIN HOMING");
  display.setCursor(50, 300);
  display.print("2. Wait for motors (" + String(LOAD_POSITION) + ")");
  display.setCursor(50, 330);
  display.print("3. Insert & fill syringes");
  display.setCursor(50, 360);
  display.print("4. Secure in holders");
  display.setCursor(50, 390);
  display.print("5. Motors move to volume");
  
  display.setCursor(50, 450);
  display.print("Target volumes:");
  drawSyringeTargetLine(1, 50, 480, false);
  drawSyringeTargetLine(2, 50, 510, false);
  
  drawActionButton(90, 580, 300, 80, 10, CONFIRM_COLOR, "BEGIN", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR, "HOMING");

  drawActionButton(40, 700, 120, 70, 10, CANCEL_COLOR, "BACK", &FreeSans9pt7b);

  drawActionButton(320, 700, 120, 70, 10, CLEAR_COLOR, "HOME", &FreeSans9pt7b, TEXT_COLOR);
  
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawWaitingForSyringesPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(40, 150);
  display.print("LOAD SYRINGES");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 230);
  display.setTextColor(CONFIRM_COLOR);
  display.print("Motors at loading position!");
  display.setTextColor(TEXT_COLOR);
  display.setCursor(50, 260);
  display.print("(" + String(LOAD_POSITION) + " steps)");
  
  display.setCursor(50, 330);
  display.print("Now:");
  display.setCursor(50, 365);
  display.print("1. Insert syringes");
  display.setCursor(50, 395);
  display.print("2. Fill with material");
  display.setCursor(50, 425);
  display.print("3. Secure in holders");
  
  display.setCursor(50, 490);
  display.print("Target volumes:");
  drawSyringeTargetLine(1, 50, 520, true);
  drawSyringeTargetLine(2, 50, 550, true);
  
  drawActionButton(90, 600, 300, 80, 10, CONFIRM_COLOR, "SYRINGES", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR, "LOADED");
  
  drawActionButton(170, 710, 140, 60, 10, CLEAR_COLOR, "HOME", &FreeSans9pt7b, TEXT_COLOR);
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawHomePage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setTextColor(TEXT_COLOR);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(35, 50);
  display.print("PARAMETER CONTROL");
  
  drawHomeButton(40, 120, "Temperature", selectedTemp, "C");
  drawHomeButton(40, 230, "Volume L", selectedVol1, "mL", syringeInUse(1));
  drawHomeButton(40, 340, "Volume R", selectedVol2, "mL", syringeInUse(2));
  drawHomeButton(40, 450, "Concentration", selectedConc, "%");
  
  // CONTINUE button (left)
  drawActionButton(HOME_CONTINUE_BTN_X, HOME_BTN_Y, HOME_CONTINUE_BTN_W, HOME_BTN_H, 10, CONFIRM_COLOR, "CONTINUE", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  
  // SHUTDOWN button (right, red)
  drawActionButton(HOME_SHUTDOWN_BTN_X, HOME_BTN_Y, HOME_SHUTDOWN_BTN_W, HOME_BTN_H, 10, CANCEL_COLOR, "SHUTDOWN", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawHomeButton(int x, int y, const char* label, float value, const char* unit, bool inUse) {
  if (inUse) {
    display.fillRoundRect(x, y, 400, 90, 10, BUTTON_COLOR);
  } else {
    display.fillRoundRect(x, y, 400, 90, 10, DISABLED_COLOR);
  }
  
  display.setFont(&FreeSansBold12pt7b);
  display.setTextColor(BUTTON_TEXT_COLOR);
  display.setCursor(x + 15, y + 30);
  display.print(label);
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(x + 15, y + 65);
  if (!inUse) {
    display.print("Not used");
  } else if (value < 0) {
    display.print("Not Set");
  } else {
    display.print("Selected: ");
    printParameterValue(value, unit, BUTTON_TEXT_COLOR);
  }
}

void drawParameterPage(int* options, int numOptions, const char* title, const char* unit) {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setTextColor(TEXT_COLOR);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, 40);
  display.print("Select ");
  display.print(title);
  display.print(":");
  
  int boxX = 40;
  int boxY = 75;
  int boxWidth = 260;
  int boxHeight = 100;
  int buttonSize = 70;
  int buttonSpacing = 10;
  
  drawActionButton(boxX, boxY, buttonSize, boxHeight, 10, CONFIRM_COLOR, "-", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);

  display.fillRoundRect(boxX + buttonSize + buttonSpacing, boxY, boxWidth, boxHeight, 10, BUTTON_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(BUTTON_TEXT_COLOR);
  
  if (tempSelection < 0) {
    display.setCursor(boxX + buttonSize + buttonSpacing + 45, boxY + 62);
    display.print("Not Set");
  } else {
    String valueStr = "";

    if (unit[0] == '%') {
      char text[16];
      formatConcentration(text, sizeof(text), tempSelection);
      valueStr = text;
    } else if (unit[0] == 'C') {
      valueStr = String(tempSelection, 1) + " C";  // measured here; ring drawn separately below
    } else {
      valueStr = String(tempSelection, 1) + " " + unit;
    }

    //Gets the text offset to allow for centering of text in button
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(valueStr, 0, 0, &x1, &y1, &w, &h);

    bool isTemp = (unit[0] == 'C');
    if (isTemp) w += 2 * degreeRingRadius() + 2;  // account for the degree ring's width

    int valueBoxX = boxX + buttonSize + buttonSpacing;
    int textX = valueBoxX + (boxWidth - w) / 2 - x1;
    int textY = boxY + (boxHeight - h) / 2 - y1;
    display.setCursor(textX, textY);
    if (isTemp) {
      display.print(String(tempSelection, 1) + " ");
      printDegreesC(BUTTON_TEXT_COLOR);
    } else {
      display.print(valueStr);
    }
  }
  
  drawActionButton(boxX + buttonSize + buttonSpacing + boxWidth + buttonSpacing, boxY, buttonSize, boxHeight, 10, CONFIRM_COLOR, "+", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  
  int cols = 3;
  int buttonWidth = 120;
  int buttonHeight = 80;
  int spacingX = 20;
  int spacingY = 20;
  int startX = 40;
  int startY = 200;
  
  for (int i = 0; i < numOptions; i++) {
    int row = i / cols;
    int col = i % cols;
    int bx = startX + col * (buttonWidth + spacingX);
    int by = startY + row * (buttonHeight + spacingY);
    
    bool isSelected = (abs(options[i] - tempSelection) < 0.01);
    uint16_t bgColor = isSelected ? BUTTON_SELECTED_COLOR : BUTTON_COLOR;
    
    display.fillRoundRect(bx, by, buttonWidth, buttonHeight, 10, bgColor);
    if (isSelected) {
      for (int ring = 0; ring < 3; ring++) {
        int inset = 3 + ring;
        display.drawRoundRect(bx + inset, by + inset, buttonWidth - 2 * inset, buttonHeight - 2 * inset, 10 - inset, BUTTON_TEXT_COLOR);
      }
    }
    display.setFont(&FreeSansBold18pt7b);
    display.setTextColor(BUTTON_TEXT_COLOR);
    
    String valueStr = String(options[i]);
    //Gets the text offset to allow for centering of text in button
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(valueStr, 0, 0, &x1, &y1, &w, &h);

    int textX = bx + (buttonWidth - w) / 2 - x1;
    int textY = by + (buttonHeight - h) / 2 - y1;
    display.setCursor(textX, textY);
    display.print(valueStr);
  }
  
  drawActionButton(PARAM_BACK_BTN_X, PARAM_BTN_Y, PARAM_BTN_W, PARAM_BTN_H, 10, CANCEL_COLOR, "BACK", &FreeSansBold12pt7b);
  drawActionButton(PARAM_HOME_BTN_X, PARAM_BTN_Y, PARAM_BTN_W, PARAM_BTN_H, 10, CLEAR_COLOR, "HOME", &FreeSansBold12pt7b, TEXT_COLOR);
  drawActionButton(PARAM_CONFIRM_BTN_X, PARAM_BTN_Y, PARAM_BTN_W, PARAM_BTN_H, 10, CONFIRM_COLOR, "CONFIRM", &FreeSansBold12pt7b);

  if (currentPage == VOLUME1 || currentPage == VOLUME2) {
    drawSyringeLegend();
  }
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawPrintConfirmPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setTextColor(TEXT_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setCursor(80, 50);
  display.print("Begin Print?");
  
  int yPos = 130;
  int lineHeight = 90;
  
  drawParameterSummary(40, yPos, "Temperature:", selectedTemp, "C");
  yPos += lineHeight;
  
  drawParameterSummary(40, yPos, "Volume L:", selectedVol1, "mL", syringeInUse(1));
  yPos += lineHeight;
  
  drawParameterSummary(40, yPos, "Volume R:", selectedVol2, "mL", syringeInUse(2));
  yPos += lineHeight;
  
  drawParameterSummary(40, yPos, "Concentration:", selectedConc, "%");
  
  drawActionButton(140, 630, 200, 70, 10, CONFIRM_COLOR, "CONFIRM", &FreeSansBold12pt7b, BUTTON_TEXT_COLOR);

  drawActionButton(40, 720, 120, 50, 10, CANCEL_COLOR, "BACK", &FreeSans9pt7b, BUTTON_TEXT_COLOR);

  drawActionButton(320, 720, 120, 50, 10, CLEAR_COLOR, "HOME", &FreeSans9pt7b, TEXT_COLOR);

  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawParameterSummary(int x, int y, const char* label, float value, const char* unit, bool inUse) {
  display.setFont(&FreeSansBold12pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(x, y);
  display.print(label);
  
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(x, y + 40);
  if (!inUse) {
    display.print("Not used");
  } else if (value < 0) {
    display.print("Not Set");
  } else {
    printParameterValue(value, unit, TEXT_COLOR);
  }
}

void drawSyringeTargetLine(int motor, int x, int y, bool showPosition) {
  display.setCursor(x, y);
  display.print(syringeName(motor));
  display.print(": ");
  if (!syringeInUse(motor)) {
    display.print("not used");
    return;
  }
  float volume = effectiveVolume(motor);
  if (volume < 0) {
    display.print("not set");
    return;
  }
  display.print(volume, 1);
  display.print(" mL");
  if (showPosition) {
    display.print(" (pos ");
    display.print(volumeToPosition(volume));
    display.print(")");
  }
}

// Erases one row of value text back to the page background so it can be
// reprinted. top/height are pixel bounds (not the text baseline), and the
// row spans the content column (x 50..450) used by the value pages.
void clearValueRow(int16_t top, int16_t height) {
  display.fillRect(50, top, 400, height, BG_COLOR);
}

// Redraws only the live values on the Loading page (temperatures, PWM, phase).
// Does NOT buffer on its own: call it inside startBuffering()/endBuffering()
// so the erase and reprint land in a single screen refresh.
void updateLoadingValues() {
  display.setTextColor(TEXT_COLOR);

  // Syringe temperature (12pt bold, baseline 235)
  clearValueRow(213, 28);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, 235);
  if (isTempValid(Input_Syringe)) {
    display.print(Input_Syringe, 1);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
    display.print(" / ");
    display.print(Setpoint_Syringe, 0);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
  } else {
    display.print("--- ");
    printDegreesC(TEXT_COLOR);
  }
  
  // Heat mat temperature (12pt bold, baseline 315)
  clearValueRow(293, 28);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, 315);
  if (isTempValid(Input_HeatMat)) {
    display.print(Input_HeatMat, 1);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
    display.print(" / 80 ");
    printDegreesC(TEXT_COLOR);
  } else {
    display.print("--- ");
    printDegreesC(TEXT_COLOR);
  }
  
  // PWM %, heating phase and raw A0-A3 readings (9pt, baselines 400-550). Clears the area before reprinting.
  clearValueRow(384, 172);
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 400);
  display.print("Heat Mat PID: ");
  display.print((Output_HeatMat / 255.0) * 100.0, 0);
  display.print("%");
  display.setCursor(50, 430);
  display.print("Syringe PID: ");
  display.print((Output_Syringe / 255.0) * 100.0, 0);
  display.print("%");
  
  display.setCursor(50, 470);
  display.setTextColor(CONFIRM_COLOR);
  if (!syringesTempReached) {
    display.print("Phase 1: Heating to 80C");
  } else {
    display.print("Phase 2: Modulating");
  }
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(50, 520);
  display.print("A0:");
  display.print(currentTemperatures[0], 1);
  printDegreesC(TEXT_COLOR);
  display.print(" A1:");
  display.print(currentTemperatures[1], 1);
  printDegreesC(TEXT_COLOR);
  
  display.setCursor(50, 550);
  display.print("A2:");
  display.print(currentTemperatures[2], 1);
  printDegreesC(TEXT_COLOR);
  display.print(" A3:");
  display.print(currentTemperatures[3], 1);
  printDegreesC(TEXT_COLOR);
}

// Full Loading page: static labels and buttons, then the live values.
void drawLoadingPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(80, 150);
  display.print("LOADING...");

  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 200);
  display.print("Syringe Temperature:");
  display.setCursor(50, 280);
  display.print("Heat Mat Temperature:");
  display.setCursor(50, 370);
  display.print("PWM Values:");

  updateLoadingValues();

  drawActionButton(140, 680, 200, 80, 10, CANCEL_COLOR, "HOME", &FreeSans9pt7b, BUTTON_TEXT_COLOR);

  drawEmergencyOffButton();
  display.endBuffering();
}

// Redraws only the live values on the Temp Ready page
void updateTempReadyValues() {
  display.setTextColor(TEXT_COLOR);

  // Syringe temperature (12pt bold, baseline 240)
  clearValueRow(218, 28);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, 240);
  if (isTempValid(Input_Syringe)) {
    display.print(Input_Syringe, 1);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
    display.print(" / ");
    display.print(Setpoint_Syringe, 0);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
  } else {
    display.print("--- ");
    printDegreesC(TEXT_COLOR);
  }
  
  // Heat mat, status list and A0-A3 (9pt, baselines 290-540). Clear them as one block.
  clearValueRow(274, 273);
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 290);
  display.print("Heat Mat: ");
  if (isTempValid(Input_HeatMat)) {
    display.print(Input_HeatMat, 1);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
  } else {
    display.print("--- ");
    printDegreesC(TEXT_COLOR);
  }
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 350);
  
  if (systemReady) {
    display.setTextColor(CONFIRM_COLOR);
    display.print("Temperature reached!");
    display.setTextColor(TEXT_COLOR);
    display.setCursor(50, 380);
    display.print("Actuators initialized");
    display.setCursor(50, 410);
    display.print("Motors homed");
  } else {
    display.print("Waiting for:");
    int yPos = 380;
    if (!syringesTempReached) {   // same source the control loop and READY transition use
      display.setCursor(50, yPos);
      display.print("- Syringe temperature");
      yPos += 30;
    }
    if (!motorsHomed) {
      display.setCursor(50, yPos);
      display.setTextColor(CANCEL_COLOR);
      display.print("- MOTOR HOMING REQUIRED!");
      display.setTextColor(TEXT_COLOR);
      display.setCursor(50, yPos + 25);
      display.print("  (Press HOME on welcome page)");
    }
  }
  
  display.setCursor(50, 510);
  display.print("A0=");
  display.print(currentTemperatures[0], 1);
  printDegreesC(TEXT_COLOR);
  display.print(" A1=");
  display.print(currentTemperatures[1], 1);
  printDegreesC(TEXT_COLOR);
  
  display.setCursor(50, 540);
  display.print("A2=");
  display.print(currentTemperatures[2], 1);
  printDegreesC(TEXT_COLOR);
  display.print(" A3=");
  display.print(currentTemperatures[3], 1);
  printDegreesC(TEXT_COLOR);
}

// Draws the Temp Ready YES button when systemReady, otherwise erases its area.
void drawTempReadyButton() {
  if (systemReady) {
    drawActionButton(90, 600, 300, 80, 10, CONFIRM_COLOR, "YES", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  } else {
    display.fillRect(90, 600, 300, 80, BG_COLOR);
  }
}

// Call when systemReady flips while on Temp Ready: refreshes the status list and shows/hides the YES button
void redrawTempReadyStatus() {
  display.startBuffering();
  updateTempReadyValues();
  drawTempReadyButton();
  display.endBuffering();
}

// Full Temp Ready page: static labels and buttons, then the live values.
void drawTempReadyPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(80, 120);
  display.print("READY?");

  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 200);
  display.print("Syringe Temperature:");

  updateTempReadyValues();
  drawTempReadyButton();
  
  drawActionButton(140, 700, 200, 60, 10, CANCEL_COLOR, "HOME", &FreeSans9pt7b, BUTTON_TEXT_COLOR);

  drawEmergencyOffButton();
  display.endBuffering();
}

void drawExtrusionSetupPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(40, 80);
  display.print("EXTRUSION");
  display.setCursor(100, 120);
  display.print("SETUP");
  
  display.setFont(&FreeSans9pt7b);
  
  // Volume to extrude section
  display.setCursor(50, 180);
  display.print("Volume to Extrude:");
  
  drawActionButton(50, 200, 80, 70, 10, CONFIRM_COLOR, "-", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);

  display.fillRoundRect(150, 200, 180, 70, 10, BUTTON_COLOR);
  display.setTextColor(BUTTON_TEXT_COLOR);
  display.setCursor(185, 245);
  display.print(extrusionVolume, 1);
  display.setFont(&FreeSans9pt7b);
  display.print(" mL");

  drawActionButton(350, 200, 80, 70, 10, CONFIRM_COLOR, "+", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  
  // Print Time section
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(50, 310);
  display.print("Print Time:");
  
  drawActionButton(50, 330, 80, 70, 10, CONFIRM_COLOR, "-", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);

  display.fillRoundRect(150, 330, 180, 70, 10, BUTTON_COLOR);
  display.setTextColor(BUTTON_TEXT_COLOR);
  display.setCursor(185, 375);
  display.print((int)printTime);
  display.setFont(&FreeSans9pt7b);
  display.print(" sec");

  drawActionButton(350, 330, 80, 70, 10, CONFIRM_COLOR, "+", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  
  // Info section
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(50, 440);
  display.print("Remaining:");
  display.setCursor(50, 470);
  display.print("L: ");
  display.print(config.remaining1, 2);
  display.print(" mL");
  display.setCursor(50, 500);
  display.print("R: ");
  display.print(config.remaining2, 2);
  display.print(" mL");
  
  // Calculate required volumes
  float reqVol1 = extrusionVolume * config.ratio1;
  float reqVol2 = extrusionVolume * config.ratio2;
  
  display.setCursor(50, 540);
  display.print("Required: Left=");
  display.print(reqVol1, 2);
  display.print(" Right=");
  display.print(reqVol2, 2);
  
  display.setCursor(50, 570);
  display.print("Speed: Left=");
  display.print(extrusionSpeedMms(reqVol1, printTime), 2);
  display.print(" Right=");
  display.print(extrusionSpeedMms(reqVol2, printTime), 2);
  display.print(" mm/s");
  
  // Buttons
  drawActionButton(90, 600, 300, 80, 10, CONFIRM_COLOR, "START", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);

  drawActionButton(140, 700, 200, 60, 10, CANCEL_COLOR, "HOME", &FreeSans9pt7b, BUTTON_TEXT_COLOR);
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawPostExtrusionOptionsPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(40, 100);
  display.print("EXTRUSION");
  display.setCursor(80, 140);
  display.print("COMPLETE!");
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 220);
  display.print("Dispensed this cycle:");
  display.setCursor(50, 250);
  display.print("L: ");
  float cycle_disp1 = config.dispensed1 - cycleStartDispensed1;
  display.print(cycle_disp1, 2);
  display.print(" mL");
  display.setCursor(50, 280);
  display.print("R: ");
  float cycle_disp2 = config.dispensed2 - cycleStartDispensed2;
  display.print(cycle_disp2, 2);
  display.print(" mL");
  
  display.setCursor(50, 330);
  display.print("Remaining:");
  display.setCursor(50, 360);
  display.print("L: ");
  display.print(config.remaining1, 2);
  display.print(" mL");
  display.setCursor(50, 390);
  display.print("R: ");
  display.print(config.remaining2, 2);
  display.print(" mL");
  
  // Three button options
  drawActionButton(40, 450, 120, 70, 10, CONFIRM_COLOR, "SAME", &FreeSansBold12pt7b, BUTTON_TEXT_COLOR);

  drawActionButton(180, 450, 120, 70, 10, BUTTON_COLOR, "ADJUST", &FreeSansBold12pt7b, BUTTON_TEXT_COLOR);

  drawActionButton(320, 450, 120, 70, 10, CLEAR_COLOR, "FINISH", &FreeSansBold12pt7b, TEXT_COLOR);

  drawActionButton(140, 600, 200, 70, 10, CANCEL_COLOR, "HOME", &FreeSans9pt7b, BUTTON_TEXT_COLOR);
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawRemoveSyringesPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  drawCenteredText("REMOVE", 130, &FreeSansBold18pt7b, TEXT_COLOR);
  drawCenteredText("SYRINGES", 175, &FreeSansBold18pt7b, TEXT_COLOR);

  drawCenteredText("Material is still left in the syringes. Remove both syringes "
                   "before the motors re-zero, or the leftover material will be pushed out.",
                   250, &FreeSans9pt7b, TEXT_COLOR, 40, 400);

  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(50, 380);
  display.print("Remaining:");
  display.setCursor(50, 410);
  display.print("Left: ");
  display.print(config.remaining1, 2);
  display.print(" mL");
  display.setCursor(50, 440);
  display.print("Right: ");
  display.print(config.remaining2, 2);
  display.print(" mL");

  drawCenteredText("Motors are stopped at the loading position.", 500, &FreeSans9pt7b, CONFIRM_COLOR, 40, 400);

  drawActionButton(90, 580, 300, 100, 10, CONFIRM_COLOR, "REMOVED", &FreeSansBold18pt7b);
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawReadyToPrintPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(60, 100);
  display.print("READY!");
  
  display.setFont(&FreeSans9pt7b);
  
  display.setCursor(50, 180);
  display.print("Temperature: ");
  if (isTempValid(Input_Syringe)) {
    display.print(Input_Syringe, 1);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
    display.print(" / ");
    display.print(Setpoint_Syringe, 0);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
  } else {
    display.print("--- ");
    printDegreesC(TEXT_COLOR);
  }
  
  display.setCursor(50, 230);
  display.print("Remaining:");
  display.setCursor(50, 260);
  display.print("L: ");
  display.print(config.remaining1, 2);
  display.print(" mL");
  display.setCursor(50, 290);
  display.print("R: ");
  display.print(config.remaining2, 2);
  display.print(" mL");
  
  display.setCursor(50, 340);
  display.print("Dispensed:");
  display.setCursor(50, 370);
  display.print("L: ");
  display.print(config.dispensed1, 2);
  display.print(" mL");
  display.setCursor(50, 400);
  display.print("R: ");
  display.print(config.dispensed2, 2);
  display.print(" mL");
  
  drawActionButton(90, 500, 300, 120, 10, CONFIRM_COLOR, "PRINT", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);

  drawActionButton(140, 670, 200, 70, 10, CANCEL_COLOR, "HOME", &FreeSans9pt7b);
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

// Redraws only the live value on the Printing page: the current temperature.
void updatePrintingValues() {
  display.setTextColor(TEXT_COLOR);

  // Current temperature (12pt bold, baseline 195)
  clearValueRow(173, 28);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, 195);
  if (isTempValid(Input_Syringe)) {
    display.print(Input_Syringe, 1);
    display.print(" ");
    printDegreesC(TEXT_COLOR);
  } else {
    display.print("--- ");
    printDegreesC(TEXT_COLOR);
  }
}

// Full Printing page: static labels, volumes and buttons, then the live value.
void drawPrintingPage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(80, 100);
  display.print("PRINTING");

  display.setFont(&FreeSans9pt7b);

  display.setCursor(50, 160);
  display.print("Current Temperature:");

  updatePrintingValues();

  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  display.setCursor(50, 235);
  display.print("Selected Temperature:");
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, 270);
  display.print(Setpoint_Syringe, 1);
  display.print(" ");
  printDegreesC(TEXT_COLOR);
  
  display.setFont(&FreeSans9pt7b);
  display.setCursor(50, 320);
  display.print("Remaining:");
  display.setCursor(50, 350);
  display.print("L: ");
  display.print(config.remaining1, 2);
  display.print(" mL");
  display.setCursor(50, 380);
  display.print("R: ");
  display.print(config.remaining2, 2);
  display.print(" mL");
  
  display.setCursor(50, 430);
  display.print("This Cycle:");
  display.setCursor(50, 460);
  display.print("L: ");
  float cycle_disp1 = config.dispensed1 - cycleStartDispensed1;
  display.print(cycle_disp1, 2);
  display.print(" / ");
  display.print(cycleTargetVol1, 2);
  display.print(" mL");
  display.setCursor(50, 490);
  display.print("R: ");
  float cycle_disp2 = config.dispensed2 - cycleStartDispensed2;
  display.print(cycle_disp2, 2);
  display.print(" / ");
  display.print(cycleTargetVol2, 2);
  display.print(" mL");
  
  // Calculate progress based on PRIMARY syringe (whichever has larger target)
  float progress = 0.0;
  if (cycleTargetVol1 >= cycleTargetVol2 && cycleTargetVol1 > 0) {
    progress = (cycle_disp1 / cycleTargetVol1) * 100.0;
  } else if (cycleTargetVol2 > 0) {
    progress = (cycle_disp2 / cycleTargetVol2) * 100.0;
  }
  progress = constrain(progress, 0.0, 100.0);
  
  display.setCursor(50, 530);
  display.print("Cycle Progress: ");
  display.print(progress, 0);
  display.print("%");
  
  drawActionButton(140, 600, 200, 80, 10, CANCEL_COLOR, "STOP", &FreeSansBold12pt7b, BUTTON_TEXT_COLOR);
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

// Patches the live values of the current page, if it has any, in a single buffered refresh
void updateCurrentPageValues() {
  switch (currentPage) {
    case LOADING_PAGE:
      display.startBuffering();
      updateLoadingValues();
      display.endBuffering();
      break;
    case TEMP_READY:
      display.startBuffering();
      updateTempReadyValues();
      display.endBuffering();
      break;
    case PRINTING_PAGE:
      display.startBuffering();
      updatePrintingValues();
      display.endBuffering();
      break;
    default:
      break;
  }
}

void drawPrintDonePage() {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(CONFIRM_COLOR);
  display.setCursor(60, 200);
  display.print("PRINT DONE!");
  
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  
  display.setCursor(80, 300);
  display.print("Total Dispensed:");
  display.setCursor(80, 340);
  display.print("L: ");
  display.print(config.dispensed1, 2);
  display.print(" mL");
  display.setCursor(80, 370);
  display.print("R: ");
  display.print(config.dispensed2, 2);
  display.print(" mL");
  
  display.setCursor(80, 430);
  display.print("Final Temperature:");
  display.setCursor(80, 460);
  if (isTempValid(Input_Syringe)) {
    display.print(Input_Syringe, 1);
    display.print(" ");
  } else {
    display.print("--- ");
  }
  printDegreesC(TEXT_COLOR);
  
  // FINISH button (return to start)
  drawActionButton(40, 550, 180, 80, 10, CLEAR_COLOR, "FINISH", &FreeSansBold18pt7b, TEXT_COLOR);

  // HOME button
  drawActionButton(260, 550, 180, 80, 10, CONFIRM_COLOR, "HOME", &FreeSansBold18pt7b, BUTTON_TEXT_COLOR);
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawErrorPage(const char* message) {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(CANCEL_COLOR);
  display.setCursor(100, 200);
  display.print("ERROR");
  
  // Centered with a 10px margin each side; wraps on spaces if the message is too wide
  drawCenteredText(message, 300, &FreeSans9pt7b, TEXT_COLOR, 10, display.width() - 20);

  drawActionButton(165, 450, 150, 70, 10, BUTTON_COLOR, "HOME", &FreeSans9pt7b, BUTTON_TEXT_COLOR);
  drawEmergencyOffButton();
  display.endBuffering();
}

void drawValidationErrorPage(String error_msg, String suggestions) {
  display.startBuffering();
  display.fillScreen(BG_COLOR);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(CANCEL_COLOR);
  display.setCursor(50, 100);
  display.print("CANNOT");
  display.setCursor(80, 140);
  display.print("EXTRUDE");
  
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  
  // Parse and display error message (split by newlines)
  int yPos = 220;
  int lineStart = 0;
  for (int i = 0; i <= error_msg.length(); i++) {
    if (i == error_msg.length() || error_msg.charAt(i) == '\n') {
      String line = error_msg.substring(lineStart, i);
      display.setCursor(50, yPos);
      display.print(line);
      yPos += 30;
      lineStart = i + 1;
    }
  }
  
  // Suggestions section
  yPos += 20;
  display.setTextColor(CONFIRM_COLOR);
  display.setFont(&FreeSansBold12pt7b);
  display.setCursor(50, yPos);
  display.print("Suggestions:");
  
  yPos += 40;
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(TEXT_COLOR);
  
  // Parse suggestions
  lineStart = 0;
  for (int i = 0; i <= suggestions.length(); i++) {
    if (i == suggestions.length() || suggestions.charAt(i) == '\n') {
      String line = suggestions.substring(lineStart, i);
      display.setCursor(50, yPos);
      display.print(line);
      yPos += 30;
      lineStart = i + 1;
    }
  }
  
  // BACK button
  drawActionButton(140, 680, 200, 70, 10, BUTTON_COLOR, "BACK", &FreeSansBold12pt7b, BUTTON_TEXT_COLOR);
  drawSyringeLegend();
  drawEmergencyOffButton();
  display.endBuffering();
}

// Validates the current extrusion request (volume/time vs. syringe contents,
// plunger travel and motor speed limits). On failure: logs it
bool validateExtrusionOrShowError() {
  ExtrusionValidation validation = validateExtrusion(config, extrusionVolume, printTime);
  if (validation.is_valid) return true;
  
  Serial.println("=== EXTRUSION VALIDATION FAILED ===");
  Serial.println(validation.error_message);
  Serial.println("Suggestions:");
  Serial.println(validation.suggestion);
  
  currentPage = VALIDATION_ERROR_PAGE;
  drawValidationErrorPage(validation.error_message, validation.suggestion);
  return false;
}

void goToPrintConfirmPage() {
  drawPrintConfirmPage();
  currentPage = PRINT_CONFIRM;
}

//Used when motor movement fails
void goToErrorPage(){
  drawErrorPage(pendingMove.failureMessage.c_str());
  currentPage = ERROR_PAGE;
}

void onCalibrationArrived() {
  motorsHomed = true;
  currentPage = WELCOME;
  drawWelcomePage();
}

void onReturnToLoading(){
  motorsHomed = true;
  if (config.remaining1 >= MIN_DISPENSE_VOLUME_ML || config.remaining2 >= MIN_DISPENSE_VOLUME_ML) {
    currentPage = REMOVE_SYRINGES;
    drawRemoveSyringesPage();
    return;
  }
  currentPage = MOTOR_ZERO_CHECK;
  drawMotorZeroCheckPage();
}

void onShutdown(){
    currentPage = SHUTDOWN_COMPLETE;
    drawShutdownCompletePage();
}

void waitingForSyringes() {
  motorsHomed = true;
  currentPage = WAITING_FOR_SYRINGES;
  drawWaitingForSyringesPage();
}

// ---- CANCEL destinations: each move returns to the page that started it ----
void goToMotorZeroCheckPage() {
  currentPage = MOTOR_ZERO_CHECK;
  drawMotorZeroCheckPage();
}

void goToHomePage() {
  currentPage = HOME;
  drawHomePage();
}

void goToPostExtrusionOptionsPage() {
  currentPage = POST_EXTRUSION_OPTIONS;
  drawPostExtrusionOptionsPage();
}

void goToPrintDonePage() {
  currentPage = PRINT_DONE;
  drawPrintDonePage();
}

void goToLoadingSyringesPage() {
  currentPage = LOADING_SYRINGES;
  drawLoadingSyringesPage();
}

void goToWaitingForSyringesPage() {
  currentPage = WAITING_FOR_SYRINGES;
  drawWaitingForSyringesPage();
}

// ==================== TOUCH HANDLERS ====================

void handleMotorZeroCheckTouch(int x, int y) {
  // YES button
  if (x >= 50 && x <= 230 && y >= 480 && y <= 600) {
    Serial.println("User confirmed motors at zero");
    currentPage = CALIBRATION_IN_PROGRESS;
    drawCalibrationInProgressPage();
    delay(500);  // Show calibration page briefly
    
    pendingMove.arm(0, 0, 1.0,
                    drawCalibrationInProgressPage, onCalibrationArrived, goToMotorZeroCheckPage,
                    "Calibration failed: motors could not confirm position");
    pendingMove.addPhase(LOAD_POSITION, LOAD_POSITION, 2.0);

    return;
  }
  
  // NO button
  if (x >= 250 && x <= 430 && y >= 480 && y <= 600) {
    Serial.println("User indicated motors NOT at zero - starting retraction");
    currentPage = RETRACTING_TO_ZERO;

    // Motors crawl toward RETRACTION_CRAWL_TARGET until the user presses AT ZERO
    Serial.println("Starting retraction - waiting for user to confirm zero");

    drawRetractingToZeroPage();
    return;
  }
}

void handleRetractingToZeroTouch(int x, int y) {
  // AT ZERO button - user has visually confirmed the syringes are at physical zero
  if (x >= 60 && x <= 420 && y >= 520 && y <= 660) {
    Serial.println("User confirmed motors physically at zero - halting retraction");
    haltAndZeroPosition();

    currentPage = MOTOR_ZERO_CHECK;
    drawMotorZeroCheckPage();
    return;
  }

  // CANCEL button - stop the crawl but keep the current step count, since the
  // plunger hasn't been confirmed at zero
  if (isCancelButtonTouch(x, y)) {
    emergencyHalt();
    logFault("user", "CANCEL pressed during zeroing retraction: motors halted, zero unchanged");
    goToMotorZeroCheckPage();
    return;
  }
}

void handleShutdownConfirmTouch(int x, int y) {
  // YES button - proceed with shutdown
  if (x >= 50 && x <= 210 && y >= 520 && y <= 620) {
    Serial.println("=== SHUTDOWN INITIATED ===");
    
    // Turn off heaters immediately
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    Serial.println("Heaters OFF");
    
    // Go to shutting down page
    currentPage = SHUTTING_DOWN;

    pendingMove.arm(0, 0, SHUTDOWN_SPEED_MMS,
                    drawShuttingDownPage, onShutdown, goToHomePage,
                    "Shutdown failed: motors could not confirm position");
    return;
  }
  
  // NO button - cancel shutdown
  if (x >= 270 && x <= 430 && y >= 520 && y <= 620) {
    Serial.println("Shutdown cancelled");
    currentPage = HOME;
    drawHomePage();
    return;
  }
}

void handleWelcomeTouch(int x, int y) {
  if (x >= 140 && x <= 340 && y >= 630 && y <= 730) {
    currentPage = HOME;
    drawHomePage();
  }
}

void handleHomeTouch(int x, int y) {
  if (x >= 40 && x <= 440) {
    if (y >= 120 && y <= 210) {
      currentPage = TEMPERATURE_PAGE;
      tempSelection = selectedTemp;
      drawParameterPage((int*)TEMP_OPTIONS, NUM_TEMP_OPTIONS, "Temperature", "C");
    } else if (y >= 230 && y <= 320 && syringeInUse(1)) {
      currentPage = VOLUME1;
      tempSelection = selectedVol1;
      drawParameterPage((int*)VOL_OPTIONS, NUM_VOL_OPTIONS, "Volume L", "mL");
    } else if (y >= 340 && y <= 430 && syringeInUse(2)) {
      currentPage = VOLUME2;
      tempSelection = selectedVol2;
      drawParameterPage((int*)VOL_OPTIONS, NUM_VOL_OPTIONS, "Volume R", "mL");
    } else if (y >= 450 && y <= 540) {
      currentPage = CONCENTRATION;
      tempSelection = selectedConc;
      drawParameterPage((int*)CONC_OPTIONS, NUM_CONC_OPTIONS, "Concentration", "%");
    }
  }
  
  // CONTINUE button
  if (isInsideRect(x, y, HOME_CONTINUE_BTN_X, HOME_BTN_Y, HOME_CONTINUE_BTN_W, HOME_BTN_H)) {
    if (selectedTemp < 0 || selectedConc < 0 ||
        (syringeInUse(1) && selectedVol1 < 0) || (syringeInUse(2) && selectedVol2 < 0)) {
      currentPage = ERROR_PAGE;
      drawErrorPage("Please specify all parameters");
    } else {
      currentPage = LOADING_SYRINGES;
      drawLoadingSyringesPage();
    }
  }
  
  // SHUTDOWN button
  if (isInsideRect(x, y, HOME_SHUTDOWN_BTN_X, HOME_BTN_Y, HOME_SHUTDOWN_BTN_W, HOME_BTN_H)) {
    currentPage = SHUTDOWN_CONFIRM;
    drawShutdownConfirmPage();
  }
}

void handleParameterTouch(int x, int y, int* options, int numOptions, float* targetVar) {
  int boxX = 40;
  int boxY = 75;
  int boxWidth = 260;
  int boxHeight = 100;
  int buttonSize = 70;
  int buttonSpacing = 10;
  
  float step = 1.0f;
  float minVal = 0;
  float maxVal = 100;
  
  if (currentPage == TEMPERATURE_PAGE) {
    step = 1.0f;
    minVal = TEMP_OPTIONS[0];
    maxVal = TEMP_OPTIONS[NUM_TEMP_OPTIONS - 1];
  } else if (currentPage == VOLUME1 || currentPage == VOLUME2) {
    step = 0.1f;
    minVal = 0.1f;
    maxVal = 10.0f;
  } else if (currentPage == CONCENTRATION) {
    step = 5.0f;
    minVal = CONC_OPTIONS[0];
    maxVal = CONC_OPTIONS[NUM_CONC_OPTIONS - 1];
  }
  
  if (x >= boxX && x <= boxX + buttonSize && y >= boxY && y <= boxY + boxHeight) {
    if (tempSelection >= 0) {
      tempSelection -= step;
      if (tempSelection < minVal) tempSelection = minVal;
      if (step < 1.0f) {
        tempSelection = round(tempSelection * 10.0) / 10.0;
      } else {
        tempSelection = round(tempSelection);
      }
      const char* title;
      const char* unit;
      getCurrentPageInfo(&title, &unit);
      drawParameterPage(options, numOptions, title, unit);
    }
    return;
  }
  
  int plusX = boxX + buttonSize + buttonSpacing + boxWidth + buttonSpacing;
  if (x >= plusX && x <= plusX + buttonSize && y >= boxY && y <= boxY + boxHeight) {
    if (tempSelection >= 0) {
      tempSelection += step;
      if (tempSelection > maxVal) tempSelection = maxVal;
      if (step < 1.0f) {
        tempSelection = round(tempSelection * 10.0) / 10.0;
      } else {
        tempSelection = round(tempSelection);
      }
      const char* title;
      const char* unit;
      getCurrentPageInfo(&title, &unit);
      drawParameterPage(options, numOptions, title, unit);
    } else {
      tempSelection = options[0];
      const char* title;
      const char* unit;
      getCurrentPageInfo(&title, &unit);
      drawParameterPage(options, numOptions, title, unit);
    }
    return;
  }
  
  if (isInsideRect(x, y, PARAM_BACK_BTN_X, PARAM_BTN_Y, PARAM_BTN_W, PARAM_BTN_H)) {
    currentPage = HOME;
    drawHomePage();
    return;
  }
  
  if (isInsideRect(x, y, PARAM_HOME_BTN_X, PARAM_BTN_Y, PARAM_BTN_W, PARAM_BTN_H)) {
    currentPage = WELCOME;
    drawWelcomePage();
    return;
  }
  
  if (isInsideRect(x, y, PARAM_CONFIRM_BTN_X, PARAM_BTN_Y, PARAM_BTN_W, PARAM_BTN_H)) {
    if (currentPage == TEMPERATURE_PAGE && tempSelection > 0) {
      selectedTemp = tempSelection;
      Setpoint_Syringe = selectedTemp;
    } else if (tempSelection >= 0) {
      *targetVar = tempSelection;
    }
    currentPage = HOME;
    drawHomePage();
    return;
  }
  
  int cols = 3;
  int buttonWidth = 120;
  int buttonHeight = 80;
  int spacingX = 20;
  int spacingY = 20;
  int startX = 40;
  int startY = 200;
  
  for (int i = 0; i < numOptions; i++) {
    int col = i % cols;
    int row = i / cols;
    int bx = startX + col * (buttonWidth + spacingX);
    int by = startY + row * (buttonHeight + spacingY);
    
    if (x >= bx && x <= bx + buttonWidth && y >= by && y <= by + buttonHeight) {
      tempSelection = options[i];
      const char* title;
      const char* unit;
      getCurrentPageInfo(&title, &unit);
      drawParameterPage(options, numOptions, title, unit);
      break;
    }
  }
}

void handlePrintConfirmTouch(int x, int y) {
  if (x >= 140 && x <= 340 && y >= 630 && y <= 700) {
    Setpoint_Syringe = selectedTemp;
    heatControlEnabled = true;
    systemReady = false;
    
    currentPage = LOADING_PAGE;
    drawLoadingPage();
    delay(500);
    
    setState(LOAD);
    
    if (!executeSetup(config, effectiveVolume(1), effectiveVolume(2), selectedConc)) {
      drawErrorPage("Setup failed");
      currentPage = ERROR_PAGE;
      return;
    }
    drawLoadingPage();
    delay(500);

    if (!executePrime(config)) {
      drawErrorPage("Prime failed");
      currentPage = ERROR_PAGE;
      return;
    }
    drawLoadingPage();
    delay(500);
    
    currentPage = TEMP_READY;
    tempStableTime = 0;
    systemReady = false;
    drawTempReadyPage();
  }
  
  if (x >= 40 && x <= 160 && y >= 720 && y <= 770) {
    currentPage = LOADING_SYRINGES;
    drawLoadingSyringesPage();
  }
  
  if (x >= 320 && x <= 440 && y >= 720 && y <= 770) {
    currentPage = WELCOME;
    drawWelcomePage();
  }
}

void handleTempReadyTouch(int x, int y) {
  if (x >= 90 && x <= 390 && y >= 600 && y <= 680 && systemReady) {
    currentPage = EXTRUSION_SETUP;
    drawExtrusionSetupPage();
  }
  
  if (x >= 140 && x <= 340 && y >= 700 && y <= 760) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
  }
}

void handleExtrusionSetupTouch(int x, int y) {
  // Volume controls
  if (x >= 50 && x <= 130 && y >= 200 && y <= 270) {
    // Decrease volume
    extrusionVolume -= 0.1;
    if (extrusionVolume < 0.1) extrusionVolume = 0.1;
    extrusionVolume = round(extrusionVolume * 10.0) / 10.0;
    drawExtrusionSetupPage();
    return;
  }
  
  if (x >= 350 && x <= 430 && y >= 200 && y <= 270) {
    // Increase volume
    extrusionVolume += 0.1;
    if (extrusionVolume > 20.0) extrusionVolume = 20.0;  // Max 20mL
    extrusionVolume = round(extrusionVolume * 10.0) / 10.0;
    drawExtrusionSetupPage();
    return;
  }
  
  // Print Time controls
  if (x >= 50 && x <= 130 && y >= 330 && y <= 400) {
    // Decrease time
    printTime -= 1.0;
    if (printTime < 2.0) printTime = 2.0;
    drawExtrusionSetupPage();
    return;
  }
  
  if (x >= 350 && x <= 430 && y >= 330 && y <= 400) {
    // Increase time
    printTime += 1.0;
    if (printTime > 15.0) printTime = 15.0;
    drawExtrusionSetupPage();
    return;
  }
  
  // START button
  if (x >= 90 && x <= 390 && y >= 600 && y <= 680) {
    if (!validateExtrusionOrShowError()) return;
    
    // Validation passed - proceed to print
    Serial.println("=== EXTRUSION VALIDATED ===");
    currentPage = READY_TO_PRINT;
    drawReadyToPrintPage();
    return;
  }
  
  // HOME button
  if (x >= 140 && x <= 340 && y >= 700 && y <= 760) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
    return;
  }
}

void handlePostExtrusionOptionsTouch(int x, int y) {
  // SAME EXTRUSION button
  if (x >= 40 && x <= 160 && y >= 450 && y <= 520) {
    // Go back to READY_TO_PRINT with same settings
    currentPage = READY_TO_PRINT;
    drawReadyToPrintPage();
    return;
  }
  
  // ADJUST PARAMETERS button
  if (x >= 180 && x <= 300 && y >= 450 && y <= 520) {
    // Go to EXTRUSION_SETUP to change volume/time
    currentPage = EXTRUSION_SETUP;
    drawExtrusionSetupPage();
    return;
  }
  
  // FINISH button
  if (x >= 320 && x <= 440 && y >= 450 && y <= 520) {
    Serial.println("FINISH pressed - returning motors to load position");
      pendingMove.arm(LOAD_POSITION, LOAD_POSITION, 3.0,
                      drawCalibrationInProgressPage, onReturnToLoading, goToPostExtrusionOptionsPage,
                      "Failed to return to load position");
      
      // Turn off heat
      heatControlEnabled = false;
      analogWrite(MOSFET_PIN, 0);
    return;
  }
  
  // HOME button
  if (x >= 140 && x <= 340 && y >= 600 && y <= 670) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
    return;
  }
}

void handleRemoveSyringesTouch(int x, int y) {
  // REMOVED button
  if (x >= 90 && x <= 390 && y >= 580 && y <= 680) {
    Serial.println("User confirmed syringes removed");
    currentPage = MOTOR_ZERO_CHECK;
    drawMotorZeroCheckPage();
  }
}

void handleReadyToPrintTouch(int x, int y) {
  if (x >= 90 && x <= 390 && y >= 500 && y <= 620) {
    // Re-validate: syringe contents change after every cycle, and "same
    // extrusion" / cancel paths reach this page without passing setup again
    if (!validateExtrusionOrShowError()) return;

    Setpoint_Syringe = selectedTemp;
    if (!heatControlEnabled) {
      logFault("temperature", "PRINT pressed with heat off: heat re-enabled");
      heatControlEnabled = true;
    }
#ifndef SKIP_TEMP_VALIDATION
    if (!syringesTempReached) {
      tempStableTime = 0;
      systemReady = false;
      currentPage = TEMP_READY;
      drawTempReadyPage();
      return;
    }
#endif

    // Initialize cycle tracking
    cycleStartDispensed1 = config.dispensed1;
    cycleStartDispensed2 = config.dispensed2;
    cycleTargetVol1 = extrusionVolume * config.ratio1;
    cycleTargetVol2 = extrusionVolume * config.ratio2;
    
    isPrinting = true;
    currentPage = PRINTING_PAGE;
    drawPrintingPage();
  }
  
  if (x >= 140 && x <= 340 && y >= 670 && y <= 740) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
  }
}

void handlePrintingTouch(int x, int y) {
  if (x >= 140 && x <= 340 && y >= 600 && y <= 680) {
    isPrinting = false;
    
    tic1.haltAndHold();
    tic2.haltAndHold();
    delay(100);
    
    long stopped_pos1 = tic1.getCurrentPosition();
    long stopped_pos2 = tic2.getCurrentPosition();
    
    arduino_pos1 = stopped_pos1;
    arduino_pos2 = stopped_pos2;
    
    float actualDispensed1 = (config.prime_pos1 - arduino_pos1) / STEPS_PER_ML;
    float actualDispensed2 = (config.prime_pos2 - arduino_pos2) / STEPS_PER_ML;
    
    config.remaining1 = config.syringe_vol1 - actualDispensed1;
    config.remaining2 = config.syringe_vol2 - actualDispensed2;
    config.dispensed1 = actualDispensed1;
    config.dispensed2 = actualDispensed2;
    
    setState(COMPLETE);
    currentPage = READY_TO_PRINT;
    drawReadyToPrintPage();
  }
}

void handleLoadingTouch(int x, int y) {
  if (x >= 140 && x <= 340 && y >= 680 && y <= 760) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
  }
}

void handlePrintDoneTouch(int x, int y) {
  // FINISH button (left)
  if (x >= 40 && x <= 220 && y >= 550 && y <= 630) {
    Serial.println("FINISH pressed from PRINT_DONE - returning to start");
    // Move motors to LOAD_POSITION
      pendingMove.arm(LOAD_POSITION, LOAD_POSITION, 3.0,
                      drawCalibrationInProgressPage, onReturnToLoading, goToPrintDonePage,
                      "Failed to return to load position");
      
      // Turn off heat
      heatControlEnabled = false;
      analogWrite(MOSFET_PIN, 0);
    return;
  }
  
  // HOME button (right)
  if (x >= 260 && x <= 440 && y >= 550 && y <= 630) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
  }
}

void handleErrorTouch(int x, int y) {
  // Original error page HOME button
  if (x >= 165 && x <= 315 && y >= 450 && y <= 520) {
    heatControlEnabled = false;
    analogWrite(MOSFET_PIN, 0);
    currentPage = HOME;
    drawHomePage();
    return;
  }
  
}

void handleValidationErrorTouch(int x, int y) {
  // BACK button (goes back to extrusion setup to adjust volume/time)
  if (x >= 140 && x <= 340 && y >= 680 && y <= 750) {
    currentPage = EXTRUSION_SETUP;
    drawExtrusionSetupPage();
    return;
  }
}

void handleLoadingSyringesTouch(int x, int y) {
  if (x >= 90 && x <= 390 && y >= 580 && y <= 660) {    
    pendingMove.arm(LOAD_POSITION, LOAD_POSITION, 2.0,
                    drawHomingPage, waitingForSyringes, goToLoadingSyringesPage,
                    "Failed to reach loading position");
    
    pendingMove.onProgress();
    currentPage = HOMING_PAGE; 
    return;
  }
  
  if (x >= 40 && x <= 160 && y >= 700 && y <= 770) {
    currentPage = HOME;
    drawHomePage();
  }
  
  if (x >= 320 && x <= 440 && y >= 700 && y <= 770) {
    currentPage = WELCOME;
    drawWelcomePage();
  }
}

void handleWaitingForSyringesTouch(int x, int y) {
  if (x >= 90 && x <= 390 && y >= 600 && y <= 680) {

    // Move motors to the target volume positions
    long target1 = arduino_pos1;
    long target2 = arduino_pos2;
    if (syringeInUse(1)) {
      target1 = volumeToPosition(selectedVol1);
    }
    if (syringeInUse(2)) {
      target2 = volumeToPosition(selectedVol2);
    }
    
    pendingMove.arm(target1, target2, 2.0,
                    drawHomingPage, goToPrintConfirmPage, goToWaitingForSyringesPage,
                    "Failed to reach volume position");
    
    pendingMove.onProgress();
    currentPage = HOMING_PAGE;
    return;    
  }
  
  if (x >= 170 && x <= 310 && y >= 710 && y <= 770) {
    currentPage = HOME;
    drawHomePage();
  }
}
#endif // UI_SYSTEM_H
