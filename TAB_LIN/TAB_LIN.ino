/*
 * ============================================================================
 *  QR_CODER  -  panel sterowania drukarka 3D (Marlin) na M5Stack Tab5
 * ============================================================================
 *  Plyta:        M5Stack -> M5Tab5 (Arduino IDE)
 *  Biblioteki:   M5Unified, M5GFX, EspUsbHost
 *  Polaczenie:   port USB-A Tab5 (host USB) -> kabel USB -> drukarka (Marlin)
 *
 *  Ekrany (dolny pasek nawigacji):
 *    PRINT   - temperatury (nastawiona/aktualna), pliki z karty SD drukarki,
 *              start / pauza / przerwanie druku
 *    MOVE    - ruch osi X/Y/Z, bazowanie (G28), wybor kroku
 *    CONFIG  - wybor predkosci portu szeregowego drukarki (baud)
 *    CONSOLE - reczne wpisywanie komend G-code i podglad odpowiedzi
 *
 *  Zasada dzialania w skrocie:
 *    - callbacki USB tylko ustawiaja flagi (newDevice / lostDevice),
 *    - loop() zajmuje sie: zdarzeniami USB, odbiorem danych z drukarki,
 *      cyklicznymi zapytaniami (M105, M27) i obsluga biezacego ekranu,
 *    - kazdy ekran ma funkcje runXxxScreen(): rysuje sie raz
 *      (screenInitialized == false), potem obsluguje dotyk i odswieza
 *      tylko to, co sie zmienilo (flagi *Dirty).
 *
 *  Wszystkie teksty na ekranie sa ASCII (domyslna czcionka nie ma polskich
 *  znakow). Pelna dokumentacja: patrz osobny dokument "QR_CODER - dokumentacja".
 * ============================================================================
 */

#include <M5Unified.h>
#include <M5GFX.h>
#include "EspUsbHost.h"

// Sposob wlaczenia 5 V na porcie USB-A:
//   1 = M5.Power.setUsbOutput(true)
//   2 = ekspander I/O, pin P3 (USB5V_EN)
// Jesli drukarka sie nie wykrywa, zmien na druga wartosc.
#define USB_POWER_MODE 2

// ============================================================================
//  OBIEKTY USB
// ============================================================================
EspUsbHost usb;                       // host USB (port USB-A)
EspUsbHostCdcSerial printer(usb);     // wirtualny port szeregowy do drukarki
                                      // (TO rozmawia z drukarka, nie "Serial")

// ============================================================================
//  STAN POLACZENIA USB
// ============================================================================
volatile bool newDevice = false;      // ustawiane w callbacku: podlaczono urzadzenie
volatile bool lostDevice = false;     // ustawiane w callbacku: odlaczono urzadzenie
volatile uint16_t devVid = 0, devPid = 0;   // VID/PID ostatnio podlaczonego urzadzenia
int deviceCount = 0;                  // ile urzadzen jest teraz podlaczonych
bool usbReady = false;                // wynik usb.begin()

bool printerOpen = false;             // czy port drukarki zostal otwarty (printer.begin)
uint32_t printerOpenedAt = 0;         // millis() w chwili otwarcia; plyta sie wtedy resetuje

char usbStatusText[64] = "";          // tekst statusu USB pokazywany na ekranie PRINT
uint16_t usbStatusColor = TFT_WHITE;  // jego kolor
bool usbStatusDirty = true;           // true = trzeba przerysowac status USB

// ============================================================================
//  TEMPERATURY
// ============================================================================
int sliderVal = 0;                    // nastawa ekstrudera z suwaka (0..300)
int sliderVal2 = 0;                   // nastawa stolu z suwaka (0..100)

float extActual = 0, extTargetRep = 0;   // ekstruder: aktualna / cel zgloszony przez drukarke
float bedActual = 0, bedTargetRep = 0;   // stol:      aktualna / cel zgloszony przez drukarke
bool tempValid = false;               // true po pierwszej odpowiedzi na M105
bool tempDirty = false;               // true = zmienila sie temperatura, przerysuj suwaki

// ============================================================================
//  DRUK Z KARTY SD DRUKARKI
// ============================================================================
enum SdState { SD_IDLE, SD_PRINTING, SD_PAUSED };
SdState sdState = SD_IDLE;            // stan druku widziany przez program
int sdProgress = 0;                   // postep 0..100 (z M27)
uint32_t sdStartedAt = 0;             // kiedy wystartowano/wznowiono (ochrona przed falszywym "Not SD printing")

const int MAX_FILES = 40;             // maks. liczba plikow na liscie
String sdFiles[MAX_FILES];            // nazwy plikow z M20
int sdFileCount = 0;                  // ile plikow na liscie
int sdScroll = 0;                     // indeks pierwszego widocznego pliku
int sdSelected = -1;                  // zaznaczony plik (-1 = brak)
bool sdListing = false;               // true miedzy "Begin file list" a "End file list"

bool fileListDirty = false;           // true = przerysuj liste plikow
bool printDirty = false;              // true = przerysuj panel druku (status, pasek, PAUSE/ABORT)
uint32_t abortArmedAt = 0;            // kiedy nacisnieto ABORT 1. raz (0 = nie uzbrojony)

// ============================================================================
//  "CICHE" ZAPYTANIA (odpowiedzi nie trafiaja do konsoli)
// ============================================================================
int quietLines = 0;                   // ile kolejnych linii z drukarki ukryc w konsoli
uint32_t lastQuietAdd = 0;            // kiedy ostatnio zwiekszono quietLines
uint32_t lastTempPoll = 0;            // kiedy ostatnio wyslano M105
uint32_t lastSdPoll = 0;              // kiedy ostatnio wyslano M27

// ============================================================================
//  EKRANY
// ============================================================================
enum ScreenState {
  SCREEN_TEST,        // ekran startowy (kolorowe pasy + nazwa)
  SCREEN_MAIN,        // ekran "PRINT"
  SCREEN_MOVE,
  SCREEN_CONFIG,
  SCREEN_CONSOLE
};

ScreenState currentScreen = SCREEN_TEST;
bool screenInitialized = false;       // false = ekran trzeba narysowac od nowa

// ---------- predkosc portu drukarki ----------
const int BAUD_RATE_COUNT = 6;
const uint32_t baudRates[] = {9600, 19200, 38400, 57600, 115200, 250000};
int baudRateIndex = 4;                // 115200; domyslny Marlin to czesto 250000 -> sprawdz w CONFIG

// ---------- konsola ----------
const int CON_LINES = 9;              // ile linii miesci okno konsoli
const int CON_MAX_INPUT = 40;         // maks. dlugosc wpisywanej komendy
char consoleCommand[48] = "";         // komenda wpisywana na klawiaturze ekranowej
String consoleLines[CON_LINES];       // bufor ostatnich linii konsoli
int consoleLineCount = 0;
bool consoleDirty = false;            // true = przyszla nowa linia, przerysuj konsole

// ---------- bufor odbioru z drukarki ----------
char rxBuf[160];                      // skladanie linii znak po znaku
int rxLen = 0;

// ---------- klawiatura konsoli ----------
const char* KEYS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-.";

// ---------- ruch osi ----------
int moveStep = 10;                    // krok ruchu w mm (1 / 10 / 50)

// ============================================================================
//  UKLAD EKRANU (1280x720 po setRotation(3))
// ============================================================================
// --- dolny pasek nawigacji (wspolny) ---
const int NAV_Y = 650;
const int NAV_H = 70;

// --- PRINT: lewa kolumna (statusy + temperatury) ---
const int LEFT_W = 630;               // szerokosc obszaru statusow
const int USB_STATUS_Y = 8;
const int ACTION_STATUS_Y = 48;
const int SLIDER_W = 600;
const int SLIDER_HANDLE_W = 24;       // szerokosc uchwytu suwaka
const int SLIDER1_X = 20, SLIDER1_Y = 165;   // suwak ekstrudera
const int BUTTON1_X = 20, BUTTON1_Y = 256;   // APPLY E1
const int SLIDER2_X = 20, SLIDER2_Y = 430;   // suwak stolu
const int BUTTON2_X = 20, BUTTON2_Y = 521;   // APPLY BED
const int APPLY_W = 240, APPLY_H = 70;

// --- PRINT: prawa kolumna (pliki SD + druk) ---
const int FL_X = 660;                 // lewa krawedz prawej kolumny
const int FL_W = 600;                 // szerokosc prawej kolumny
const int FL_TOP_Y = 10;              // rzad przyciskow LIST / UP / DN
const int FL_TOP_H = 56;
const int FL_Y0 = 80;                 // pierwszy wiersz listy plikow
const int FL_RH = 52;                 // wysokosc wiersza
const int FL_ROWS = 9;                // ile wierszy widac naraz
const int PRINFO_Y = 455;             // napis IDLE/PRINTING + procent
const int BAR_Y = 495;                // pasek postepu
const int BAR_H = 22;
const int ACT_Y = 555;                // rzad przyciskow START / PAUSE / ABORT
const int ACT_H = 70;

// --- CONSOLE ---
const int CON_BOX_Y = 8;              // okno z liniami
const int CON_BOX_H = 300;
const int CON_LINE_PITCH = 32;        // odstep miedzy liniami
const int CON_IN_Y = 316;             // pole wpisywania
const int CON_IN_H = 50;
const int CON_IN_W = 760;
const int CON_BTN_Y = 316;            // przyciski M105 / BACK / SPACE / SEND
const int CON_BTN_H = 50;
const int CON_BTN_W = 110;
const int KEY_Y0 = 376;               // pierwszy rzad klawiatury
const int KEY_W = 116, KEY_H = 56, KEY_GAP = 8, KEY_COLS = 10;

// ============================================================================
//  KONSOLA: bufor linii
// ============================================================================
/** Dopisuje linie do bufora konsoli (obcina do 95 znakow, przesuwa stare w gore). */
void appendConsoleLine(const String& lineIn) {
  String line = lineIn;
  if (line.length() > 95) line = line.substring(0, 95);
  if (consoleLineCount < CON_LINES) {
    consoleLines[consoleLineCount++] = line;
  } else {
    for (int i = 1; i < CON_LINES; i++) consoleLines[i - 1] = consoleLines[i];
    consoleLines[CON_LINES - 1] = line;
  }
}

// ============================================================================
//  DRUKARKA: wysylanie
// ============================================================================
/** true, gdy port jest otwarty i minely 2 s od otwarcia (plyta Marlin sie resetuje). */
bool printerReady() {
  return printerOpen && (millis() - printerOpenedAt >= 2000);
}

/**
 * Wysyla jedna linie G-code zakonczona '\n' (Marlin czyta do konca linii).
 * Wpis "> komenda" trafia do konsoli. Zwraca false, gdy drukarka nie jest gotowa.
 */
bool sendLine(const char* s) {
  if (!printerReady()) {
    appendConsoleLine("! printer not ready");
    return false;
  }
  printer.print(s);
  printer.print('\n');
  Serial.printf("> %s\n", s);
  appendConsoleLine(String("> ") + s);
  return true;
}

/**
 * Zapytanie "ciche": wysyla komende, ale odpowiedz (expectedLines linii)
 * nie trafi do konsoli. Uzywane przez M105 (1 linia) i M27 (2 linie).
 */
bool sendQuiet(const char* s, int expectedLines) {
  if (!printerReady()) return false;
  printer.print(s);
  printer.print('\n');
  quietLines = min(quietLines + expectedLines, 8);
  lastQuietAdd = millis();
  return true;
}

// ============================================================================
//  DRUKARKA: odbior i parsowanie odpowiedzi
// ============================================================================
/**
 * Szuka w linii temperatur: "ok T:210.00 /210.00 B:60.00 /60.00 @:64 B@:0".
 * Aktualizuje extActual/extTargetRep/bedActual/bedTargetRep i ustawia tempDirty
 * tylko wtedy, gdy zmienila sie wartosc calkowita (zeby nie migalo).
 */
bool parseTemps(const char* line) {
  int oE = (int)(extActual + 0.5f), oEt = (int)(extTargetRep + 0.5f);
  int oB = (int)(bedActual + 0.5f), oBt = (int)(bedTargetRep + 0.5f);
  bool found = false;

  const char* p = strstr(line, "T:");
  if (p && (p == line || *(p - 1) == ' ')) {
    float a = 0, tg = extTargetRep;
    int n = sscanf(p, "T:%f /%f", &a, &tg);
    if (n >= 1) {
      extActual = a;
      if (n == 2) extTargetRep = tg;
      found = true;
    }
  }
  const char* q = strstr(line, "B:");
  if (q && (q == line || *(q - 1) == ' ')) {
    float a = 0, tg = bedTargetRep;
    int n = sscanf(q, "B:%f /%f", &a, &tg);
    if (n >= 1) {
      bedActual = a;
      if (n == 2) bedTargetRep = tg;
      found = true;
    }
  }

  if (found) {
    bool wasValid = tempValid;
    tempValid = true;
    if (!wasValid ||
        oE != (int)(extActual + 0.5f) || oEt != (int)(extTargetRep + 0.5f) ||
        oB != (int)(bedActual + 0.5f) || oBt != (int)(bedTargetRep + 0.5f)) {
      tempDirty = true;
    }
  }
  return found;
}

/**
 * Obsluga jednej kompletnej linii z drukarki:
 *   1. lista plikow (Begin/End file list) -> sdFiles[]
 *   2. temperatury (parseTemps)
 *   3. postep druku (SD printing byte a/b, Not SD printing, Done printing file)
 *   4. reszta (lub wszystko, jesli nie jest "cicha") -> konsola
 */
void handleLine(const char* line) {
  String s(line);

  // --- lista plikow z M20 ---
  if (s.startsWith("Begin file list")) {
    sdListing = true;
    sdFileCount = 0;
    sdScroll = 0;
    sdSelected = -1;
    return;
  }
  if (s.startsWith("End file list")) {
    sdListing = false;
    fileListDirty = true;
    appendConsoleLine(String("SD: ") + sdFileCount + " files");
    consoleDirty = true;
    return;
  }
  if (sdListing) {
    if (s.endsWith("/")) return;                  // katalog - pomijamy
    int sp = s.lastIndexOf(' ');                  // format: "NAZWA.GCO 12345"
    String name = (sp > 0) ? s.substring(0, sp) : s;
    if (sdFileCount < MAX_FILES) sdFiles[sdFileCount++] = name;
    return;
  }

  // --- temperatury ---
  parseTemps(line);

  // --- postep druku z SD ---
  if (s.startsWith("SD printing byte")) {
    unsigned long a = 0, b = 0;
    if (sscanf(line, "SD printing byte %lu/%lu", &a, &b) == 2 && b > 0) {
      sdProgress = (int)((uint64_t)a * 100ULL / b);
    }
    if (sdState == SD_IDLE) sdState = SD_PRINTING;   // druk zaczety np. z LCD drukarki
    printDirty = true;
  } else if (s.startsWith("Not SD printing")) {
    // w pauzie Marlin tez tak odpowiada, wiec konczymy tylko stan PRINTING
    if (sdState == SD_PRINTING && millis() - sdStartedAt > 5000) {
      sdState = SD_IDLE;
      printDirty = true;
    }
  } else if (s.indexOf("Done printing file") >= 0) {
    sdState = SD_IDLE;
    sdProgress = 100;
    printDirty = true;
  }

  // --- konsola ---
  if (quietLines > 0) {                           // odpowiedz na zapytanie ciche
    quietLines--;
    return;
  }
  appendConsoleLine(s);
  consoleDirty = true;
}

void drawConsole();   // deklaracja (definicja nizej)

/** Czyta bajty z drukarki, sklada linie (konczone '\n') i przekazuje do handleLine(). */
void pollPrinter() {
  if (!printerOpen) return;
  while (printer.available()) {
    char c = printer.read();
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxLen > 0) {
        Serial.printf("< %s\n", rxBuf);
        handleLine(rxBuf);
      }
      rxLen = 0;
    } else if (c != '\r' && rxLen < (int)sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
  if (consoleDirty) {
    consoleDirty = false;
    if (currentScreen == SCREEN_CONSOLE && screenInitialized) drawConsole();
  }
}

/** Cykliczne zapytania: M105 co 2 s (temperatury), M27 co 3 s (tylko podczas druku). */
void pollTimers() {
  if (quietLines > 0 && millis() - lastQuietAdd > 4000) quietLines = 0;   // zabezpieczenie
  if (!printerReady()) return;

  uint32_t now = millis();
  if (now - lastTempPoll >= 2000) {
    lastTempPoll = now;
    sendQuiet("M105", 1);
  }
  if (sdState != SD_IDLE && now - lastSdPoll >= 3000) {
    lastSdPoll = now;
    sendQuiet("M27", 2);
  }
}

/** Przetwarza flagi z callbackow USB: otwiera port po podlaczeniu, sprzata po odlaczeniu. */
void handleUsbEvents() {
  if (newDevice) {
    newDevice = false;
    deviceCount++;
    printer.begin(baudRates[baudRateIndex]);
    printerOpen = true;
    printerOpenedAt = millis();
    quietLines = 0;
    snprintf(usbStatusText, sizeof(usbStatusText),
             "USB CONNECTED: VID:%04X PID:%04X", devVid, devPid);
    usbStatusColor = TFT_GREEN;
    usbStatusDirty = true;
  }
  if (lostDevice) {
    lostDevice = false;
    deviceCount = max(0, deviceCount - 1);
    if (deviceCount == 0) {
      printerOpen = false;
      tempValid = false;
      tempDirty = true;
      sdState = SD_IDLE;
      printDirty = true;
    }
    snprintf(usbStatusText, sizeof(usbStatusText), "USB DISCONNECTED");
    usbStatusColor = TFT_RED;
    usbStatusDirty = true;
  }
}

// ============================================================================
//  RYSOWANIE: elementy wspolne
// ============================================================================
/**
 * Suwak z etykieta "<nazwa>: nastawiona/aktualna    C".
 * Po aktualnej temperaturze sa 4 spacje (zeby liczby i jednostka sie nie zlewaly).
 * Pod suwakiem szary napis "printer target" - cel zgloszony przez drukarke.
 */
void drawSlider(int x, int y, int w, int val, int minVal, int maxVal,
                const char* label, float actual, float reported) {
  M5.Display.fillRect(x, y - 58, w, 130, TFT_BLACK);

  char act[8];
  if (tempValid) snprintf(act, sizeof(act), "%d", (int)(actual + 0.5f));
  else strcpy(act, "--");

  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(4);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(x, y - 52);
  M5.Display.printf("%s: %d/%s    C", label, val, act);   // nastawiona/aktualna + 4 spacje

  const int handleH = 44;
  int activeWidth = map(val, minVal, maxVal, 0, w - SLIDER_HANDLE_W);
  activeWidth = constrain(activeWidth, 0, w - SLIDER_HANDLE_W);

  M5.Display.fillRect(x, y + 14, w, 16, TFT_DARKGREY);          // tor
  M5.Display.fillRect(x, y + 14, activeWidth, 16, TFT_RED);     // wypelnienie
  int handleX = x + activeWidth;
  M5.Display.fillRect(handleX, y, SLIDER_HANDLE_W, handleH, TFT_RED);
  M5.Display.drawRect(handleX, y, SLIDER_HANDLE_W, handleH, TFT_WHITE);

  if (tempValid) {
    M5.Display.setTextSize(2);
    M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
    M5.Display.setCursor(x, y + 52);
    M5.Display.printf("printer target: %d", (int)(reported + 0.5f));
  }
}

void drawExtSlider() {
  drawSlider(SLIDER1_X, SLIDER1_Y, SLIDER_W, sliderVal, 0, 300, "E1 temp", extActual, extTargetRep);
}
void drawBedSlider() {
  drawSlider(SLIDER2_X, SLIDER2_Y, SLIDER_W, sliderVal2, 0, 100, "Bed temp", bedActual, bedTargetRep);
}

/** Przycisk z ramka i wysrodkowanym napisem (isPressed = czerwone tlo). */
void drawButton(int x, int y, int w, int h, const char* text, bool isPressed) {
  uint16_t bgColor = isPressed ? TFT_RED : TFT_BLACK;

  M5.Display.fillRect(x, y, w, h, bgColor);
  M5.Display.drawRect(x, y, w, h, TFT_WHITE);

  M5.Display.setTextSize(3);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE, bgColor);
  M5.Display.drawString(text, x + w / 2, y + h / 2);
  M5.Display.setTextDatum(top_left);
}

/** Linia komunikatu o ostatniej akcji (PRINT, lewa kolumna, pod statusem USB). */
void drawActionStatus(const char* text, uint16_t color) {
  M5.Display.fillRect(10, ACTION_STATUS_Y - 2, LEFT_W, 30, TFT_BLACK);
  M5.Display.setCursor(10, ACTION_STATUS_Y);
  M5.Display.setTextSize(2);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextColor(color, TFT_BLACK);
  M5.Display.print(text);
}

/** Linia statusu USB (PRINT, lewa kolumna, na samej gorze). */
void drawUsbStatus(const char* text, uint16_t color) {
  M5.Display.fillRect(10, USB_STATUS_Y - 2, LEFT_W, 36, TFT_BLACK);
  M5.Display.setCursor(10, USB_STATUS_Y);
  M5.Display.setTextSize(3);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextColor(color, TFT_BLACK);
  M5.Display.print(text);
}

/** Przelacza ekran (przy nastepnym obiegu loop() zostanie narysowany od nowa). */
void switchScreen(ScreenState nextScreen) {
  if (currentScreen != nextScreen) {
    currentScreen = nextScreen;
    screenInitialized = false;
  }
}

/** Rysuje dolny pasek nawigacji: PRINT / MOVE / CONFIG / CONSOLE. */
void drawBottomNav(ScreenState active) {
  const char* labels[] = {"PRINT", "MOVE", "CONFIG", "CONSOLE"};
  ScreenState screens[] = {SCREEN_MAIN, SCREEN_MOVE, SCREEN_CONFIG, SCREEN_CONSOLE};
  int w = M5.Display.width();
  int buttonW = w / 4;

  M5.Display.fillRect(0, NAV_Y, w, NAV_H, TFT_BLACK);
  M5.Display.drawLine(0, NAV_Y - 2, w, NAV_Y - 2, TFT_WHITE);

  for (int i = 0; i < 4; i++) {
    int x = i * buttonW;
    bool selected = active == screens[i];
    M5.Display.fillRect(x + 2, NAV_Y + 4, buttonW - 4, NAV_H - 8, selected ? TFT_RED : TFT_BLACK);
    M5.Display.drawRect(x + 2, NAV_Y + 4, buttonW - 4, NAV_H - 8, TFT_WHITE);
    M5.Display.setTextDatum(middle_center);
    M5.Display.setTextSize(3);
    M5.Display.setTextColor(TFT_WHITE, selected ? TFT_RED : TFT_BLACK);
    M5.Display.drawString(labels[i], x + buttonW / 2, NAV_Y + NAV_H / 2);
  }
  M5.Display.setTextDatum(top_left);
}

/** Jesli dotkniecie trafilo w pasek nawigacji - zmienia ekran i zwraca true. */
bool handleBottomNav(int tx, int ty) {
  if (ty < NAV_Y || ty >= NAV_Y + NAV_H) return false;
  int w = M5.Display.width();
  int buttonW = w / 4;
  int index = constrain(tx / buttonW, 0, 3);
  ScreenState screens[] = {SCREEN_MAIN, SCREEN_MOVE, SCREEN_CONFIG, SCREEN_CONSOLE};
  switchScreen(screens[index]);
  return true;
}

// ============================================================================
//  EKRAN STARTOWY
// ============================================================================
/** Kolorowe pasy + napis; dotkniecie przechodzi do ekranu PRINT. */
void runTestScreen() {
  if (!screenInitialized) {
    int w = M5.Display.width();
    int h = M5.Display.height();

    int quarterW = w / 4;
    M5.Display.fillRect(0,            0, quarterW,           h, TFT_RED);
    M5.Display.fillRect(quarterW,     0, quarterW,           h, TFT_GREEN);
    M5.Display.fillRect(quarterW * 2, 0, quarterW,           h, TFT_BLUE);
    M5.Display.fillRect(quarterW * 3, 0, w - quarterW * 3,   h, TFT_WHITE);

    int boxW = min(w - 40, 877);
    int boxH = 220;
    int boxX = (w - boxW) / 2;
    int boxY = (h - boxH) / 2;

    M5.Display.fillRect(boxX, boxY, boxW, boxH, TFT_BLACK);
    M5.Display.drawRect(boxX, boxY, boxW, boxH, TFT_WHITE);

    M5.Display.setTextDatum(middle_center);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(12);
    M5.Display.drawString("TAP-LIN", w / 2, h / 2);
    M5.Display.setTextDatum(top_left);

    screenInitialized = true;
  }

  auto t = M5.Touch.getDetail();
  if (t.wasPressed()) {
    switchScreen(SCREEN_MAIN);
  }
}

// ============================================================================
//  EKRAN PRINT
//  Lewa kolumna:  status USB, komunikat akcji, suwaki E1 i BED z APPLY
//  Prawa kolumna: LIST/UP/DN, lista plikow SD, status druku + pasek, START/PAUSE/ABORT
// ============================================================================
/** Rysuje widoczny fragment listy plikow (FL_ROWS wierszy od sdScroll) i licznik "a-b / n". */
void drawFileList() {
  M5.Display.fillRect(FL_X, FL_Y0 - 4, FL_W, FL_ROWS * FL_RH + 8, TFT_BLACK);
  M5.Display.fillRect(1040, FL_TOP_Y, 220, FL_TOP_H, TFT_BLACK);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(2);

  if (sdFileCount == 0) {
    M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
    M5.Display.setCursor(FL_X + 10, FL_Y0 + 14);
    M5.Display.print("No files. Press LIST.");
    return;
  }

  for (int i = 0; i < FL_ROWS; i++) {
    int idx = sdScroll + i;
    if (idx >= sdFileCount) break;
    int y = FL_Y0 + i * FL_RH;
    bool sel = (idx == sdSelected);
    uint16_t bg = sel ? TFT_RED : TFT_BLACK;
    M5.Display.fillRect(FL_X, y, FL_W, FL_RH - 4, bg);
    M5.Display.drawRect(FL_X, y, FL_W, FL_RH - 4, TFT_DARKGREY);
    M5.Display.setTextColor(TFT_WHITE, bg);
    M5.Display.setCursor(FL_X + 10, y + 16);
    String n = sdFiles[idx];
    if (n.length() > 46) n = n.substring(0, 46);
    M5.Display.print(n);
  }

  int last = min(sdScroll + FL_ROWS, sdFileCount);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(1040, FL_TOP_Y + 20);
  M5.Display.printf("%d-%d / %d", sdScroll + 1, last, sdFileCount);
}

/** Rysuje status druku (IDLE/PRINTING/PAUSED + %), pasek postepu oraz przyciski PAUSE/RESUME i ABORT/CONFIRM?. */
void drawPrintInfo() {
  M5.Display.fillRect(FL_X, PRINFO_Y - 5, FL_W, 70, TFT_BLACK);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(3);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(FL_X, PRINFO_Y);

  //M5.Display.printf("%s %d%%", sdState == SD_PAUSED ? "PAUSED" : "PRINTING", sdProgress);
 

  drawButton(860, ACT_Y, 190, ACT_H, sdState == SD_PAUSED ? "RESUME" : "PAUSE", false);
  bool armed = abortArmedAt != 0 && millis() - abortArmedAt < 3000;
  drawButton(1060, ACT_Y, 200, ACT_H, armed ? "CONFIRM?" : "ABORT", armed);
}

/** Wysyla zmiane nastawy temperatury po nacisnieciu APPLY; pokazuje wynik w statusie akcji. */
void applyTemp(const char* gcodeName, int value, const char* shortName) {
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "%s S%d", gcodeName, value);
  if (sendLine(cmd)) {
    char msg[48];
    snprintf(msg, sizeof(msg), "%s SENT: %s", shortName, cmd);
    drawActionStatus(msg, TFT_GREEN);
  } else {
    drawActionStatus(deviceCount > 0 ? "Printer resetting, wait 2 s" : "No USB device!", TFT_RED);
  }
}

void runMainScreen() {
  // ---------- pierwsze rysowanie ----------
  if (!screenInitialized) {
    M5.Display.fillScreen(TFT_BLACK);

    // lewa kolumna
    drawExtSlider();
    drawButton(BUTTON1_X, BUTTON1_Y, APPLY_W, APPLY_H, "APPLY E1", false);
    drawButton(BUTTON1_X, BUTTON1_Y, APPLY_W, APPLY_H, "APPLY E1", false);
    drawBedSlider();
    drawButton(BUTTON2_X, BUTTON2_Y, APPLY_W, APPLY_H, "APPLY BED", false);
    drawActionStatus("", TFT_BLACK);
    usbStatusDirty = true;

    // prawa kolumna
    drawButton(FL_X, FL_TOP_Y, 150, FL_TOP_H, "LIST", false);
    drawButton(820, FL_TOP_Y, 100, FL_TOP_H, "UP", false);
    drawButton(930, FL_TOP_Y, 100, FL_TOP_H, "DN", false);
    drawButton(FL_X, ACT_Y, 190, ACT_H, "START", false);
    drawFileList();
    drawPrintInfo();

    drawBottomNav(SCREEN_MAIN);
    screenInitialized = true;
  }

  // ---------- odswiezanie zmienionych elementow ----------
  if (usbStatusDirty) {
    usbStatusDirty = false;
    if (usbStatusText[0] != '\0') {
      drawUsbStatus(usbStatusText, usbStatusColor);
    } else if (usbReady) {
      drawUsbStatus("<--READY TO PLUG", TFT_WHITE);
    } else {
      drawUsbStatus("X--USB_ERROR DON'T PLUG", TFT_RED);
    }
  }
  if (tempDirty) {
    tempDirty = false;
    drawExtSlider();
    drawBedSlider();
  }
  if (fileListDirty) {
    fileListDirty = false;
    drawFileList();
  }
  if (abortArmedAt != 0 && millis() - abortArmedAt >= 3000) {   // uzbrojenie ABORT wygaslo
    abortArmedAt = 0;
    printDirty = true;
  }
  if (printDirty) {
    printDirty = false;
    drawPrintInfo();
  }

  // ---------- dotyk ----------
  auto t = M5.Touch.getDetail();

  if (t.wasPressed() && handleBottomNav(t.x, t.y)) return;

  // suwaki (przeciaganie)
  if (t.isPressed() || t.isHolding()) {
    if (t.x >= SLIDER1_X - 20 && t.x <= SLIDER1_X + SLIDER_W + 20 &&
        t.y >= SLIDER1_Y - 35 && t.y <= SLIDER1_Y + 75) {
      int newVal = map(t.x, SLIDER1_X, SLIDER1_X + SLIDER_W - SLIDER_HANDLE_W, 0, 300);
      newVal = constrain(newVal, 0, 300);
      if (newVal != sliderVal) {
        sliderVal = newVal;
        drawExtSlider();
      }
    }
    if (t.x >= SLIDER2_X - 20 && t.x <= SLIDER2_X + SLIDER_W + 20 &&
        t.y >= SLIDER2_Y - 35 && t.y <= SLIDER2_Y + 75) {
      int newVal2 = map(t.x, SLIDER2_X, SLIDER2_X + SLIDER_W - SLIDER_HANDLE_W, 0, 100);
      newVal2 = constrain(newVal2, 0, 100);
      if (newVal2 != sliderVal2) {
        sliderVal2 = newVal2;
        drawBedSlider();
      }
    }
  }

  if (!t.wasPressed()) return;     // ponizej tylko pojedyncze "klikniecia"

  // APPLY E1 (M104) / APPLY BED (M140)
  if (t.x >= BUTTON1_X && t.x <= BUTTON1_X + APPLY_W &&
      t.y >= BUTTON1_Y && t.y <= BUTTON1_Y + APPLY_H) {
    drawButton(BUTTON1_X, BUTTON1_Y, APPLY_W, APPLY_H, "APPLY E1", true);
    delay(100);
    drawButton(BUTTON1_X, BUTTON1_Y, APPLY_W, APPLY_H, "APPLY E1", false);
    applyTemp("M104", sliderVal, "E1");
  }
  if (t.x >= BUTTON2_X && t.x <= BUTTON2_X + APPLY_W &&
      t.y >= BUTTON2_Y && t.y <= BUTTON2_Y + APPLY_H) {
    drawButton(BUTTON2_X, BUTTON2_Y, APPLY_W, APPLY_H, "APPLY BED", true);
    delay(100);
    drawButton(BUTTON2_X, BUTTON2_Y, APPLY_W, APPLY_H, "APPLY BED", false);
    applyTemp("M140", sliderVal2, "BED");
  }

  // LIST: M21 (zamontuj karte) + M20 (lista plikow)
  if (t.x >= FL_X && t.x <= FL_X + 150 && t.y >= FL_TOP_Y && t.y <= FL_TOP_Y + FL_TOP_H) {
    if (sendLine("M21") && sendLine("M20")) {
      drawActionStatus("Reading SD card...", TFT_WHITE);
    } else {
      drawActionStatus(deviceCount > 0 ? "Printer resetting, wait 2 s" : "No USB device!", TFT_RED);
    }
  }

  // UP / DN (przewijanie o strone)
  if (t.x >= 820 && t.x <= 920 && t.y >= FL_TOP_Y && t.y <= FL_TOP_Y + FL_TOP_H) {
    if (sdScroll > 0) { sdScroll = max(0, sdScroll - FL_ROWS); drawFileList(); }
  }
  if (t.x >= 930 && t.x <= 1030 && t.y >= FL_TOP_Y && t.y <= FL_TOP_Y + FL_TOP_H) {
    if (sdScroll + FL_ROWS < sdFileCount) { sdScroll += FL_ROWS; drawFileList(); }
  }

  // wybor pliku z listy
  if (t.x >= FL_X && t.x <= FL_X + FL_W && t.y >= FL_Y0 && t.y < FL_Y0 + FL_ROWS * FL_RH) {
    int idx = sdScroll + (t.y - FL_Y0) / FL_RH;
    if (idx < sdFileCount) {
      sdSelected = idx;
      drawFileList();
    }
  }

  // START: M23 <plik> + M24
  if (t.x >= FL_X && t.x <= FL_X + 190 && t.y >= ACT_Y && t.y <= ACT_Y + ACT_H) {
    if (sdSelected < 0) {
      drawActionStatus("Select a file first", TFT_RED);
    } else if (sdState != SD_IDLE) {
      drawActionStatus("Already printing", TFT_RED);
    } else {
      char cmd[96];
      snprintf(cmd, sizeof(cmd), "M23 %s", sdFiles[sdSelected].c_str());
      if (sendLine(cmd) && sendLine("M24")) {
        sdState = SD_PRINTING;
        sdProgress = 0;
        sdStartedAt = millis();
        lastSdPoll = millis();
        printDirty = true;
        char msg[64];
        snprintf(msg, sizeof(msg), "START: %.45s", sdFiles[sdSelected].c_str());
        drawActionStatus(msg, TFT_GREEN);
      } else {
        drawActionStatus("Printer not ready", TFT_RED);
      }
    }
  }

  // PAUSE / RESUME: M25 / M24
  if (t.x >= 860 && t.x <= 1050 && t.y >= ACT_Y && t.y <= ACT_Y + ACT_H) {
    if (sdState == SD_PRINTING) {
      if (sendLine("M25")) {
        sdState = SD_PAUSED;
        printDirty = true;
        drawActionStatus("PAUSED", TFT_YELLOW);
      }
    } else if (sdState == SD_PAUSED) {
      if (sendLine("M24")) {
        sdState = SD_PRINTING;
        sdStartedAt = millis();
        printDirty = true;
        drawActionStatus("RESUMED", TFT_GREEN);
      }
    } else {
      drawActionStatus("Not printing", TFT_RED);
    }
  }

  // ABORT: M524 (dwa dotkniecia w ciagu 3 s)
  if (t.x >= 1060 && t.x <= 1260 && t.y >= ACT_Y && t.y <= ACT_Y + ACT_H) {
    bool armed = abortArmedAt != 0 && millis() - abortArmedAt < 3000;
    if (!armed) {
      abortArmedAt = millis();
      printDirty = true;
    } else {
      abortArmedAt = 0;
      if (sendLine("M524")) {
        sdState = SD_IDLE;
        sdProgress = 0;
        drawActionStatus("ABORTED (heaters stay ON!)", TFT_ORANGE);
      }
      printDirty = true;
    }
  }
}

// ============================================================================
//  EKRAN MOVE
// ============================================================================
/**
 * Ruch o moveStep mm po osi: G91 (wzgledny) -> G1 <os><+/-krok> F3000 -> G90 (bezwzgledny).
 * Kazda linia wysylana osobno.
 */
void sendMoveCommand(const char* axis, int direction) {
  char cmd[40];
  snprintf(cmd, sizeof(cmd), "G1 %s%d F3000", axis, direction * moveStep);
  sendLine("G91");
  sendLine(cmd);
  sendLine("G90");
}

/** Rysuje napis "Step: N mm" i trzy przyciski kroku (1/10/50 mm). */
void drawStepInfo() {
  M5.Display.fillRect(0, 320, M5.Display.width(), 120, TFT_BLACK);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(3);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(40, 330);
  M5.Display.printf("Step: %d mm", moveStep);

  const char* steps[] = {"1 mm", "10 mm", "50 mm"};
  int stepValues[] = {1, 10, 50};
  for (int i = 0; i < 3; i++) {
    drawButton(40 + i * 220, 370, 200, 70, steps[i], moveStep == stepValues[i]);
  }
}

void runMoveScreen() {
  if (!screenInitialized) {
    M5.Display.fillScreen(TFT_BLACK);

    M5.Display.setTextDatum(middle_center);
    M5.Display.setTextSize(5);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.drawString("AXIS MOVEMENT", M5.Display.width() / 2, 55);

    drawButton(40, 130, 200, 70, "X-", false);
    drawButton(260, 130, 200, 70, "X+", false);
    drawButton(480, 130, 200, 70, "Y-", false);
    drawButton(700, 130, 200, 70, "Y+", false);
    drawButton(920, 130, 200, 70, "Z-", false);
    drawButton(1140, 130, 120, 70, "Z+", false);

    drawButton(40, 230, 200, 70, "HOME X", false);
    drawButton(260, 230, 200, 70, "HOME Y", false);
    drawButton(480, 230, 200, 70, "HOME Z", false);
    drawButton(700, 230, 220, 70, "HOME ALL", false);

    drawStepInfo();
    drawBottomNav(SCREEN_MOVE);
    screenInitialized = true;
  }

  auto t = M5.Touch.getDetail();
  if (t.wasPressed()) {
    if (handleBottomNav(t.x, t.y)) return;

    if (t.x >= 40 && t.x <= 240 && t.y >= 130 && t.y <= 200) sendMoveCommand("X", -1);
    if (t.x >= 260 && t.x <= 460 && t.y >= 130 && t.y <= 200) sendMoveCommand("X", 1);
    if (t.x >= 480 && t.x <= 680 && t.y >= 130 && t.y <= 200) sendMoveCommand("Y", -1);
    if (t.x >= 700 && t.x <= 900 && t.y >= 130 && t.y <= 200) sendMoveCommand("Y", 1);
    if (t.x >= 920 && t.x <= 1120 && t.y >= 130 && t.y <= 200) sendMoveCommand("Z", -1);
    if (t.x >= 1140 && t.x <= 1260 && t.y >= 130 && t.y <= 200) sendMoveCommand("Z", 1);

    if (t.x >= 40 && t.x <= 240 && t.y >= 230 && t.y <= 300) sendLine("G28 X");
    if (t.x >= 260 && t.x <= 460 && t.y >= 230 && t.y <= 300) sendLine("G28 Y");
    if (t.x >= 480 && t.x <= 680 && t.y >= 230 && t.y <= 300) sendLine("G28 Z");
    if (t.x >= 700 && t.x <= 920 && t.y >= 230 && t.y <= 300) sendLine("G28");

    int stepValues[] = {1, 10, 50};
    for (int i = 0; i < 3; i++) {
      int x = 40 + i * 220;
      if (t.x >= x && t.x <= x + 200 && t.y >= 370 && t.y <= 440) {
        moveStep = stepValues[i];
        drawStepInfo();
      }
    }
  }
}

// ============================================================================
//  EKRAN CONFIG
// ============================================================================
/** Rysuje 6 przyciskow z predkosciami (zaznaczona = baudRateIndex). */
void drawBaudButtons() {
  for (int i = 0; i < BAUD_RATE_COUNT; i++) {
    int col = i % 3;
    int row = i / 3;
    int x = 180 + col * 320;
    int y = 220 + row * 150;
    char label[16];
    snprintf(label, sizeof(label), "%lu", (unsigned long)baudRates[i]);
    drawButton(x, y, 280, 100, label, baudRateIndex == i);
  }
}

void runConfigScreen() {
  if (!screenInitialized) {
    M5.Display.fillScreen(TFT_BLACK);

    M5.Display.setTextDatum(middle_center);
    M5.Display.setTextSize(5);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.drawString("CONFIG", M5.Display.width() / 2, 55);

    M5.Display.setTextSize(3);
    M5.Display.drawString("Marlin serial baud rate", M5.Display.width() / 2, 150);

    drawBaudButtons();

    M5.Display.setTextSize(2);
    M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
    M5.Display.drawString("Marlin default: 250000. Must match printer firmware.", M5.Display.width() / 2, 540);

    drawBottomNav(SCREEN_CONFIG);
    M5.Display.setTextDatum(top_left);
    screenInitialized = true;
  }

  auto t = M5.Touch.getDetail();
  if (t.wasPressed()) {
    if (handleBottomNav(t.x, t.y)) return;

    for (int i = 0; i < BAUD_RATE_COUNT; i++) {
      int col = i % 3;
      int row = i / 3;
      int x = 180 + col * 320;
      int y = 220 + row * 150;
      if (t.x >= x && t.x <= x + 280 && t.y >= y && t.y <= y + 100) {
        baudRateIndex = i;
        if (printerOpen) {
          printer.begin(baudRates[baudRateIndex]);   // predkosc portu drukarki
          printerOpenedAt = millis();                // plyta moze sie zresetowac
        }
        drawBaudButtons();
      }
    }
  }
}

// ============================================================================
//  EKRAN CONSOLE
//  Na gorze okno z liniami (CON_LINES), pod nim pole wpisywania + przyciski
//  M105 / BACK / SPACE / SEND, nizej klawiatura (KEYS) w 4 rzedach.
// ============================================================================
/** Rysuje okno konsoli i zawartosc bufora consoleLines. */
void drawConsole() {
  M5.Display.fillRect(20, CON_BOX_Y, 1240, CON_BOX_H, TFT_BLACK);
  M5.Display.drawRect(20, CON_BOX_Y, 1240, CON_BOX_H, TFT_DARKGREY);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);

  for (int i = 0; i < consoleLineCount; i++) {
    M5.Display.setCursor(30, CON_BOX_Y + 10 + i * CON_LINE_PITCH);
    M5.Display.print(consoleLines[i]);
  }
}

/** Rysuje pole z aktualnie wpisywana komenda (">komenda"). */
void drawConsoleInput() {
  M5.Display.fillRect(20, CON_IN_Y, CON_IN_W, CON_IN_H, TFT_BLACK);
  M5.Display.drawRect(20, CON_IN_Y, CON_IN_W, CON_IN_H, TFT_WHITE);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(3);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(30, CON_IN_Y + 13);
  M5.Display.printf(">%s", consoleCommand);
}

/** Wysyla wpisana komende (sendLine sam dopisuje ja do konsoli) i czysci pole. */
void sendConsoleCommand() {
  if (consoleCommand[0] == '\0') return;
  sendLine(consoleCommand);
  consoleCommand[0] = '\0';
  drawConsole();
  drawConsoleInput();
}

void runConsoleScreen() {
  int keyCount = strlen(KEYS);
  // x przyciskow specjalnych: M105, BACK, SPACE, SEND (kolejno po prawej od pola wpisywania)
  const int bx0 = 20 + CON_IN_W + 10;                 // 790
  const int bxStep = CON_BTN_W + 10;                  // 120

  if (!screenInitialized) {
    M5.Display.fillScreen(TFT_BLACK);

    drawConsole();
    drawConsoleInput();

    drawButton(bx0,              CON_BTN_Y, CON_BTN_W, CON_BTN_H, "M105",  false);
    drawButton(bx0 + bxStep,     CON_BTN_Y, CON_BTN_W, CON_BTN_H, "BACK",  false);
    drawButton(bx0 + bxStep * 2, CON_BTN_Y, CON_BTN_W, CON_BTN_H, "SPACE", false);
    drawButton(bx0 + bxStep * 3, CON_BTN_Y, CON_BTN_W, CON_BTN_H, "SEND",  false);

    for (int i = 0; i < keyCount; i++) {
      int x = 20 + (i % KEY_COLS) * (KEY_W + KEY_GAP);
      int y = KEY_Y0 + (i / KEY_COLS) * (KEY_H + KEY_GAP);
      char label[2] = {KEYS[i], '\0'};
      drawButton(x, y, KEY_W, KEY_H, label, false);
    }

    drawBottomNav(SCREEN_CONSOLE);
    screenInitialized = true;
  }

  auto t = M5.Touch.getDetail();
  if (!t.wasPressed()) return;
  if (handleBottomNav(t.x, t.y)) return;

  // klawisze znakow
  for (int i = 0; i < keyCount; i++) {
    int x = 20 + (i % KEY_COLS) * (KEY_W + KEY_GAP);
    int y = KEY_Y0 + (i / KEY_COLS) * (KEY_H + KEY_GAP);
    if (t.x >= x && t.x <= x + KEY_W && t.y >= y && t.y <= y + KEY_H) {
      int len = strlen(consoleCommand);
      if (len < CON_MAX_INPUT) {
        consoleCommand[len] = KEYS[i];
        consoleCommand[len + 1] = '\0';
        drawConsoleInput();
      }
      return;
    }
  }

  // przyciski specjalne
  if (t.y >= CON_BTN_Y && t.y <= CON_BTN_Y + CON_BTN_H) {
    int idx = (t.x - bx0) / bxStep;                       // 0..3
    int inBtn = (t.x - bx0) % bxStep;
    if (t.x >= bx0 && idx >= 0 && idx <= 3 && inBtn <= CON_BTN_W) {
      if (idx == 0) {                                     // M105: szybki test polaczenia
        sendLine("M105");
        drawConsole();
      } else if (idx == 1) {                              // BACK: kasuj ostatni znak
        int len = strlen(consoleCommand);
        if (len > 0) {
          consoleCommand[len - 1] = '\0';
          drawConsoleInput();
        }
      } else if (idx == 2) {                              // SPACE
        int len = strlen(consoleCommand);
        if (len < CON_MAX_INPUT) {
          consoleCommand[len] = ' ';
          consoleCommand[len + 1] = '\0';
          drawConsoleInput();
        }
      } else {                                            // SEND
        sendConsoleCommand();
      }
    }
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup() {
  M5.begin();
  Serial.begin(115200);              // tylko podglad dla komputera (USB-C), nie drukarka

  M5.Display.setRotation(3);         // widok poziomy 1280x720

  // zasilanie 5 V na USB-A
#if USB_POWER_MODE == 1
  M5.Power.setUsbOutput(true);
#else
  M5.getIOExpander(0).digitalWrite(3, true);
#endif

  // callbacki USB: tylko ustawiaja flagi (bez rysowania i bez wysylania)
  usb.onDeviceConnected([](const EspUsbHostDeviceInfo &d) {
    devVid = d.vid;
    devPid = d.pid;
    newDevice = true;
    espUsbHostPrint(d);              // opis urzadzenia na Serial (USB-C)
  });
  usb.onDeviceDisconnected([](const EspUsbHostDeviceInfo &d) {
    lostDevice = true;
  });

  printer.setRxBufferSize(4096);
  usbReady = usb.begin();
}

void loop() {
  M5.update();

  handleUsbEvents();    // otwarcie portu drukarki po podlaczeniu / sprzatanie po odlaczeniu
  pollPrinter();        // odbior odpowiedzi ("ok T:...", lista plikow, postep)
  pollTimers();         // cykliczne M105 (temperatury) i M27 (postep druku)

  switch (currentScreen) {
    case SCREEN_TEST:    runTestScreen();    break;
    case SCREEN_MAIN:    runMainScreen();    break;
    case SCREEN_MOVE:    runMoveScreen();    break;
    case SCREEN_CONFIG:  runConfigScreen();  break;
    case SCREEN_CONSOLE: runConsoleScreen(); break;
  }
}