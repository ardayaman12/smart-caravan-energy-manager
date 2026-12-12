/*
 * ============================================================================
 *  AKILLI KARAVAN - Dinamik Enerji ve Yük Yönetim Sistemi
 * ============================================================================
 *  Donanım   : Deneyap Kart v1 (ESP32-WROVER-E) - Arduino Framework
 *  Mimari    : FreeRTOS Çift Çekirdek (Core 1: Kontrol, Core 0: Wi-Fi + Web)
 *  Bağımlılık: Harici 3. parti kütüphane YOK (yalnızca dahili ESP32/FreeRTOS)
 *
 *  Pin Bağlantıları (Deneyap Kart v1):
 *    - A0  : Potansiyometre (Batarya Simülatörü, 12-bit ADC: 0-4095)
 *    - D12 : 1. Priz (Kırmızı LED) - Varsayılan: Buzdolabı   (Öncelik 1 - Kritik)
 *    - D13 : 2. Priz (Mavi LED)    - Varsayılan: Televizyon  (Öncelik 2 - Orta)
 *    - D14 : 3. Priz (Yeşil LED)   - Varsayılan: Aydınlatma  (Öncelik 3 - Düşük)
 *
 *  Wi-Fi Access Point:
 *    - SSID  : Akilli_Karavan
 *    - Şifre : 12345678
 *    - Adres : http://192.168.4.1
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ============================================================================
//  DONANIM PİN TANIMLAMALARI (Deneyap Kart v1)
// ============================================================================
static const uint8_t PIN_POT      = A0;
static const uint8_t PIN_OUTLET_1 = D12;  // Kırmızı LED
static const uint8_t PIN_OUTLET_2 = D13;  // Mavi LED
static const uint8_t PIN_OUTLET_3 = D14;  // Yeşil LED

// ============================================================================
//  SABİTLER VE YAPILANDIRMA
// ============================================================================
static const char* AP_SSID = "Akilli_Karavan";
static const char* AP_PASS = "12345678";

static const uint8_t  OUTLET_COUNT       = 3;
static const uint8_t  MA_WINDOW_SIZE     = 15;       // Moving Average pencere boyutu
static const uint32_t CONTROL_PERIOD_MS  = 50;       // Sensör okuma periyodu (50 ms)
static const uint32_t SERIAL_PERIOD_MS   = 1000;     // Seri monitör çıktı periyodu (1 sn)

static const float    ADC_MAX_VALUE      = 4095.0f;
static const float    BATT_VOLT_MIN      = 10.5f;
static const float    BATT_VOLT_MAX      = 14.4f;

// Histerezis Eşikleri (SoC %)
static const float    TH_P3_OFF          = 50.0f;    // Öncelik 3 (Düşük) kesme
static const float    TH_P3_ON           = 53.0f;    // Öncelik 3 (Düşük) tekrar açma
static const float    TH_P2_OFF          = 25.0f;    // Öncelik 2 (Orta) kesme
static const float    TH_P2_ON           = 28.0f;    // Öncelik 2 (Orta) tekrar açma
static const float    TH_P1_OFF          = 10.0f;    // Öncelik 1 (Kritik) kesme
static const float    TH_P1_ON           = 13.0f;    // Öncelik 1 (Kritik) tekrar açma

static const size_t   MAX_NAME_BYTES     = 48;

// ============================================================================
//  VERİ YAPILARI VE PAYLAŞILAN DURUM (MUTEX KORUMALI)
// ============================================================================
enum SystemMode : uint8_t {
  MODE_NORMAL = 0,
  MODE_SAVING = 1,
  MODE_CRITICAL = 2
};

struct OutletInfo {
  uint8_t id;
  uint8_t pin;
  uint8_t priority;                  // 1: Kritik, 2: Orta, 3: Düşük
  bool    active;                    // true: AKTİF (LED yanık), false: KESİLDİ
  char    color[8];                  // "red", "blue", "green"
  char    name[MAX_NAME_BYTES];      // UTF-8 cihaz adı
};

struct SharedState {
  uint16_t   rawAdc;
  float      filteredAdc;
  float      socPercent;             // 0.0 - 100.0
  float      batteryVoltage;         // 10.5 - 14.4 V
  SystemMode mode;
  OutletInfo outlets[OUTLET_COUNT];
};

static SharedState       g_state;
static SemaphoreHandle_t g_stateMutex        = nullptr;
static TaskHandle_t      g_taskControlHandle = nullptr;
static TaskHandle_t      g_taskNetworkHandle = nullptr;

// Core 0 Web sunucu nesnesi
static WebServer g_server(80);

// ============================================================================
//  GÖMÜLÜ ÇEVRİMDIŞI WEB ARAYÜZÜ (HTML + CSS + SVG + JS)
// ============================================================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="tr">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
  <title>Akıllı Karavan · Enerji Kontrol Paneli</title>
  <style>
    :root {
      --bg-0: #060913;
      --bg-1: #0c1324;
      --card: rgba(15, 23, 42, 0.72);
      --card-border: rgba(148, 163, 184, 0.16);
      --card-hover: rgba(148, 163, 184, 0.28);
      --text-main: #f1f5f9;
      --text-muted: #94a3b8;
      --text-dim: #64748b;
      --green: #22c55e;
      --green-soft: rgba(34, 197, 94, 0.16);
      --orange: #f59e0b;
      --orange-soft: rgba(245, 158, 11, 0.16);
      --red: #ef4444;
      --red-soft: rgba(239, 68, 68, 0.18);
      --blue: #3b82f6;
      --blue-soft: rgba(59, 130, 246, 0.18);
      --cyan: #06b6d4;
      --radius: 18px;
      --shadow: 0 18px 42px -16px rgba(0, 0, 0, 0.72);
    }

    * {
      box-sizing: border-box;
      margin: 0;
      padding: 0;
      -webkit-tap-highlight-color: transparent;
    }

    body {
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif;
      background:
        radial-gradient(900px 500px at 12% -10%, rgba(14, 165, 233, 0.16), transparent 60%),
        radial-gradient(800px 480px at 92% 0%, rgba(34, 197, 94, 0.12), transparent 60%),
        linear-gradient(180deg, var(--bg-1) 0%, var(--bg-0) 100%);
      color: var(--text-main);
      min-height: 100vh;
      line-height: 1.45;
      padding: 18px 14px 36px;
      transition: background 0.5s ease;
    }

    body.mode-saving {
      background:
        radial-gradient(900px 500px at 12% -10%, rgba(245, 158, 11, 0.18), transparent 60%),
        radial-gradient(800px 480px at 92% 0%, rgba(234, 88, 12, 0.12), transparent 60%),
        linear-gradient(180deg, var(--bg-1) 0%, var(--bg-0) 100%);
    }

    body.mode-critical {
      background:
        radial-gradient(900px 500px at 15% -10%, rgba(239, 68, 68, 0.24), transparent 60%),
        radial-gradient(800px 480px at 90% 0%, rgba(185, 28, 28, 0.16), transparent 60%),
        linear-gradient(180deg, #160c14 0%, var(--bg-0) 100%);
    }

    .container {
      max-width: 1060px;
      margin: 0 auto;
      display: flex;
      flex-direction: column;
      gap: 18px;
    }

    /* Toast Bildirim Alanı */
    .toast-stack {
      position: fixed;
      top: 14px;
      left: 50%;
      transform: translateX(-50%);
      width: min(92vw, 480px);
      z-index: 9999;
      display: flex;
      flex-direction: column;
      gap: 10px;
      pointer-events: none;
    }

    .toast {
      pointer-events: auto;
      display: flex;
      align-items: center;
      gap: 11px;
      padding: 13px 16px;
      border-radius: 14px;
      background: rgba(15, 23, 42, 0.92);
      backdrop-filter: blur(16px);
      -webkit-backdrop-filter: blur(16px);
      border: 1px solid rgba(148, 163, 184, 0.24);
      box-shadow: 0 18px 38px rgba(0, 0, 0, 0.55);
      color: var(--text-main);
      font-size: 0.9rem;
      font-weight: 500;
      opacity: 0;
      transform: translateY(-22px) scale(0.97);
      transition: transform 0.34s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.28s ease;
    }

    .toast.show {
      opacity: 1;
      transform: translateY(0) scale(1);
    }

    .toast.hide {
      opacity: 0;
      transform: translateY(-16px) scale(0.96);
    }

    .toast-warning { border-left: 4px solid var(--orange); }
    .toast-danger  { border-left: 4px solid var(--red); }
    .toast-success { border-left: 4px solid var(--green); }
    .toast-info    { border-left: 4px solid var(--blue); }

    .toast-bar {
      font-size: 1.15rem;
      line-height: 1;
      flex-shrink: 0;
    }

    .toast-msg { flex: 1; }

    /* Üst Başlık */
    .topbar {
      display: flex;
      align-items: center;
      justify-content: space-between;
      flex-wrap: wrap;
      gap: 12px;
      padding: 4px 4px 2px;
    }

    .brand {
      display: flex;
      align-items: center;
      gap: 12px;
    }

    .brand-icon {
      width: 44px;
      height: 44px;
      border-radius: 14px;
      background: linear-gradient(135deg, rgba(6, 182, 212, 0.24), rgba(59, 130, 246, 0.16));
      border: 1px solid rgba(56, 189, 248, 0.32);
      display: grid;
      place-items: center;
      color: #38bdf8;
      box-shadow: 0 0 24px rgba(56, 189, 248, 0.18);
      flex-shrink: 0;
    }

    .brand h1 {
      font-size: 1.25rem;
      font-weight: 700;
      letter-spacing: -0.02em;
    }

    .brand p {
      font-size: 0.8rem;
      color: var(--text-muted);
    }

    .conn-pill {
      display: inline-flex;
      align-items: center;
      gap: 8px;
      padding: 7px 13px;
      border-radius: 999px;
      background: rgba(15, 23, 42, 0.7);
      border: 1px solid var(--card-border);
      font-size: 0.78rem;
      font-weight: 600;
      color: var(--text-muted);
    }

    .conn-dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: var(--green);
      box-shadow: 0 0 10px var(--green);
      animation: pulse 2s infinite;
    }

    .conn-pill.offline .conn-dot {
      background: var(--red);
      box-shadow: 0 0 10px var(--red);
      animation: none;
    }

    @keyframes pulse {
      0%, 100% { opacity: 1; transform: scale(1); }
      50%      { opacity: 0.45; transform: scale(0.85); }
    }

    /* Glass Kartlar */
    .glass-card {
      background: var(--card);
      backdrop-filter: blur(14px);
      -webkit-backdrop-filter: blur(14px);
      border: 1px solid var(--card-border);
      border-radius: var(--radius);
      box-shadow: var(--shadow);
      padding: 20px;
      transition: border-color 0.25s ease, transform 0.25s ease, box-shadow 0.25s ease;
    }

    /* Üst Enerji Paneli */
    .hero-grid {
      display: grid;
      grid-template-columns: 220px 1fr;
      gap: 24px;
      align-items: center;
    }

    .gauge-wrap {
      position: relative;
      width: 200px;
      height: 200px;
      margin: 0 auto;
    }

    .gauge-svg {
      width: 100%;
      height: 100%;
      transform: rotate(-90deg);
    }

    .gauge-track {
      fill: none;
      stroke: rgba(148, 163, 184, 0.14);
      stroke-width: 14;
    }

    .gauge-fill {
      fill: none;
      stroke: var(--green);
      stroke-width: 14;
      stroke-linecap: round;
      stroke-dasharray: 502.65;
      stroke-dashoffset: 502.65;
      transition: stroke-dashoffset 0.38s cubic-bezier(0.22, 1, 0.36, 1), stroke 0.35s ease, filter 0.35s ease;
      filter: drop-shadow(0 0 10px rgba(34, 197, 94, 0.45));
    }

    .gauge-center {
      position: absolute;
      inset: 0;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      text-align: center;
    }

    .gauge-soc {
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 2.35rem;
      font-weight: 800;
      letter-spacing: -0.04em;
      line-height: 1.05;
    }

    .gauge-label {
      margin-top: 4px;
      font-size: 0.7rem;
      letter-spacing: 0.12em;
      text-transform: uppercase;
      color: var(--text-muted);
      font-weight: 600;
    }

    .energy-info {
      display: flex;
      flex-direction: column;
      gap: 16px;
    }

    .energy-header {
      display: flex;
      align-items: center;
      justify-content: space-between;
      flex-wrap: wrap;
      gap: 10px;
    }

    .section-kicker {
      font-size: 0.74rem;
      font-weight: 700;
      letter-spacing: 0.1em;
      text-transform: uppercase;
      color: var(--text-muted);
    }

    .mode-badge {
      display: inline-flex;
      align-items: center;
      gap: 8px;
      padding: 7px 14px;
      border-radius: 999px;
      font-size: 0.78rem;
      font-weight: 800;
      letter-spacing: 0.06em;
      border: 1px solid transparent;
      transition: all 0.3s ease;
    }

    .mode-badge.normal {
      background: var(--green-soft);
      color: #4ade80;
      border-color: rgba(34, 197, 94, 0.35);
    }

    .mode-badge.saving {
      background: var(--orange-soft);
      color: #fbbf24;
      border-color: rgba(245, 158, 11, 0.4);
    }

    .mode-badge.critical {
      background: var(--red-soft);
      color: #f87171;
      border-color: rgba(239, 68, 68, 0.48);
      animation: criticalPulse 1.4s infinite;
    }

    @keyframes criticalPulse {
      0%, 100% { box-shadow: 0 0 0 0 rgba(239, 68, 68, 0.38); }
      50%      { box-shadow: 0 0 0 8px rgba(239, 68, 68, 0); }
    }

    .metrics-row {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 12px;
    }

    .metric-box {
      background: rgba(2, 6, 23, 0.45);
      border: 1px solid rgba(148, 163, 184, 0.12);
      border-radius: 14px;
      padding: 13px 14px;
    }

    .metric-title {
      font-size: 0.74rem;
      color: var(--text-muted);
      margin-bottom: 5px;
      display: flex;
      align-items: center;
      gap: 6px;
    }

    .metric-val {
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 1.38rem;
      font-weight: 700;
      color: var(--text-main);
    }

    .metric-sub {
      font-size: 0.72rem;
      color: var(--text-dim);
      margin-top: 3px;
    }

    .volt-bar-wrap {
      margin-top: 8px;
      height: 5px;
      border-radius: 999px;
      background: rgba(148, 163, 184, 0.16);
      overflow: hidden;
    }

    .volt-bar-fill {
      height: 100%;
      width: 0%;
      border-radius: 999px;
      background: linear-gradient(90deg, var(--red), var(--orange), var(--green));
      transition: width 0.35s ease;
    }

    .hyst-legend {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
      font-size: 0.74rem;
      color: var(--text-muted);
    }

    .hyst-chip {
      background: rgba(15, 23, 42, 0.65);
      border: 1px solid rgba(148, 163, 184, 0.14);
      border-radius: 999px;
      padding: 4px 10px;
      display: inline-flex;
      align-items: center;
      gap: 6px;
    }

    .hyst-chip b { color: var(--text-main); font-weight: 600; }

    /* Priz Kartları */
    .section-title {
      display: flex;
      align-items: center;
      justify-content: space-between;
      padding: 2px 4px;
    }

    .section-title h2 {
      font-size: 0.96rem;
      font-weight: 700;
      letter-spacing: 0.01em;
      display: flex;
      align-items: center;
      gap: 8px;
    }

    .section-title span {
      font-size: 0.78rem;
      color: var(--text-muted);
    }

    .outlets-grid {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 16px;
    }

    .outlet-card {
      position: relative;
      overflow: hidden;
      display: flex;
      flex-direction: column;
      gap: 15px;
    }

    .outlet-card::before {
      content: "";
      position: absolute;
      top: 0;
      left: 0;
      right: 0;
      height: 3px;
      background: rgba(148, 163, 184, 0.22);
      transition: background 0.3s ease, box-shadow 0.3s ease;
    }

    .outlet-card.active.color-red::before   { background: var(--red);   box-shadow: 0 0 18px var(--red); }
    .outlet-card.active.color-blue::before  { background: var(--blue);  box-shadow: 0 0 18px var(--blue); }
    .outlet-card.active.color-green::before { background: var(--green); box-shadow: 0 0 18px var(--green); }

    .outlet-card.off {
      opacity: 0.84;
      border-color: rgba(148, 163, 184, 0.12);
    }

    .outlet-top {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
    }

    .outlet-id-wrap {
      display: flex;
      align-items: center;
      gap: 11px;
    }

    .led-bulb {
      width: 18px;
      height: 18px;
      border-radius: 50%;
      border: 2px solid rgba(255, 255, 255, 0.16);
      background: #1e293b;
      transition: all 0.32s ease;
      flex-shrink: 0;
    }

    .outlet-card.active.color-red .led-bulb {
      background: #ff4d4d;
      border-color: #fecaca;
      box-shadow: 0 0 10px #ef4444, 0 0 22px rgba(239, 68, 68, 0.75);
    }

    .outlet-card.active.color-blue .led-bulb {
      background: #60a5fa;
      border-color: #dbeafe;
      box-shadow: 0 0 10px #3b82f6, 0 0 22px rgba(59, 130, 246, 0.78);
    }

    .outlet-card.active.color-green .led-bulb {
      background: #4ade80;
      border-color: #dcfce7;
      box-shadow: 0 0 10px #22c55e, 0 0 22px rgba(34, 197, 94, 0.78);
    }

    .outlet-card.off.color-red .led-bulb   { background: rgba(239, 68, 68, 0.22); }
    .outlet-card.off.color-blue .led-bulb  { background: rgba(59, 130, 246, 0.22); }
    .outlet-card.off.color-green .led-bulb { background: rgba(34, 197, 94, 0.22); }

    .outlet-title {
      font-size: 0.95rem;
      font-weight: 700;
    }

    .outlet-pin {
      font-size: 0.73rem;
      color: var(--text-muted);
    }

    .state-badge {
      padding: 5px 10px;
      border-radius: 999px;
      font-size: 0.71rem;
      font-weight: 800;
      letter-spacing: 0.06em;
      border: 1px solid transparent;
      transition: all 0.25s ease;
    }

    .state-badge.on {
      background: var(--green-soft);
      color: #4ade80;
      border-color: rgba(34, 197, 94, 0.35);
    }

    .state-badge.off {
      background: var(--red-soft);
      color: #f87171;
      border-color: rgba(239, 68, 68, 0.35);
    }

    .device-field {
      display: flex;
      flex-direction: column;
      gap: 6px;
    }

    .field-label {
      font-size: 0.72rem;
      color: var(--text-muted);
      font-weight: 600;
      display: flex;
      justify-content: space-between;
      align-items: center;
    }

    .name-input {
      width: 100%;
      padding: 10px 12px;
      border-radius: 11px;
      border: 1px solid rgba(148, 163, 184, 0.18);
      background: rgba(2, 6, 23, 0.52);
      color: var(--text-main);
      font-size: 0.92rem;
      font-weight: 600;
      font-family: inherit;
      outline: none;
      transition: border-color 0.2s ease, background 0.2s ease;
    }

    .name-input:focus {
      border-color: rgba(56, 189, 248, 0.65);
      background: rgba(2, 6, 23, 0.8);
    }

    .prio-group {
      display: flex;
      flex-direction: column;
      gap: 8px;
    }

    .prio-buttons {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 7px;
    }

    .prio-btn {
      appearance: none;
      border: 1px solid rgba(148, 163, 184, 0.18);
      background: rgba(2, 6, 23, 0.48);
      color: var(--text-muted);
      border-radius: 10px;
      padding: 9px 4px;
      font-family: inherit;
      font-size: 0.76rem;
      font-weight: 700;
      cursor: pointer;
      transition: all 0.2s ease;
      text-align: center;
    }

    .prio-btn:hover {
      border-color: rgba(148, 163, 184, 0.42);
      color: var(--text-main);
    }

    .prio-btn:active {
      transform: scale(0.97);
    }

    .prio-btn.selected-1 {
      background: rgba(239, 68, 68, 0.22);
      border-color: rgba(239, 68, 68, 0.65);
      color: #fca5a5;
      box-shadow: 0 0 14px rgba(239, 68, 68, 0.22);
    }

    .prio-btn.selected-2 {
      background: rgba(245, 158, 11, 0.22);
      border-color: rgba(245, 158, 11, 0.65);
      color: #fcd34d;
      box-shadow: 0 0 14px rgba(245, 158, 11, 0.22);
    }

    .prio-btn.selected-3 {
      background: rgba(59, 130, 246, 0.22);
      border-color: rgba(59, 130, 246, 0.65);
      color: #93c5fd;
      box-shadow: 0 0 14px rgba(59, 130, 246, 0.22);
    }

    .rule-hint {
      font-size: 0.72rem;
      color: var(--text-dim);
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      text-align: center;
      padding-top: 2px;
    }

    /* Sistem Olay Günlüğü */
    .log-header {
      display: flex;
      align-items: center;
      justify-content: space-between;
      margin-bottom: 12px;
      gap: 10px;
    }

    .log-header h3 {
      font-size: 0.94rem;
      font-weight: 700;
      display: flex;
      align-items: center;
      gap: 8px;
    }

    .clear-btn {
      background: rgba(148, 163, 184, 0.1);
      border: 1px solid rgba(148, 163, 184, 0.2);
      color: var(--text-muted);
      font-size: 0.74rem;
      font-weight: 600;
      padding: 5px 11px;
      border-radius: 8px;
      cursor: pointer;
      transition: all 0.2s ease;
    }

    .clear-btn:hover {
      color: var(--text-main);
      border-color: rgba(148, 163, 184, 0.42);
    }

    .log-list {
      list-style: none;
      display: flex;
      flex-direction: column;
      gap: 8px;
    }

    .log-item {
      display: flex;
      align-items: center;
      gap: 10px;
      padding: 9px 12px;
      border-radius: 11px;
      background: rgba(2, 6, 23, 0.45);
      border: 1px solid rgba(148, 163, 184, 0.1);
      font-size: 0.83rem;
      animation: logFade 0.28s ease;
    }

    @keyframes logFade {
      from { opacity: 0; transform: translateY(-6px); }
      to   { opacity: 1; transform: translateY(0); }
    }

    .log-dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      flex-shrink: 0;
    }

    .log-dot.warning { background: var(--orange); box-shadow: 0 0 8px var(--orange); }
    .log-dot.danger  { background: var(--red);    box-shadow: 0 0 8px var(--red); }
    .log-dot.success { background: var(--green);  box-shadow: 0 0 8px var(--green); }
    .log-dot.info    { background: var(--blue);   box-shadow: 0 0 8px var(--blue); }

    .log-time {
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 0.74rem;
      color: var(--text-dim);
      flex-shrink: 0;
    }

    .log-text {
      color: var(--text-main);
      flex: 1;
    }

    .log-empty {
      text-align: center;
      color: var(--text-dim);
      font-size: 0.82rem;
      padding: 14px 8px;
    }

    /* Mobil Uyumluluk */
    @media (max-width: 860px) {
      .hero-grid {
        grid-template-columns: 1fr;
        text-align: center;
      }
      .energy-header {
        justify-content: center;
      }
      .hyst-legend {
        justify-content: center;
      }
      .outlets-grid {
        grid-template-columns: 1fr;
      }
    }

    @media (max-width: 520px) {
      .metrics-row {
        grid-template-columns: 1fr;
      }
      .metric-box {
        text-align: left;
      }
      .gauge-wrap {
        width: 178px;
        height: 178px;
      }
      .gauge-soc {
        font-size: 2.05rem;
      }
    }
  </style>
</head>
<body>
  <!-- Canlı Bildirim Balonları (Toast) -->
  <div id="toastStack" class="toast-stack" aria-live="polite"></div>

  <div class="container">
    <!-- Üst Çubuk -->
    <header class="topbar">
      <div class="brand">
        <div class="brand-icon" aria-hidden="true">
          <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
            <path d="M13 2L3 14h9l-1 8 10-12h-9l1-8z"/>
          </svg>
        </div>
        <div>
          <h1>Akıllı Karavan</h1>
          <p>FreeRTOS Dinamik Enerji ve Yük Yönetimi</p>
        </div>
      </div>

      <div id="connPill" class="conn-pill">
        <span class="conn-dot"></span>
        <span id="connText">Bağlanıyor...</span>
      </div>
    </header>

    <!-- Üst Enerji Paneli -->
    <section class="glass-card hero-grid">
      <div class="gauge-wrap">
        <svg class="gauge-svg" viewBox="0 0 180 180" aria-label="Batarya Doluluk Göstergesi">
          <circle class="gauge-track" cx="90" cy="90" r="80"></circle>
          <circle id="gaugeArc" class="gauge-fill" cx="90" cy="90" r="80"></circle>
        </svg>
        <div class="gauge-center">
          <div id="socValue" class="gauge-soc">--%</div>
          <div class="gauge-label">BATARYA SoC</div>
        </div>
      </div>

      <div class="energy-info">
        <div class="energy-header">
          <span class="section-kicker">Anlık Akü ve Sistem Durumu</span>
          <span id="modeBadge" class="mode-badge normal">NORMAL</span>
        </div>

        <div class="metrics-row">
          <div class="metric-box">
            <div class="metric-title">
              <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="7" width="18" height="10" rx="2"/><line x1="22" y1="11" x2="22" y2="13"/></svg>
              Akü Gerilimi
            </div>
            <div id="voltValue" class="metric-val">--.- V</div>
            <div class="volt-bar-wrap"><div id="voltBar" class="volt-bar-fill"></div></div>
          </div>

          <div class="metric-box">
            <div class="metric-title">
              <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M12 2v6"/><path d="M8 2v6"/><path d="M16 2v6"/><path d="M6 8h12v4a6 6 0 0 1-12 0V8z"/><path d="M12 18v4"/></svg>
              Aktif Prizler
            </div>
            <div id="activeCount" class="metric-val">- / 3</div>
            <div class="metric-sub">Otomatik yük koruması</div>
          </div>

          <div class="metric-box">
            <div class="metric-title">
              <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><polyline points="22 12 18 12 15 21 9 3 6 12 2 12"/></svg>
              Filtreli ADC
            </div>
            <div id="adcValue" class="metric-val">----</div>
            <div class="metric-sub">15 örnek hareketli ort.</div>
          </div>
        </div>

        <div class="hyst-legend">
          <span class="hyst-chip"><b>1-Kritik:</b> &lt;%10 kes / &gt;%13 aç</span>
          <span class="hyst-chip"><b>2-Orta:</b> &lt;%25 kes / &gt;%28 aç</span>
          <span class="hyst-chip"><b>3-Düşük:</b> &lt;%50 kes / &gt;%53 aç</span>
        </div>
      </div>
    </section>

    <!-- Priz Kontrol Kartları -->
    <div class="section-title">
      <h2>
        <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="10"/><line x1="9" y1="9" x2="9" y2="12"/><line x1="15" y1="9" x2="15" y2="12"/><path d="M9 15h6"/></svg>
        Akıllı Priz Kontrolü
      </h2>
      <span>Öncelikler anında ESP32'ye işlenir</span>
    </div>

    <section class="outlets-grid">
      <!-- Priz 1 -->
      <article id="card-1" class="glass-card outlet-card color-red active">
        <div class="outlet-top">
          <div class="outlet-id-wrap">
            <span class="led-bulb" aria-hidden="true"></span>
            <div>
              <div class="outlet-title">Priz 1 · Kırmızı LED</div>
              <div class="outlet-pin">Pin D12</div>
            </div>
          </div>
          <span id="badge-1" class="state-badge on">AKTİF</span>
        </div>

        <div class="device-field">
          <label class="field-label" for="name-1">
            <span>Bağlı Cihaz Adı</span>
            <span style="color:#64748b">Enter ile kaydet</span>
          </label>
          <input id="name-1" class="name-input" type="text" maxlength="24" value="Buzdolabı" autocomplete="off">
        </div>

        <div class="prio-group">
          <span class="field-label">Öncelik Seviyesi</span>
          <div class="prio-buttons">
            <button type="button" class="prio-btn" data-outlet="1" data-prio="1">1-Kritik</button>
            <button type="button" class="prio-btn" data-outlet="1" data-prio="2">2-Orta</button>
            <button type="button" class="prio-btn" data-outlet="1" data-prio="3">3-Düşük</button>
          </div>
          <div id="rule-1" class="rule-hint">Kesme: &lt;%10 · Açma: &gt;%13</div>
        </div>
      </article>

      <!-- Priz 2 -->
      <article id="card-2" class="glass-card outlet-card color-blue active">
        <div class="outlet-top">
          <div class="outlet-id-wrap">
            <span class="led-bulb" aria-hidden="true"></span>
            <div>
              <div class="outlet-title">Priz 2 · Mavi LED</div>
              <div class="outlet-pin">Pin D13</div>
            </div>
          </div>
          <span id="badge-2" class="state-badge on">AKTİF</span>
        </div>

        <div class="device-field">
          <label class="field-label" for="name-2">
            <span>Bağlı Cihaz Adı</span>
            <span style="color:#64748b">Enter ile kaydet</span>
          </label>
          <input id="name-2" class="name-input" type="text" maxlength="24" value="Televizyon" autocomplete="off">
        </div>

        <div class="prio-group">
          <span class="field-label">Öncelik Seviyesi</span>
          <div class="prio-buttons">
            <button type="button" class="prio-btn" data-outlet="2" data-prio="1">1-Kritik</button>
            <button type="button" class="prio-btn" data-outlet="2" data-prio="2">2-Orta</button>
            <button type="button" class="prio-btn" data-outlet="2" data-prio="3">3-Düşük</button>
          </div>
          <div id="rule-2" class="rule-hint">Kesme: &lt;%25 · Açma: &gt;%28</div>
        </div>
      </article>

      <!-- Priz 3 -->
      <article id="card-3" class="glass-card outlet-card color-green active">
        <div class="outlet-top">
          <div class="outlet-id-wrap">
            <span class="led-bulb" aria-hidden="true"></span>
            <div>
              <div class="outlet-title">Priz 3 · Yeşil LED</div>
              <div class="outlet-pin">Pin D14</div>
            </div>
          </div>
          <span id="badge-3" class="state-badge on">AKTİF</span>
        </div>

        <div class="device-field">
          <label class="field-label" for="name-3">
            <span>Bağlı Cihaz Adı</span>
            <span style="color:#64748b">Enter ile kaydet</span>
          </label>
          <input id="name-3" class="name-input" type="text" maxlength="24" value="Aydınlatma" autocomplete="off">
        </div>

        <div class="prio-group">
          <span class="field-label">Öncelik Seviyesi</span>
          <div class="prio-buttons">
            <button type="button" class="prio-btn" data-outlet="3" data-prio="1">1-Kritik</button>
            <button type="button" class="prio-btn" data-outlet="3" data-prio="2">2-Orta</button>
            <button type="button" class="prio-btn" data-outlet="3" data-prio="3">3-Düşük</button>
          </div>
          <div id="rule-3" class="rule-hint">Kesme: &lt;%50 · Açma: &gt;%53</div>
        </div>
      </article>
    </section>

    <!-- Sistem Olay Günlüğü -->
    <section class="glass-card">
      <div class="log-header">
        <h3>
          <svg width="17" height="17" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="10"/><polyline points="12 6 12 12 16 14"/></svg>
          Sistem Olay Günlüğü
        </h3>
        <button id="clearLogBtn" class="clear-btn" type="button">Temizle</button>
      </div>
      <ul id="logList" class="log-list">
        <li class="log-empty">Sistem verileri bekleniyor...</li>
      </ul>
    </section>
  </div>

  <script>
    (function () {
      const POLL_MS = 450;
      const MAX_LOGS = 8;
      const CIRCUMFERENCE = 2 * Math.PI * 80; // r = 80 -> 502.65

      const PRIO_LABELS = { 1: "1-Kritik", 2: "2-Orta", 3: "3-Düşük" };
      const PRIO_RULES = {
        1: "Kesme: <%10 · Açma: >%13",
        2: "Kesme: <%25 · Açma: >%28",
        3: "Kesme: <%50 · Açma: >%53"
      };

      const els = {
        toastStack: document.getElementById("toastStack"),
        connPill: document.getElementById("connPill"),
        connText: document.getElementById("connText"),
        gaugeArc: document.getElementById("gaugeArc"),
        socValue: document.getElementById("socValue"),
        modeBadge: document.getElementById("modeBadge"),
        voltValue: document.getElementById("voltValue"),
        voltBar: document.getElementById("voltBar"),
        activeCount: document.getElementById("activeCount"),
        adcValue: document.getElementById("adcValue"),
        logList: document.getElementById("logList"),
        clearLogBtn: document.getElementById("clearLogBtn")
      };

      let prevSnapshot = null;
      let warn25Latched = false;
      let warn10Latched = false;
      let eventLogs = [];
      let pollTimer = null;
      let isFetching = false;
      let pendingFetch = false;

      function formatTime() {
        const d = new Date();
        const pad = (n) => String(n).padStart(2, "0");
        return pad(d.getHours()) + ":" + pad(d.getMinutes()) + ":" + pad(d.getSeconds());
      }

      function showToast(message, type, icon) {
        const toast = document.createElement("div");
        toast.className = "toast toast-" + type;

        const ic = document.createElement("span");
        ic.className = "toast-bar";
        ic.textContent = icon;

        const txt = document.createElement("span");
        txt.className = "toast-msg";
        txt.textContent = message;

        toast.appendChild(ic);
        toast.appendChild(txt);
        els.toastStack.prepend(toast);

        // En fazla 4 aktif toast göster
        while (els.toastStack.children.length > 4) {
          els.toastStack.removeChild(els.toastStack.lastChild);
        }

        requestAnimationFrame(() => toast.classList.add("show"));

        setTimeout(() => {
          toast.classList.remove("show");
          toast.classList.add("hide");
          setTimeout(() => {
            if (toast.parentNode) toast.parentNode.removeChild(toast);
          }, 320);
        }, 4600);
      }

      function addLog(message, type) {
        eventLogs.unshift({
          time: formatTime(),
          message: message,
          type: type || "info"
        });
        if (eventLogs.length > MAX_LOGS) {
          eventLogs.length = MAX_LOGS;
        }
        renderLogs();
      }

      function renderLogs() {
        els.logList.innerHTML = "";
        if (eventLogs.length === 0) {
          const empty = document.createElement("li");
          empty.className = "log-empty";
          empty.textContent = "Henüz kayıtlı sistem olayı yok.";
          els.logList.appendChild(empty);
          return;
        }
        eventLogs.forEach((entry) => {
          const li = document.createElement("li");
          li.className = "log-item";

          const dot = document.createElement("span");
          dot.className = "log-dot " + entry.type;

          const tm = document.createElement("span");
          tm.className = "log-time";
          tm.textContent = entry.time;

          const tx = document.createElement("span");
          tx.className = "log-text";
          tx.textContent = entry.message;

          li.appendChild(dot);
          li.appendChild(tm);
          li.appendChild(tx);
          els.logList.appendChild(li);
        });
      }

      function updateEnergyPanel(data) {
        const soc = Math.max(0, Math.min(100, Number(data.soc) || 0));
        const volt = Number(data.voltage) || 10.5;
        const adc = Number(data.adc) || 0;

        els.socValue.textContent = Math.round(soc) + "%";
        els.voltValue.textContent = volt.toFixed(2) + " V";
        els.adcValue.textContent = String(adc);

        // Dairesel gösterge animasyonu ve rengi (>50 yeşil, 25-50 turuncu, <25 kırmızı)
        const offset = CIRCUMFERENCE * (1 - soc / 100);
        els.gaugeArc.style.strokeDasharray = CIRCUMFERENCE.toFixed(2);
        els.gaugeArc.style.strokeDashoffset = offset.toFixed(2);

        let color = "#22c55e";
        let glow = "rgba(34, 197, 94, 0.45)";
        if (soc < 25) {
          color = "#ef4444";
          glow = "rgba(239, 68, 68, 0.52)";
        } else if (soc <= 50) {
          color = "#f59e0b";
          glow = "rgba(245, 158, 11, 0.48)";
        }
        els.gaugeArc.style.stroke = color;
        els.gaugeArc.style.filter = "drop-shadow(0 0 10px " + glow + ")";

        // Gerilim çubuğu (10.5V - 14.4V)
        const vPct = Math.max(0, Math.min(100, ((volt - 10.5) / (14.4 - 10.5)) * 100));
        els.voltBar.style.width = vPct.toFixed(1) + "%";

        // Sistem modu rozeti ve arka plan teması
        document.body.classList.remove("mode-saving", "mode-critical");
        els.modeBadge.classList.remove("normal", "saving", "critical");
        if (data.mode === "KRİTİK SEVİYE") {
          els.modeBadge.textContent = "KRİTİK SEVİYE";
          els.modeBadge.classList.add("critical");
          document.body.classList.add("mode-critical");
        } else if (data.mode === "TASARRUF MODU") {
          els.modeBadge.textContent = "TASARRUF MODU";
          els.modeBadge.classList.add("saving");
          document.body.classList.add("mode-saving");
        } else {
          els.modeBadge.textContent = "NORMAL";
          els.modeBadge.classList.add("normal");
        }

        // Aktif priz sayısı
        const onCount = data.outlets.filter((o) => o.active).length;
        els.activeCount.textContent = onCount + " / " + data.outlets.length;
      }

      function updateOutletCards(outlets) {
        outlets.forEach((o) => {
          const card = document.getElementById("card-" + o.id);
          const badge = document.getElementById("badge-" + o.id);
          const input = document.getElementById("name-" + o.id);
          const rule = document.getElementById("rule-" + o.id);
          if (!card) return;

          card.classList.toggle("active", !!o.active);
          card.classList.toggle("off", !o.active);

          badge.textContent = o.active ? "AKTİF" : "KESİLDİ";
          badge.classList.toggle("on", !!o.active);
          badge.classList.toggle("off", !o.active);

          // Kullanıcı yazarken kutunun içeriğini bozma
          if (document.activeElement !== input && input.value !== o.name) {
            input.value = o.name;
          }

          rule.textContent = PRIO_RULES[o.priority] || PRIO_RULES[3];

          const btns = card.querySelectorAll(".prio-btn");
          btns.forEach((btn) => {
            btn.classList.remove("selected-1", "selected-2", "selected-3");
            if (Number(btn.dataset.prio) === Number(o.priority)) {
              btn.classList.add("selected-" + o.priority);
            }
          });
        });
      }

      function evaluateNotifications(curr) {
        if (!prevSnapshot) {
          warn25Latched = curr.soc < 25;
          warn10Latched = curr.soc < 10;
          addLog("Akıllı Karavan kontrol paneline bağlanıldı (SoC: %" + Math.round(curr.soc) + ").", "info");
          return;
        }

        // Priz kesme / açma olaylarını algıla
        curr.outlets.forEach((o, idx) => {
          const prev = prevSnapshot.outlets[idx];
          if (!prev) return;
          const label = "Priz " + o.id + " (" + o.name + ")";

          if (prev.active && !o.active) {
            const msg = "Enerji Tasarrufu: " + label + " kapatıldı!";
            showToast(msg, "warning", "⚠️");
            addLog(msg, "warning");
          } else if (!prev.active && o.active) {
            const msg = "Batarya Yükseldi: " + label + " tekrar aktif!";
            showToast(msg, "success", "✅");
            addLog(msg, "success");
          }
        });

        // Kritik batarya seviyesi bildirimleri (%25 ve %10 altı, histerezisli)
        if (!warn25Latched && curr.soc < 25) {
          warn25Latched = true;
          const msg = "Batarya %25 altına düştü! Kritik seviyeye yaklaşılıyor.";
          showToast(msg, "warning", "🟠");
          addLog(msg, "warning");
        } else if (warn25Latched && curr.soc > 28) {
          warn25Latched = false;
        }

        if (!warn10Latched && curr.soc < 10) {
          warn10Latched = true;
          const msg = "KRİTİK SEVİYE: Batarya %10 altında! Tüm yükler koruma altında.";
          showToast(msg, "danger", "🚨");
          addLog(msg, "danger");
        } else if (warn10Latched && curr.soc > 13) {
          warn10Latched = false;
        }
      }

      async function setPriority(outletId, priority) {
        const card = document.getElementById("card-" + outletId);
        const input = document.getElementById("name-" + outletId);
        const devName = (input && input.value.trim()) ? input.value.trim() : ("Priz " + outletId);

        // Anında görsel tepki (optimistic UI)
        if (card) {
          card.querySelectorAll(".prio-btn").forEach((b) => {
            b.classList.remove("selected-1", "selected-2", "selected-3");
            if (Number(b.dataset.prio) === priority) b.classList.add("selected-" + priority);
          });
          const ruleEl = document.getElementById("rule-" + outletId);
          if (ruleEl) ruleEl.textContent = PRIO_RULES[priority] || PRIO_RULES[3];
        }

        try {
          const url = "/set?outlet=" + encodeURIComponent(outletId) + "&priority=" + encodeURIComponent(priority);
          const res = await fetch(url, { cache: "no-store" });
          if (!res.ok) throw new Error("HTTP " + res.status);
          const msg = "Priz " + outletId + " (" + devName + ") önceliği " + PRIO_LABELS[priority] + " yapıldı.";
          showToast(msg, "info", "🔧");
          addLog(msg, "info");
          // Core 1 kontrol döngüsünün yeni önceliği uygulaması için kısa süre sonra tazele
          setTimeout(fetchStatusOnce, 80);
        } catch (err) {
          showToast("Öncelik güncellenemedi, bağlantıyı kontrol edin.", "danger", "❌");
        }
      }

      async function saveDeviceName(outletId, rawName) {
        const clean = rawName.trim();
        if (!clean) return;
        try {
          const url = "/set?outlet=" + encodeURIComponent(outletId) + "&name=" + encodeURIComponent(clean);
          const res = await fetch(url, { cache: "no-store" });
          if (!res.ok) throw new Error("HTTP " + res.status);
          addLog("Priz " + outletId + " cihaz adı '" + clean + "' olarak güncellendi.", "info");
        } catch (err) {
          showToast("Cihaz adı kaydedilemedi.", "danger", "❌");
        }
      }

      async function fetchStatusOnce() {
        if (isFetching) {
          pendingFetch = true;
          return;
        }
        isFetching = true;
        try {
          const res = await fetch("/status", { cache: "no-store" });
          if (!res.ok) throw new Error("HTTP " + res.status);
          const data = await res.json();

          els.connPill.classList.remove("offline");
          els.connText.textContent = "Canlı · 192.168.4.1";

          evaluateNotifications(data);
          updateEnergyPanel(data);
          updateOutletCards(data.outlets);
          prevSnapshot = data;
        } catch (err) {
          els.connPill.classList.add("offline");
          els.connText.textContent = "Bağlantı Koptu";
        } finally {
          isFetching = false;
          if (pendingFetch) {
            pendingFetch = false;
            fetchStatusOnce();
          }
        }
      }

      async function pollLoop() {
        await fetchStatusOnce();
        pollTimer = setTimeout(pollLoop, POLL_MS);
      }

      // Olay dinleyicileri
      document.querySelectorAll(".prio-btn").forEach((btn) => {
        btn.addEventListener("click", () => {
          const outletId = Number(btn.dataset.outlet);
          const prio = Number(btn.dataset.prio);
          setPriority(outletId, prio);
        });
      });

      [1, 2, 3].forEach((id) => {
        const input = document.getElementById("name-" + id);
        if (!input) return;
        input.addEventListener("keydown", (e) => {
          if (e.key === "Enter") {
            e.preventDefault();
            input.blur();
          }
        });
        input.addEventListener("blur", () => {
          const currentServerName = prevSnapshot && prevSnapshot.outlets[id - 1]
            ? prevSnapshot.outlets[id - 1].name
            : "";
          const trimmed = input.value.trim();
          if (!trimmed) {
            input.value = currentServerName || ("Priz " + id);
            return;
          }
          if (trimmed !== currentServerName) {
            saveDeviceName(id, trimmed);
          }
        });
      });

      els.clearLogBtn.addEventListener("click", () => {
        eventLogs = [];
        renderLogs();
      });

      // Başlat
      pollLoop();
    })();
  </script>
</body>
</html>
)rawliteral";

// ============================================================================
//  YARDIMCI FONKSİYONLAR
// ============================================================================
static const char* modeToString(SystemMode mode) {
  switch (mode) {
    case MODE_CRITICAL: return "KRİTİK SEVİYE";
    case MODE_SAVING:   return "TASARRUF MODU";
    case MODE_NORMAL:
    default:            return "NORMAL";
  }
}

static void getHysteresisThresholds(uint8_t priority, float& offThreshold, float& onThreshold) {
  switch (priority) {
    case 1:  // Kritik
      offThreshold = TH_P1_OFF;
      onThreshold  = TH_P1_ON;
      break;
    case 2:  // Orta
      offThreshold = TH_P2_OFF;
      onThreshold  = TH_P2_ON;
      break;
    case 3:  // Düşük
    default:
      offThreshold = TH_P3_OFF;
      onThreshold  = TH_P3_ON;
      break;
  }
}

static String jsonEscape(const char* input) {
  String out;
  out.reserve(strlen(input) + 8);
  for (size_t i = 0; input[i] != '\0'; ++i) {
    unsigned char c = static_cast<unsigned char>(input[i]);
    if (c == '\"') {
      out += "\\\"";
    } else if (c == '\\') {
      out += "\\\\";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (c == '\t') {
      out += "\\t";
    } else if (c >= 0x20) {
      out += static_cast<char>(c);
    }
  }
  return out;
}

static void copySafeUtf8Name(char* dest, size_t destSize, const String& src) {
  if (destSize == 0) return;
  size_t len = src.length();
  if (len >= destSize) {
    len = destSize - 1;
    // Çok baytlı UTF-8 karakterinin ortasından kesmemek için geri adım at
    while (len > 0 && (static_cast<uint8_t>(src[len]) & 0xC0) == 0x80) {
      len--;
    }
  }
  memcpy(dest, src.c_str(), len);
  dest[len] = '\0';
}

// ============================================================================
//  WEB SUNUCU İŞLEYİCİLERİ (CORE 0)
// ============================================================================
static void handleRoot() {
  g_server.sendHeader("Cache-Control", "no-cache");
  g_server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handleStatus() {
  SharedState snap;
  if (xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
    snap = g_state;
    xSemaphoreGive(g_stateMutex);
  }

  String json;
  json.reserve(512);
  json += "{\"adc\":";
  json += String(static_cast<int>(snap.filteredAdc + 0.5f));
  json += ",\"soc\":";
  json += String(snap.socPercent, 1);
  json += ",\"voltage\":";
  json += String(snap.batteryVoltage, 2);
  json += ",\"mode\":\"";
  json += modeToString(snap.mode);
  json += "\",\"outlets\":[";

  for (uint8_t i = 0; i < OUTLET_COUNT; ++i) {
    if (i > 0) json += ",";
    json += "{\"id\":";
    json += String(snap.outlets[i].id);
    json += ",\"name\":\"";
    json += jsonEscape(snap.outlets[i].name);
    json += "\",\"priority\":";
    json += String(snap.outlets[i].priority);
    json += ",\"active\":";
    json += snap.outlets[i].active ? "true" : "false";
    json += ",\"color\":\"";
    json += snap.outlets[i].color;
    json += "\"}";
  }
  json += "]}";

  g_server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  g_server.send(200, "application/json; charset=utf-8", json);
}

static void handleSet() {
  if (!g_server.hasArg("outlet")) {
    g_server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Eksik outlet parametresi\"}");
    return;
  }

  int outletNum = g_server.arg("outlet").toInt();
  if (outletNum < 1 || outletNum > OUTLET_COUNT) {
    g_server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Gecersiz priz numarasi\"}");
    return;
  }

  bool hasPriority = g_server.hasArg("priority");
  bool hasName     = g_server.hasArg("name");

  if (!hasPriority && !hasName) {
    g_server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"priority veya name gerekli\"}");
    return;
  }

  int newPriority = 0;
  if (hasPriority) {
    newPriority = g_server.arg("priority").toInt();
    if (newPriority < 1 || newPriority > 3) {
      g_server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Oncelik 1-3 arasinda olmali\"}");
      return;
    }
  }

  String newName;
  if (hasName) {
    newName = g_server.arg("name");
    newName.trim();
    if (newName.length() == 0) {
      hasName = false;
    }
  }

  uint8_t idx = static_cast<uint8_t>(outletNum - 1);
  if (xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
    if (hasPriority) {
      g_state.outlets[idx].priority = static_cast<uint8_t>(newPriority);
    }
    if (hasName) {
      copySafeUtf8Name(g_state.outlets[idx].name, MAX_NAME_BYTES, newName);
    }
    xSemaphoreGive(g_stateMutex);
  }

  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

static void handleNotFound() {
  g_server.send(404, "text/plain; charset=utf-8", "404 - Sayfa bulunamadi");
}

// ============================================================================
//  CORE 1 — SENSÖR OKUMA, FİLTRELEME VE HİSTEREZİSLİ YÜK KONTROLÜ
// ============================================================================
static void TaskControl(void* pvParameters) {
  (void)pvParameters;

  uint16_t adcRing[MA_WINDOW_SIZE] = {0};
  uint8_t  ringIndex   = 0;
  uint8_t  sampleCount = 0;
  uint32_t adcSum      = 0;

  TickType_t lastWakeTime = xTaskGetTickCount();
  uint32_t   lastSerialMs = millis();

  for (;;) {
    // 1. 12-bit ADC okuması (0 - 4095)
    uint16_t raw = static_cast<uint16_t>(analogRead(PIN_POT));

    // 2. Son 15 okumanın Hareketli Ortalaması (Moving Average)
    if (sampleCount < MA_WINDOW_SIZE) {
      adcRing[ringIndex] = raw;
      adcSum += raw;
      sampleCount++;
    } else {
      adcSum -= adcRing[ringIndex];
      adcRing[ringIndex] = raw;
      adcSum += raw;
    }
    ringIndex = static_cast<uint8_t>((ringIndex + 1) % MA_WINDOW_SIZE);

    float filtered = static_cast<float>(adcSum) / static_cast<float>(sampleCount);

    // 3. SoC (%0 - %100) ve Simüle Akü Gerilimi (10.5V - 14.4V) dönüşümü
    float soc = (filtered / ADC_MAX_VALUE) * 100.0f;
    if (soc < 0.0f)   soc = 0.0f;
    if (soc > 100.0f) soc = 100.0f;

    float voltage = BATT_VOLT_MIN + (soc / 100.0f) * (BATT_VOLT_MAX - BATT_VOLT_MIN);

    SystemMode currentMode = MODE_NORMAL;
    if (soc < 25.0f) {
      currentMode = MODE_CRITICAL;
    } else if (soc < 50.0f) {
      currentMode = MODE_SAVING;
    }

    // 4. Mutex altında öncelikleri oku, histerezis algoritmasını uygula ve durumu güncelle
    bool outletStates[OUTLET_COUNT] = {false, false, false};
    uint8_t outletPins[OUTLET_COUNT] = {PIN_OUTLET_1, PIN_OUTLET_2, PIN_OUTLET_3};
    SharedState debugSnap;

    if (xSemaphoreTake(g_stateMutex, portMAX_DELAY) == pdTRUE) {
      g_state.rawAdc         = raw;
      g_state.filteredAdc    = filtered;
      g_state.socPercent     = soc;
      g_state.batteryVoltage = voltage;
      g_state.mode           = currentMode;

      for (uint8_t i = 0; i < OUTLET_COUNT; ++i) {
        float offTh = TH_P3_OFF;
        float onTh  = TH_P3_ON;
        getHysteresisThresholds(g_state.outlets[i].priority, offTh, onTh);

        if (g_state.outlets[i].active) {
          if (soc < offTh) {
            g_state.outlets[i].active = false;
          }
        } else {
          if (soc > onTh) {
            g_state.outlets[i].active = true;
          }
        }

        outletStates[i] = g_state.outlets[i].active;
        outletPins[i]   = g_state.outlets[i].pin;
      }

      debugSnap = g_state;
      xSemaphoreGive(g_stateMutex);
    }

    // 5. Fiziksel LED / Priz çıkışlarını sür (Mutex dışında)
    for (uint8_t i = 0; i < OUTLET_COUNT; ++i) {
      digitalWrite(outletPins[i], outletStates[i] ? HIGH : LOW);
    }

    // 6. Saniyede bir Seri Monitör debug çıktısı
    uint32_t nowMs = millis();
    if (nowMs - lastSerialMs >= SERIAL_PERIOD_MS) {
      lastSerialMs = nowMs;
      Serial.printf(
        "[KONTROL] ADC:%4u (Ort:%6.1f) | SoC:%5.1f%% | Aku:%5.2fV | Mod:%-14s | "
        "P1(O%u):%-3s | P2(O%u):%-3s | P3(O%u):%-3s\n",
        debugSnap.rawAdc,
        debugSnap.filteredAdc,
        debugSnap.socPercent,
        debugSnap.batteryVoltage,
        modeToString(debugSnap.mode),
        debugSnap.outlets[0].priority, debugSnap.outlets[0].active ? "ON" : "OFF",
        debugSnap.outlets[1].priority, debugSnap.outlets[1].active ? "ON" : "OFF",
        debugSnap.outlets[2].priority, debugSnap.outlets[2].active ? "ON" : "OFF"
      );
    }

    // Tam 50 ms periyodik bekleme
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
}

// ============================================================================
//  CORE 0 — WI-FI ACCESS POINT VE WEB SUNUCU TASK'I
// ============================================================================
static void TaskNetwork(void* pvParameters) {
  (void)pvParameters;

  const IPAddress localIP(192, 168, 4, 1);
  const IPAddress gateway(192, 168, 4, 1);
  const IPAddress subnet(255, 255, 255, 0);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(localIP, gateway, subnet);
  bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);

  if (apStarted) {
    Serial.println(F("=================================================="));
    Serial.print(F("[AG] Wi-Fi AP Baslatildi -> SSID: "));
    Serial.println(AP_SSID);
    Serial.print(F("[AG] Sifre               -> "));
    Serial.println(AP_PASS);
    Serial.print(F("[AG] Web Arayuzu         -> http://"));
    Serial.println(WiFi.softAPIP());
    Serial.println(F("=================================================="));
  } else {
    Serial.println(F("[AG] HATA: Wi-Fi Access Point baslatilamadi!"));
  }

  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/status", HTTP_GET, handleStatus);
  g_server.on("/set", HTTP_ANY, handleSet);
  g_server.onNotFound(handleNotFound);
  g_server.begin();

  for (;;) {
    g_server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ============================================================================
//  KURULUM VE BAŞLATMA
// ============================================================================
static void initSharedState() {
  memset(&g_state, 0, sizeof(g_state));
  g_state.socPercent     = 100.0f;
  g_state.batteryVoltage = BATT_VOLT_MAX;
  g_state.mode           = MODE_NORMAL;

  g_state.outlets[0] = {1, PIN_OUTLET_1, 1, true, "red",   "Buzdolabı"};
  g_state.outlets[1] = {2, PIN_OUTLET_2, 2, true, "blue",  "Televizyon"};
  g_state.outlets[2] = {3, PIN_OUTLET_3, 3, true, "green", "Aydınlatma"};
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println();
  Serial.println(F("Akilli Karavan Enerji Yonetim Sistemi baslatiliyor..."));

  // ADC ve Çıkış Pin Yapılandırması
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_POT, INPUT);

  pinMode(PIN_OUTLET_1, OUTPUT);
  pinMode(PIN_OUTLET_2, OUTPUT);
  pinMode(PIN_OUTLET_3, OUTPUT);
  digitalWrite(PIN_OUTLET_1, LOW);
  digitalWrite(PIN_OUTLET_2, LOW);
  digitalWrite(PIN_OUTLET_3, LOW);

  initSharedState();

  // Paylaşılan durum için FreeRTOS Mutex oluştur
  g_stateMutex = xSemaphoreCreateMutex();
  if (g_stateMutex == nullptr) {
    Serial.println(F("[HATA] Mutex olusturulamadi! Sistem durduruluyor."));
    while (true) {
      delay(1000);
    }
  }

  // Core 1: Sensör okuma ve Histerezisli Dinamik Yük Kontrol Task'ı
  xTaskCreatePinnedToCore(
    TaskControl,
    "TaskControl",
    4096,
    nullptr,
    2,
    &g_taskControlHandle,
    1
  );

  // Core 0: Wi-Fi AP ve Web Sunucu Task'ı
  xTaskCreatePinnedToCore(
    TaskNetwork,
    "TaskNetwork",
    8192,
    nullptr,
    1,
    &g_taskNetworkHandle,
    0
  );
}

void loop() {
  // Tüm işler FreeRTOS görevlerinde (Core 0 ve Core 1) yürütülür.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
