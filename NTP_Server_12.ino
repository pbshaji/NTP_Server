#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <TinyGPS++.h>
#include <TimeLib.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <DNSServer.h>
#include <esp_wifi.h> // Required for low-level WiFi tuning

#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define PPS_PIN 4
#define GPS_BAUD 9600

const long IST_OFFSET = 19800L;
WiFiUDP ntpUdp;
TinyGPSPlus gps;
LiquidCrystal_I2C lcd(0x27, 20, 4);
WebServer webServer(80);
DNSServer dnsServer;
Preferences pref;

String ssid, pass, static_ip, gateway_ip, subnet_mask;
volatile uint32_t latestUnix = 0, ppsMicros = 0, lastPpsTrigger = 0, ntpCount = 0;
volatile bool ppsActive = false;
uint8_t packetBuffer[48];
bool ntpStarted = false;

void IRAM_ATTR ppsHandler() {
    ppsMicros = micros();
    latestUnix++;
    lastPpsTrigger = millis();
    ppsActive = true;
}

void setup() {
    Serial.begin(115200);
    Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    pinMode(PPS_PIN, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(PPS_PIN), ppsHandler, RISING);

    lcd.init();
    lcd.backlight();
    lcd.print(F("STRATUM-1 MASTER"));

    loadSettings();
    
    if (ssid == "") {
        WiFi.mode(WIFI_AP);
        WiFi.softAP("NTP-MASTER-SETUP");
        dnsServer.start(53, "*", IPAddress(192, 168, 4, 1));
    } else {
        WiFi.mode(WIFI_STA);
        if (static_ip != "") {
            IPAddress ip, gw, sn;
            ip.fromString(static_ip); gw.fromString(gateway_ip); sn.fromString(subnet_mask);
            WiFi.config(ip, gw, sn);
        }
        WiFi.begin(ssid.c_str(), pass.c_str());
        // --- BEST PRACTICE: High Performance WiFi ---
        esp_wifi_set_ps(WIFI_PS_NONE); 
    }

    // Pre-fill NTP Header: Stratum 1, Precision -20
    memset(packetBuffer, 0, 48);
    packetBuffer[0] = 0x24; packetBuffer[1] = 1; packetBuffer[2] = 6; packetBuffer[3] = 0xEC; 
    memcpy(&packetBuffer[12], "GPS ", 4);

    xTaskCreatePinnedToCore(gpsCoreTask, "GPS_CORE", 4096, NULL, 1, NULL, 0);
    setupWebServer();
    lcd.clear();
    updateLCDStatic();
}

// --- Improved GPS Task: Only syncs the absolute second, never increments ---
void gpsCoreTask(void * pvParameters) {
    for (;;) {
        while (Serial2.available() > 0) {
            if (gps.encode(Serial2.read())) {
                if (gps.time.isUpdated() && gps.time.isValid()) {
                    tmElements_t tm;
                    tm.Second = gps.time.second();
                    tm.Minute = gps.time.minute();
                    tm.Hour = gps.time.hour();
                    tm.Day = gps.date.day();
                    tm.Month = gps.date.month();
                    tm.Year = CalendarYrToTm(gps.date.year());
                    uint32_t uTime = makeTime(tm);

                    // If we have PPS, we only use Serial to verify the absolute second
                    // GPS Serial time usually reports the time of the PREVIOUS pulse
                    if (ppsActive) {
                        // If we are significantly off, jump to GPS time
                        if (abs((long)(latestUnix - uTime)) > 1) {
                            latestUnix = uTime;
                        }
                    } else {
                        latestUnix = uTime;
                        ppsMicros = micros();
                    }
                }
            }
        }
        if (millis() - lastPpsTrigger > 2000) ppsActive = false;
        vTaskDelay(1);
    }
}

// --- High Precision NTP Handler ---
void handleNTPRequest() {
    uint32_t recvMicros = micros(); // Capture immediately on packet arrival
    IPAddress remoteIP = ntpUdp.remoteIP();
    uint16_t remotePort = ntpUdp.remotePort();
    uint8_t incoming[48];
    if (ntpUdp.read(incoming, 48) < 48) return;

    portMUX_TYPE myMutex = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&myMutex);
    uint32_t sU = latestUnix;
    uint32_t sM = ppsMicros;
    portEXIT_CRITICAL(&myMutex);

    if (sU > 0) {
        // Copy client Transmit time to our Origin time (Handshake)
        memcpy(&packetBuffer[24], &incoming[40], 8);

        // 1. Calculate time since the last PPS pulse
        uint32_t microOffset;
        if (recvMicros >= sM) {
            microOffset = recvMicros - sM;
        } else {
            // Handle micros() rollover (rare)
            microOffset = (0xFFFFFFFF - sM) + recvMicros;
        }

        // 2. Safety: If offset is > 1s, the PPS is likely dead or lagging
        if (microOffset > 1000000) microOffset = 999999;

        // 3. NTP Math: Convert microseconds to a 32-bit fraction
        // Formula: fraction = (microseconds / 1,000,000) * 2^32
        // Simplified: microseconds * 4294.967296
        uint32_t ntpS = sU + 2208988800UL;
        uint32_t ntpF = (uint32_t)(microOffset * 4294.967296);

        uint32_t ns = htonl(ntpS);
        uint32_t nf = htonl(ntpF);

        // Reference Timestamp (Last pulse)
        memcpy(&packetBuffer[16], &ns, 4); 
        
        // Receive Timestamp (When packet arrived)
        memcpy(&packetBuffer[32], &ns, 4); 
        memcpy(&packetBuffer[36], &nf, 4); 
        
        // Transmit Timestamp (Same as Receive for ESP32 speed)
        memcpy(&packetBuffer[40], &ns, 4); 
        memcpy(&packetBuffer[44], &nf, 4); 

        ntpUdp.beginPacket(remoteIP, remotePort);
        ntpUdp.write(packetBuffer, 48);
        ntpUdp.endPacket();
        ntpCount++;
    }
}

void loop() {
    if (!ntpStarted && WiFi.status() == WL_CONNECTED) {
        ntpUdp.begin(123);
        ntpStarted = true;
        updateLCDStatic();
    }

    if (ntpStarted) {
        // Drain UDP queue completely
        while (ntpUdp.parsePacket() >= 48) handleNTPRequest();
    }

    webServer.handleClient();
    if (ssid == "") dnsServer.processNextRequest();

    static uint32_t lastLCD = 0;
    if (millis() - lastLCD > 1000) {
        updateLCDDynamic();
        lastLCD = millis();
        
        // Auto-reconnect if WiFi drops
        if (WiFi.status() == WL_DISCONNECTED && ssid != "") {
            WiFi.reconnect();
            ntpStarted = false;
        }
    }
}

// --- BEST UI: Memory Efficient & Mobile Responsive ---
void handleRootwifi() {
    webServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
    webServer.send(200, "text/html", "");
    
    webServer.sendContent(F("<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'><style>"));
    webServer.sendContent(F("body{font-family:sans-serif; background:#0f0f0f; color:#00ff00; text-align:center;} .card{background:#1a1a1a; padding:20px; border-radius:12px; display:inline-block; width:90%; max-width:380px; text-align:left; border:1px solid #333;}"));
    webServer.sendContent(F("input, select{width:100%; padding:12px; margin:8px 0; border-radius:6px; border:1px solid #444; background:#000; color:#00ff00; box-sizing:border-box;}"));
    webServer.sendContent(F("input[type='submit']{background:#00ff00; color:#000; border:none; font-weight:bold; cursor:pointer;} .btn-reset{background:#ff0000 !important; color:white !important; margin-top:20px;} </style></head><body>"));
    webServer.sendContent(F("<div class='card'><h2>NTP MASTER CONFIG</h2><form action='/save' method='POST'><label>Network List:</label><select name='ssid'>"));

    int n = WiFi.scanNetworks(); 
    for (int i = 0; i < n; ++i) {
        String opt = "<option value='" + WiFi.SSID(i) + "'>" + WiFi.SSID(i) + " (" + WiFi.RSSI(i) + "dBm)</option>";
        webServer.sendContent(opt);
    }

    webServer.sendContent(F("</select><input type='password' name='password' placeholder='WiFi Password'><hr>"));
    webServer.sendContent(F("<p style='color:#888; font-size:12px;'>STATIC IP SETTINGS</p>"));
    webServer.sendContent("<input type='text' name='ip' placeholder='IP Address' value='"+static_ip+"'>");
    webServer.sendContent("<input type='text' name='gw' placeholder='Gateway' value='"+gateway_ip+"'>");
    webServer.sendContent("<input type='text' name='sn' placeholder='Subnet' value='"+subnet_mask+"'>");
    webServer.sendContent(F("<input type='submit' value='SAVE & REBOOT'></form>"));
    webServer.sendContent(F("<form action='/reset' method='POST'><input type='submit' class='btn-reset' value='FACTORY RESET'></form></div></body></html>"));
    webServer.sendContent("");
}

void handleSave() {
    pref.begin("wifi", false);
    pref.putString("ssid", webServer.arg("ssid"));
    pref.putString("pass", webServer.arg("password"));
    pref.putString("ip", webServer.arg("ip"));
    pref.putString("gw", webServer.arg("gw"));
    pref.putString("sn", webServer.arg("sn"));
    pref.end();
    webServer.send(200, "text/html", "Rebooting... System Online in 10s.");
    delay(1000); ESP.restart();
}

void handleReset() {
    pref.begin("wifi", false); pref.clear(); pref.end();
    webServer.send(200, "text/html", "Memory Wiped. AP Mode active.");
    delay(1000); ESP.restart();
}

void setupWebServer() {
    webServer.on("/", handleRootwifi);
    webServer.on("/save", HTTP_POST, handleSave);
    webServer.on("/reset", HTTP_POST, handleReset);
    webServer.onNotFound(handleRootwifi);
    webServer.begin();
}

void loadSettings() {
    pref.begin("wifi", true);
    ssid = pref.getString("ssid", ""); pass = pref.getString("pass", "");
    static_ip = pref.getString("ip", ""); gateway_ip = pref.getString("gw", "");
    subnet_mask = pref.getString("sn", "255.255.255.0");
    pref.end();
}

void updateLCDStatic() {
    lcd.setCursor(0, 0); lcd.print("IP: ");
    lcd.print(WiFi.localIP().toString() == "0.0.0.0" ? "192.168.4.1" : WiFi.localIP().toString());
    lcd.setCursor(0, 3); lcd.print("Hits: ");
}

void updateLCDDynamic() {
    lcd.setCursor(0, 1);
    if (ppsActive) lcd.print(F("MODE: PPS SYNC   "));
    else if (latestUnix > 0) lcd.print(F("MODE: SERIAL ONLY"));
    else lcd.print(F("MODE: SEARCHING  "));

    lcd.setCursor(0, 2);
    time_t t = latestUnix + IST_OFFSET;
    char b[21]; 
    snprintf(b, sizeof(b), "IST: %02d:%02d:%02d      ", hour(t), minute(t), second(t));
    lcd.print(b);

    lcd.setCursor(6, 3); lcd.print(ntpCount); lcd.print("   ");
    lcd.setCursor(14, 3); lcd.print("S:"); 
    int sats = gps.satellites.value();
    lcd.print(sats); if (sats < 10) lcd.print(" ");
}
