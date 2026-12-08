// ============================================================================
// NetLink.h — Secure TCP link between Terrace Node and Kitchen Node
// ----------------------------------------------------------------------------
// Replaces the old ESP-NOW link. Both nodes are on the same LAN (bridged
// routers), so we use a plain TCP socket instead of ESP-NOW's MAC-based
// direct radio link.
//
// Design goals (matches what was asked for):
//   - Reliable, self-healing connection (auto reconnect, no manual re-init)
//   - No dependency on static IPs / router config -> uses mDNS
//     ("terrace-node.local" / "kitchen-node.local")
//   - Every message is authenticated with HMAC-SHA256 (shared secret) so a
//     rogue device on the LAN can't inject fake motor commands. This is
//     AUTHENTICATION, not encryption — payload bytes travel in clear text
//     on your LAN. Fine for relay ON/OFF commands on a home network; if you
//     ever want confidentiality too, swap sendFrame()/readIncomingFrames()
//     to use WiFiClientSecure with a PSK cipher suite instead of WiFiClient.
//   - Symmetric role: each node runs a TCP server AND tries to dial out.
//     Whichever succeeds first is used; duplicate connections are dropped.
//
// Usage (identical on both nodes, just swap hostnames):
//
//   NetLink netLink;
//   void onNetMessage(const uint8_t *data, size_t len) { ... }
//
//   setup() {
//     netLink.begin("terrace-node", "kitchen-node", "SOME_LONG_SHARED_SECRET");
//     netLink.onMessage(onNetMessage);
//   }
//
//   loop() / gpio_task() {
//     netLink.loop();              // call frequently (every 10-50ms is fine)
//     netLink.send(&cmd, sizeof(cmd));
//   }
// ============================================================================

#pragma once
#include <WiFi.h>
#include <ESPmDNS.h>
#include "mbedtls/md.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

class NetLink {
public:
  typedef void (*MessageCallback)(const uint8_t *data, size_t len);

  static const size_t MAX_PAYLOAD = 128;   // MotorCommand/MotorRequest are tiny; plenty of headroom

  // myHostname / peerHostname: mDNS names WITHOUT ".local" suffix.
  // sharedSecret: must be identical on both nodes. Keep it out of source
  // control if possible (e.g. define via build flag) — it's hardcoded here
  // only to mirror how the old GROUND_ESP32_MAC/TERRACE_ESP32_MAC constants
  // were declared.
  void begin(const char *myHostname, const char *peerHostname,
             const char *sharedSecret, uint16_t port = 5757) {
    _myHostname   = myHostname;
    _peerHostname = peerHostname;
    _secret       = sharedSecret;
    _secretLen    = strlen(sharedSecret);
    _port         = port;
    if (!_mutex) _mutex = xSemaphoreCreateRecursiveMutex();
  }

  void onMessage(MessageCallback cb) { _cb = cb; }

  bool isConnected() {
    if (!_mutex) return _client && _client.connected();
    xSemaphoreTakeRecursive(_mutex, portMAX_DELAY);
    bool c = _client && _client.connected();
    xSemaphoreGiveRecursive(_mutex);
    return c;
  }

  // Signed "DATA" frame. Returns false if not currently connected —
  // caller should treat that the same way ESP-NOW send-failure was handled
  // (log it; the higher-level queue/state machine already retries on the
  // next control-loop pass).
  bool send(const uint8_t *data, size_t len) {
    if (!_mutex || len > MAX_PAYLOAD) return false;
    xSemaphoreTakeRecursive(_mutex, portMAX_DELAY);
    bool ok = isConnected() && sendFrame(TYPE_DATA, data, len);
    xSemaphoreGiveRecursive(_mutex);
    return ok;
  }

  // Call this often (gpio_task loop, or main loop()). Non-blocking.
  void loop() {
    if (WiFi.status() != WL_CONNECTED) return;

    if (!_started) {
      if (!MDNS.begin(_myHostname)) {
        Serial.println("[NetLink] mDNS responder failed to start");
      } else {
        Serial.printf("[NetLink] mDNS responder up: %s.local\n", _myHostname);
      }
      _server.begin(_port);
      _server.setNoDelay(true);
      _started = true;
      Serial.printf("[NetLink] TCP server listening on port %u\n", _port);
    }

    if (!_mutex) return;
    xSemaphoreTakeRecursive(_mutex, portMAX_DELAY);
    loopLocked();
    xSemaphoreGiveRecursive(_mutex);
  }

private:
  // Everything below touches _client / _server and must only run while
  // holding _mutex — called only from loop() above, which already holds it.
  void loopLocked() {
    // Accept an incoming connection if we don't already have one
    WiFiClient incoming = _server.available();
    if (incoming) {
      if (!isConnected()) {
        _client = incoming;
        _client.setNoDelay(true);
        _rxState = 0;
        _lastRxMs = millis();
        Serial.println("[NetLink] Accepted incoming connection.");
      } else {
        incoming.stop();   // already have a link — reject duplicate
      }
    }

    if (!isConnected()) {
      if (millis() - _lastConnectAttemptMs > RECONNECT_INTERVAL_MS) {
        _lastConnectAttemptMs = millis();
        tryConnectOut();
      }
      return;
    }

    readIncomingFrames();

    if (millis() - _lastHeartbeatMs > HEARTBEAT_INTERVAL_MS) {
      _lastHeartbeatMs = millis();
      sendFrame(TYPE_HEARTBEAT, nullptr, 0);
    }

    if (millis() - _lastRxMs > LINK_TIMEOUT_MS) {
      Serial.println("[NetLink] Peer silent too long — dropping connection.");
      _client.stop();
    }
  }
  static const uint8_t  TYPE_DATA      = 0x01;
  static const uint8_t  TYPE_HEARTBEAT = 0x03;
  static const uint32_t RECONNECT_INTERVAL_MS = 3000;
  static const uint32_t HEARTBEAT_INTERVAL_MS = 5000;
  static const uint32_t LINK_TIMEOUT_MS       = 15000;

  void tryConnectOut() {
    IPAddress ip = MDNS.queryHost(_peerHostname, 2000);
    if (ip == IPAddress(0, 0, 0, 0)) {
      Serial.printf("[NetLink] mDNS resolve failed for %s.local\n", _peerHostname);
      return;
    }
    WiFiClient c;
    Serial.printf("[NetLink] Dialing %s.local (%s)...\n", _peerHostname, ip.toString().c_str());
    if (c.connect(ip, _port, 2000)) {
      if (!isConnected()) {
        _client = c;
        _client.setNoDelay(true);
        _rxState = 0;
        _lastRxMs = millis();
        Serial.println("[NetLink] Outgoing connection established.");
      } else {
        c.stop();  // race with an accepted incoming connection — keep the existing one
      }
    }
  }

  bool sendFrame(uint8_t type, const uint8_t *payload, size_t len) {
    if (!_client || !_client.connected()) return false;

    uint8_t header[5];
    header[0] = type;
    header[1] = (uint8_t)((len >> 24) & 0xFF);
    header[2] = (uint8_t)((len >> 16) & 0xFF);
    header[3] = (uint8_t)((len >> 8) & 0xFF);
    header[4] = (uint8_t)(len & 0xFF);

    uint8_t hmacInput[5 + MAX_PAYLOAD];
    memcpy(hmacInput, header, 5);
    if (len) memcpy(hmacInput + 5, payload, len);

    uint8_t tag[32];
    computeHmac(hmacInput, 5 + len, tag);

    _client.write(header, 5);
    if (len) _client.write(payload, len);
    _client.write(tag, 32);
    return true;
  }

  void readIncomingFrames() {
    while (isConnected() && _client.available()) {
      if (_rxState == 0) {
        if ((size_t)_client.available() < 5) return;
        uint8_t header[5];
        _client.readBytes(header, 5);
        _rxType = header[0];
        _rxLen = ((uint32_t)header[1] << 24) | ((uint32_t)header[2] << 16) |
                 ((uint32_t)header[3] << 8) | header[4];
        if (_rxLen > MAX_PAYLOAD) {
          Serial.println("[NetLink] Oversized/garbled frame — dropping connection.");
          _client.stop();
          return;
        }
        _rxState = 1;
      }

      if (_rxState == 1) {
        size_t need = _rxLen + 32;
        if ((size_t)_client.available() < need) return;

        uint8_t payload[MAX_PAYLOAD];
        if (_rxLen) _client.readBytes(payload, _rxLen);
        uint8_t tag[32];
        _client.readBytes(tag, 32);

        uint8_t header[5] = {
          _rxType,
          (uint8_t)((_rxLen >> 24) & 0xFF), (uint8_t)((_rxLen >> 16) & 0xFF),
          (uint8_t)((_rxLen >> 8) & 0xFF), (uint8_t)(_rxLen & 0xFF)
        };
        uint8_t hmacInput[5 + MAX_PAYLOAD];
        memcpy(hmacInput, header, 5);
        if (_rxLen) memcpy(hmacInput + 5, payload, _rxLen);

        uint8_t expected[32];
        computeHmac(hmacInput, 5 + _rxLen, expected);

        if (memcmp(tag, expected, 32) != 0) {
          Serial.println("[NetLink] HMAC MISMATCH (possible spoofed frame) — dropping connection.");
          _client.stop();
          _rxState = 0;
          return;
        }

        _lastRxMs = millis();
        if (_rxType == TYPE_DATA && _cb) {
          _cb(payload, _rxLen);
        }
        // TYPE_HEARTBEAT: nothing to do besides the _lastRxMs refresh above

        _rxState = 0;
      }
    }
  }

  void computeHmac(const uint8_t *data, size_t dataLen, uint8_t out[32]) {
    mbedtls_md_context_t ctx;
    mbedtls_md_init(&ctx);
    const mbedtls_md_info_t *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    mbedtls_md_setup(&ctx, info, 1 /* HMAC */);
    mbedtls_md_hmac_starts(&ctx, (const uint8_t *)_secret, _secretLen);
    mbedtls_md_hmac_update(&ctx, data, dataLen);
    mbedtls_md_hmac_finish(&ctx, out);
    mbedtls_md_free(&ctx);
  }

  WiFiServer _server{5757};
  WiFiClient _client;

  const char *_myHostname   = nullptr;
  const char *_peerHostname = nullptr;
  const char *_secret       = nullptr;
  size_t      _secretLen    = 0;
  uint16_t    _port         = 5757;
  bool        _started      = false;

  unsigned long _lastConnectAttemptMs = 0;
  unsigned long _lastHeartbeatMs      = 0;
  unsigned long _lastRxMs             = 0;

  uint8_t  _rxState = 0;   // 0 = waiting for header, 1 = waiting for payload+tag
  uint8_t  _rxType  = 0;
  uint32_t _rxLen   = 0;

  MessageCallback _cb = nullptr;

  // Guards every access to _client/_server. send() (called from ANY task —
  // e.g. an OTA-shutdown handler running outside gpio_task) and loop()
  // (called from gpio_task) can otherwise race and interleave partial TCP
  // writes, corrupting frames. Recursive because loop() takes it and then
  // internally calls sendFrame() (heartbeat) while still holding it.
  SemaphoreHandle_t _mutex = nullptr;
};
