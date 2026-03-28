#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>
#include <esp_wifi.h>

// ========== CONFIGURATION ==========
#define NODE_ID 3            // 1, 2, 3, or 4
#define MAX_NODES 6
#define HEARTBEAT_INTERVAL 2000
#define LEADER_TIMEOUT     10000
#define ELECTION_INTERVAL  5000

// List of all node MACs (AP MACs)
uint8_t macList[][6] = {
  {0xF4, 0x65, 0x0B, 0x57, 0xCD, 0x11},  // Node 1
  {0x38, 0x18, 0x2B, 0xB2, 0xAD, 0x15},  // Node 2
  {0x14, 0x08, 0x08, 0xA4, 0x8D, 0x61},  // Node 3
  {0x1C, 0xC3, 0xAB, 0xB3, 0x24, 0x8D}   // Node 4
};
const int NUM_NODES = 4;

struct NodeData {
  int id;
  char status[10];
  unsigned long lastSeen;
};
NodeData network[MAX_NODES];

WebServer server(80);
bool webServerRunning = false;
int currentMaster = -1;

typedef struct {
  int id;
  char status[10];
  unsigned long timestamp;
} Message;

// ========== ESP‑NOW RECEIVE CALLBACK ==========
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  Message msg;
  memcpy(&msg, data, sizeof(msg));
  if (msg.id > 0 && msg.id < MAX_NODES) {
    network[msg.id].id = msg.id;
    strcpy(network[msg.id].status, msg.status);
    network[msg.id].lastSeen = millis();
    Serial.printf("[%d] RECV from Node %d: %s\n", NODE_ID, msg.id, msg.status);
  }
}

// ========== WEB DASHBOARD ==========
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Fire Mesh Monitor</title>
  <style>
    body { font-family: Arial, sans-serif; background: #0f172a; color: white; text-align: center; margin: 0; padding: 20px; }
    h1 { font-weight: 300; }
    .container { display: flex; flex-wrap: wrap; justify-content: center; gap: 20px; margin-top: 40px; }
    .card { background: #1e293b; padding: 20px; border-radius: 12px; width: 140px; border-bottom: 5px solid #475569; transition: 0.3s; }
    .SAFE { border-color: #22c55e; }
    .DANGER { border-color: #ef4444; }
    .OFFLINE { opacity: 0.5; border-color: #475569; }
  </style>
</head>
<body>
  <h1>🔥 FIRE MESH MONITOR</h1>
  <div id="nodes" class="container"></div>
  <script>
    async function update() {
      try {
        const res = await fetch('/status');
        const data = await res.json();
        document.getElementById('nodes').innerHTML = data.map(n => `
          <div class="card ${n.status ? n.status : 'OFFLINE'} ${!n.active ? 'OFFLINE' : ''}">
            <h3>NODE ${n.id}</h3>
            <p>${n.active ? n.status : 'LOST'}</p>
          </div>
        `).join('');
      } catch(e) { console.error(e); }
    }
    setInterval(update, 2000);
    update();
  </script>
</body>
</html>)rawliteral";

void startWebServer() {
  if (!webServerRunning) {
    server.on("/", []() { server.send(200, "text/html", index_html); });
    server.on("/status", []() {
      String json = "[";
      for (int i = 1; i < MAX_NODES; i++) {
        bool active = (millis() - network[i].lastSeen < LEADER_TIMEOUT);
        json += "{\"id\":" + String(i) + ",\"active\":" + (active ? "true" : "false") +
                ",\"status\":\"" + String(network[i].status) + "\"}";
        if (i < MAX_NODES - 1) json += ",";
      }
      json += "]";
      server.send(200, "application/json", json);
    });
    server.begin();
    webServerRunning = true;
    Serial.printf("[%d] Web server started (master)\n", NODE_ID);
  }
}

void stopWebServer() {
  if (webServerRunning) {
    server.stop();
    webServerRunning = false;
    Serial.printf("[%d] Web server stopped\n", NODE_ID);
  }
}

// ========== LEADER ELECTION ==========
int determineLeader() {
  int leader = -1;
  unsigned long now = millis();
  for (int i = 1; i < MAX_NODES; i++) {
    if (network[i].id > 0 && (now - network[i].lastSeen) < LEADER_TIMEOUT) {
      if (leader == -1 || i < leader) leader = i;
    }
  }
  if (leader == -1) leader = NODE_ID;
  return leader;
}

void updateLeadership() {
  int newLeader = determineLeader();
  if (newLeader != currentMaster) {
    currentMaster = newLeader;
    if (currentMaster == NODE_ID) {
      startWebServer();
    } else {
      stopWebServer();
    }
    Serial.printf("[%d] New master: Node %d\n", NODE_ID, currentMaster);
  }
}

// ========== SEND HEARTBEAT TO ALL PEERS ==========
void sendHeartbeatToAll() {
  Message msg = {NODE_ID, "SAFE", millis()};
  for (int i = 0; i < NUM_NODES; i++) {
    if (i + 1 == NODE_ID) continue;
    esp_err_t result = esp_now_send(macList[i], (uint8_t *)&msg, sizeof(msg));
    if (result != ESP_OK) {
      Serial.printf("[%d] Send to Node %d failed: %d\n", NODE_ID, i+1, result);
    }
  }
}

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  delay(1000);

  // 1. AP mode, channel 1
  WiFi.mode(WIFI_AP);
  WiFi.softAP(("FireNode_" + String(NODE_ID)).c_str(), "12345678", 1);
  delay(500);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  // 2. Init ESP‑NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP‑NOW init failed");
    return;
  }
  // esp_now_register_send_cb(onDataSent); // Removed to fix compilation
  esp_now_register_recv_cb(onDataRecv);

  // 3. Add all other nodes as peers (AP interface)
  esp_now_peer_info_t peerInfo = {};
  peerInfo.channel = 1;
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_AP;

  for (int i = 0; i < NUM_NODES; i++) {
    if (i + 1 == NODE_ID) continue;
    memcpy(peerInfo.peer_addr, macList[i], 6);
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.printf("Failed to add peer Node %d\n", i+1);
    } else {
      Serial.printf("Peer added: Node %d\n", i+1);
    }
  }

  // 4. Initialise own entry in network table
  network[NODE_ID].id = NODE_ID;
  strcpy(network[NODE_ID].status, "SAFE");
  network[NODE_ID].lastSeen = millis();

  Serial.printf("Node %d ready. AP SSID: FireNode_%d, IP: 192.168.4.1\n", NODE_ID, NODE_ID);
}

// ========== LOOP ==========
unsigned long lastHeartbeat = 0;
unsigned long lastElectionCheck = 0;

void loop() {
  if (webServerRunning) server.handleClient();

  if (millis() - lastHeartbeat >= HEARTBEAT_INTERVAL) {
    sendHeartbeatToAll();
    network[NODE_ID].lastSeen = millis();
    lastHeartbeat = millis();
  }

  if (millis() - lastElectionCheck >= ELECTION_INTERVAL) {
    updateLeadership();
    lastElectionCheck = millis();
  }

  delay(10);
}