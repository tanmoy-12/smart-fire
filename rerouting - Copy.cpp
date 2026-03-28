#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>
#include <esp_wifi.h>
#include <vector>
#include <queue>
#include <cmath>
using namespace std;

// ========== CONFIGURATION ==========
#define NODE_ID 5           // 1..6
#define MAX_NODES 7          // index 0 unused, 1..6
#define NUM_NODES 6          // actual number of ESP32s
#define HEARTBEAT_INTERVAL 2000
#define LEADER_TIMEOUT     10000
#define ELECTION_INTERVAL  5000

// Sensor configuration (per node)
// GPIO pins: for ESP32 dev board use GPIO34, for ESP32-S3 use GPIO4, for ESP32-CAM use GPIO14
const int sensorPinMap[] = {0, 34, 34, 34, 34, 4, 14}; // index = node ID
#define SMOKE_THRESHOLD 700
#define SENSOR_READ_INTERVAL 500

// LED configuration (per node) - green, red
const int ledGreenPin[] = {0, 16, 16, 16, 16, 10, 4};   // node 1-4: GPIO16, node5: GPIO10, node6: GPIO4
const int ledRedPin[]   = {0, 17, 17, 17, 17, 11, 5};   // node 1-4: GPIO17, node5: GPIO11, node6: GPIO5

// Routing configuration
#define PATH_UPDATE_INTERVAL 3000

// List of all node MACs (AP MACs) – REPLACE WITH ACTUAL MACs
uint8_t macList[][6] = {
  {0xF4, 0x65, 0x0B, 0x57, 0xCD, 0x11},  // Node 1
  {0x38, 0x18, 0x2B, 0xB2, 0xAD, 0x15},  // Node 2
  {0x14, 0x08, 0x08, 0xA4, 0x8D, 0x61},  // Node 3
  {0x1C, 0xC3, 0xAB, 0xB3, 0x24, 0x8D},  // Node 4
  {0x82, 0xB5, 0x4E, 0xC3, 0x28, 0x74},  // Node 5 (replace)
  {0x88, 0x57, 0x21, 0x79, 0x47, 0xDD}   // Node 6 (replace)
};

struct NodeData {
  int id;
  char status[10];        // "SAFE" or "DANGER"
  unsigned long lastSeen;
  int adcValue;
  int congestion;         // number of people (0 for most nodes, live for node6)
};
NodeData network[MAX_NODES];

WebServer server(80);
bool webServerRunning = false;
int currentMaster = -1;

typedef struct {
  int id;
  char status[10];
  unsigned long timestamp;
  int adcValue;
  int congestion;         // added congestion field
} Message;

// ========== NETWORK TOPOLOGY ==========
float adj[MAX_NODES][MAX_NODES];
vector<int> exitNodes;
float heuristicValue[MAX_NODES];
bool graphInitialized = false;

// A* results
int nextHop[MAX_NODES];
float pathCost[MAX_NODES];
String pathString[MAX_NODES];

// Forward declarations
void initGraph();
float heuristic(int node);
float moveCost(int from, int to);
vector<int> aStar(int start, int goal);
void computeAllPaths();
bool isNodeAlive(int id);
bool isNodeDanger(int id);
float getSmokePenalty(int id);
float getCongestionPenalty(int id);
int findSafestNode();
float computePathCost(const vector<int>& path);
String jsonEscape(const String& s);
void updateLEDs();

// ========== ESP‑NOW RECEIVE CALLBACK ==========
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  Message msg;
  memcpy(&msg, data, sizeof(msg));
  if (msg.id > 0 && msg.id < MAX_NODES) {
    network[msg.id].id = msg.id;
    strcpy(network[msg.id].status, msg.status);
    network[msg.id].lastSeen = millis();
    network[msg.id].adcValue = msg.adcValue;
    network[msg.id].congestion = msg.congestion;
    Serial.printf("[%d] RECV from Node %d: %s (ADC=%d, congestion=%d)\n", 
                  NODE_ID, msg.id, msg.status, msg.adcValue, msg.congestion);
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
    .card { background: #1e293b; padding: 20px; border-radius: 12px; width: 160px; border-bottom: 5px solid #475569; transition: 0.3s; }
    .SAFE { border-color: #22c55e; }
    .DANGER { border-color: #ef4444; }
    .OFFLINE { opacity: 0.5; border-color: #475569; }
    .path-info { font-size: 12px; margin-top: 8px; color: #ccc; }
    select, button { padding: 8px; margin: 10px; background: #334155; color: white; border: none; border-radius: 5px; }
    .full-path { margin-top: 20px; padding: 15px; background: #1e293b; border-radius: 8px; }
  </style>
</head>
<body>
  <h1>🔥 FIRE MESH MONITOR</h1>
  <div id="nodes" class="container"></div>
  
  <div style="margin: 30px auto;">
    <h3>Show Full Evacuation Path for:</h3>
    <select id="nodeSelect"></select>
    <button onclick="showPath()">Show Path</button>
    <div id="fullPath" class="full-path"></div>
  </div>
  
  <div id="paths" style="margin-top: 30px;"></div>

  <script>
    async function update() {
      try {
        const res = await fetch('/status');
        const data = await res.json();
        let nodesHtml = '';
        let options = '';
        data.forEach(n => {
          nodesHtml += `
            <div class="card ${n.status ? n.status : 'OFFLINE'} ${!n.active ? 'OFFLINE' : ''}">
              <h3>NODE ${n.id}</h3>
              <p>${n.active ? n.status : 'LOST'}</p>
              <div class="path-info">ADC: ${n.adc} | Cong: ${n.cong}</div>
            </div>`;
          if (n.active) {
            options += `<option value="${n.id}">Node ${n.id}</option>`;
          }
        });
        document.getElementById('nodes').innerHTML = nodesHtml;
        document.getElementById('nodeSelect').innerHTML = options;
      } catch(e) { console.error(e); }
    }
    
    async function showPath() {
      const node = document.getElementById('nodeSelect').value;
      if (!node) return;
      try {
        const res = await fetch(`/path?node=${node}`);
        if (!res.ok) throw new Error('Server error');
        const data = await res.json();
        if (data.error) {
          document.getElementById('fullPath').innerHTML = `<span style="color:red;">Error: ${data.error}</span>`;
        } else {
          document.getElementById('fullPath').innerHTML = `
            <strong>Node ${node}</strong> → ${data.path}<br>
            <span style="color:#aaa;">Cost: ${data.cost === null ? '∞' : data.cost.toFixed(2)}</span>
          `;
        }
      } catch(e) {
        document.getElementById('fullPath').innerHTML = `<span style="color:red;">Failed to fetch path: ${e.message}</span>`;
      }
    }

    async function updatePaths() {
      try {
        const res = await fetch('/paths');
        const data = await res.json();
        let html = '<h2>Evacuation Paths (Next Hop)</h2><div class="container">';
        for (let id in data) {
          let node = data[id];
          let costDisplay = (node.cost === null) ? '∞' : node.cost.toFixed(2);
          html += `<div class="card">
            <h3>NODE ${id}</h3>
            <p>Next: ${node.next == -1 ? 'None' : node.next}</p>
            <div class="path-info">Cost: ${costDisplay}</div>
          </div>`;
        }
        html += '</div>';
        document.getElementById('paths').innerHTML = html;
      } catch(e) { console.error(e); }
    }
    
    setInterval(update, 2000);
    setInterval(updatePaths, 3000);
    update();
    updatePaths();
  </script>
</body>
</html>)rawliteral";

String jsonEscape(const String& s) {
  String out = "";
  for (char c : s) {
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else out += c;
  }
  return out;
}

void startWebServer() {
  if (!webServerRunning) {
    server.on("/", []() { server.send(200, "text/html", index_html); });
    server.on("/status", []() {
      String json = "[";
      for (int i = 1; i < MAX_NODES; i++) {
        bool active = (millis() - network[i].lastSeen < LEADER_TIMEOUT);
        json += "{\"id\":" + String(i) + ",\"active\":" + (active ? "true" : "false") +
                ",\"status\":\"" + String(network[i].status) + "\"" +
                ",\"adc\":" + String(network[i].adcValue) +
                ",\"cong\":" + String(network[i].congestion) + "}";
        if (i < MAX_NODES - 1) json += ",";
      }
      json += "]";
      server.send(200, "application/json", json);
    });
    server.on("/paths", []() {
      String json = "{";
      for (int i = 1; i <= NUM_NODES; i++) {
        if (i < 1 || i >= MAX_NODES) continue;
        json += "\"" + String(i) + "\":{";
        json += "\"next\":" + String(nextHop[i]) + ",";
        if (isinf(pathCost[i])) {
          json += "\"cost\":null";
        } else {
          json += "\"cost\":" + String(pathCost[i]);
        }
        json += "}";
        if (i < NUM_NODES) json += ",";
      }
      json += "}";
      server.send(200, "application/json", json);
    });
    server.on("/path", []() {
      if (server.hasArg("node")) {
        int node = server.arg("node").toInt();
        if (node >= 1 && node <= NUM_NODES) {
          String path = jsonEscape(pathString[node]);
          float cost = pathCost[node];
          String json = "{\"path\":\"" + path + "\",";
          if (isinf(cost)) {
            json += "\"cost\":null";
          } else {
            json += "\"cost\":" + String(cost);
          }
          json += "}";
          server.send(200, "application/json", json);
        } else {
          server.send(400, "application/json", "{\"error\":\"Invalid node\"}");
        }
      } else {
        server.send(400, "application/json", "{\"error\":\"Missing node parameter\"}");
      }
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
  for (int i = 1; i <= NUM_NODES; i++) {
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
  Message msg = {NODE_ID, "", millis(), network[NODE_ID].adcValue, network[NODE_ID].congestion};
  strcpy(msg.status, network[NODE_ID].status);
  for (int i = 0; i < NUM_NODES; i++) {
    if (i + 1 == NODE_ID) continue;
    esp_err_t result = esp_now_send(macList[i], (uint8_t *)&msg, sizeof(msg));
    if (result != ESP_OK) {
      Serial.printf("[%d] Send to Node %d failed: %d\n", NODE_ID, i+1, result);
    }
  }
}

// ========== SENSOR READING ==========
void updateSensorStatus() {
  static unsigned long lastRead = 0;
  if (millis() - lastRead < SENSOR_READ_INTERVAL) return;
  lastRead = millis();

  int adcValue = analogRead(sensorPinMap[NODE_ID]);
  network[NODE_ID].adcValue = adcValue;
  Serial.printf("[%d] Sensor ADC: %d\n", NODE_ID, adcValue);

  // Rolling average to reduce false positives
  static int readings[10] = {0};
  static int idx = 0;
  readings[idx] = adcValue;
  idx = (idx + 1) % 10;
  int avg = 0;
  for (int i = 0; i < 10; i++) avg += readings[i];
  avg /= 10;

  if (avg > SMOKE_THRESHOLD) {
    if (strcmp(network[NODE_ID].status, "DANGER") != 0) {
      strcpy(network[NODE_ID].status, "DANGER");
      Serial.printf("[%d] *** DANGER! Smoke detected! ***\n", NODE_ID);
    }
  } else {
    if (strcmp(network[NODE_ID].status, "SAFE") != 0) {
      strcpy(network[NODE_ID].status, "SAFE");
      Serial.printf("[%D] Safe\n", NODE_ID);
    }
  }
}

// ========== CONGESTION UPDATE (only for Node 6 with camera) ==========
void updateCongestion() {
#if NODE_ID == 6
  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate < 3000) return; // update every 3 seconds
  lastUpdate = millis();
  
  // TODO: Implement actual face detection with ESP32-CAM
  // For demo, we can simulate congestion by reading a serial input or using a button.
  // Here we'll use a dummy value that you can replace.
  static int simulatedPeople = 0;
  // Toggle between 0 and 5 every 10 seconds for demonstration
  if ((millis() / 10000) % 2 == 0) simulatedPeople = 0;
  else simulatedPeople = 5;
  
  network[NODE_ID].congestion = simulatedPeople;
  Serial.printf("[%d] Congestion updated: %d\n", NODE_ID, network[NODE_ID].congestion);
#endif
}

// ========== LED CONTROL ==========
void updateLEDs() {
  bool isDanger = isNodeDanger(NODE_ID);
  bool isAlive = isNodeAlive(NODE_ID);
  if (!isAlive) {
    digitalWrite(ledGreenPin[NODE_ID], LOW);
    digitalWrite(ledRedPin[NODE_ID], LOW);
  } else if (isDanger) {
    digitalWrite(ledGreenPin[NODE_ID], LOW);
    digitalWrite(ledRedPin[NODE_ID], HIGH);
  } else {
    digitalWrite(ledGreenPin[NODE_ID], HIGH);
    digitalWrite(ledRedPin[NODE_ID], LOW);
  }
}

// ========== ROUTING HELPER FUNCTIONS ==========
bool isNodeAlive(int id) {
  if (id < 1 || id > NUM_NODES) return false;
  if (network[id].id == 0) return false;
  return (millis() - network[id].lastSeen) < LEADER_TIMEOUT;
}

bool isNodeDanger(int id) {
  if (!isNodeAlive(id)) return false;
  return strcmp(network[id].status, "DANGER") == 0;
}

float getSmokePenalty(int id) {
  if (!isNodeAlive(id)) return 0;
  if (isNodeDanger(id)) return 0;
  int adc = network[id].adcValue;
  return (adc / 4095.0) * 0.1;   // max 0.1
}

float getCongestionPenalty(int id) {
  if (!isNodeAlive(id)) return 0;
  int cong = network[id].congestion;
  // Small penalty per person, max 0.05 (for 50 people)
  return cong * 0.001;   // 0.001 per person, so 50 people = 0.05
}

float moveCost(int from, int to) {
  if (adj[from][to] == 0) return INFINITY;
  if (isNodeDanger(to)) return INFINITY;
  return adj[from][to] + getSmokePenalty(to) + getCongestionPenalty(to);
}

float heuristic(int node) {
  return heuristicValue[node];
}

vector<int> aStar(int start, int goal) {
  vector<int> path;
  if (start == goal) {
    path.push_back(start);
    return path;
  }
  if (!isNodeAlive(start) || !isNodeAlive(goal)) return path;

  using Node = pair<float, int>;
  priority_queue<Node, vector<Node>, greater<Node>> pq;
  float dist[MAX_NODES];
  int prev[MAX_NODES];
  for (int i = 0; i < MAX_NODES; i++) {
    dist[i] = INFINITY;
    prev[i] = -1;
  }
  dist[start] = 0;
  pq.push({0 + heuristic(start), start});

  while (!pq.empty()) {
    float f = pq.top().first;
    int u = pq.top().second;
    pq.pop();
    if (u == goal) break;
    if (f > dist[u] + heuristic(u)) continue;

    for (int v = 1; v <= NUM_NODES; v++) {
      float cost = moveCost(u, v);
      if (cost >= INFINITY) continue;
      float newDist = dist[u] + cost;
      if (newDist < dist[v]) {
        dist[v] = newDist;
        prev[v] = u;
        pq.push({newDist + heuristic(v), v});
      }
    }
  }

  if (prev[goal] != -1 || start == goal) {
    int cur = goal;
    while (cur != -1) {
      path.push_back(cur);
      cur = prev[cur];
    }
    reverse(path.begin(), path.end());
  }
  return path;
}

int findSafestNode() {
  int best = -1;
  float bestScore = INFINITY;
  for (int i = 1; i <= NUM_NODES; i++) {
    if (isNodeAlive(i)) {
      float score = network[i].adcValue;
      if (score < bestScore) {
        bestScore = score;
        best = i;
      }
    }
  }
  return best;
}

float computePathCost(const vector<int>& path) {
  if (path.size() < 2) return 0;
  float cost = 0;
  for (size_t i = 0; i < path.size()-1; i++) {
    cost += moveCost(path[i], path[i+1]);
  }
  return cost;
}

void computeAllPaths() {
  vector<int> safeExits;
  for (int e : exitNodes) {
    if (isNodeAlive(e) && !isNodeDanger(e)) safeExits.push_back(e);
  }

  for (int node = 1; node <= NUM_NODES; node++) {
    if (!isNodeAlive(node)) {
      nextHop[node] = -1;
      pathCost[node] = INFINITY;
      pathString[node] = "Offline";
      continue;
    }

    if (safeExits.empty()) {
      int target = findSafestNode();
      if (target == -1) {
        nextHop[node] = -1;
        pathCost[node] = INFINITY;
        pathString[node] = "No safe zone";
        continue;
      }
      vector<int> path = aStar(node, target);
      if (path.size() >= 2) {
        nextHop[node] = path[1];
        pathCost[node] = computePathCost(path);
        pathString[node] = "";
        for (size_t i = 0; i < path.size(); i++) {
          if (i > 0) pathString[node] += " → ";
          pathString[node] += String(path[i]);
        }
      } else if (path.size() == 1) {
        nextHop[node] = node;
        pathCost[node] = 0;
        pathString[node] = String(node);
      } else {
        nextHop[node] = -1;
        pathCost[node] = INFINITY;
        pathString[node] = "No path";
      }
    } else {
      float bestCost = INFINITY;
      int bestNext = -1;
      vector<int> bestPath;
      for (int e : safeExits) {
        vector<int> path = aStar(node, e);
        if (path.size() >= 2) {
          float cost = computePathCost(path);
          if (cost < bestCost) {
            bestCost = cost;
            bestNext = path[1];
            bestPath = path;
          }
        } else if (path.size() == 1) {
          bestCost = 0;
          bestNext = node;
          bestPath = path;
        }
      }
      if (bestNext != -1) {
        nextHop[node] = bestNext;
        pathCost[node] = bestCost;
        pathString[node] = "";
        for (size_t i = 0; i < bestPath.size(); i++) {
          if (i > 0) pathString[node] += " → ";
          pathString[node] += String(bestPath[i]);
        }
      } else {
        nextHop[node] = -1;
        pathCost[node] = INFINITY;
        pathString[node] = "No path";
      }
    }
  }
}

// ========== GRAPH INITIALIZATION ==========
void initGraph() {
  // Clear adjacency
  for (int i = 0; i < MAX_NODES; i++)
    for (int j = 0; j < MAX_NODES; j++)
      adj[i][j] = 0;

  auto addEdge = [&](int u, int v, float dist) {
    adj[u][v] = dist;
    adj[v][u] = dist;
  };

  // ------------------- Graph Definition (6 nodes) -------------------
  // Existing 4-node network
  addEdge(1, 2, 1.0);
  addEdge(1, 3, 1.0);
  addEdge(1, 4, 1.0);
  addEdge(3, 4, 1.0);
  
  // New nodes
  addEdge(2, 5, 1.0);   // Node 5 connected to node 2
  addEdge(3, 5, 1.0);   // Node 5 also connected to node 3
  addEdge(1, 6, 1.0);   // Node 6 connected to node 1
  addEdge(4, 6, 1.0);   // Node 6 connected to node 4
  addEdge(5, 6, 1.0);   // Optional: direct link 5-6

  // ---------------------------------------------------------------

  // Define exit nodes (safe places to evacuate)
  exitNodes.clear();
  exitNodes.push_back(3);
  exitNodes.push_back(4);
  // Optionally add node 5 as an exit if desired (for demo, we keep 3,4 as exits)

  // Precompute heuristic (minimum number of hops to any exit) using BFS
  int dist[MAX_NODES];
  for (int i = 0; i < MAX_NODES; i++) dist[i] = 999;
  queue<int> q;
  for (int e : exitNodes) {
    dist[e] = 0;
    q.push(e);
  }
  while (!q.empty()) {
    int u = q.front(); q.pop();
    for (int v = 1; v <= NUM_NODES; v++) {
      if (adj[u][v] > 0 && dist[v] > dist[u] + 1) {
        dist[v] = dist[u] + 1;
        q.push(v);
      }
    }
  }
  for (int i = 1; i <= NUM_NODES; i++) {
    heuristicValue[i] = dist[i];
  }

  graphInitialized = true;
  Serial.println("Graph initialized.");
}

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Configure LED pins
  pinMode(ledGreenPin[NODE_ID], OUTPUT);
  pinMode(ledRedPin[NODE_ID], OUTPUT);
  digitalWrite(ledGreenPin[NODE_ID], LOW);
  digitalWrite(ledRedPin[NODE_ID], LOW);

  initGraph();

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
  network[NODE_ID].adcValue = 0;
  network[NODE_ID].congestion = 0;

  // 5. Configure ADC
  analogReadResolution(12);
  pinMode(sensorPinMap[NODE_ID], INPUT);

  Serial.printf("Node %d ready. AP SSID: FireNode_%d, IP: 192.168.4.1\n", NODE_ID, NODE_ID);
  Serial.printf("Sensor pin: GPIO%d, Threshold: %d\n", sensorPinMap[NODE_ID], SMOKE_THRESHOLD);
}

// ========== LOOP ==========
unsigned long lastHeartbeat = 0;
unsigned long lastElectionCheck = 0;
unsigned long lastPathUpdate = 0;

void loop() {
  if (webServerRunning) server.handleClient();

  updateSensorStatus();
  updateCongestion();   // only does something for node 6
  updateLEDs();

  if (millis() - lastHeartbeat >= HEARTBEAT_INTERVAL) {
    sendHeartbeatToAll();
    network[NODE_ID].lastSeen = millis();
    lastHeartbeat = millis();
  }

  if (millis() - lastElectionCheck >= ELECTION_INTERVAL) {
    updateLeadership();
    lastElectionCheck = millis();
  }

  if (currentMaster == NODE_ID && millis() - lastPathUpdate >= PATH_UPDATE_INTERVAL) {
    computeAllPaths();
    lastPathUpdate = millis();
  }

  delay(10);
}