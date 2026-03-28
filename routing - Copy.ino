#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>
#include <esp_wifi.h>
#include <vector>
#include <queue>
#include <cmath>
using namespace std;

// ========== CONFIGURATION ==========
#define NODE_ID 4            // 1, 2, 3, 4
#define MAX_NODES 6
#define NUM_NODES 4          // actual number of ESP32s
#define HEARTBEAT_INTERVAL 2000
#define LEADER_TIMEOUT     10000
#define ELECTION_INTERVAL  5000

// Sensor configuration
#define SENSOR_PIN 34       // ADC pin connected to MQ-2 output
#define SMOKE_THRESHOLD 500 // Calibrate (0-4095)
#define SENSOR_READ_INTERVAL 500 // ms

// Routing configuration
#define PATH_UPDATE_INTERVAL 3000 // ms: how often master recomputes paths

// List of all node MACs (AP MACs)
uint8_t macList[][6] = {
  {0xF4, 0x65, 0x0B, 0x57, 0xCD, 0x11},  // Node 1
  {0x38, 0x18, 0x2B, 0xB2, 0xAD, 0x15},  // Node 2
  {0x14, 0x08, 0x08, 0xA4, 0x8D, 0x61},  // Node 3
  {0x1C, 0xC3, 0xAB, 0xB3, 0x24, 0x8D}   // Node 4
};

struct NodeData {
  int id;
  char status[10];        // "SAFE" or "DANGER"
  unsigned long lastSeen;
  int adcValue;           // latest analog reading (0-4095)
};
NodeData network[MAX_NODES];

WebServer server(80);
bool webServerRunning = false;
int currentMaster = -1;

// Message exchanged over ESP‑NOW (includes ADC value)
typedef struct {
  int id;
  char status[10];
  unsigned long timestamp;
  int adcValue;
} Message;

// ========== NETWORK TOPOLOGY ==========
float adj[MAX_NODES][MAX_NODES];
vector<int> exitNodes;                     // list of exit node IDs
float heuristicValue[MAX_NODES];           // precomputed heuristic (hops to nearest exit)
bool graphInitialized = false;

// A* results
int nextHop[MAX_NODES];    // -1 if no path
float pathCost[MAX_NODES];
String pathString[MAX_NODES];  // full path as a string like "1→2→3"

// Forward declarations
void initGraph();
float heuristic(int node);
float moveCost(int from, int to);
vector<int> aStar(int start, int goal);
void computeAllPaths();
bool isNodeAlive(int id);
bool isNodeDanger(int id);
float getSmokePenalty(int id);
int findSafestNode();
float computePathCost(const vector<int>& path);
String jsonEscape(const String& s);

// ========== ESP‑NOW RECEIVE CALLBACK ==========
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  Message msg;
  memcpy(&msg, data, sizeof(msg));
  if (msg.id > 0 && msg.id < MAX_NODES) {
    network[msg.id].id = msg.id;
    strcpy(network[msg.id].status, msg.status);
    network[msg.id].lastSeen = millis();
    network[msg.id].adcValue = msg.adcValue;
    Serial.printf("[%d] RECV from Node %d: %s (ADC=%d)\n", NODE_ID, msg.id, msg.status, msg.adcValue);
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
              <div class="path-info">ADC: ${n.adc}</div>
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
                ",\"adc\":" + String(network[i].adcValue) + "}";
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
  for (int i = 1; i <= NUM_NODES; i++) {          // only actual nodes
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
  Message msg = {NODE_ID, "", millis(), network[NODE_ID].adcValue};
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

  int adcValue = analogRead(SENSOR_PIN);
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
      Serial.printf("[%d] Safe\n", NODE_ID);
    }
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
  if (adc <= SMOKE_THRESHOLD) return 0;
  float penalty = (adc - SMOKE_THRESHOLD) / 500.0;
  if (penalty > 5.0) penalty = 5.0;
  return penalty;
}
float getSmokePenalty(int id) {
  if (!isNodeAlive(id)) return 0;
  if (isNodeDanger(id)) return 0;   // danger nodes are blocked elsewhere, but we keep 0 here
  int adc = network[id].adcValue;
  // Small penalty proportional to ADC, even below threshold
  // Range: 0.0 (ADC=0) to 0.1 (ADC=4095)
  return (adc / 4095.0) * 0.1;
}

float moveCost(int from, int to) {
  if (adj[from][to] == 0) return INFINITY;
  if (isNodeDanger(to)) return INFINITY;
  return adj[from][to] + getSmokePenalty(to);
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

  // ------------------- Graph Definition -------------------
  addEdge(1, 2, 1.0);
  addEdge(1, 3, 1.0);
  addEdge(1, 4, 1.0);
  addEdge(3, 4, 1.0);

  // -------------------------------------------------------

  // Define exit nodes
  exitNodes.clear();
  exitNodes.push_back(3);
  exitNodes.push_back(4);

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

  // 5. Configure ADC
  analogReadResolution(12);
  pinMode(SENSOR_PIN, INPUT);

  Serial.printf("Node %d ready. AP SSID: FireNode_%d, IP: 192.168.4.1\n", NODE_ID, NODE_ID);
  Serial.printf("Sensor pin: GPIO%d, Threshold: %d\n", SENSOR_PIN, SMOKE_THRESHOLD);
}

// ========== LOOP ==========
unsigned long lastHeartbeat = 0;
unsigned long lastElectionCheck = 0;
unsigned long lastPathUpdate = 0;

void loop() {
  if (webServerRunning) server.handleClient();

  updateSensorStatus();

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