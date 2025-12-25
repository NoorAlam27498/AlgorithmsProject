#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <limits>
#include <fstream>
#include "json.hpp"
#include <chrono>
using json = nlohmann::json;
using namespace std;
using namespace chrono;

// color constants and alpha, beta and gamma for weight function
#define BLUE1  "\033[38;5;39m"
#define YELLOW1 "\033[38;5;228m"
#define RED1 "\033[38;5;203m"
#define GREEN1 "\033[38;5;82m"
#define RESET "\033[0m"

const double ALPHA = 1.0;
const double BETA = 1.0;
const double GAMMA = 1.0;
const double INF_DIST = 1e9; // Used for G cost in A*

// Edge, Vehicle and Node structures

struct Edge {
    int to;
    int cost;
    double reliability;
};

struct Node {
    int demand;
    int priority;
};

struct Vehicle {
    int capacity;
    vector<int> route;
    int totalCost = 0;
    double totalReliabilityLoss = 0.0;
    int idleTime = 0;
};

//Graph Structure

struct Graph {
    int N;
    vector<vector<Edge>> adj;

    Graph(int n) : N(n), adj(n) {}

    void addEdge(int u, int v, int cost, double rel) {
        adj[u].push_back({ v, cost, rel });
        adj[v].push_back({ u, cost, rel });
    }
};

//Multi objective weight function

double edgeWeightedCost(const Edge& e) {
    return (ALPHA + GAMMA) * e.cost + BETA * (1.0 - e.reliability);
}

// A* search algorithm

double heuristic(int a, int b) {
    return abs(a - b) * (ALPHA + GAMMA);
}

double Astar(const Graph& G, int start, int goal, vector<int>& parent) {

    vector<double> g(G.N, INF_DIST);
    vector<bool> visited(G.N, false);

    parent.assign(G.N, -1);
    g[start] = 0;

    using P = pair<double, int>;
    priority_queue<P, vector<P>, greater<P>> pq;

    pq.push({ heuristic(start, goal), start });

    while (!pq.empty()) {
        auto p = pq.top();
        double f = p.first;
        int u = p.second;
        pq.pop();

        if (visited[u]) continue;
        visited[u] = true;
        if (u == goal) break;

        for (auto& e : G.adj[u]) {
            int v = e.to;
            double weighted_cost = edgeWeightedCost(e);
            double ng = g[u] + weighted_cost;

            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = u;
                pq.push({ g[v] + heuristic(v, goal), v });
            }
        }
    }

    return (parent[goal] == -1) ? INF_DIST : g[goal];
}

//path reconstruction

int buildPath(const Graph& G, int start, int goal,
    const vector<int>& parent,
    vector<int>& path,
    double& rLoss)
{
    vector<int> rev;
    int cur = goal;
    while (cur != -1) {
        rev.push_back(cur);
        cur = parent[cur];
    }
    reverse(rev.begin(), rev.end());
    path = rev;

    int cost = 0;
    rLoss = 0;

    for (int i = 0; i + 1 < (int)path.size(); i++) {
        int u = path[i], v = path[i + 1];
        for (auto& e : G.adj[u]) {
            if (e.to == v) {
                cost += e.cost;
                rLoss += (1 - e.reliability);
            }
        }
    }
    return cost;
}

//knapsack

vector<int> knapsack(const vector<Node>& nodes, int cap) {
    int N = (int)nodes.size() - 1;
    vector<vector<int>> dp(N + 1, vector<int>(cap + 1, 0));

    for (int i = 1; i <= N; i++) {
        for (int w = 0; w <= cap; w++) {
            dp[i][w] = dp[i - 1][w];
            if (nodes[i].demand <= w) {
                dp[i][w] = max(dp[i][w],
                    dp[i - 1][w - nodes[i].demand] + nodes[i].priority);
            }
        }
    }

    vector<int> sel((size_t)N + 1, 0);
    int w = cap;
    for (int i = N; i >= 1; i--) {
        if (dp[i][w] != dp[i - 1][w]) {
            sel[i] = 1;
            w -= nodes[i].demand;
        }
    }
    return sel;
}

//Route Builder

void buildRoute(const Graph& G, Vehicle& V, const vector<int>& sel) {
    V.route.clear();
    V.route.push_back(0);

    vector<int> selected_nodes;
    for (int i = 1; i < G.N; ++i) {
        if (i < (int)sel.size() && sel[i]) {
            selected_nodes.push_back(i);
        }
    }

    int current = 0;
    vector<bool> used(G.N, false);

    while (true) {
        int bestNode = -1;
        double bestCost = INF_DIST;

        for (int i = 1; i < G.N; i++) {
            if (i < (int)sel.size() && sel[i] && !used[i]) {
                vector<int> temp_parent;
                double cost = Astar(G, current, i, temp_parent);

                if (cost < bestCost) {
                    bestCost = cost;
                    bestNode = i;
                }
            }
        }

        if (bestNode == -1) break;

        vector<int> parent2, seg;
        double rloss;
        Astar(G, current, bestNode, parent2);
        int cost = buildPath(G, current, bestNode, parent2, seg, rloss);

        for (size_t i = 1; i < seg.size(); i++)
            V.route.push_back(seg[i]);

        used[bestNode] = true;
        V.totalCost += cost;
        V.totalReliabilityLoss += rloss;

        current = bestNode;
    }

    vector<int> parent3, seg2;
    double rloss2;
    Astar(G, current, 0, parent3);
    int c2 = buildPath(G, current, 0, parent3, seg2, rloss2);

    for (size_t i = 1; i < seg2.size(); i++)
        V.route.push_back(seg2[i]);

    V.totalCost += c2;
    V.totalReliabilityLoss += rloss2;

    V.idleTime = V.capacity;
}



//main


int main() {

    ifstream file("input.json");
    if (!file.is_open()) {
        cout << RED1 << "ERROR: Could not open input.json\n" << RESET;
        return 1;
    }

    json data;
    file >> data;
    file.close();

    int N = data["nodes"].size();
    vector<Node> allNodes(N);
    vector<Node> availableNodes(N);

    for (int i = 0; i < N; i++) {
        allNodes[i].demand = data["nodes"][i]["demand"];
        allNodes[i].priority = data["nodes"][i]["priority"];
        availableNodes[i] = allNodes[i];
    }

    Graph G(N);

    for (auto& e : data["edges"]) {
        int u = e["u"];
        int v = e["v"];
        int cost = e["cost"];
        double rel = e["reliability"];
        G.addEdge(u, v, cost, rel);
    }

    vector<Vehicle> vehicles;

    for (auto& v : data["vehicles"]) {
        Vehicle temp;
        temp.capacity = v["capacity"];
        vehicles.push_back(temp);
    }


    auto start = high_resolution_clock::now(); // ccomputation starts here


    for (auto& v : vehicles) {
        vector<int> sel = knapsack(availableNodes, v.capacity);
        buildRoute(G, v, sel);

        for (int i = 1; i < N; ++i) {
            if (sel[i]) {
                availableNodes[i].demand = 0;
                availableNodes[i].priority = 0;
            }
        }
    }

    double totalCost = 0, totalRel = 0, totalIdle = 0;

    cout << BLUE1 << "\n==================== RESULTS ====================\n" << RESET;

    for (int i = 0; i < (int)vehicles.size(); i++) {
        auto& v = vehicles[i];

        cout << YELLOW1 << "\n Vehicle " << i + 1 << " Route: " << RESET;
        for (int x : v.route) cout << x << " ";

        vector<int> unique_nodes;
        for (int x : v.route) {
            if (x != 0 && find(unique_nodes.begin(), unique_nodes.end(), x) == unique_nodes.end())
                unique_nodes.push_back(x);
        }

        cout << GREEN1 << "\n Customers Served: " << RESET;
        for (int x : unique_nodes) cout << x << " ";
        cout << "\n";

        cout << BLUE1 << "\nDelivered Capacity Used = "
            << (v.capacity - v.idleTime) << RESET;

        cout << RED1 << "\nTotal Cost = " << v.totalCost << RESET;
        cout << RED1 << "\nReliability Loss = " << v.totalReliabilityLoss << RESET;
        cout << YELLOW1 << "\nIdle = " << v.idleTime << "\n" << RESET;

        totalCost += v.totalCost;
        totalRel += v.totalReliabilityLoss;
        totalIdle += v.idleTime;
    }


    auto stop = high_resolution_clock::now();  // End timer
    auto duration = duration_cast<milliseconds>(stop - start);  // duration in milliseconds

    cout << BLUE1 << "\nTotal Running Time: " << duration.count() << " ms" << RESET << endl;



    double totalCombinedCost = totalCost;

    int totalEdges = 0;
    for (auto& v : vehicles) {
        totalEdges += (int)v.route.size() - 1;
    }

    double avgReliability = 1.0;
    if (totalEdges > 0) {
        avgReliability = 1.0 - (totalRel / totalEdges);
    }

    double deliveredPriority = 0, totalPriority = 0;

    for (int i = 1; i < allNodes.size(); i++) {
        totalPriority += allNodes[i].priority;
    }

    vector<int> visited(allNodes.size(), 0);
    for (auto& v : vehicles) {
        for (int x : v.route) {
            if (x != 0) visited[x] = 1;
        }
    }

    for (int i = 1; i < allNodes.size(); i++) {
        if (visited[i]) deliveredPriority += allNodes[i].priority;
    }

    double priorityScore = deliveredPriority / totalPriority;

    cout << BLUE1 << "\n========= Extra Metrics =========" << RESET;

    cout << RED1 << "\nTotal Combined Cost : " << totalCombinedCost << RESET;
    cout << GREEN1 << "\nAverage Reliability : " << avgReliability << RESET;
    cout << YELLOW1 << "\nPriority Satisfaction Score : " << priorityScore << "\n" << RESET;

    return 0;
}
