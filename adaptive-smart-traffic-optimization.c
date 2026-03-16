
#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <time.h>

#define MAX 100
#define INF 99999

int graph[MAX][MAX];
int V;

/* ---------- GRAPH CREATION ---------- */

void createGraph() {
    int edges, u, v, weight;

    printf("Enter number of vertices: ");
    scanf("%d", &V);

    for(int i = 0; i < V; i++) {
        for(int j = 0; j < V; j++) {
            if(i == j)
                graph[i][j] = 0;
            else
                graph[i][j] = INF;
        }
    }

    printf("Enter number of edges: ");
    scanf("%d", &edges);

    for(int i = 0; i < edges; i++) {
        printf("Enter edge (u v weight): ");
        scanf("%d %d %d", &u, &v, &weight);
        graph[u][v] = weight;
        graph[v][u] = weight;
    }
}

/* ---------- TRAFFIC SIMULATION ---------- */

void simulateTraffic(int type) {

    if(type == 1) {
        printf("\nPeak Hour Traffic Activated\n");
        for(int i = 0; i < V; i++)
            for(int j = 0; j < V; j++)
                if(graph[i][j] != INF && i != j)
                    graph[i][j] += 5;
    }

    else if(type == 2) {
        int u, v;
        printf("Enter road to block (u v): ");
        scanf("%d %d", &u, &v);
        graph[u][v] = INF;
        graph[v][u] = INF;
        printf("Road Blocked\n");
    }
}

/* ---------- DENSITY ---------- */

float calculateDensity() {
    int edges = 0;

    for(int i = 0; i < V; i++)
        for(int j = i+1; j < V; j++)
            if(graph[i][j] != INF)
                edges++;

    return (float)edges / (V*(V-1)/2);
}

/* ---------- PATH PRINT ---------- */

void printPath(int parent[], int j) {
    if(parent[j] == -1)
        return;

    printPath(parent, parent[j]);
    printf("%d ", j);
}

/* ---------- DIJKSTRA ---------- */

void dijkstra(int source, int destination) {

    int dist[MAX], visited[MAX], parent[MAX];

    for(int i = 0; i < V; i++) {
        dist[i] = INF;
        visited[i] = 0;
        parent[i] = -1;
    }

    dist[source] = 0;

    for(int count = 0; count < V-1; count++) {
        int min = INF, u = -1;

        for(int i = 0; i < V; i++)
            if(!visited[i] && dist[i] <= min) {
                min = dist[i];
                u = i;
            }

        if(u == -1) break;

        visited[u] = 1;

        for(int v = 0; v < V; v++)
            if(!visited[v] && graph[u][v] != INF &&
               dist[u] + graph[u][v] < dist[v]) {

                dist[v] = dist[u] + graph[u][v];
                parent[v] = u;
            }
    }

    printf("\nShortest distance: %d\n", dist[destination]);
    printf("Path: %d ", source);
    printPath(parent, destination);
    printf("\n");
}

/* ---------- A* ---------- */

int heuristic(int current, int goal) {
    return abs(goal - current);
}

void aStar(int source, int goal) {

    int dist[MAX], visited[MAX], parent[MAX];

    for(int i = 0; i < V; i++) {
        dist[i] = INF;
        visited[i] = 0;
        parent[i] = -1;
    }

    dist[source] = 0;

    for(int count = 0; count < V-1; count++) {

        int min = INF, u = -1;

        for(int i = 0; i < V; i++) {
            int f_cost = dist[i] + heuristic(i, goal);
            if(!visited[i] && f_cost <= min) {
                min = f_cost;
                u = i;
            }
        }

        if(u == -1) break;

        visited[u] = 1;

        for(int v = 0; v < V; v++)
            if(!visited[v] && graph[u][v] != INF &&
               dist[u] + graph[u][v] < dist[v]) {

                dist[v] = dist[u] + graph[u][v];
                parent[v] = u;
            }
    }

    printf("\nA* Shortest distance: %d\n", dist[goal]);
    printf("Path: %d ", source);
    printPath(parent, goal);
    printf("\n");
}

/* ---------- FLOYD WARSHALL ---------- */

void floydWarshallWithPath(int source, int destination) {

    int dist[MAX][MAX];
    int next[MAX][MAX];

    for(int i = 0; i < V; i++)
        for(int j = 0; j < V; j++) {
            dist[i][j] = graph[i][j];
            if(graph[i][j] != INF && i != j)
                next[i][j] = j;
            else
                next[i][j] = -1;
        }

    for(int k = 0; k < V; k++)
        for(int i = 0; i < V; i++)
            for(int j = 0; j < V; j++)
                if(dist[i][k] + dist[k][j] < dist[i][j]) {
                    dist[i][j] = dist[i][k] + dist[k][j];
                    next[i][j] = next[i][k];
                }

    if(next[source][destination] == -1) {
        printf("No path exists\n");
        return;
    }

    printf("\nFloyd Shortest distance: %d\n", dist[source][destination]);
    printf("Path: %d ", source);

    while(source != destination) {
        source = next[source][destination];
        printf("%d ", source);
    }
    printf("\n");
}

/* ---------- ADAPTIVE SELECTION ---------- */

void selectAlgorithm(int source, int destination, int emergency, int multipleQueries) {

    float density = calculateDensity();
    clock_t start, end;

    printf("\nGraph Density: %.2f\n", density);

    start = clock();

    if(emergency == 1) {
        printf("Using A* Algorithm\n");
        aStar(source, destination);
    }
    else if(density < 0.3) {
        printf("Using Dijkstra Algorithm\n");
        dijkstra(source, destination);
    }
    else if(multipleQueries == 1) {
        printf("Using Floyd-Warshall Algorithm\n");
        floydWarshallWithPath(source, destination);
    }
    else {
        printf("Using Dijkstra Algorithm\n");
        dijkstra(source, destination);
    }

    end = clock();

    printf("Execution Time: %f seconds\n",
           ((double)(end - start))/CLOCKS_PER_SEC);
}

/* ---------- MAIN ---------- */

int main() {

    int source, destination;
    int emergency, multipleQueries;
    int trafficType;

    createGraph();

    printf("\nTraffic Simulation Options:\n");
    printf("0 - Normal\n1 - Peak Hour\n2 - Road Block\n");
    scanf("%d", &trafficType);

    if(trafficType != 0)
        simulateTraffic(trafficType);

    printf("Enter source and destination: ");
    scanf("%d %d", &source, &destination);

    printf("Emergency? (1-Yes / 0-No): ");
    scanf("%d", &emergency);

    printf("Multiple Queries? (1-Yes / 0-No): ");
    scanf("%d", &multipleQueries);

    selectAlgorithm(source, destination, emergency, multipleQueries);

    return 0;
}
