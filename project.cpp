// ============================================================================
//  UNIVERSITY NAVIGATION AND PATHFINDING SYSTEM
//  A menu-driven C++ console application that finds routes between campus
//  locations using Breadth-First Search (BFS) and Depth-First Search (DFS).
//

//
//  Structure (matches the project proposal):
//    Module 1 - CampusMap      : 2D array map, locations, graph, validation
//    Module 2 - Pathfinder     : BFS (queue) and DFS (stack), path rebuilding
//    Module 3 - RouteDisplay   : highlighted map, directions, total steps
//    Main menu - NavigationApp : ties the three modules together
// ============================================================================

#include <algorithm>    
#include <iostream>      
#include <queue>       
#include <sstream>    
#include <stack>      
#include <string>         
#include <utility>       
#include <vector>       

using namespace std;

// ----------------------------------------------------------------------------
//  Shared types
// ----------------------------------------------------------------------------

enum class Algorithm { BFS, DFS };

struct Location {
    char   symbol;   // letter drawn on the map
    string name;     // full name shown to the user
    int    row;
    int    col;
};

struct SearchResult {
    bool        found = false;
    vector<int> path;              // node ids from start to destination
    int         nodesExplored = 0; 
};

static const int NO_NODE = -1;

// ============================================================================
//  MODULE 1: CAMPUS MAP AND LOCATION MANAGEMENT
//  Data structures: two-dimensional array (grid) and graph (adjacency list).
// ============================================================================
class CampusMap {
public:
    CampusMap() {
        // Map legend: '#' = building/wall, '.' = walkable path, letters = locations.
        // The cell at (9,27) is a gate that option 6 can close so the Science
        // Block becomes unreachable (demonstrates the "no route" message).
        buildGrid();
        buildLocations();
        buildGraph();
    }

    // ---- basic information ----------------------------------------------
    int rows() const { 
	return static_cast<int>(grid_.size()); 
	}
    int cols() const { return static_cast<int>(grid_[0].size()); }
    int nodeId(int r, int c) const { return r * cols() + c; }
    int rowOf(int id) const { return id / cols(); }
    int colOf(int id) const { return id % cols(); }
    char cellAt(int r, int c) const { return grid_[r][c]; }

    const vector<Location>& locations() const { return locations_; }
    const vector<int>& neighbours(int id) const { return adjacency_[id]; }

    int locationNode(int index) const {
        return nodeId(locations_[index].row, locations_[index].col);
    }

    // Returns the index of the location standing on this node, or -1.
    int locationAtNode(int id) const {
        for (size_t i = 0; i < locations_.size(); ++i)
            if (locationNode(static_cast<int>(i)) == id) return static_cast<int>(i);
        return -1;
    }

    // ---- validation ------------------------------------------------------
    bool inBounds(int r, int c) const {
        return r >= 0 && r < rows() && c >= 0 && c < cols();
    }
    bool isWalkable(int r, int c) const {
        if (!inBounds(r, c)) return false;
        char ch = grid_[r][c];
        return ch != '#' && ch != 'X';
    }
    bool isValidLocationIndex(int index) const {
        return index >= 0 && index < static_cast<int>(locations_.size());
    }
    // A location is usable only if it is on a walkable (not blocked) cell.
    bool isLocationUsable(int index) const {
        return isValidLocationIndex(index) &&
               isWalkable(locations_[index].row, locations_[index].col);
    }

    // ---- construction barrier (demo of an unreachable destination) -------
    bool toggleBarrier() {
        char& cell = grid_[BARRIER_ROW][BARRIER_COL];
        cell = (cell == 'X') ? '.' : 'X';
        buildGraph();
        return cell == 'X';
    }
    bool barrierClosed() const { return grid_[BARRIER_ROW][BARRIER_COL] == 'X'; }

private:
    static const int BARRIER_ROW = 9;
    static const int BARRIER_COL = 27;

    vector<string>   grid_;       // the 2D map
    vector<Location> locations_;  // named destinations
    vector<vector<int> > adjacency_; // graph: node id -> walkable neighbours

    void buildGrid() {
        grid_ = {
            "########################################",
            "#G.....................................#",
            "#.######.#######.#####.#######.#######.#",
            "#.######.#######.#####.#######.#######.#",
            "#.######.#######.#####.#######.#######.#",
            "#......L......................A........#",
            "#.#####.#####.######.####.##############",
            "#.#####.#####.######.####.##############",
            "#.#####.#####.######.####.##############",
            "#.......D............C.......B.........#",
            "########################################"
        };
    }

    void buildLocations() {
        struct Def { char symbol; const char* name; };
        const Def defs[] = {
            {'G', "Main Gate"},
            {'L', "Library"},
            {'C', "Cafeteria"},
            {'D', "Computer Department"},
            {'A', "Administration Office"},
            {'B', "Science Block"}
        };
        for (size_t d = 0; d < sizeof(defs) / sizeof(defs[0]); ++d) {
            for (int r = 0; r < rows(); ++r)
                for (int c = 0; c < cols(); ++c)
                    if (grid_[r][c] == defs[d].symbol)
                        locations_.push_back({defs[d].symbol, defs[d].name, r, c});
        }
    }

    // Graph representation: every walkable cell is a node; edges join
    // walkable cells that are neighbours (up, down, left, right).
    void buildGraph() {
        static const int dr[4] = {-1, 1, 0, 0};
        static const int dc[4] = {0, 0, -1, 1};
        adjacency_.assign(rows() * cols(), vector<int>());
        for (int r = 0; r < rows(); ++r) {
            for (int c = 0; c < cols(); ++c) {
                if (!isWalkable(r, c)) continue;
                for (int k = 0; k < 4; ++k) {
                    int nr = r + dr[k], nc = c + dc[k];
                    if (isWalkable(nr, nc))
                        adjacency_[nodeId(r, c)].push_back(nodeId(nr, nc));
                }
            }
        }
    }
};

// ============================================================================
//  MODULE 2: PATHFINDING AND ROUTE SELECTION
//  Data structures: queue (BFS), stack (DFS), visited array, predecessor array.
// ============================================================================
class Pathfinder {
public:
    static SearchResult findRoute(const CampusMap& map, int start, int goal,
                                  Algorithm algo) {
        return (algo == Algorithm::BFS) ? bfs(map, start, goal)
                                        : dfs(map, start, goal);
    }

    static string algorithmName(Algorithm a) {
        return a == Algorithm::BFS ? "Breadth-First Search (BFS)"
                                   : "Depth-First Search (DFS)";
    }

private:
    // BFS: explores level by level using a FIFO queue. Because every move has
    // equal cost, the first time the goal is reached is a shortest route.
    static SearchResult bfs(const CampusMap& map, int start, int goal) {
        const int n = map.rows() * map.cols();
        vector<bool> visited(n, false);
        vector<int>  pred(n, NO_NODE);
        queue<int>   frontier;
        SearchResult result;

        visited[start] = true;
        frontier.push(start);

        while (!frontier.empty()) {
            int cur = frontier.front();
            frontier.pop();
            ++result.nodesExplored;

            if (cur == goal) {
                result.found = true;
                break;
            }
            const vector<int>& next = map.neighbours(cur);
            for (size_t i = 0; i < next.size(); ++i) {
                int v = next[i];
                if (!visited[v]) {
                    visited[v] = true;
                    pred[v] = cur;
                    frontier.push(v);
                }
            }
        }
        if (result.found) result.path = rebuildPath(pred, start, goal);
        return result;
    }

    // DFS: goes as deep as possible along one route, then backtracks. Uses an
    // explicit stack so that very long routes cannot overflow the call stack.
    // The route found is valid but not necessarily the shortest.
    static SearchResult dfs(const CampusMap& map, int start, int goal) {
        const int n = map.rows() * map.cols();
        vector<bool> visited(n, false);
        vector<int>  pred(n, NO_NODE);
        stack<pair<int, int> > pending; // (node, node we came from)
        SearchResult result;

        pending.push(make_pair(start, NO_NODE));

        while (!pending.empty()) {
            pair<int, int> top = pending.top();
            pending.pop();
            int cur = top.first;
            if (visited[cur]) continue;

            visited[cur] = true;
            pred[cur] = top.second;
            ++result.nodesExplored;

            if (cur == goal) {
                result.found = true;
                break;
            }
            // Push in reverse so the first neighbour (up) is explored first.
            const vector<int>& next = map.neighbours(cur);
            for (int i = static_cast<int>(next.size()) - 1; i >= 0; --i)
                if (!visited[next[i]]) pending.push(make_pair(next[i], cur));
        }
        if (result.found) result.path = rebuildPath(pred, start, goal);
        return result;
    }

    // Walk the predecessor array backwards from the goal, then reverse.
    static vector<int> rebuildPath(const vector<int>& pred, int start, int goal) {
        vector<int> path;
        for (int at = goal; at != NO_NODE; at = pred[at]) {
            path.push_back(at);
            if (at == start) break;
        }
        reverse(path.begin(), path.end());
        return path;
    }
};

// ============================================================================
//  MODULE 3: ROUTE DISPLAY AND NAVIGATION RESULTS
//  Data structures: arrays for the map display, path list for directions.
// ============================================================================
class RouteDisplay {
public:
    // Prints the campus map. Cells on the route are shown as '*'.
    static void showMap(const CampusMap& map, const vector<int>* path = NULL) {
        vector<bool> onRoute(map.rows() * map.cols(), false);
        if (path)
            for (size_t i = 0; i < path->size(); ++i) onRoute[(*path)[i]] = true;

        cout << "\n";
        for (int r = 0; r < map.rows(); ++r) {
            cout << "   ";
            for (int c = 0; c < map.cols(); ++c) {
                char ch = map.cellAt(r, c);
                bool isLocation = (ch >= 'A' && ch <= 'Z');
                if (onRoute[map.nodeId(r, c)] && !isLocation) ch = '*';
                else if (ch == '.') ch = ' ';
                cout << ch;
            }
            cout << "\n";
        }
        cout << "\n   Legend: # building/wall   * route   X closed gate\n   ";
        const vector<Location>& locs = map.locations();
        for (size_t i = 0; i < locs.size(); ++i)
            cout << locs[i].symbol << "=" << locs[i].name
                 << (i + 1 < locs.size() ? "  " : "");
        cout << "\n";
    }

    // Prints the full navigation result for a route search.
    static void showResult(const CampusMap& map, const SearchResult& result,
                           int startIdx, int destIdx, Algorithm algo) {
        const Location& from = map.locations()[startIdx];
        const Location& to   = map.locations()[destIdx];

        cout << "\n================ NAVIGATION RESULT ================\n";
        cout << "From      : " << from.name << "\n";
        cout << "To        : " << to.name << "\n";
        cout << "Algorithm : " << Pathfinder::algorithmName(algo) << "\n";

        if (!result.found) {
            cout << "Status    : NO ROUTE AVAILABLE\n";
            cout << "\nSorry, " << to.name << " cannot be reached from "
                 << from.name << " right now (a path may be blocked).\n";
            cout << "Cells explored before giving up: "
                 << result.nodesExplored << "\n";
            cout << "===================================================\n";
            return;
        }

        int steps = static_cast<int>(result.path.size()) - 1;
        cout << "Status    : ROUTE FOUND\n";
        cout << "Total steps    : " << steps << "\n";
        cout << "Cells explored : " << result.nodesExplored << "\n";

        showMap(map, &result.path);
        showDirections(map, result.path);

        cout << "\nDestination status: ";
        if (steps == 0) cout << "you are already at " << to.name << ".\n";
        else            cout << "arrived at " << to.name << " after " << steps
                             << (steps == 1 ? " step.\n" : " steps.\n");
        cout << "===================================================\n";
    }

private:
    static string directionName(const CampusMap& map, int from, int to) {
        if (map.rowOf(to) < map.rowOf(from)) return "North";
        if (map.rowOf(to) > map.rowOf(from)) return "South";
        if (map.colOf(to) < map.colOf(from)) return "West";
        return "East";
    }

    // Groups consecutive moves in the same direction, and ends a group
    // whenever the walker reaches a named location.
    static void showDirections(const CampusMap& map, const vector<int>& path) {
        cout << "\nStep-by-step directions:\n";
        if (path.size() < 2) {
            cout << "  (no movement needed)\n";
            return;
        }
        int instruction = 1;
        size_t i = 1;
        while (i < path.size()) {
            string dir = directionName(map, path[i - 1], path[i]);
            int run = 0;
            int reached = -1;
            while (i < path.size() &&
                   directionName(map, path[i - 1], path[i]) == dir) {
                ++run;
                reached = map.locationAtNode(path[i]);
                ++i;
                if (reached != -1) break;
            }
            cout << "  " << instruction++ << ". Walk " << dir << " for " << run
                 << (run == 1 ? " step" : " steps");
            if (reached != -1)
                cout << "  -> reach " << map.locations()[reached].name;
            cout << "\n";
        }
    }
};

// ============================================================================
//  MAIN MENU: connects the three modules
// ============================================================================
class NavigationApp {
public:
    NavigationApp() : startIdx_(-1), destIdx_(-1), algo_(Algorithm::BFS),
                      algoChosen_(false) {}

    void run() {
        cout << "\n*** UNIVERSITY NAVIGATION AND PATHFINDING SYSTEM ***\n";
        while (true) {
            printMenu();
            int choice = readInt("Enter your choice: ", 0, 7);
            if (choice == EOF_VALUE || choice == 0) break;
            switch (choice) {
                case 1: RouteDisplay::showMap(map_); break;
                case 2: selectLocation(true);  break;
                case 3: selectLocation(false); break;
                case 4: selectAlgorithm();     break;
                case 5: findRoute();           break;
                case 6: toggleBarrier();       break;
                case 7: reset();               break;
            }
        }
        cout << "\nThank you for using the University Navigation System. Goodbye!\n";
    }

private:
    static const int EOF_VALUE = -999;

    CampusMap map_;
    int       startIdx_;
    int       destIdx_;
    Algorithm algo_;
    bool      algoChosen_;

    void printMenu() const {
        cout << "\n--------------------- MAIN MENU ---------------------\n";
        cout << " Start       : "
             << (startIdx_ < 0 ? "(not selected)" : map_.locations()[startIdx_].name) << "\n";
        cout << " Destination : "
             << (destIdx_ < 0 ? "(not selected)" : map_.locations()[destIdx_].name) << "\n";
        cout << " Algorithm   : " << Pathfinder::algorithmName(algo_)
             << (algoChosen_ ? "" : " (default)") << "\n";
        cout << " Science gate: " << (map_.barrierClosed() ? "CLOSED"
                                                           : "open") << "\n";
        cout << "-----------------------------------------------------\n";
        cout << "  1. Display campus map\n";
        cout << "  2. Select starting location\n";
        cout << "  3. Select destination\n";
        cout << "  4. Choose algorithm (BFS / DFS)\n";
        cout << "  5. Find route\n";
        cout << "  6. Open / close the Science Block gate (demo)\n";
        cout << "  7. Reset navigation\n";
        cout << "  0. Exit\n";
    }

    // Reads an integer in [lo, hi]; keeps asking until the input is valid.
    int readInt(const string& prompt, int lo, int hi) const {
        string line;
        while (true) {
            cout << prompt;
            if (!getline(cin, line)) return EOF_VALUE;
            istringstream in(line);
            int value;
            char extra;
            if ((in >> value) && !(in >> extra) && value >= lo && value <= hi)
                return value;
            cout << "  Invalid input. Please enter a number from " << lo
                 << " to " << hi << ".\n";
        }
    }

    void listLocations() const {
        const vector<Location>& locs = map_.locations();
        for (size_t i = 0; i < locs.size(); ++i)
            cout << "  " << (i + 1) << ". " << locs[i].name << " (" << locs[i].symbol << ")\n";
    }

    void selectLocation(bool isStart) {
        cout << "\nSelect " << (isStart ? "STARTING location" : "DESTINATION") << ":\n";
        listLocations();
        int n = static_cast<int>(map_.locations().size());
        int pick = readInt("Enter number (0 to cancel): ", 0, n);
        if (pick == EOF_VALUE || pick == 0) return;
        int idx = pick - 1;

        if (!map_.isLocationUsable(idx)) {
            cout << "  That location is on a blocked cell and cannot be selected.\n";
            return;
        }
        (isStart ? startIdx_ : destIdx_) = idx;
        cout << "  " << (isStart ? "Start" : "Destination") << " set to "
             << map_.locations()[idx].name << ".\n";
    }

    void selectAlgorithm() {
        cout << "\nChoose pathfinding algorithm:\n"
             << "  1. BFS - finds a shortest route (equal move cost)\n"
             << "  2. DFS - finds a valid route, may be longer\n";
        int pick = readInt("Enter number (0 to cancel): ", 0, 2);
        if (pick == EOF_VALUE || pick == 0) return;
        algo_ = (pick == 1) ? Algorithm::BFS : Algorithm::DFS;
        algoChosen_ = true;
        cout << "  Algorithm set to " << Pathfinder::algorithmName(algo_) << ".\n";
    }

    void findRoute() {
        if (startIdx_ < 0 || destIdx_ < 0) {
            cout << "\n  Please select both a starting location (option 2) and a "
                    "destination (option 3) first.\n";
            return;
        }
        int s = map_.locationNode(startIdx_);
        int t = map_.locationNode(destIdx_);
        SearchResult result = Pathfinder::findRoute(map_, s, t, algo_);
        RouteDisplay::showResult(map_, result, startIdx_, destIdx_, algo_);
    }

    void toggleBarrier() {
        bool closed = map_.toggleBarrier();
        cout << "\n  The gate in front of the Science Block is now "
             << (closed ? "CLOSED (marked X)." : "OPEN.") << "\n";
    }

    void reset() {
        startIdx_ = destIdx_ = -1;
        algo_ = Algorithm::BFS;
        algoChosen_ = false;
        if (map_.barrierClosed()) map_.toggleBarrier();
        cout << "\n  Navigation reset. You can search for a new route.\n";
    }
};

int main() {
    NavigationApp app;
    app.run();
    return 0;
}