// csv_to_ply.cpp
// Строит полный 3D-параллелепипед с правильными осями (Серво = Азимут, Шаговик = Наклон)
//
// Сборка:  g++ -O2 -std=c++11 csv_to_ply.cpp -o csv_to_ply.exe
// Запуск:  .\csv_to_ply.exe measurements.csv cloud_mesh.ply

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <cstdlib>
#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <cctype>

using namespace std;

constexpr double PI      = 3.14159265358979323846;
constexpr double DEG2RAD = PI / 180.0;

// ==== НАСТРОЙКИ ПОД ВАШУ УСТАНОВКУ ====
constexpr double SERVO_HORIZONTAL_DEG = 90.0;  // 90 = горизонт
constexpr bool   SERVO_INVERT         = false; // true если 0=вверх, 180=вниз
constexpr bool   STEPPER_INVERT       = false; // true для обратного вращения
constexpr double SCALE                = 0.01;  // см -> м

constexpr bool   MIRROR_360           = true;  // true = достроить вторую половину (от 180 до 360)
constexpr double MIN_DIST_CM          = 25.0;  // Отсекаем пол/крепления ближе 25 см
constexpr double MAX_EDGE_CM          = 40.0;  // Макс. длина ребра (без "паутины")
constexpr double MAX_DIFF_CM          = 40.0;  // Отсев выбросов
// =====================================

struct Row { int step, servo; double dist; };
struct Vec3 { double x, y, z; uint8_t r, g, b; };
struct Tri  { int a, b, c; };

static void colorByValue(double v, double vmin, double vmax, uint8_t& r, uint8_t& g, uint8_t& b) {
    double t = (vmax > vmin) ? (v - vmin) / (vmax - vmin) : 0.5;
    if (t < 0.0) t = 0.0; if (t > 1.0) t = 1.0;
    double h = (1.0 - t) * 240.0; double hp = h / 60.0;
    double x = 1.0 - std::fabs(std::fmod(hp, 2.0) - 1.0);
    double r1 = 0, g1 = 0, b1 = 0;
    switch ((int)hp) {
        case 0: r1 = 1; g1 = x; b1 = 0; break; case 1: r1 = x; g1 = 1; b1 = 0; break;
        case 2: r1 = 0; g1 = 1; b1 = x; break; case 3: r1 = 0; g1 = x; b1 = 1; break;
        default:r1 = x; g1 = 0; b1 = 1; break;
    }
    r = (uint8_t)(r1 * 255); g = (uint8_t)(g1 * 255); b = (uint8_t)(b1 * 255);
}

int main(int argc, char** argv) {
    string inputFile  = (argc >= 2) ? argv[1] : "measurements.csv";
    string outputFile = (argc >= 3) ? argv[2] : "cloud_mesh.ply";

    ifstream in(inputFile);
    if (!in) { cerr << "Не могу открыть " << inputFile << "\n"; return 1; }

    vector<Row> rows; string line;
    while (getline(in, line)) {
        if (line.empty()) continue;
        unsigned char c0 = (unsigned char)line[0];
        if (!isdigit(c0) && c0 != '-') continue;
        stringstream ss(line); string tok; vector<string> t;
        while (getline(ss, tok, ',')) t.push_back(tok);
        if (t.size() < 3) continue;
        Row r; r.step = (int)atof(t[0].c_str()); r.servo = (int)atof(t[1].c_str()); r.dist = atof(t[2].c_str());
        if (r.dist > 0) rows.push_back(r);
    }
    if (rows.empty()) { cerr << "Нет валидных строк\n"; return 1; }

    vector<int> uniqueSteps, uniqueServos;
    for (size_t i = 0; i < rows.size(); ++i) {
        if (find(uniqueSteps.begin(), uniqueSteps.end(), rows[i].step) == uniqueSteps.end()) uniqueSteps.push_back(rows[i].step);
        if (find(uniqueServos.begin(), uniqueServos.end(), rows[i].servo) == uniqueServos.end()) uniqueServos.push_back(rows[i].servo);
    }
    sort(uniqueSteps.begin(), uniqueSteps.end()); sort(uniqueServos.begin(), uniqueServos.end());

    int NS = (int)uniqueSteps.size(); int NV = (int)uniqueServos.size();
    vector<vector<double>> grid(NS, vector<double>(NV, -1.0));

    for (size_t c = 0; c < rows.size(); ++c) {
        int i = lower_bound(uniqueSteps.begin(), uniqueSteps.end(), rows[c].step) - uniqueSteps.begin();
        int j = lower_bound(uniqueServos.begin(), uniqueServos.end(), rows[c].servo) - uniqueServos.begin();
        if (i >= 0 && i < NS && j >= 0 && j < NV) grid[i][j] = rows[c].dist;
    }

    // 2D-фильтр выбросов
    vector<vector<double>> filtered_grid = grid;
    for (int i = 0; i < NS; ++i) {
        for (int j = 0; j < NV; ++j) {
            if (grid[i][j] <= 0) continue;
            vector<double> neighbors;
            for (int di = -1; di <= 1; ++di) for (int dj = -1; dj <= 1; ++dj) {
                if (di == 0 && dj == 0) continue;
                int ni = i + di, nj = j + dj;
                if (ni >= 0 && ni < NS && nj >= 0 && nj < NV && grid[ni][nj] > 0) neighbors.push_back(grid[ni][nj]);
            }
            if (neighbors.size() >= 2) {
                sort(neighbors.begin(), neighbors.end());
                if (abs(grid[i][j] - neighbors[neighbors.size() / 2]) > MAX_DIFF_CM) filtered_grid[i][j] = -1;
            }
        }
    }
    grid = filtered_grid;

    double dmin = 1e9, dmax = -1e9;
    for (int i = 0; i < NS; ++i) for (int j = 0; j < NV; ++j) if (grid[i][j] > 0) {
        if (grid[i][j] < dmin) dmin = grid[i][j]; if (grid[i][j] > dmax) dmax = grid[i][j];
    }

    // ГЕНЕРАЦИЯ ТОЧЕК
    vector<Vec3> points;
    int numAzimuths = MIRROR_360 ? 2 : 1;
    vector<vector<vector<int>>> indexAll(numAzimuths, vector<vector<int>>(NS, vector<int>(NV, -1)));

    for (int m = 0; m < numAzimuths; ++m) {
        double azOffset = MIRROR_360 ? (m * PI) : 0; 
        
        for (int i = 0; i < NS; ++i) {
            for (int j = 0; j < NV; ++j) {
                if (grid[i][j] <= 0 || grid[i][j] < MIN_DIST_CM) continue; 

                // ИСПРАВЛЕНО: Серво - это азимут, Шаговик - это наклон
                double az = uniqueServos[j] * DEG2RAD + azOffset;
                double el = (uniqueSteps[i] - SERVO_HORIZONTAL_DEG) * DEG2RAD;
                
                if (STEPPER_INVERT) el = -el; 
                if (SERVO_INVERT) az = -az;
                
                double rr = grid[i][j] * SCALE;

                Vec3 v;
                v.x = rr * cos(el) * cos(az);
                v.y = rr * cos(el) * sin(az);
                v.z = rr * sin(el);
                colorByValue(grid[i][j], dmin, dmax, v.r, v.g, v.b);

                indexAll[m][i][j] = (int)points.size();
                points.push_back(v);
            }
        }
    }

    // Генерация граней
    vector<Tri> faces;
    const double maxEdgeSq = (MAX_EDGE_CM * SCALE) * (MAX_EDGE_CM * SCALE);

    struct Adder {
        vector<Vec3>& pts; vector<Tri>& tris; double maxE2;
        static double d2(const Vec3& a, const Vec3& b) { return (a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y) + (a.z-b.z)*(a.z-b.z); }
        void add(int a, int b, int c) {
            if (a < 0 || b < 0 || c < 0) return;
            const Vec3 &p = pts[a], &q = pts[b], &s = pts[c];
            if (d2(p,q) > maxE2 || d2(q,s) > maxE2 || d2(s,p) > maxE2) return;
            Tri t; t.a = a; t.b = b; t.c = c; tris.push_back(t);
        }
    } adder{points, faces, maxEdgeSq};

    for (int m = 0; m < numAzimuths; ++m) {
        for (int i = 0; i < NS - 1; ++i) {
            for (int j = 0; j < NV - 1; ++j) {
                adder.add(indexAll[m][i][j], indexAll[m][i+1][j], indexAll[m][i][j+1]);
                adder.add(indexAll[m][i+1][j], indexAll[m][i+1][j+1], indexAll[m][i][j+1]);
            }
        }
        
        if (MIRROR_360) {
            int nextM = (m + 1) % numAzimuths;
            for (int i = 0; i < NS - 1; ++i) {
                // Сшиваем стык по серво (последний угол серво с первым углом следующего азимута)
                int j1 = NV - 1, j2 = 0; 
                adder.add(indexAll[m][i][j1], indexAll[nextM][i][j2], indexAll[m][i+1][j1]);
                adder.add(indexAll[nextM][i][j2], indexAll[nextM][i+1][j2], indexAll[m][i+1][j1]);
            }
        }
    }

    ofstream out(outputFile);
    if (!out) { cerr << "Не могу записать " << outputFile << "\n"; return 1; }
    out << "ply\nformat ascii 1.0\ncomment LiDAR scan (full 3D)\n"
        << "element vertex " << points.size() << "\n"
        << "property float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
        << "element face " << faces.size() << "\n"
        << "property list uchar int vertex_index\nend_header\n";
    out << fixed << setprecision(4);
    for (size_t i = 0; i < points.size(); ++i) out << points[i].x << ' ' << points[i].y << ' ' << points[i].z << ' ' << (int)points[i].r << ' ' << (int)points[i].g << ' ' << (int)points[i].b << '\n';
    for (size_t i = 0; i < faces.size(); ++i) out << "3 " << faces[i].a << ' ' << faces[i].b << ' ' << faces[i].c << '\n';

    cout << "Сгенерировано граней: " << faces.size() << "\nЗаписано: " << outputFile << "\n";
    return 0;
}