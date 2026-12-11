// csv_to_ply.cpp
// Читает CSV, удаляет 2D-выбросы и сохраняет ТРИАНГУЛИРОВАННЫЙ МЕШ в PLY для Blender.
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
constexpr double SERVO_HORIZONTAL_DEG = 90.0;  // угол servo = горизонт
constexpr bool   SERVO_INVERT         = false; // true если 0=вверх, 180=вниз
constexpr bool   STEPPER_INVERT       = false; // true для обратного вращения
constexpr double SCALE                = 0.01;  // см -> м (Blender units)

// Настройки фильтрации выбросов
constexpr double MAX_DIFF_CM          = 40.0;  // Если точка отличается от соседей больше чем на 40 см -> это выброс
constexpr double MAX_EDGE_CM          = 35.0;  // Макс. длина ребра треугольника (защита от длинных "паутин")
// =====================================

struct Row { int step, servo; double dist; };
struct Vec3 { double x, y, z; uint8_t r, g, b; };
struct Tri  { int a, b, c; };

// HSV-раскраска
static void colorByValue(double v, double vmin, double vmax, uint8_t& r, uint8_t& g, uint8_t& b)
{
    double t = (vmax > vmin) ? (v - vmin) / (vmax - vmin) : 0.5;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    double h  = (1.0 - t) * 240.0;
    double hp = h / 60.0;
    double x  = 1.0 - std::fabs(std::fmod(hp, 2.0) - 1.0);
    double r1 = 0, g1 = 0, b1 = 0;

    switch ((int)hp) {
        case 0: r1 = 1; g1 = x; b1 = 0; break;
        case 1: r1 = x; g1 = 1; b1 = 0; break;
        case 2: r1 = 0; g1 = 1; b1 = x; break;
        case 3: r1 = 0; g1 = x; b1 = 1; break;
        default:r1 = x; g1 = 0; b1 = 1; break;
    }
    r = (uint8_t)(r1 * 255);
    g = (uint8_t)(g1 * 255);
    b = (uint8_t)(b1 * 255);
}

int main(int argc, char** argv)
{
    string inputFile  = (argc >= 2) ? argv[1] : "measurements.csv";
    string outputFile = (argc >= 3) ? argv[2] : "cloud_mesh.ply";

    ifstream in(inputFile);
    if (!in) { cerr << "Не могу открыть " << inputFile << "\n"; return 1; }

    // ---------- 1. Чтение CSV ----------
    vector<Row> rows;
    string line;
    while (getline(in, line)) {
        if (line.empty()) continue;
        unsigned char c0 = (unsigned char)line[0];
        if (!isdigit(c0) && c0 != '-') continue;
        
        stringstream ss(line);
        string tok; vector<string> t;
        while (getline(ss, tok, ',')) t.push_back(tok);
        if (t.size() < 3) continue;

        Row r;
        // Жестко приводим углы к int, чтобы избежать ошибок с плавающей точкой
        r.step  = (int)atof(t[0].c_str());
        r.servo = (int)atof(t[1].c_str());
        r.dist  = atof(t[2].c_str());

        if (r.dist > 0) rows.push_back(r);
    }
    if (rows.empty()) { cerr << "Нет валидных строк\n"; return 1; }

    // ---------- 2. Поиск уникальных углов ----------
    vector<int> uniqueSteps, uniqueServos;
    for (size_t i = 0; i < rows.size(); ++i) {
        if (find(uniqueSteps.begin(), uniqueSteps.end(), rows[i].step) == uniqueSteps.end())
            uniqueSteps.push_back(rows[i].step);
        if (find(uniqueServos.begin(), uniqueServos.end(), rows[i].servo) == uniqueServos.end())
            uniqueServos.push_back(rows[i].servo);
    }
    sort(uniqueSteps.begin(), uniqueSteps.end());
    sort(uniqueServos.begin(), uniqueServos.end());

    int NS = (int)uniqueSteps.size();
    int NV = (int)uniqueServos.size();

    // ---------- 3. Построение 2D-сетки расстояний ----------
    vector<vector<double>> grid(NS, vector<double>(NV, -1.0));
    for (size_t c = 0; c < rows.size(); ++c) {
        int i = lower_bound(uniqueSteps.begin(), uniqueSteps.end(), rows[c].step) - uniqueSteps.begin();
        int j = lower_bound(uniqueServos.begin(), uniqueServos.end(), rows[c].servo) - uniqueServos.begin();
        if (i >= 0 && i < NS && j >= 0 && j < NV) {
            grid[i][j] = rows[c].dist;
        }
    }

    // ---------- 4. 2D-фильтр пространственных выбросов (Outlier Removal) ----------
    // Если точка сильно отличается от своих соседей по сетке, мы её стираем
    int outliersCount = 0;
    vector<vector<double>> filtered_grid = grid;
    
    for (int i = 0; i < NS; ++i) {
        for (int j = 0; j < NV; ++j) {
            if (grid[i][j] <= 0) continue;

            vector<double> neighbors;
            // Собираем валидных соседей (окно 3x3)
            for (int di = -1; di <= 1; ++di) {
                for (int dj = -1; dj <= 1; ++dj) {
                    if (di == 0 && dj == 0) continue; // Пропускаем саму точку
                    int ni = i + di, nj = j + dj;
                    if (ni >= 0 && ni < NS && nj >= 0 && nj < NV && grid[ni][nj] > 0) {
                        neighbors.push_back(grid[ni][nj]);
                    }
                }
            }

            if (neighbors.size() >= 2) { // Если есть с чем сравнивать
                sort(neighbors.begin(), neighbors.end());
                double med = neighbors[neighbors.size() / 2]; // Медиана соседей
                
                // Если отклонение от соседей больше порога - это выброс
                if (abs(grid[i][j] - med) > MAX_DIFF_CM) {
                    filtered_grid[i][j] = -1; // Удаляем точку
                    outliersCount++;
                }
            }
        }
    }
    grid = filtered_grid; // Применяем очищенную сетку

    // ---------- 5. Диапазон для раскраски ----------
    double dmin = 1e9, dmax = -1e9;
    for (int i = 0; i < NS; ++i)
        for (int j = 0; j < NV; ++j)
            if (grid[i][j] > 0) {
                if (grid[i][j] < dmin) dmin = grid[i][j];
                if (grid[i][j] > dmax) dmax = grid[i][j];
            }

    // ---------- 6. Генерация 3D-точек ----------
    vector<Vec3> points;
    vector<vector<int>> index(NS, vector<int>(NV, -1));

    for (int i = 0; i < NS; ++i) {
        for (int j = 0; j < NV; ++j) {
            if (grid[i][j] <= 0) continue;

            double az = uniqueSteps[i] * DEG2RAD;
            double el = (uniqueServos[j] - SERVO_HORIZONTAL_DEG) * DEG2RAD;
            if (STEPPER_INVERT) az = -az;
            if (SERVO_INVERT)   el = -el;
            double rr = grid[i][j] * SCALE;

            Vec3 v;
            v.x = rr * cos(el) * cos(az);
            v.y = rr * cos(el) * sin(az);
            v.z = rr * sin(el);
            colorByValue(grid[i][j], dmin, dmax, v.r, v.g, v.b);

            index[i][j] = (int)points.size();
            points.push_back(v);
        }
    }

    // ---------- 7. Генерация треугольников ----------
    vector<Tri> faces;
    const double maxEdgeSq = (MAX_EDGE_CM * SCALE) * (MAX_EDGE_CM * SCALE);
    int skippedFaces = 0;

    struct Adder {
        vector<Vec3>& pts;
        vector<Tri>&  tris;
        double        maxE2;
        int&          skipped;
        
        Adder(vector<Vec3>& p, vector<Tri>& t, double m, int& s) : pts(p), tris(t), maxE2(m), skipped(s) {}

        static double d2(const Vec3& a, const Vec3& b) {
            double dx = a.x-b.x, dy = a.y-b.y, dz = a.z-b.z;
            return dx*dx + dy*dy + dz*dz;
        }
        void add(int ia, int ja, int ib, int jb, int ic, int jc, const vector<vector<int>>& idx) {
            int a = idx[ia][ja], b = idx[ib][jb], c = idx[ic][jc];
            if (a < 0 || b < 0 || c < 0) return; // Пропускаем, если есть дырка

            const Vec3 &p = pts[a], &q = pts[b], &s = pts[c];
            // Проверяем, не слишком ли длинные ребра у этого треугольника
            if (d2(p,q) > maxE2 || d2(q,s) > maxE2 || d2(s,p) > maxE2) {
                skipped++;
                return; 
            }
            Tri t; t.a = a; t.b = b; t.c = c;
            tris.push_back(t);
        }
    } adder(points, faces, maxEdgeSq, skippedFaces);

    for (int i = 0; i < NS - 1; ++i) {
        for (int j = 0; j < NV - 1; ++j) {
            adder.add(i,   j,   i+1, j,   i,   j+1, index);
            adder.add(i+1, j,   i+1, j+1, i,   j+1, index);
        }
    }

    // ---------- 8. Запись PLY ----------
    ofstream out(outputFile);
    if (!out) { cerr << "Не могу записать " << outputFile << "\n"; return 1; }

    out << "ply\n"
        << "format ascii 1.0\n"
        << "comment LiDAR scan (filtered mesh)\n"
        << "element vertex " << points.size() << "\n"
        << "property float x\n"
        << "property float y\n"
        << "property float z\n"
        << "property uchar red\n"
        << "property uchar green\n"
        << "property uchar blue\n"
        << "element face " << faces.size() << "\n"
        << "property list uchar int vertex_index\n"
        << "end_header\n";

    out << fixed << setprecision(4);
    for (size_t i = 0; i < points.size(); ++i) {
        const Vec3& p = points[i];
        out << p.x << ' ' << p.y << ' ' << p.z << ' ' << (int)p.r << ' ' << (int)p.g << ' ' << (int)p.b << '\n';
    }
    for (size_t i = 0; i < faces.size(); ++i) {
        out << "3 " << faces[i].a << ' ' << faces[i].b << ' ' << faces[i].c << '\n';
    }

    // ---------- 9. Вывод статистики ----------
    cout << "Исходных точек:      " << rows.size() << "\n"
         << "Удалено выбросов:    " << outliersCount << "\n"
         << "Сгенерировано граней:" << faces.size() << "\n"
         << "Пропущено граней:    " << skippedFaces << " (из-за разрывов или MAX_EDGE_CM)\n"
         << "Записано: " << outputFile << "\n";
         
    return 0;
}