// csv_to_ply.cpp
// Читает CSV с LiDAR-скана и сохраняет ТРИАНГУЛИРОВАННЫЙ МЕШ в PLY для Blender.
//
// Вход : stepper_deg, servo_deg, distance_cm
// Выход: PLY (вершины XYZ + RGB + грани)
//
// Сборка:  g++ -O2 -std=c++11 csv_to_ply.cpp -o csv_to_ply.exe
// Запуск:  .\csv_to_ply.exe measurements.csv cloud.ply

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
constexpr double SERVO_HORIZONTAL_DEG = 90.0;  // какой servo = горизонт
constexpr bool   SERVO_INVERT         = false; // инверсия наклона
constexpr bool   STEPPER_INVERT       = false; // инверсия азимута
constexpr double SCALE                = 0.01;  // см -> м (Blender units)
constexpr bool   APPLY_MEDIAN_FILTER  = true;  // медиана по servo
constexpr double MAX_EDGE_CM          = 30.0;  // макс. длина ребра треугольника
// =====================================

struct Row { double step, servo, dist; };
struct Vec3 { double x, y, z; uint8_t r, g, b; };
struct Tri  { int a, b, c; };

// HSV-раскраска: синий = близко, красный = далеко
static void colorByValue(double v, double vmin, double vmax,
                         uint8_t& r, uint8_t& g, uint8_t& b)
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

// Медианный фильтр
static vector<double> medianFilter(const vector<double>& v, int window)
{
    int half = window / 2;
    vector<double> out(v.size());
    for (size_t i = 0; i < v.size(); ++i) {
        vector<double> w;
        for (int j = -half; j <= half; ++j) {
            int k = (int)i + j;
            if (k >= 0 && k < (int)v.size()) w.push_back(v[k]);
        }
        sort(w.begin(), w.end());
        out[i] = w[w.size() / 2];
    }
    return out;
}

int main(int argc, char** argv)
{
    string inputFile  = (argc >= 2) ? argv[1] : "measurements.csv";
    string outputFile = (argc >= 3) ? argv[2] : "cloud.ply";

    ifstream in(inputFile);
    if (!in) { cerr << "Не могу открыть " << inputFile << "\n"; return 1; }

    // ---------- 1. Чтение CSV ----------
    vector<Row> rows;
    string line;
    while (getline(in, line)) {
        if (line.empty()) continue;
        unsigned char c0 = (unsigned char)line[0];
        if (!isdigit(c0) && c0 != '-') continue;      // заголовок / BOM
        stringstream ss(line);
        string tok; vector<string> t;
        while (getline(ss, tok, ',')) t.push_back(tok);
        if (t.size() < 3) continue;
        Row r;
        r.step  = atof(t[0].c_str());
        r.servo = atof(t[1].c_str());
        r.dist  = atof(t[2].c_str());
        if (r.dist > 0) rows.push_back(r);
    }
    if (rows.empty()) { cerr << "Нет валидных строк\n"; return 1; }

    // ---------- 2. Медианный фильтр по строкам (servo) ----------
    // Группируем по stepper, внутри сортируем по servo, фильтруем.
    vector<vector<Row>> columns;
    {
        vector<double> seenSteps;
        for (size_t i = 0; i < rows.size(); ++i) {
            double s = rows[i].step;
            if (find(seenSteps.begin(), seenSteps.end(), s) == seenSteps.end()) {
                vector<Row> col;
                for (size_t j = 0; j < rows.size(); ++j)
                    if (rows[j].step == s) col.push_back(rows[j]);
                columns.push_back(col);
                seenSteps.push_back(s);
            }
        }
    }
    if (APPLY_MEDIAN_FILTER) {
        for (size_t c = 0; c < columns.size(); ++c) {
            vector<Row>& col = columns[c];
            sort(col.begin(), col.end(),
                 [](const Row& a, const Row& b){ return a.servo < b.servo; });
            vector<double> d;
            for (size_t i = 0; i < col.size(); ++i) d.push_back(col[i].dist);
            vector<double> med = medianFilter(d, 3);
            for (size_t i = 0; i < col.size(); ++i) col[i].dist = med[i];
        }
    }

    // ---------- 3. Уникальные углы -> сетка ----------
    vector<double> uniqueSteps, uniqueServos;
    for (size_t i = 0; i < rows.size(); ++i) {
        if (find(uniqueSteps.begin(),  uniqueSteps.end(),  rows[i].step)  == uniqueSteps.end())
            uniqueSteps.push_back(rows[i].step);
        if (find(uniqueServos.begin(), uniqueServos.end(), rows[i].servo) == uniqueServos.end())
            uniqueServos.push_back(rows[i].servo);
    }
    sort(uniqueSteps.begin(),  uniqueSteps.end());
    sort(uniqueServos.begin(), uniqueServos.end());

    int NS = (int)uniqueSteps.size();
    int NV = (int)uniqueServos.size();

    // grid[i][j] = расстояние, или -1 если нет данных
    vector<vector<double>> grid(NS, vector<double>(NV, -1.0));
    for (size_t c = 0; c < columns.size(); ++c) {
        for (size_t k = 0; k < columns[c].size(); ++k) {
            const Row& r = columns[c][k];
            int i = (int)(lower_bound(uniqueSteps.begin(),  uniqueSteps.end(),  r.step)  - uniqueSteps.begin());
            int j = (int)(lower_bound(uniqueServos.begin(), uniqueServos.end(), r.servo) - uniqueServos.begin());
            if (i >= 0 && i < NS && j >= 0 && j < NV) grid[i][j] = r.dist;
        }
    }

    // ---------- 4. Диапазон расстояний ----------
    double dmin = 1e9, dmax = -1e9;
    for (int i = 0; i < NS; ++i)
        for (int j = 0; j < NV; ++j)
            if (grid[i][j] > 0) {
                if (grid[i][j] < dmin) dmin = grid[i][j];
                if (grid[i][j] > dmax) dmax = grid[i][j];
            }

    // ---------- 5. Точки ----------
    vector<Vec3> points;
    vector<vector<int>> index(NS, vector<int>(NV, -1));

    for (int i = 0; i < NS; ++i) {
        for (int j = 0; j < NV; ++j) {
            if (grid[i][j] <= 0) continue;

            double az = uniqueSteps[i]  * DEG2RAD;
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

    // ---------- 6. Треугольники ----------
    vector<Tri> faces;
    const double maxEdgeSq = (MAX_EDGE_CM * SCALE) * (MAX_EDGE_CM * SCALE);

    // лямбда: добавить треугольник, если вершины есть и рёбра не длинные
    struct Adder {
        vector<Vec3>& pts;
        vector<Tri>&  tris;
        double        maxE2;
        Adder(vector<Vec3>& p, vector<Tri>& t, double m) : pts(p), tris(t), maxE2(m) {}

        static double d2(const Vec3& a, const Vec3& b) {
            double dx = a.x-b.x, dy = a.y-b.y, dz = a.z-b.z;
            return dx*dx + dy*dy + dz*dz;
        }
        void add(int ia, int ja, int ib, int jb, int ic, int jc,
                 const vector<vector<int>>& idx) {
            int a = idx[ia][ja], b = idx[ib][jb], c = idx[ic][jc];
            if (a < 0 || b < 0 || c < 0) return;
            const Vec3 &p = pts[a], &q = pts[b], &s = pts[c];
            if (d2(p,q) > maxE2) return;
            if (d2(q,s) > maxE2) return;
            if (d2(s,p) > maxE2) return;
            Tri t; t.a = a; t.b = b; t.c = c;
            tris.push_back(t);
        }
    } adder(points, faces, maxEdgeSq);

    for (int i = 0; i < NS - 1; ++i) {
        for (int j = 0; j < NV - 1; ++j) {
            // два треугольника на ячейку
            adder.add(i,   j,   i+1, j,   i,   j+1, index);
            adder.add(i+1, j,   i+1, j+1, i,   j+1, index);
        }
    }

    // ---------- 7. Запись PLY ----------
    ofstream out(outputFile);
    if (!out) { cerr << "Не могу записать " << outputFile << "\n"; return 1; }

    out << "ply\n"
        << "format ascii 1.0\n"
        << "comment LiDAR scan (Arduino Uno + TF-Luna)\n"
        << "comment triangulated mesh\n"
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
        out << p.x << ' ' << p.y << ' ' << p.z << ' '
            << (int)p.r << ' ' << (int)p.g << ' ' << (int)p.b << '\n';
    }
    for (size_t i = 0; i < faces.size(); ++i) {
        out << "3 " << faces[i].a << ' ' << faces[i].b << ' ' << faces[i].c << '\n';
    }

    // ---------- 8. Диагностика ----------
    int j90 = -1;
    double bestDelta = 1e9;
    for (int j = 0; j < NV; ++j) {
        double d = fabs(uniqueServos[j] - 90.0);
        if (d < bestDelta) { bestDelta = d; j90 = j; }
    }
    double mn90 = 1e9, mx90 = -1e9, sum90 = 0; int cnt90 = 0;
    if (j90 >= 0) {
        for (int i = 0; i < NS; ++i) {
            if (grid[i][j90] > 0) {
                if (grid[i][j90] < mn90) mn90 = grid[i][j90];
                if (grid[i][j90] > mx90) mx90 = grid[i][j90];
                sum90 += grid[i][j90];
                ++cnt90;
            }
        }
    }

    cout << "Строк CSV:       " << rows.size() << "\n"
         << "Сетка:           " << NS << " x " << NV
         << "  (stepper x servo)\n"
         << "Вершин:          " << points.size() << "\n"
         << "Граней:          " << faces.size() << "\n"
         << "Дальность:       " << dmin << " .. " << dmax << " см\n";

    if (cnt90 > 0) {
        cout << "\nГоризонтальный срез (servo ~90):\n"
             << "  min = " << mn90 << " см, max = " << mx90
             << " см, avg = " << (sum90/cnt90) << " см\n"
             << "  разброс = " << (mx90 - mn90) << " см\n";
        if (mx90 - mn90 < 0.2 * (mn90 + mx90) / 2.0)
            cout << "  [внимание] разброс < 20%: комната выглядит как ЦИЛИНДР,\n"
                 << "  а не прямоугольник. Проверьте физическую установку.\n";
    }

    cout << "\nЗаписано: " << outputFile << "\n";
    return 0;
}