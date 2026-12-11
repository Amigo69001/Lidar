
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>

#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

using namespace std;

int main() {
    const char* portName = "/dev/ttyACM0";

    int serial = open(portName, O_RDONLY | O_NOCTTY);

    if (serial < 0) {
        cerr << "Error: cannot open serial port " << portName << endl;
        return 1;
    }

    termios tty{};

    if (tcgetattr(serial, &tty) != 0) {
        cerr << "Error: cannot get port settings" << endl;
        close(serial);
        return 1;
    }

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag |= CREAD | CLOCAL;

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_oflag &= ~OPOST;

    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(serial, TCSANOW, &tty) != 0) {
        cerr << "Error: cannot configure serial port" << endl;
        close(serial);
        return 1;
    }

    ofstream file("measurements.csv");

    if (!file.is_open()) {
        cerr << "Error: cannot create CSV file" << endl;
        close(serial);
        return 1;
    }

    file << "stepper_angle,servo_angle,distance_cm\n";

    cout << "Arduino connected!" << endl;
    cout << "Receiving measurements..." << endl;
    cout << "All measurements, including -1, will be saved." << endl;
    cout << "Press Ctrl+C to stop." << endl << endl;

    string line;
    char c;

    while (true) {
        int n = read(serial, &c, 1);

        if (n < 0) {
            cerr << "Serial read error" << endl;
            break;
        }

        if (n == 0) continue;

        if (c == '\n') {
            stringstream ss(line);

            double stepperAngle, servoAngle, distance;
            char comma1, comma2;

            if (ss >> stepperAngle >> comma1
                   >> servoAngle >> comma2 >> distance
                && comma1 == ',' && comma2 == ',') {

                cout << "Stepper: " << stepperAngle
                     << " | Servo: " << servoAngle
                     << " | Distance: " << distance << " cm" << endl;

                file << stepperAngle << ","
                     << servoAngle << ","
                     << distance << "\n";

                file.flush();
            }

            line.clear();
        }
        else if (c != '\r') {
            line += c;
        }
    }

    file.close();
    close(serial);

    return 0;
}
