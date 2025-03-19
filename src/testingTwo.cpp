#include <cmath>
#include <array>

// Tuning Parameters
constexpr double INITIAL_X = 0.0; // Initial X position of the robot
constexpr double INITIAL_Y = 0.0; // Initial Y position of the robot
constexpr double INITIAL_THETA = 0.0; // Initial orientation of the robot (radians)

constexpr double INITIAL_COVARIANCE = 1.0; // Initial covariance for state uncertainty
constexpr double PROCESS_NOISE = 0.1; // Process noise for motion model (higher = less confidence in motion)
constexpr double MEASUREMENT_NOISE = 0.5; // Measurement noise for sensor data (higher = less trust in sensors)

struct SensorOffset {
    double x_offset;
    double y_offset;
};

constexpr std::array<SensorOffset, 4> SENSOR_OFFSETS = {
    SensorOffset{5.0, 0.0},   // Front sensor offset (X, Y)
    SensorOffset{-5.0, 0.0},  // Back sensor offset (X, Y)
    SensorOffset{0.0, 5.0},   // Left sensor offset (X, Y)
    SensorOffset{0.0, -5.0}   // Right sensor offset (X, Y)
};

// Define state size (deltaX, deltaY, deltaTheta)
constexpr int STATE_SIZE = 3;
constexpr int MEASUREMENT_SIZE = 4; // 4 distance sensors

constexpr double FIELD_SIZE = 144.0; // 12 feet in inches

class EKF {
public:
    EKF(std::array<SensorOffset, MEASUREMENT_SIZE> offsets) : sensor_offsets(offsets) {
        initialize(INITIAL_X, INITIAL_Y, INITIAL_THETA);
    }

    void initialize(double startX, double startY, double startTheta) {
        x_hat[0] = startX;
        x_hat[1] = startY;
        x_hat[2] = startTheta;

        for (int i = 0; i < STATE_SIZE; i++) {
            for (int j = 0; j < STATE_SIZE; j++) {
                P[i][j] = (i == j) ? INITIAL_COVARIANCE : 0.0;
                Q[i][j] = (i == j) ? PROCESS_NOISE : 0.0;
            }
        }
        for (int i = 0; i < MEASUREMENT_SIZE; i++) {
            for (int j = 0; j < STATE_SIZE; j++) {
                H[i][j] = (i == j) ? 1.0 : 0.0;
            }
            R[i][i] = MEASUREMENT_NOISE;
        }
    }

    // Prediction step using motion model deltas
    void predict(double deltaX, double deltaY, double deltaTheta) {
        x_hat[0] += deltaX;
        x_hat[1] += deltaY;
        x_hat[2] += deltaTheta;

        // Update covariance P = P + Q
        for (int i = 0; i < STATE_SIZE; i++) {
            for (int j = 0; j < STATE_SIZE; j++) {
                P[i][j] += Q[i][j];
            }
        }
    }

    // Detects if a sensor measurement is likely obstructed
    bool isObstructed(double measured, double expected) {
        return measured < expected * 0.8; // Threshold for detecting an obstacle
    }

    // Update step using distance sensor measurements, accounting for sensor offsets and obstacles
    std::array<double, 3> update(std::array<double, MEASUREMENT_SIZE> z) {
        double y[MEASUREMENT_SIZE];
        for (int i = 0; i < MEASUREMENT_SIZE; i++) {
            double adjusted_x = x_hat[0] + sensor_offsets[i].x_offset * cos(x_hat[2]) - sensor_offsets[i].y_offset * sin(x_hat[2]);
            double adjusted_y = x_hat[1] + sensor_offsets[i].x_offset * sin(x_hat[2]) + sensor_offsets[i].y_offset * cos(x_hat[2]);
            
            double expected_distance = FIELD_SIZE - std::max(adjusted_x, adjusted_y); // Approximate expected distance
            
            // Ignore sensor data if it is obstructed
            if (isObstructed(z[i], expected_distance)) {
                continue;
            }
            y[i] = z[i] - (H[i][0] * adjusted_x + H[i][1] * adjusted_y + H[i][2] * x_hat[2]);
        }

        double S[MEASUREMENT_SIZE][MEASUREMENT_SIZE] = {};
        for (int i = 0; i < MEASUREMENT_SIZE; i++) {
            for (int j = 0; j < MEASUREMENT_SIZE; j++) {
                S[i][j] = R[i][j];
                for (int k = 0; k < STATE_SIZE; k++) {
                    S[i][j] += H[i][k] * P[k][j];
                }
            }
        }

        double K[STATE_SIZE][MEASUREMENT_SIZE] = {};
        for (int i = 0; i < STATE_SIZE; i++) {
            for (int j = 0; j < MEASUREMENT_SIZE; j++) {
                for (int k = 0; k < STATE_SIZE; k++) {
                    K[i][j] += P[i][k] * H[j][k];
                }
                K[i][j] /= S[j][j];
            }
        }

        for (int i = 0; i < STATE_SIZE; i++) {
            for (int j = 0; j < MEASUREMENT_SIZE; j++) {
                x_hat[i] += K[i][j] * y[j];
            }
        }

        std::array<double, 3> improvedDeltas = {x_hat[0], x_hat[1], x_hat[2]};
        return improvedDeltas;
    }

private:
    double x_hat[STATE_SIZE];
    double P[STATE_SIZE][STATE_SIZE];
    double Q[STATE_SIZE][STATE_SIZE];
    double R[MEASUREMENT_SIZE][MEASUREMENT_SIZE] = {};
    double H[MEASUREMENT_SIZE][STATE_SIZE];
    std::array<SensorOffset, MEASUREMENT_SIZE> sensor_offsets;
};
