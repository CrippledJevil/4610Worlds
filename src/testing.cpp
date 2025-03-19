#include <cmath>
#include <omp.h> // For parallelization
#include "robot-config.h"
#include "lemlibPIDs.h"

// State vector: [x, y, theta]
float X[3] = {0.0f, 0.0f, 0.0f}; // Initial state: x, y, theta
//START TUNING HERE
/*HOW TO TUNE
diagnally in the matrix from top to bottom the values correspond to X, Y, Theta
the values in the matrix are the certainty of the starting position of the robot
the higher the value the more certain the robot is of its starting position
the lower the value the less certain the robot is of its starting position
If system is confident but diverging from truth increase the corresponding value
If the system takes too long to adapt to sensor values decrease the corresponding value
*/
// Process and measurement noise
float P[3][3] = { // Initial covariance matrix
    {1.0f, 0.0f, 0.0f},
    {0.0f, 1.0f, 0.0f},
    {0.0f, 0.0f, 1.0f}
};
/*HOW TO TUNE
diagnally in the matrix from top to bottom the values correspond to X, Y, Theta
the values in the matrix are the amount of noise that is expected to be present in the system
the higher the value the more noise is expected to be present in the system
the lower the value the less noise is expected to be present in the system
If system is confident (smooth value) but diverging from truth increase the corresponding value
If the system isn't confident (fluctuating value) decrease the corresponding value
*/
float Q[3][3] = { // Process noise
    {0.01f, 0.0f, 0.0f},
    {0.0f, 0.01f, 0.0f},
    {0.0f, 0.0f, 0.01f}
};
/*HOW TO TUNE
diagnally in the matrix from top to bottom the values correspond to front sensor, back sensor, left sensor, right sensor
the values in the matrix are the amount of noise that is expected from the sensors
Place the robot in a static position and record multiple readings from each sensor.
Compute the variance of the readings for each sensor:
variance = sum((reading - mean)^2) / (number of readings - 1);
Use the computed variances as the diagonal elements of R
*/
float R[4][4] = { // Measurement noise (4 sensors)
    {0.1f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.1f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.1f, 0.0f},
    {0.0f, 0.0f, 0.0f, 0.1f}
};
// Threshold for detecting outliers
const float threshold = 50.0f;
/*HOW TO TUNE
float H[4][3] = {
    {1.0f, 0.0f, -frontOffsetY},
    {1.0f, 0.0f, backOffsetY},
    {0.0f, 1.0f, leftOffsetX},
    {0.0f, 1.0f, -rightOffsetX}
};
*/
// Measurement matrix (H)
const float H[4][3] = {
    {1.0f, 0.0f, 0.0f}, // Front sensor measures x
    {1.0f, 0.0f, 0.0f}, // Back sensor measures x
    {0.0f, 1.0f, 0.0f}, // Left sensor measures y
    {0.0f, 1.0f, 0.0f}  // Right sensor measures y
};
/* HOW TO TUNE
const float H_T[3][4] = {
    {1.0f, 1.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 1.0f, 1.0f},
    {-frontOffsetY, backOffsetY, leftOffsetX, -rightOffsetX}
};
*/
const float H_T[3][4] = { // Precomputed transpose of H
    {1.0f, 1.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 1.0f, 1.0f},
    {0.0f, 0.0f, 0.0f, 0.0f}
};
//END TUNING HERE

// Sensor readings
float frontSensor = 0, backSensor = 0, leftSensor = 0, rightSensor = 0;
float prevFront = 0, prevBack = 0, prevLeft = 0, prevRight = 0;


void initializeSensorReadings() {
    prevFront = frontSensor;
    prevBack = backSensor;
    prevLeft = leftSensor;
    prevRight = rightSensor;
}
// Multiply 4x3 and 3x3 matrices → Result is 4x3
void matrixMultiply4x3_3x3(const float A[4][3], const float B[3][3], float result[4][3]) {
    #pragma omp parallel for
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 3; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 3; ++k) {
                sum += A[i][k] * B[k][j];
            }
            result[i][j] = sum;
        }
    }
}

// Multiply 4x3 and 3x4 matrices → Result is 4x4
void matrixMultiply4x3_3x4(const float A[4][3], const float B[3][4], float result[4][4]) {
    #pragma omp parallel for
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 3; ++k) {
                sum += A[i][k] * B[k][j];
            }
            result[i][j] = sum;
        }
    }
}

// Multiply 3x3 and 3x4 matrices → Result is 3x4
void matrixMultiply3x3_3x4(const float A[3][3], const float B[3][4], float result[3][4]) {
    #pragma omp parallel for
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 3; ++k) {
                sum += A[i][k] * B[k][j];
            }
            result[i][j] = sum;
        }
    }
}

// Multiply 3x4 and 4x4 matrices → Result is 3x4
void matrixMultiply3x4_4x4(const float A[3][4], const float B[4][4], float result[3][4]) {
    #pragma omp parallel for
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += A[i][k] * B[k][j];
            }
            result[i][j] = sum;
        }
    }
}

// Multiply 3x4 and 4x3 matrices → Result is 3x3
void matrixMultiply3x4_4x3(const float A[3][4], const float B[4][3], float result[3][3]) {
    #pragma omp parallel for
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += A[i][k] * B[k][j];
            }
            result[i][j] = sum;
        }
    }
}
// Multiply 3x3 matrix and 3x1 vector → Result is 3x1
void matrixVectorMultiply(const float A[3][3], const float B[3], float result[3]) {
    #pragma omp parallel for
    for (int i = 0; i < 3; ++i) {
        float sum = 0.0f;
        for (int j = 0; j < 3; ++j) {
            sum += A[i][j] * B[j];
        }
        result[i] = sum;
    }
}
// Helper function to invert a 4x4 matrix
bool invert4x4Matrix(float A[4][4], float result[4][4]) {
    const float epsilon = 1e-6f; // Small value to add to the diagonal for numerical stability

    // Regularize the matrix to improve numerical stability
    for (int i = 0; i < 4; ++i) {
        A[i][i] += epsilon;
    }

    // Compute the determinant of the matrix
    float det = A[0][0] * (A[1][1] * (A[2][2] * A[3][3] - A[2][3] * A[3][2]) -
                           A[1][2] * (A[2][1] * A[3][3] - A[2][3] * A[3][1]) +
                           A[1][3] * (A[2][1] * A[3][2] - A[2][2] * A[3][1])) -
                A[0][1] * (A[1][0] * (A[2][2] * A[3][3] - A[2][3] * A[3][2]) -
                           A[1][2] * (A[2][0] * A[3][3] - A[2][3] * A[3][0]) +
                           A[1][3] * (A[2][0] * A[3][2] - A[2][2] * A[3][0])) +
                A[0][2] * (A[1][0] * (A[2][1] * A[3][3] - A[2][3] * A[3][1]) -
                           A[1][1] * (A[2][0] * A[3][3] - A[2][3] * A[3][0]) +
                           A[1][3] * (A[2][0] * A[3][1] - A[2][1] * A[3][0])) -
                A[0][3] * (A[1][0] * (A[2][1] * A[3][2] - A[2][2] * A[3][1]) -
                           A[1][1] * (A[2][0] * A[3][2] - A[2][2] * A[3][0]) +
                           A[1][2] * (A[2][0] * A[3][1] - A[2][1] * A[3][0]));

    // Check if the determinant is close to zero (non-invertible matrix)
    if (std::fabs(det) < epsilon) {
        std::cerr << "Matrix inversion failed: Determinant is too small." << std::endl;
        return false; // Matrix is not invertible
    }

    // Compute the adjugate matrix
    float adj[4][4];
    adj[0][0] =  (A[1][1] * (A[2][2] * A[3][3] - A[2][3] * A[3][2]) -
                  A[1][2] * (A[2][1] * A[3][3] - A[2][3] * A[3][1]) +
                  A[1][3] * (A[2][1] * A[3][2] - A[2][2] * A[3][1]));
    adj[0][1] = -(A[1][0] * (A[2][2] * A[3][3] - A[2][3] * A[3][2]) -
                  A[1][2] * (A[2][0] * A[3][3] - A[2][3] * A[3][0]) +
                  A[1][3] * (A[2][0] * A[3][2] - A[2][2] * A[3][0]));
    adj[0][2] =  (A[1][0] * (A[2][1] * A[3][3] - A[2][3] * A[3][1]) -
                  A[1][1] * (A[2][0] * A[3][3] - A[2][3] * A[3][0]) +
                  A[1][3] * (A[2][0] * A[3][1] - A[2][1] * A[3][0]));
    adj[0][3] = -(A[1][0] * (A[2][1] * A[3][2] - A[2][2] * A[3][1]) -
                  A[1][1] * (A[2][0] * A[3][2] - A[2][2] * A[3][0]) +
                  A[1][2] * (A[2][0] * A[3][1] - A[2][1] * A[3][0]));

    adj[1][0] = -(A[0][1] * (A[2][2] * A[3][3] - A[2][3] * A[3][2]) -
                  A[0][2] * (A[2][1] * A[3][3] - A[2][3] * A[3][1]) +
                  A[0][3] * (A[2][1] * A[3][2] - A[2][2] * A[3][1]));
    adj[1][1] =  (A[0][0] * (A[2][2] * A[3][3] - A[2][3] * A[3][2]) -
                  A[0][2] * (A[2][0] * A[3][3] - A[2][3] * A[3][0]) +
                  A[0][3] * (A[2][0] * A[3][2] - A[2][2] * A[3][0]));
    adj[1][2] = -(A[0][0] * (A[2][1] * A[3][3] - A[2][3] * A[3][1]) -
                  A[0][1] * (A[2][0] * A[3][3] - A[2][3] * A[3][0]) +
                  A[0][3] * (A[2][0] * A[3][1] - A[2][1] * A[3][0]));
    adj[1][3] =  (A[0][0] * (A[2][1] * A[3][2] - A[2][2] * A[3][1]) -
                  A[0][1] * (A[2][0] * A[3][2] - A[2][2] * A[3][0]) +
                  A[0][2] * (A[2][0] * A[3][1] - A[2][1] * A[3][0]));

    // Compute the remaining elements of the adjugate matrix (similar pattern)
    adj[2][0] =  (A[0][1] * (A[1][2] * A[3][3] - A[1][3] * A[3][2]) -
                  A[0][2] * (A[1][1] * A[3][3] - A[1][3] * A[3][1]) +
                  A[0][3] * (A[1][1] * A[3][2] - A[1][2] * A[3][1]));
    adj[2][1] = -(A[0][0] * (A[1][2] * A[3][3] - A[1][3] * A[3][2]) -
                  A[0][2] * (A[1][0] * A[3][3] - A[1][3] * A[3][0]) +
                  A[0][3] * (A[1][0] * A[3][2] - A[1][2] * A[3][0]));
    adj[2][2] =  (A[0][0] * (A[1][1] * A[3][3] - A[1][3] * A[3][1]) -
                  A[0][1] * (A[1][0] * A[3][3] - A[1][3] * A[3][0]) +
                  A[0][3] * (A[1][0] * A[3][1] - A[1][1] * A[3][0]));
    adj[2][3] = -(A[0][0] * (A[1][1] * A[3][2] - A[1][2] * A[3][1]) -
                  A[0][1] * (A[1][0] * A[3][2] - A[1][2] * A[3][0]) +
                  A[0][2] * (A[1][0] * A[3][1] - A[1][1] * A[3][0]));

    // Divide the adjugate matrix by the determinant to get the inverse
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            result[i][j] = adj[i][j] / det;
        }
    }

    return true; // Matrix inversion successful
}
bool isOutlier(float current, float previous, float threshold) {
    return std::fabs(current - previous) > threshold;
}
void filterOutliers(float& front, float& back, float& left, float& right,
    float& prevFront, float& prevBack, float& prevLeft, float& prevRight,
    float threshold) {
if (isOutlier(front, prevFront, threshold)) {
front = prevFront; // Replace with previous valid reading
}
if (isOutlier(back, prevBack, threshold)) {
back = prevBack;
}
if (isOutlier(left, prevLeft, threshold)) {
left = prevLeft;
}
if (isOutlier(right, prevRight, threshold)) {
right = prevRight;
}

// Update previous readings
prevFront = front;
prevBack = back;
prevLeft = left;
prevRight = right;
}
void setInitialState(float x, float y, float theta) {
    X[0] = x;
    X[1] = y;
    X[2] = theta;
}
// Kalman filter update function
void kalmanFilterUpdate(float deltaX, float deltaY, float deltaTheta) {
    // Prediction step
    float U[3] = {deltaX, deltaY, deltaTheta};
    float X_pred[3];
    matrixVectorMultiply(P, U, X_pred);

    float P_pred[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P_pred[i][j] = P[i][j] + Q[i][j];
        }
    }
    filterOutliers(frontSensor, backSensor, leftSensor, rightSensor,
        prevFront, prevBack, prevLeft, prevRight, threshold);

    // Measurement residual (Y = Z - H * X_pred)
    float Z[4] = {frontSensor, backSensor, leftSensor, rightSensor};
    float Y[4];
    for (int i = 0; i < 4; ++i) {
        Y[i] = Z[i];
        for (int j = 0; j < 3; ++j) {
            Y[i] -= H[i][j] * X_pred[j];
        }
    }
    // Kalman gain (K = P_pred * H^T * (H * P_pred * H^T + R)^-1)
    float S[4][4];
    float temp[4][3];
    matrixMultiply4x3_3x3(H, P_pred, temp);
    matrixMultiply4x3_3x4(temp, H_T, S);
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            S[i][j] += R[i][j];
        }
    }

    float S_inv[4][4];
    if (!invert4x4Matrix(S, S_inv)) {
        return;
    }

    float K[3][4];
    float temp2[3][4];
    matrixMultiply3x3_3x4(P_pred, H_T, temp2);
    matrixMultiply3x4_4x4(temp2, S_inv, K);

    // Update state (X = X_pred + K * Y)
    for (int i = 0; i < 3; ++i) {
        X[i] = X_pred[i];
        for (int j = 0; j < 4; ++j) {
            X[i] += K[i][j] * Y[j];
        }
    }

    // Update covariance (P = (I - K * H) * P_pred)
    float KH[3][3];
    matrixMultiply3x4_4x3(K, H, KH);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P[i][j] = P_pred[i][j] - KH[i][j];
        }
    }
}