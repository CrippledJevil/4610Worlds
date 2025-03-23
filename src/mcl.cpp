#include <cmath>
#include <random>
#include <vector>
#include <iostream>
#include <thread>
#include <chrono>

// Structure to hold sensor data
struct SensorData {
    double distance1;
    double distance2;
    double distance3;
    double distance4;
    double inertialYaw; // Orientation in radians
};

// Structure to hold robot position
struct Position {
    double x;
    double y;
};

// Structure to represent a particle
struct Particle {
    double x;
    double y;
    double weight;
};

// Structure to hold sensor offsets
struct SensorOffset {
    double x; // X offset from the robot's center
    double y; // Y offset from the robot's center
};

const int fieldWidth = 144;
const int fieldHeight = 144;
const double maxRadius = 5.0; // Maximum movement radius (in inches) per update

// Function to generate random numbers
double randomDouble(double min, double max) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(min, max);
    return dis(gen);
}

// Function to check if a point is an obstacle
bool isObstacle(double x, double y) {
    double shiftedX = x + fieldWidth / 2.0;
    double shiftedY = y + fieldHeight / 2.0;

    // Outer walls
    if (shiftedX <= 0 || shiftedX >= fieldWidth || shiftedY <= 0 || shiftedY >= fieldHeight) {
        return true;
    }

    // Horizontal line obstacle in the middle
    if (shiftedY >= 70 && shiftedY <= 74 && shiftedX >= 50 && shiftedX <= 100) {
        return true;
    }

    // Circular obstacle at the center
    double centerX = fieldWidth / 2.0, centerY = fieldHeight / 2.0, radius = 10.0;
    if (std::pow(shiftedX - centerX, 2) + std::pow(shiftedY - centerY, 2) <= std::pow(radius, 2)) {
        return true;
    }

    return false;
}

// Function to initialize particles around a given (x, y) position
std::vector<Particle> initializeParticles(int numParticles, double startX, double startY, double spread) {
    std::vector<Particle> particles;
    int maxAttempts = 100; // Limit the number of attempts to find a valid position
    for (int i = 0; i < numParticles; ++i) {
        Particle p;
        int attempts = 0;
        do {
            p.x = randomDouble(startX - spread, startX + spread);
            p.y = randomDouble(startY - spread, startY + spread);
            attempts++;
        } while (isObstacle(p.x, p.y) && attempts < maxAttempts);

        if (attempts < maxAttempts) {
            p.weight = 1.0 / numParticles;
            particles.push_back(p);
        }
    }
    return particles;
}

// Function to simulate a distance sensor using raycasting, accounting for sensor offsets
double simulateSensorWithOffset(double robotX, double robotY, double robotTheta, const SensorOffset& offset, double sensorTheta) {
    // Calculate the global position of the sensor based on the robot's position, orientation, and sensor offset
    double sensorX = robotX + offset.x * std::cos(robotTheta) - offset.y * std::sin(robotTheta);
    double sensorY = robotY + offset.x * std::sin(robotTheta) + offset.y * std::cos(robotTheta);

    // Adjust the sensor's direction based on the robot's orientation
    double adjustedTheta = robotTheta + sensorTheta;

    // Perform raycasting from the sensor's global position
    double stepSize = 1.0;
    double maxRange = 144.0;

    double dx = std::cos(adjustedTheta) * stepSize;
    double dy = std::sin(adjustedTheta) * stepSize;

    double currentX = sensorX;
    double currentY = sensorY;

    for (double distance = 0; distance < maxRange; distance += stepSize) {
        if (isObstacle(currentX, currentY)) {
            return distance;
        }

        currentX += dx;
        currentY += dy;
    }

    return maxRange;
}

double gaussian(double mu, double sigma, double x) {     
    return std::exp(-0.5 * std::pow((x - mu) / sigma, 2)) / (sigma * std::sqrt(2 * M_PI)); 
}

// Function to calculate the weight of a particle based on sensor data
double calculateWeight(const Particle& particle, const SensorData& data, double sensorNoise, const std::vector<SensorOffset>& sensorOffsets) {
    // Use the inertialYaw (theta) from the sensor data for calculations
    double expectedDistance1 = simulateSensorWithOffset(particle.x, particle.y, data.inertialYaw, sensorOffsets[0], 0.0);
    double expectedDistance2 = simulateSensorWithOffset(particle.x, particle.y, data.inertialYaw, sensorOffsets[1], M_PI / 2);
    double expectedDistance3 = simulateSensorWithOffset(particle.x, particle.y, data.inertialYaw, sensorOffsets[2], M_PI);
    double expectedDistance4 = simulateSensorWithOffset(particle.x, particle.y, data.inertialYaw, sensorOffsets[3], 3 * M_PI / 2);

    // Apply outlier detection: Ignore readings that deviate significantly
    double threshold = 20.0; // Example threshold for outlier detection
    if (std::abs(data.distance1 - expectedDistance1) > threshold) expectedDistance1 = data.distance1;
    if (std::abs(data.distance2 - expectedDistance2) > threshold) expectedDistance2 = data.distance2;
    if (std::abs(data.distance3 - expectedDistance3) > threshold) expectedDistance3 = data.distance3;
    if (std::abs(data.distance4 - expectedDistance4) > threshold) expectedDistance4 = data.distance4;

    // Calculate weights using Gaussian noise model
    double weight1 = gaussian(data.distance1, sensorNoise, expectedDistance1);
    double weight2 = gaussian(data.distance2, sensorNoise, expectedDistance2);
    double weight3 = gaussian(data.distance3, sensorNoise, expectedDistance3);
    double weight4 = gaussian(data.distance4, sensorNoise, expectedDistance4);

    // Combine weights (product of individual weights)
    return weight1 * weight2 * weight3 * weight4;
}

void normalizeWeights(std::vector<Particle>& particles) {
    double totalWeight = 0.0;
    for (const auto& p : particles) {
        totalWeight += p.weight;
    }
    for (auto& p : particles) {
        p.weight /= totalWeight;
    }
}

std::vector<Particle> resampleParticles(const std::vector<Particle>& particles) {
    std::vector<Particle> newParticles;
    std::vector<double> cumulativeWeights;
    double cumulativeSum = 0.0;

    for (const auto& p : particles) {
        cumulativeSum += p.weight;
        cumulativeWeights.push_back(cumulativeSum);
    }

    for (size_t i = 0; i < particles.size(); ++i) {
        double randomValue = randomDouble(0, 1);
        for (size_t j = 0; j < particles.size(); ++j) {
            if (randomValue <= cumulativeWeights[j]) {
                newParticles.push_back(particles[j]);
                break;
            }
        }
    }

    return newParticles;
}

void moveParticles(std::vector<Particle>& particles, double maxRadius) {
    for (auto& particle : particles) {
        double dx = randomDouble(-maxRadius, maxRadius);
        double dy = randomDouble(-maxRadius, maxRadius);

        particle.x += dx;
        particle.y += dy;

        // Ensure particles stay within the field boundaries
        particle.x = std::max(-fieldWidth / 2.0, std::min(fieldWidth / 2.0, particle.x));
        particle.y = std::max(-fieldHeight / 2.0, std::min(fieldHeight / 2.0, particle.y));
    }
}

Position estimatePosition(const SensorData& data, std::vector<Particle>& particles, double sensorNoise, const std::vector<SensorOffset>& sensorOffsets) {
    for (auto& particle : particles) {
        particle.weight = calculateWeight(particle, data, sensorNoise, sensorOffsets);
    }

    normalizeWeights(particles);
    particles = resampleParticles(particles);

    Position estimatedPosition = {0.0, 0.0};
    double totalWeight = 0.0;

    for (const auto& particle : particles) {
        estimatedPosition.x += particle.x * particle.weight;
        estimatedPosition.y += particle.y * particle.weight;
        totalWeight += particle.weight;
    }

    if (totalWeight > 0) {
        estimatedPosition.x /= totalWeight;
        estimatedPosition.y /= totalWeight;
    }

    return estimatedPosition;
}

int main() {
    const int numParticles = 1000;
    const double sensorNoise = 5.0;
    const double initialX = 0.0; // Initial X position
    const double initialY = 0.0; // Initial Y position
    const double spread = 10.0;  // Spread of particles around the initial position

    // Define sensor offsets (example values, adjust based on your robot's design)
    std::vector<SensorOffset> sensorOffsets = {
        {5.0, 0.0},  // Front sensor offset (5 inches forward from the center)
        {0.0, 5.0},  // Right sensor offset (5 inches to the right of the center)
        {-5.0, 0.0}, // Back sensor offset (5 inches backward from the center)
        {0.0, -5.0}  // Left sensor offset (5 inches to the left of the center)
    };

    // Initialize particles around the initial position
    std::vector<Particle> particles = initializeParticles(numParticles, initialX, initialY, spread);

    // Example sensor data
    SensorData sensorData = {50.0, 60.0, 70.0, 80.0, 0.785};

    // Main loop
    while (true) {
        moveParticles(particles, maxRadius);

        Position robotPosition = estimatePosition(sensorData, particles, sensorNoise, sensorOffsets);

        std::cout << "Estimated Position: X = " << robotPosition.x
                  << ", Y = " << robotPosition.y << std::endl;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return 0;
}