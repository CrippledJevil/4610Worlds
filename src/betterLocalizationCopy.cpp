#include <algorithm>
#include <list>
#include <stdexcept>
#include <vector>
#include "lemlibPIDs.h"
#include "robot-config.h"
class Vec2d{
    public:
        float x;
        float y;
        Vec2d(float x, float y) {
            this->x = x;
            this->y = y;
        }

        bool operator==(const Vec2d& other) const {
            const float epsilon = 1e-5; // Tolerance for floating-point comparison
            return fabs(x - other.x) < epsilon && fabs(y - other.y) < epsilon;
        }
        Vec2d rotate(float angle) {
            float newX = x * cos(angle) - y * sin(angle);
            float newY = x * sin(angle) + y * cos(angle);
            return Vec2d(newX, newY);
        }

    float slopeTo(Vec2d other){
        return (other.y - y) / (other.x - x);
    }

    float lineIntercept(float slope){
        return y - slope * x;
    }
};

Vec2d pose = Vec2d(0.0, 0.0);
Vec2d prevPose = Vec2d(0.0, 0.0);
Vec2d drivePose = Vec2d(0.0, 0.0);
float prevLeftPos = 0.0f;
float prevRightPos = 0.0f;
const float SENSOR_X_OFFSETS[4] = {5.0, 0.0, -5.0, 0.0}; // Front, Right, Back, Left
const float SENSOR_Y_OFFSETS[4] = {0.0, 5.0, 0.0, -5.0}; // Front, Right, Back, Left
class Line{
    public:
        float slope;
        float intercept;
        Line(float slope, float intercept) {
            this->slope = slope;
            this->intercept = intercept;
        }
        std::list<Vec2d>intersections(std::list<Line> lines) const {
            std::list<Vec2d> results;
            std::transform(lines.begin(), lines.end(), std::back_inserter(results),
                        [this](const Line& line) { return intersection(line); });
            return results;
        }

        Vec2d intersection(Line other) const {
            try {
                float a = (other.intercept - intercept) / (other.slope - slope);
                return Vec2d(
                    round(a*100)/100,
                    round((slope * a + intercept)*100)/100
                );
            } catch (const std::exception& e) {
                throw std::invalid_argument("Lines are parallel and do not intersect.");
            }
        }

        Vec2d verticalIntersection(float x){
            return Vec2d(x, slope * x + intercept);
        }

        Vec2d horizontalIntersection(float y){
            return Vec2d(slope * y + intercept, y);
        }

        Line translate(Vec2d point) const {
            float newIntercept = intercept - slope * point.x + point.y;
            return Line(slope, newIntercept);
        }
};

float getLeftDistance() {
    // Wheel diameter in inches (example: 4 inches)
    const float wheelDiameter = 4.0;
    const float wheelCircumference = M_PI * wheelDiameter;

    // Get the encoder value in degrees from the left motor
    float leftPos = left_motors.get_position();
    float degrees = leftPos-prevLeftPos; // Returns degrees

    // Convert degrees to rotations
    float rotations = degrees / 360.0;

    // Calculate the distance traveled
    float distance = rotations * wheelCircumference;
    prevLeftPos = leftPos;
    return distance;
}

float getRightDistance() {
    // Wheel diameter in inches (example: 4 inches)
    const float wheelDiameter = 4.0;
    const float wheelCircumference = M_PI * wheelDiameter;

    // Get the encoder value in degrees from the left motor
    float rightPos = right_motors.get_position(); // Returns degrees
    float degrees = rightPos-prevRightPos;
    // Convert degrees to rotations
    float rotations = degrees / 360.0;

    // Calculate the distance traveled
    float distance = rotations * wheelCircumference;
    prevRightPos = rightPos;
    return distance;
}

Vec2d driveEncoderPos(){
    const float WHEEL_BASE = 12.0;
    Vec2d prevPos = prevPose;
    float leftDistance = getLeftDistance();
    float rightDistance = getRightDistance();
    float angle = imu.get_heading()*M_PI/180;
    if (fabs(leftDistance - rightDistance) < 1e-5) {
        float delta_x = leftDistance * cos(angle);
        float delta_y = leftDistance * sin(angle);
        drivePose = Vec2d(prevPos.x + delta_x, prevPos.y + delta_y);
        return Vec2d(prevPos.x + delta_x, prevPos.y + delta_y);
    }
    if (leftDistance == 0 && rightDistance == 0) return drivePose;
    float delta_angle = (rightDistance - leftDistance) / WHEEL_BASE;
    if (fabs(delta_angle) < 1e-5) {
        float delta_x = leftDistance * cos(angle);
        float delta_y = leftDistance * sin(angle);
        drivePose = Vec2d(prevPos.x + delta_x, prevPos.y + delta_y);
        return Vec2d(prevPos.x + delta_x, prevPos.y + delta_y);
    }
    float arc_radius = (rightDistance + leftDistance) / (2 * delta_angle);
    float delta_x = arc_radius * (sin(angle + delta_angle) - sin(angle));
    float delta_y = arc_radius * (cos(angle) - cos(angle + delta_angle));
    drivePose = Vec2d(prevPos.x + delta_x, prevPos.y + delta_y);
    return drivePose;
}

Vec2d findEstimate(std::list<Line> left, std::list<Line> top, std::list<Line> right, std::list<Line> bottom){
    std::list<Vec2d> leftsIntersections;
    for (const auto& line : left) {
        auto intersections = line.intersections(top);
        intersections.splice(intersections.end(), line.intersections(right));
        intersections.splice(intersections.end(), line.intersections(bottom));
        leftsIntersections.splice(leftsIntersections.end(), intersections);
    }
    
    std::list<Vec2d> topsIntersections;
    for (const auto& line : top) {
        auto intersections = line.intersections(left);
        intersections.splice(intersections.end(), line.intersections(right));
        intersections.splice(intersections.end(), line.intersections(bottom));
        topsIntersections.splice(topsIntersections.end(), intersections);
    }
    
    std::list<Vec2d> rightsIntersections;
    for (const auto& line : right) {
        auto intersections = line.intersections(top);
        intersections.splice(intersections.end(), line.intersections(left));
        intersections.splice(intersections.end(), line.intersections(bottom));
        rightsIntersections.splice(rightsIntersections.end(), intersections);
    }
    
    std::list<Vec2d> bottomsIntersections;
    for (const auto& line : bottom) {
        auto intersections = line.intersections(top);
        intersections.splice(intersections.end(), line.intersections(left));
        intersections.splice(intersections.end(), line.intersections(right));
        bottomsIntersections.splice(bottomsIntersections.end(), intersections);
    }
    std::list<Vec2d> allIntersections;
    allIntersections.splice(allIntersections.end(), leftsIntersections);
    allIntersections.splice(allIntersections.end(), topsIntersections);
    allIntersections.splice(allIntersections.end(), rightsIntersections);
    allIntersections.splice(allIntersections.end(), bottomsIntersections);

    // map to occurance
    int maxOccurances = 0;
    std::vector<Vec2d> possiblePoints;
    for(Vec2d a : allIntersections) {
        int occurances = std::count(allIntersections.begin(), allIntersections.end(), a);
        if (occurances == 4) return a;
        if(occurances == 3) possiblePoints.push_back(a);
    }
    Vec2d drivePos = driveEncoderPos();
    if(possiblePoints.size()==0)return drivePos;
    const float threshold=2.0f;
    Vec2d deltaPointOne = Vec2d(possiblePoints[0].x-drivePos.x, possiblePoints[0].y-drivePos.y);
    Vec2d deltaPointTwo = Vec2d(possiblePoints[1].x-drivePos.x, possiblePoints[1].y-drivePos.y);
    float deltaOneDist = sqrt((deltaPointOne.x*deltaPointOne.x)+(deltaPointOne.y*deltaPointOne.y));
    float deltaTwoDist = sqrt((deltaPointTwo.x*deltaPointTwo.x)+(deltaPointTwo.y*deltaPointTwo.y));
    if(deltaOneDist<deltaTwoDist&&deltaOneDist<threshold) return possiblePoints[0];
    if(deltaTwoDist<deltaOneDist&&deltaTwoDist<threshold) return possiblePoints[1];
    return drivePos;
}

Vec2d calculate(float imuHeading, float leftDistance, float rightDistance, float topDistance, float bottomDistance){
    Vec2d fieldSize = Vec2d(144.0, 144.0);

    float adjustedLeftDistance = leftDistance + SENSOR_X_OFFSETS[3] * cos(imuHeading) + SENSOR_Y_OFFSETS[3] * sin(imuHeading);
    float adjustedRightDistance = rightDistance + SENSOR_X_OFFSETS[1] * cos(imuHeading) + SENSOR_Y_OFFSETS[1] * sin(imuHeading);
    float adjustedTopDistance = topDistance + SENSOR_X_OFFSETS[0] * cos(imuHeading) + SENSOR_Y_OFFSETS[0] * sin(imuHeading);
    float adjustedBottomDistance = bottomDistance + SENSOR_X_OFFSETS[2] * cos(imuHeading) + SENSOR_Y_OFFSETS[2] * sin(imuHeading);

    if (fabs(fmod(imuHeading, 90.0)) < 1e-5) {
        float avgX = adjustedLeftDistance;
        float avgY = adjustedTopDistance;
        return Vec2d(avgX, avgY).rotate(imuHeading);
    }

    Vec2d topLeft = Vec2d(-fieldSize.x / 2, fieldSize.y / 2).rotate(-imuHeading);
    Vec2d topRight = Vec2d(fieldSize.x / 2, fieldSize.y / 2).rotate(-imuHeading);
    Vec2d bottomLeft = Vec2d(-fieldSize.x / 2, -fieldSize.y / 2).rotate(-imuHeading);
    Vec2d bottomRight = Vec2d(fieldSize.x / 2, -fieldSize.y / 2).rotate(-imuHeading);

    Line leftWall = Line(topLeft.slopeTo(bottomLeft), topLeft.lineIntercept(topLeft.slopeTo(bottomLeft)));
    Line rightWall = Line(leftWall.slope, topRight.lineIntercept(leftWall.slope));
    Line topWall = Line(topLeft.slopeTo(topRight), topLeft.lineIntercept(topLeft.slopeTo(topRight)));
    Line bottomWall = Line(topWall.slope, bottomLeft.lineIntercept(topWall.slope));

    Line left = leftWall.translate(Vec2d(adjustedLeftDistance, 0.0));
    Line right = rightWall.translate(Vec2d(adjustedRightDistance, 0.0));
    Line top = topWall.translate(Vec2d(0.0, adjustedTopDistance));
    Line bottom = bottomWall.translate(Vec2d(0.0, adjustedBottomDistance));

    // replace this segment with just a [floor(heading / 90.0)] type shit but im lazy and supermaven is cooking

    std::list<Line> possibleLeft;
    if (imuHeading < 90.0)       possibleLeft = {left, bottom};
    else if (imuHeading < 180.0) possibleLeft = {bottom, right};
    else if (imuHeading < 270.0) possibleLeft = {right, top};
    else                         possibleLeft = {top, left};

    std::list<Line> possibleBottom;
    if (imuHeading < 90.0)       possibleBottom = {bottom, right};
    else if (imuHeading < 180.0) possibleBottom = {right, top};
    else if (imuHeading < 270.0) possibleBottom = {top, left};
    else                         possibleBottom = {left, bottom};

    std::list<Line> possibleRight;
    if (imuHeading < 90.0)       possibleRight = {right, top};
    else if (imuHeading < 180.0) possibleRight = {top, left};
    else if (imuHeading < 270.0) possibleRight = {left, bottom};
    else                         possibleRight = {bottom, right};

    std::list<Line> possibleTop;
    if (imuHeading < 90.0)       possibleTop = {top, left};
    else if (imuHeading < 180.0) possibleTop = {left, bottom};
    else if (imuHeading < 270.0) possibleTop = {bottom, right};
    else                         possibleTop = {right, top};

    std::list<Line> newLeft;
    for (const auto& line : possibleLeft) newLeft.push_back(line.translate(Vec2d(adjustedLeftDistance, 0.0)));
    std::list<Line> newRight;
    for (const auto& line : possibleRight) newRight.push_back(line.translate(Vec2d(adjustedRightDistance, 0.0)));
    std::list<Line> newTop;
    for (const auto& line : possibleTop) newTop.push_back(line.translate(Vec2d(0.0, adjustedTopDistance)));
    std::list<Line> newBottom;
    for (const auto& line : possibleBottom) newBottom.push_back(line.translate(Vec2d(0.0, adjustedBottomDistance)));

    return findEstimate(newLeft, newTop, newRight, newBottom);
}

void updatePose(){
    Vec2d prevPos = pose;
    prevLeftPos = left_motors.get_position();
    prevRightPos = right_motors.get_position();
    float imuHeading = imu.get_heading();
    float leftDistance;
    float rightDistance;
    float topDistance;
    float bottomDistance;
    pose = calculate(imuHeading, leftDistance, rightDistance, topDistance, bottomDistance);
    prevPose = prevPos;
}