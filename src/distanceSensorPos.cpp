#include <cmath>
#define EIGEN_DONT_VECTORIZE
#include "eigen-3.4.0/Eigen/Dense"
#include "lemlibPIDs.h"
#include "robot-config.h"

/*PROBLEMS: 
bad sensor detection fails near corners
try to predict bad sensor true distance when sensor bad
*/
double d_1;
double d_2;
double d_3;
double d_4;
double prevD_1;
double prevD_2;
double prevD_3;
double prevD_4;
double d1Offset=0;
double d2Offset=0;
double d3Offset=0;
double d4Offset=0;
bool d1or3Obstructed;
bool d2or4Obstructed;
bool d1Obstructed;
bool d2Obstructed;
bool d3Obstructed;
bool d4Obstructed;
double theta;
double angleCalc;
double triangleAngle=90.0;
double toWall1;
double toWall2;
double toWall3;
double toWall4;
double X;
double Y;
const float threshold = 10.0f;
float toRad(float thetaF){
    return thetaF*M_PI/180;
}
void detectBadSensors(){
    if(round(d_1+d_3+d1Offset+d3Offset)!=round((sin(theta)+cos(theta))*144)){
        d1or3Obstructed=true;
    }
    if(round(d_2+d_4+d2Offset+d4Offset)!=round((sin(theta)+cos(theta))*144)){
        d2or4Obstructed=true;
    }
}
void update(){
    //SET D_1-4 TO THE VALUES OF THE SENSORS
    theta=chassis.getPose().theta;
    angleCalc=90.0;
    detectBadSensors();
    if(d1or3Obstructed){
        if(fabs(d_1-prevD_1)>threshold){
            d_1=prevD_1;
            d1Obstructed=true;
        }
        else d1Obstructed=false;
        if(fabs(d_3-prevD_3)>threshold){
            d_3=prevD_3;
            d3Obstructed=true;
        }
        else d3Obstructed=false;
    }
    if(d2or4Obstructed){
        if(fabs(d_2-prevD_2)>threshold){
            d_2=prevD_2;
            d2Obstructed=true;
        }
        else d2Obstructed=false;
        if(fabs(d_4-prevD_4)>threshold){
            d_4=prevD_4;
            d4Obstructed=true;
        }
        else d4Obstructed=false;
    }
    prevD_1=d_1;
    prevD_2=d_2;
    prevD_3=d_3;
    prevD_4=d_4;
    while(angleCalc<theta){
        angleCalc+=90.0;
    }
    triangleAngle=angleCalc-theta;
    toWall1=d_1*cos(toRad(triangleAngle))+d1Offset;
    toWall2=d_2*cos(toRad(triangleAngle+90))+d2Offset;
    toWall3=d_3*cos(toRad(triangleAngle+180))+d3Offset;
    toWall4=d_4*cos(toRad(triangleAngle+270))+d4Offset;
    X=toWall3*(cos(toRad(triangleAngle)))-toWall1*(cos(toRad(triangleAngle)))+toWall2*(sin(toRad(triangleAngle+90)))-toWall4*(sin(toRad(triangleAngle+90)));
    Y=toWall3*(sin(toRad(triangleAngle)))-toWall1*(sin(toRad(triangleAngle)))+toWall2*(cos(toRad(triangleAngle+90)))-toWall4*(cos(toRad(triangleAngle+90)));
}