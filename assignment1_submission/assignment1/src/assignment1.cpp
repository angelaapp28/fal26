/**
   EN.601.463/663
   Assignment #1 

   Cartesian trajectory generation
   
 */
#include "assignment1.hpp"
#include <math.h>

// Compute the forward kinematics (position and orientation)
// input: the joints angles
// output: the 4x4 homogeneous transformation
void ForwardKinematics( double q1, double q2, double q3, double q4, double q5, double q6, double E[4][4] ){
  
  for(int r=0; r<4; r++)
    for(int c=0; c<4; c++)
      E[r][c] = 0.0;

  // fill in values from matlab
  E[0][0] = cos(q1+q2+q3+q4+q5+q6);
  E[0][1] = -sin(q1+q2+q3+q4+q5+q6);
  E[0][3] = sin(q1+q2+q3+q4+q5)*(-1.0/1.0E+1)-cos(q1+q2+q3)*(4.9E+1/1.25E+2)+sin(q1+q2+q3+q4)/1.0E+1-cos(q1+q2)*(1.7E+1/4.0E+1);
  E[1][0] = sin(q1+q2+q3+q4+q5+q6);
  E[1][1] = cos(q1+q2+q3+q4+q5+q6);
  E[1][3] = sin(q1+q2+q3)*(-4.9E+1/1.25E+2)-cos(q1+q2+q3+q4)/1.0E+1-sin(q1+q2)*(1.7E= cos(q5)*sin(q6)*1.0E-1);
  E[2][2] = 1.0;
  E[2][3] = 3.7E+1/1.25E+2;
  E[3][3] = 1.0;

 
}

// Compute the inverse of the forward kinematics (position and orientation)
// input: the joints angles
// output: the 4x4 homogeneous transformation
void ForwardKinematicsInverse( double q1, double q2, double q3, double q4, double q5, double q6, double E[4][4] ){

  for(int r=0; r<4; r++)
    for(int c=0; c<4; c++)
      E[r][c] = 0.0;

    E[0][0] = cos(q1+q2+q3+q4+q5+q6);
    E[0][1] = sin(q1+q2+q3+q4+q5+q6);
    E[0][3] = cos(q4+q5+q6)*(4.9E+1/1.25E+2)+cos(q3+q4+q5+q6)*(1.7E+1/4.0E+1)+sin(q5+q6)/1.0E+1-sin(q6)/1.0E+1;
    E[1][0] = -sin(q1+q2+q3+q4+q5+q6);
    E[1][1] = cos(q1+q2+q3+q4+q5+q6);
    E[1][3] = sin(q4+q5+q6)*(-4.9E+1/1.25E+2)-sin(q3+q4+q5+q6)*(1.7E+1/4.0E+1)+cos(q5+q6)/1.0E+1-cos(q6)/1.0E+1;
    E[2][2] = 1.0;
    E[2][3] = -3.7E+1/1.25E+2;
    E[3][3] = 1.0;
}

// Compute the Adjoint transformation inverse matrix
// input E: the rotation/translation between the base and the hand frame
//          (as computed by the forward kinematics)
// output Ad: the 6x6 adjoint transformation inverse matrix
void AdjointTransformationInverse( double E[4][4], double Ad[6][6] ){

  for(int r=0; r<6; r++)
    for(int c=0; c<6; c++)
      Ad[r][c] = 0.0;  

       Ad[0][0] = cos(q1+q2+q3+q4+q5+q6);
       Ad[0][1] = sin(q1+q2+q3+q4+q5+q6);
       Ad[0][3] = sin(q1+q2+q3+q4+q5+q6)*(-3.7E+1/1.25E+2);
       Ad[0][4] = cos(q1+q2+q3+q4+q5+q6)*(3.7E+1/1.25E+2);
       Ad[0][5] = sin(q4+q5+q6)*(-4.9E+1/1.25E+2)-sin(q3+q4+q5+q6)*(1.7E+1/4.0E+1)+cos(q5+q6)/1.0E+1-cos(q6)/1.0E+1;
       Ad[1][0] = -sin(q1+q2+q3+q4+q5+q6);
       Ad[1][1] = cos(q1+q2+q3+q4+q5+q6);
       Ad[1][3] = cos(q1+q2+q3+q4+q5+q6)*(-3.7E+1/1.25E+2);
       Ad[1][4] = sin(q1+q2+q3+q4+q5+q6)*(-3.7E+1/1.25E+2);
       Ad[1][5] = cos(q4+q5+q6)*(-4.9E+1/1.25E+2)-cos(q3+q4+q5+q6)*(1.7E+1/4.0E+1)-sin(q5+q6)/1.0E+1+sin(q6)/1.0E+1;
       Ad[2][2] = 1.0;
       Ad[2][3] = sin(q1+q2+q3)*(-4.9E+1/1.25E+2)-cos(q1+q2+q3+q4)/1.0E+1-sin(q1+q2)*(1.7E+1/4.0E+1)+cos(q1+q2+q3+q4+q5)/1.0E+1;
       Ad[2][4] = sin(q1+q2+q3+q4+q5)/1.0E+1+cos(q1+q2+q3)*(4.9E+1/1.25E+2)-sin(q1+q2+q3+q4)/1.0E+1+cos(q1+q2)*(1.7E+1/4.0E+1);
       Ad[3][3] = cos(q1+q2+q3+q4+q5+q6);
       Ad[3][4] = sin(q1+q2+q3+q4+q5+q6);
       Ad[4][3] = -sin(q1+q2+q3+q4+q5+q6);
       Ad[4][4] = cos(q1+q2+q3+q4+q5+q6);
       Ad[5][5] = 1.0;
  
  
  
  
}

// Compute and return the Jacobian of the robot given the current joint positions
// input: the joints angles
// output: the 6x6 Jacobian
void Jacobian( double q1, double q2, double q3, double q4, double q5, double q6, double J[6][6] ){
  
  for(int r=0; r<6; r++)
    for(int c=0; c<6; c++)
      J[r][c] = 0.0;


  J[0][2] = sin(q1+q2)*(-1.7E+1/4.0E+1);
  J[0][3] = sin(q1+q2+q3)*(-4.9E+1/1.25E+2)-sin(q1+q2)*(1.7E+1/4.0E+1);
  J[0][4] = sin(q1+q2+q3)*(-4.9E+1/1.25E+2)-cos(q1+q2+q3+q4)/1.0E+1-sin(q1+q2)*(1.7E+1/4.0E+1);
  J[0][5] = sin(q1+q2+q3)*(-4.9E+1/1.25E+2)-cos(q1+q2+q3+q4)/1.0E+1-sin(q1+q2)*(1.7E+1/4.0E+1)+cos(q1+q2+q3+q4+q5)/1.0E+1;
  J[1][2] = cos(q1+q2)*(1.7E+1/4.0E+1);
  J[1][3] = cos(q1+q2+q3)*(4.9E+1/1.25E+2)+cos(q1+q2)*(1.7E+1/4.0E+1);
  J[1][4] = cos(q1+q2+q3)*(4.9E+1/1.25E+2)-sin(q1+q2+q3+q4)/1.0E+1+cos(q1+q2)*(1.7E+1/4.0E+1);
  J[1][5] = sin(q1+q2+q3+q4+q5)/1.0E+1+cos(q1+q2+q3)*(4.9E+1/1.25E+2)-sin(q1+q2+q3+q4)/1.0E+1+cos(q1+q2)*(1.7E+1/4.0E+1);
  J[5][0] = 1.0;
  J[5][1] = 1.0;
  J[5][2] = 1.0;
  J[5][3] = 1.0;
  J[5][4] = 1.0;
  J[5][5] = 1.0;

}

