#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <Arduino.h>
#include <BasicLinearAlgebra.h>

using namespace BLA;

// Parametri Denavit-Hartenberg per un giunto
struct DHParams {
    float a;      // Link length (mm)
    float alpha;  // Link twist (rad)
    float d;      // Link offset (mm)
    float theta0; // Angle offset (rad)
    float scale;  // Scale factor (per correggere non-linearità servo)
};

// Limiti dello spazio di lavoro (Obstacle Box)
struct ObstacleBox {
    float min_x, min_y, min_z;
    float max_x, max_y, max_z;
};

class Kinematics {
public:
    Kinematics();

    // Cinematica Diretta: Angoli -> Posizione End Effector
    // Restituisce true se tutto ok
    // Output: x, y, z (mm)
    void forwardKinematics(float j0, float j1, float j2, float j3, float j4, float &x, float &y, float &z);

    // Wrapper per array
    void forwardKinematics(const float* angles, float &x, float &y, float &z);

    // Cinematica Inversa: Target XYZ -> Angoli Giunti
    // Restituisce true se ha trovato una soluzione valida
    bool inverseKinematics(float tx, float ty, float tz, float* out_angles);

    // Verifica collisioni
    bool checkCollision(float x, float y, float z);

    // Getters per parametri DH (se servissero per debug)
    DHParams getParams(int joint_idx);

private:
    // 5 Giunti
    DHParams _dh[5];
    
    // Angoli di riposo (Zero)
    float _zeroAngles[5];
    
    // Limiti Giunti
    float _jointLimits[5][2]; // [min, max] per ogni giunto
    
    // Ambiente
    float _floorZ;
    ObstacleBox _mcuBox;

    // Helper: Matrice di Trasformazione DH
    Matrix<4,4> dhMatrix(float a, float alpha, float d, float theta);
    
    // Helper: Clamping angoli
    float clampAngle(float angle, int joint_idx);
    
    // Algoritmo Damped Least Squares
    // Calcola lo Jacobiano numerico
    void computeJacobian(const float* angles, Matrix<3,5> &J);
};

#endif
