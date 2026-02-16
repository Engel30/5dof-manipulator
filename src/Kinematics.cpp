#include "Kinematics.h"

Kinematics::Kinematics() {
    // 1. Configurazione Parametri DH (Copiati dal tuo kinematics.py)
    // Joint 0
    _dh[0] = { -17.2f,  (float)radians(-90), 56.5f,  (float)radians(90),  1.0f };
    // Joint 1
    _dh[1] = { 120.0f,  0.0f,                0.0f,   (float)radians(207), 1.135f };
    // Joint 2
    _dh[2] = { 40.0f,   (float)radians(90),  0.0f,   (float)radians(90),  1.0f };
    // Joint 3
    _dh[3] = { 0.0f,    (float)radians(90),  165.0f, (float)radians(90),  1.0f };
    // Joint 4
    _dh[4] = { 38.0f,   0.0f,                0.0f,   (float)radians(-7),  1.0f };

    // 2. Angoli di riposo
    _zeroAngles[0] = 90.0f;
    _zeroAngles[1] = 180.0f;
    _zeroAngles[2] = 10.0f;
    _zeroAngles[3] = 90.0f;
    _zeroAngles[4] = 90.0f;

    // 3. Limiti Giunti (0-180 gradi standard)
    for(int i=0; i<5; i++) {
        _jointLimits[i][0] = 0.0f;
        _jointLimits[i][1] = 180.0f;
    }

    // 4. Ambiente
    _floorZ = -70.0f;
    // Box Microcontrollore (40, -80, -70) -> (210, 80, 0)
    _mcuBox = {40.0f, -80.0f, -70.0f, 210.0f, 80.0f, 0.0f};
}

Matrix<4,4> Kinematics::dhMatrix(float a, float alpha, float d, float theta) {
    float ct = cos(theta);
    float st = sin(theta);
    float ca = cos(alpha);
    float sa = sin(alpha);

    Matrix<4,4> T;
    T = {
        ct, -st * ca,  st * sa, a * ct,
        st,  ct * ca, -ct * sa, a * st,
        0.0f, sa,       ca,      d,
        0.0f, 0.0f,     0.0f,    1.0f
    };
    return T;
}

void Kinematics::forwardKinematics(float j0, float j1, float j2, float j3, float j4, float &x, float &y, float &z) {
    float angles[] = {j0, j1, j2, j3, j4};
    forwardKinematics(angles, x, y, z);
}

void Kinematics::forwardKinematics(const float* angles, float &x, float &y, float &z) {
    Matrix<4,4> T = {
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    };

    for (int i = 0; i < 5; i++) {
        // Conversione angolo in rad, scale e offset
        float theta = radians(angles[i] * _dh[i].scale) - _dh[i].theta0;
        
        Matrix<4,4> Ti = dhMatrix(_dh[i].a, _dh[i].alpha, _dh[i].d, theta);
        T = T * Ti;
    }

    x = T(0, 3);
    y = T(1, 3);
    z = T(2, 3);
}

bool Kinematics::checkCollision(float x, float y, float z) {
    // Floor
    if (z < _floorZ) return true;
    
    // MCU Box
    if (x >= _mcuBox.min_x && x <= _mcuBox.max_x &&
        y >= _mcuBox.min_y && y <= _mcuBox.max_y &&
        z >= _mcuBox.min_z && z <= _mcuBox.max_z) {
        return true;
    }
    
    return false;
}

// Calcolo Jacobiano Numerico
void Kinematics::computeJacobian(const float* angles, Matrix<3,5> &J) {
    float currentPos[3];
    float x, y, z;
    forwardKinematics(angles, x, y, z);
    currentPos[0] = x; currentPos[1] = y; currentPos[2] = z;

    float delta = 0.1f; // delta piccolo per derivata

    for (int i = 0; i < 5; i++) {
        float perturbedAngles[5];
        // Copia array
        for(int k=0; k<5; k++) perturbedAngles[k] = angles[k];
        
        perturbedAngles[i] += delta;
        
        float px, py, pz;
        forwardKinematics(perturbedAngles, px, py, pz);
        
        J(0, i) = (px - currentPos[0]) / delta;
        J(1, i) = (py - currentPos[1]) / delta;
        J(2, i) = (pz - currentPos[2]) / delta;
    }
}

bool Kinematics::inverseKinematics(float tx, float ty, float tz, float* out_angles) {
    // 0. Check preliminare collisione target
    if (checkCollision(tx, ty, tz)) return false;

    // 1. Inizializzazione
    // Partiamo dalla posizione attuale (gli angoli passati in out_angles)
    // o dagli angoli di zero se non specificati.
    // Qui assumiamo che out_angles contenga già una stima iniziale (es. posizione corrente)
    float currentAngles[5];
    for(int i=0; i<5; i++) currentAngles[i] = out_angles[i];

    float damping = 0.1f;
    int max_iter = 200; // Aumentato per permettere convergenza
    float tolerance = 2.0f; // 2mm tolleranza

    // Target vector
    Matrix<3> targetPos = {tx, ty, tz};

    for (int iter = 0; iter < max_iter; iter++) {
        // FK Corrente
        float cx, cy, cz;
        forwardKinematics(currentAngles, cx, cy, cz);
        Matrix<3> currentPos = {cx, cy, cz};

        // Errore
        Matrix<3> error = targetPos - currentPos;
        float errorNorm = sqrt(pow(error(0),2) + pow(error(1),2) + pow(error(2),2));

        if (errorNorm < tolerance) {
            // Convergenza!
            // Copia risultato
            for(int i=0; i<5; i++) out_angles[i] = currentAngles[i];
            return true;
        }

        // Jacobiano
        Matrix<3,5> J;
        computeJacobian(currentAngles, J);

        // Damped Least Squares: delta_theta = J.T * (J * J.T + lambda^2 * I)^-1 * error
        // BLA non ha solve() generico potente come NumPy, usiamo la trasposta semplice (Gradiente) 
        // per risparmiare risorse, oppure approssimazione DLS.
        // Metodo Jacobiano Trasposto (più leggero per MCU):
        // delta_theta = alpha * J.T * error
        
        Matrix<5,3> JT = ~J; // Trasposta
        Matrix<5> deltaTheta = JT * error; // Gradiente
        
        // Scaling step (alpha) 
        // Aumentiamo alpha perché abbiamo il clamping che ci protegge
        float alpha = 0.05f; 

        for(int i=0; i<5; i++) {
            float step = alpha * deltaTheta(i);
            
            // Limitiamo lo step massimo per stabilità
            if (step > 10.0f) step = 10.0f;
            if (step < -10.0f) step = -10.0f;

            currentAngles[i] += step;
            // Clamping
            currentAngles[i] = clampAngle(currentAngles[i], i);
        }
        
        if (iter % 10 == 0) {
             Serial.printf("[IK] Iter %d Error: %.2f\n", iter, errorNorm);
        }
    }

    // Se arriviamo qui, non ha converso completamente
    // Ritorniamo comunque la best guess se l'errore è accettabile?
    // Per ora ritorniamo false per sicurezza
    return false;
}

float Kinematics::clampAngle(float angle, int joint_idx) {
    if (angle < _jointLimits[joint_idx][0]) return _jointLimits[joint_idx][0];
    if (angle > _jointLimits[joint_idx][1]) return _jointLimits[joint_idx][1];
    return angle;
}
