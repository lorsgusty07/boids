#ifndef BOID_H
#define BOID_H

#include <vector>

// Simple 3D Vector Structure
struct Vec3 {
    float x, y, z;
    
    Vec3(float x_ = 0, float y_ = 0, float z_ = 0) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
    Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(float s) const { return Vec3(x / s, y / s, z / s); }
    
    Vec3& operator+=(const Vec3& v) { x += v.x; y += v.y; z += v.z; return *this; }
    Vec3& operator-=(const Vec3& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& operator/=(float s) { x /= s; y /= s; z /= s; return *this; }
    
    float length() const;
    Vec3 normalize() const;
    float distance(const Vec3& v) const;
};

class Boid {
public:
    Vec3 position;
    Vec3 velocity;
    Vec3 acceleration;
    
    float maxForce;
    float minSpeed;
    float maxSpeed;

    Boid(float x, float y, float z);

    void applyForce(const Vec3& force);
    void update(float dt);
    
    // Reglas del comportamiento Flocking
    Vec3 separate(const std::vector<Boid>& boids, float separationDist, float boundary, int mode);
    Vec3 align(const std::vector<Boid>& boids, float neighborDist, float boundary, int mode);
    Vec3 cohesion(const std::vector<Boid>& boids, float neighborDist, float boundary, int mode);
    
    void flock(const std::vector<Boid>& boids, float sepWeight, float aliWeight, float cohWeight, float neighborDist, float separationDist, float boundary, int mode);
    
    // Mantiene los boids en un area limitada
    void borders(float limitX, float limitY, float limitZ, int mode);
};

#endif
