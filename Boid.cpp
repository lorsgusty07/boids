#include "Boid.h"
#include <cmath>
#include <cstdlib>

// --- Vec3 Implementation ---
float Vec3::length() const { return std::sqrt(x * x + y * y + z * z); }

Vec3 Vec3::normalize() const {
  float l = length();
  if (l > 0) {
    return *this / l;
  }
  return *this;
}

float Vec3::distance(const Vec3 &v) const { return (*this - v).length(); }

// --- Boid Implementation ---
Boid::Boid(float x, float y, float z) : position(x, y, z) {
  // Velocidad inicial aleatoria
  float vx = (std::rand() % 100) / 100.0f * 2.0f - 1.0f;
  float vy = (std::rand() % 100) / 100.0f * 2.0f - 1.0f;
  float vz = (std::rand() % 100) / 100.0f * 2.0f - 1.0f;
  velocity =
      Vec3(vx, vy, vz).normalize() * 2.0f; // velocidad inicial normalizada
  acceleration = Vec3(0, 0, 0);

  maxForce = 0.05f; // maxima fuerza de maniobrabilidad
  maxSpeed = 3.0f;  // maxima velocidad
  minSpeed = 1.0f;  // minima velocidad
}

void Boid::applyForce(const Vec3 &force) { acceleration += force; }

void Boid::update(float dt) {

  velocity += acceleration;

  // Limitar la velocidad máxima y mínima
  float speed = velocity.length();
  if (speed > maxSpeed) {
    velocity = velocity.normalize() * maxSpeed;
  } else if (speed < minSpeed && speed > 0.0f) {
    velocity = velocity.normalize() * minSpeed;
  }

  position += velocity * dt;

  // Resetear aceleración
  acceleration = Vec3(0, 0, 0);
}

// Helper para calcular el vector de diferencia (Target - Source) respetando el
// mundo toroidal
Vec3 getDiff(const Vec3 &target, const Vec3 &source, float boundary, int mode) {
  Vec3 diff = target - source;
  if (mode == 0) { // Si es toroidal
    float width = boundary * 2.0f;
    if (diff.x > boundary)
      diff.x -= width;
    else if (diff.x < -boundary)
      diff.x += width;

    if (diff.y > boundary)
      diff.y -= width;
    else if (diff.y < -boundary)
      diff.y += width;

    if (diff.z > boundary)
      diff.z -= width;
    else if (diff.z < -boundary)
      diff.z += width;
  }
  return diff;
}

Vec3 Boid::separate(const std::vector<Boid> &boids, float separationDist,
                    float boundary, int mode) {
  Vec3 steer(0, 0, 0);
  int count = 0;

  for (const auto &other : boids) {
    Vec3 diff = getDiff(position, other.position, boundary,
                        mode); // vector desde OTHER hacia MI
    float d = diff.length();
    if ((d > 0) && (d < separationDist)) {
      // Vector de repulsión (alejarse del vecino)
      diff = diff.normalize() / d; // Más fuerte mientras más cerca
      steer += diff;
      count++;
    }
  }

  if (count > 0) {
    steer /= (float)count;
  }

  if (steer.length() > 0) {
    steer = steer.normalize() * maxSpeed;
    steer -= velocity;

    // Limitar fuerza de giro
    if (steer.length() > maxForce) {
      steer = steer.normalize() * maxForce;
    }
  }
  return steer;
}

Vec3 Boid::align(const std::vector<Boid> &boids, float neighborDist,
                 float boundary, int mode) {
  Vec3 sum(0, 0, 0);
  int count = 0;

  for (const auto &other : boids) {
    Vec3 diff = getDiff(other.position, position, boundary, mode);
    float d = diff.length();
    if ((d > 0) && (d < neighborDist)) {
      sum += other.velocity;
      count++;
    }
  }

  if (count > 0) {
    sum /= (float)count;
    sum = sum.normalize() * maxSpeed;

    Vec3 steer = sum - velocity;
    if (steer.length() > maxForce) {
      steer = steer.normalize() * maxForce;
    }
    return steer;
  }
  return Vec3(0, 0, 0);
}

Vec3 Boid::cohesion(const std::vector<Boid> &boids, float neighborDist,
                    float boundary, int mode) {
  Vec3 sum(0, 0, 0); // Centro de masa de vecinos
  int count = 0;

  for (const auto &other : boids) {
    Vec3 diff = getDiff(other.position, position, boundary,
                        mode); // Vector desde MI hacia OTHER
    float d = diff.length();
    if ((d > 0) && (d < neighborDist)) {
      sum += diff; // Sumamos la posición relativa en el mundo toroidal
      count++;
    }
  }

  if (count > 0) {
    sum /= (float)count; // Dirección relativa media
    Vec3 desired = sum.normalize() * maxSpeed;

    Vec3 steer = desired - velocity;
    if (steer.length() > maxForce) {
      steer = steer.normalize() * maxForce;
    }
    return steer;
  }
  return Vec3(0, 0, 0);
}

void Boid::flock(const std::vector<Boid> &boids, float sepWeight,
                 float aliWeight, float cohWeight, float neighborDist,
                 float separationDist, float boundary, int mode) {
  Vec3 sep = separate(boids, separationDist, boundary, mode);
  Vec3 ali = align(boids, neighborDist, boundary, mode);
  Vec3 coh = cohesion(boids, neighborDist, boundary, mode);

  sep *= sepWeight;
  ali *= aliWeight;
  coh *= cohWeight;

  applyForce(sep);
  applyForce(ali);
  applyForce(coh);
}

void Boid::borders(float limitX, float limitY, float limitZ, int mode) {
  if (mode == 0) {
    // Mundo Toroidal: Si cruza un borde, teletransportarse al opuesto
    if (position.x < -limitX)
      position.x = limitX;
    if (position.y < -limitY)
      position.y = limitY;
    if (position.z < -limitZ)
      position.z = limitZ;
    if (position.x > limitX)
      position.x = -limitX;
    if (position.y > limitY)
      position.y = -limitY;
    if (position.z > limitZ)
      position.z = -limitZ;
  } else {
    // Rebote: Invertir velocidad y reajustar posición
    if (position.x < -limitX) {
      position.x = -limitX;
      velocity.x *= -1;
    }
    if (position.y < -limitY) {
      position.y = -limitY;
      velocity.y *= -1;
    }
    if (position.z < -limitZ) {
      position.z = -limitZ;
      velocity.z *= -1;
    }
    if (position.x > limitX) {
      position.x = limitX;
      velocity.x *= -1;
    }
    if (position.y > limitY) {
      position.y = limitY;
      velocity.y *= -1;
    }
    if (position.z > limitZ) {
      position.z = limitZ;
      velocity.z *= -1;
    }
  }
}
